# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Non-blocking Linux /dev/input/event* USB mouse and keyboard reader (stdlib only)."""

from dataclasses import dataclass
import errno
import fcntl
import glob
import os
import select
import struct
import time


EVENT_STRUCT = struct.Struct("llHHi")  # struct input_event (24B on 64-bit Linux)
EV_SYN = 0x00
EV_KEY = 0x01
EV_REL = 0x02
EV_ABS = 0x03

REL_X = 0x00
REL_Y = 0x01
REL_WHEEL = 0x08

BTN_LEFT = 0x110
BTN_RIGHT = 0x111
BTN_MIDDLE = 0x112

KEY_LEFTSHIFT = 42
KEY_RIGHTSHIFT = 54

KEY_NAMES = {
    1: "esc",
    2: "1",
    3: "2",
    4: "3",
    5: "4",
    12: "-",
    13: "+",
    15: "tab",
    17: "w",
    19: "r",
    25: "p",
    30: "a",
    31: "s",
    33: "f",
    35: "h",
    46: "c",
    47: "v",
    49: "n",
    50: "m",
    57: "space",
    74: "-",
    78: "+",
    103: "up",
    105: "left",
    106: "right",
    108: "down",
}

# EVIOCGBIT(0, 8): read 64-bit event-type capability bitmask
_EVIOCGBIT_EV = (2 << 30) | (8 << 16) | (ord("E") << 8) | 0x20


@dataclass(frozen=True)
class InputEvent:
    kind: str  # "move" | "down" | "up" | "wheel" | "key"
    x: int
    y: int
    button: int = 0
    delta: int = 0
    key: str = ""
    shift: bool = False


class EvdevReader:
    """Poll USB mouse and keyboard devices non-blockingly with hot-plug support."""

    def __init__(self, width=1920, height=1080, *, device_glob="/dev/input/event*",
                 rescan_s=2.0, pointer_scale=1.35):
        self.width = int(width)
        self.height = int(height)
        self._glob = device_glob
        self._rescan_s = float(rescan_s)
        self._pointer_scale = float(pointer_scale)
        self._last_scan = 0.0
        self._fds = {}  # path -> fd
        self.x = self.width // 2
        self.y = self.height // 2
        self._fx = float(self.x)
        self._fy = float(self.y)
        self.left_down = False
        self.right_down = False
        self.shift = False
        self.seen_pointer = False
        self._moved = False

    def close(self):
        for fd in list(self._fds.values()):
            try:
                os.close(fd)
            except OSError:
                pass
        self._fds.clear()

    def __enter__(self):
        self.rescan(force=True)
        return self

    def __exit__(self, *exc):
        self.close()

    @staticmethod
    def _is_useful_device(fd):
        try:
            buf = bytearray(8)
            fcntl.ioctl(fd, _EVIOCGBIT_EV, buf, True)
            mask = int.from_bytes(buf, "little")
            return bool(mask & ((1 << EV_KEY) | (1 << EV_REL)))
        except OSError:
            return True

    def rescan(self, *, force=False):
        now = time.monotonic()
        if not force and (now - self._last_scan) < self._rescan_s:
            return
        self._last_scan = now
        if not self._glob:
            return
        present = set(glob.glob(self._glob))
        for stale in list(self._fds):
            if stale not in present:
                try:
                    os.close(self._fds.pop(stale))
                except OSError:
                    pass
        for path in sorted(present):
            if path in self._fds:
                continue
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
            except OSError:
                continue
            if not self._is_useful_device(fd):
                os.close(fd)
                continue
            self._fds[path] = fd

    def _apply_rel(self, dx, dy):
        # Smooth benchtop acceleration: 1:1 pixel accuracy for tiny nudges, crisp glide on flicks
        mag = abs(dx) + abs(dy)
        if self._pointer_scale == 1.0:
            gain = 1.0
        elif mag <= 2:
            gain = 1.0
        elif mag <= 8:
            gain = self._pointer_scale
        else:
            gain = min(2.4, self._pointer_scale + 0.06 * (mag - 8))
        self._fx = max(0.0, min(float(self.width - 1), self._fx + dx * gain))
        self._fy = max(0.0, min(float(self.height - 1), self._fy + dy * gain))
        self.x = int(round(self._fx))
        self.y = int(round(self._fy))
        self.seen_pointer = True
        self._moved = True

    def feed_bytes(self, data):
        """Decode raw Linux input_event bytes into semantic UI events, coalescing motion."""
        events = []
        size = EVENT_STRUCT.size
        count = len(data) // size
        dx = dy = 0
        for i in range(count):
            _, _, ev_type, code, value = EVENT_STRUCT.unpack_from(data, i * size)
            if ev_type == EV_REL:
                if code == REL_X:
                    dx += int(value)
                elif code == REL_Y:
                    dy += int(value)
                elif code == REL_WHEEL and value != 0:
                    if dx or dy:
                        self._apply_rel(dx, dy)
                        dx = dy = 0
                    if self._moved:
                        self._moved = False
                        events.append(InputEvent("move", self.x, self.y, shift=self.shift))
                    self.seen_pointer = True
                    events.append(InputEvent("wheel", self.x, self.y, delta=int(value), shift=self.shift))
            elif ev_type == EV_KEY:
                if dx or dy:
                    self._apply_rel(dx, dy)
                    dx = dy = 0
                if self._moved:
                    self._moved = False
                    events.append(InputEvent("move", self.x, self.y, shift=self.shift))
                if code in (KEY_LEFTSHIFT, KEY_RIGHTSHIFT):
                    self.shift = value != 0
                elif code in (BTN_LEFT, BTN_RIGHT, BTN_MIDDLE):
                    self.seen_pointer = True
                    pressed = value != 0
                    if code == BTN_LEFT:
                        self.left_down = pressed
                    elif code == BTN_RIGHT:
                        self.right_down = pressed
                    btn = 1 if code == BTN_LEFT else (2 if code == BTN_RIGHT else 3)
                    events.append(InputEvent("down" if pressed else "up", self.x, self.y,
                                             button=btn, shift=self.shift))
                elif value in (1, 2):  # key press or auto-repeat
                    name = KEY_NAMES.get(code)
                    if name:
                        events.append(InputEvent("key", self.x, self.y, key=name, shift=self.shift))
            elif ev_type == EV_SYN and (dx or dy):
                self._apply_rel(dx, dy)
                dx = dy = 0
        if dx or dy:
            self._apply_rel(dx, dy)
        if self._moved:
            self._moved = False
            events.append(InputEvent("move", self.x, self.y, shift=self.shift))
        return events

    def poll(self):
        """Read all pending mouse/keyboard events without blocking."""
        self.rescan()
        if not self._fds:
            return []
        fds = list(self._fds.items())
        try:
            ready, _, _ = select.select([fd for _, fd in fds], [], [], 0.0)
        except OSError:
            return []
        if not ready:
            return []
        by_fd = {fd: path for path, fd in fds}
        out = []
        for fd in ready:
            try:
                while True:
                    chunk = os.read(fd, EVENT_STRUCT.size * 64)
                    if not chunk:
                        break
                    out.extend(self.feed_bytes(chunk))
                    if len(chunk) < EVENT_STRUCT.size * 64:
                        break
            except BlockingIOError:
                pass
            except OSError as err:
                if err.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    continue
                path = by_fd.get(fd)
                if path and self._fds.get(path) == fd:
                    self._fds.pop(path, None)
                try:
                    os.close(fd)
                except OSError:
                    pass
        return out
