# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Standalone 1080p RGB565 DRM/KMS DisplayPort presenter for RFSoC 4x2 (ZynqMP PS DP)."""

import ctypes as c
import os
import select
import struct

WIDTH, HEIGHT = 1920, 1080
RG16 = int.from_bytes(b"RG16", "little")  # DRM_FORMAT_RGB565
u32 = c.c_uint32


class Resources(c.Structure):
    _fields_ = [(field, typ) for name in ("fbs", "crtcs", "connectors")
                for field, typ in (("n_" + name, c.c_int), (name, c.POINTER(u32)))]


class Mode(c.Structure):
    _fields_ = [("clock", u32), ("width", c.c_uint16), ("h", c.c_uint16 * 4),
                ("height", c.c_uint16), ("v", c.c_uint16 * 4),
                ("refresh", u32), ("flags", u32), ("type", u32), ("name", c.c_char * 32)]


class Connector(c.Structure):
    _fields_ = [(k, u32) for k in ("id", "encoder", "kind", "index", "status",
                                    "mm_width", "mm_height", "subpixel", "count")]
    _fields_ += [("modes", c.POINTER(Mode))]


class Crtc(c.Structure):
    _fields_ = [("id", u32), ("fb", u32), ("x", u32), ("y", u32),
                ("width", u32), ("height", u32), ("valid", c.c_int), ("mode", Mode)]


def _load_libs():
    drm = c.CDLL("libdrm.so.2", use_errno=True)
    xrt = c.CDLL("libxrt_core.so", use_errno=True)
    xrt.xclExportBO.argtypes = [c.c_void_p, u32]
    return drm, xrt


def _check(ok, what):
    if not ok:
        code = c.get_errno()
        raise OSError(code, f"{what}: {os.strerror(code)}")


def _setup_display(drm, stack, fd):
    def get(cls, *args):
        fun = getattr(drm, "drmModeGet" + cls.__name__)
        fun.restype = c.POINTER(cls)
        obj = fun(fd, *args)
        _check(obj, fun.__name__)
        stack.callback(getattr(drm, "drmModeFree" + cls.__name__), obj)
        return obj.contents

    if drm.drmIsMaster(fd) != 1:
        raise RuntimeError("Another client owns the display")
    res = get(Resources)
    if (res.n_crtcs, res.n_connectors) != (1, 1):
        raise RuntimeError("Expected a single PS display controller and connector")
    conn = get(Connector, res.connectors[0])
    if (conn.kind, conn.status) != (10, 1):  # DisplayPort, connected
        raise RuntimeError("Connect the DisplayPort receiver first")
    old = get(Crtc, res.crtcs[0])
    modes = [m for m in conn.modes[:conn.count]
             if (m.width, m.height) == (WIDTH, HEIGHT) and m.refresh in (30, 60)
             and not m.flags & 0x30]
    if not modes:
        raise RuntimeError("Receiver has no progressive 1080p60 or 1080p30 mode")
    mode = max(modes, key=lambda m: (m.refresh, m.type & 8))
    connector = u32(conn.id)

    def set_mode(fb, mode_cfg, x=0, y=0):
        rc = drm.drmModeSetCrtc(
            fd, old.id, fb, x, y,
            c.byref(connector) if mode_cfg else None, int(bool(mode_cfg)),
            c.byref(mode_cfg) if mode_cfg else None,
        )
        _check(rc == 0, "drmModeSetCrtc")

    def start(blank):
        set_mode(blank, mode)
        stack.callback(set_mode, old.fb, old.mode if old.valid else None, old.x, old.y)
        print(f"DP mode 1080p{mode.refresh} nominal {mode.clock} kHz RGB565 CRTC {old.id}", flush=True)

    return old.id, start


def _framebuffer(drm, xrt, fd, frame):
    prime = xrt.xclExportBO(frame.device.handle, frame.bo)
    _check(prime >= 0, "xclExportBO")
    handles = (u32 * 4)()
    try:
        _check(drm.drmPrimeFDToHandle(fd, prime, handles) == 0, "PRIME import")
    finally:
        os.close(prime)
    fb = u32()
    _check(
        drm.drmModeAddFB2(
            fd, WIDTH, HEIGHT, RG16, handles, (u32 * 4)(frame.strides[0]),
            (u32 * 4)(), c.byref(fb), 0,
        ) == 0,
        "RGB565 framebuffer",
    )
    return fb.value


def _wait_flip(fd, crtc, fb):
    if not select.select([fd], [], [], 2)[0]:
        raise TimeoutError("No DisplayPort page-flip completion")
    event, size, cookie, sec, usec, seq, source = struct.unpack("=IIQIIII", os.read(fd, 32))
    if (event, size, cookie) != (2, 32, fb) or source not in (0, crtc):
        raise RuntimeError("Unexpected DRM page-flip event")
    return seq, sec * 1_000_000 + usec


class Display:
    """Three RGB565 CMA pages owned until the display returns a page-flip event."""

    def __init__(self, stack):
        from pynq import allocate

        self._drm, xrt = _load_libs()
        frames = [stack.enter_context(allocate(shape=(HEIGHT, WIDTH), dtype="<u2"))
                  for _ in range(3)]
        fd = os.open("/dev/dri/card0", os.O_RDWR)
        stack.callback(os.close, fd)
        crtc, start = _setup_display(self._drm, stack, fd)
        fbs = [_framebuffer(self._drm, xrt, fd, frame) for frame in frames]
        frames[-1].fill(0)
        frames[-1].flush()
        start(fbs[-1])
        self.frames, self.fbs, self.crtc, self.fd = frames, fbs, crtc, fd
        self.pending = None
        self.submitted = 0

    @property
    def page(self):
        return self.frames[self.submitted % len(self.frames)]

    def wait(self):
        if self.pending is not None:
            event = _wait_flip(self.fd, self.crtc, self.pending)
            self.pending = None
            return event

    def submit(self):
        assert self.pending is None
        fb = self.fbs[self.submitted % len(self.frames)]
        _check(self._drm.drmModePageFlip(self.fd, self.crtc, fb, 1, c.c_void_p(fb)) == 0,
               "drmModePageFlip")
        self.pending = fb
        self.submitted += 1
