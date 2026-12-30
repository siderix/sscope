# sScope: An Open-Source RFSoC 4x2 Direct-RF Instrument Suite Compiled with Siderix

<p align="center">
  <a href="LICENSE-HARDWARE"><img src="https://img.shields.io/badge/HW_Lic-CERN--OHL--S_v2-blue.svg" alt="HW License: CERN-OHL-S-2.0"></a>
  <a href="LICENSE-SOFTWARE"><img src="https://img.shields.io/badge/SW_Lic-GPLv3%2B-blue.svg" alt="SW License: GPL-3.0-or-later"></a>
  <img src="https://img.shields.io/badge/RF--ADC-4x_4.9152_GS%2Fs_MTS-0072B2.svg" alt="RF-ADC: 4x 4.9152 GS/s MTS">
  <img src="https://img.shields.io/badge/RF--DAC-2x_4.9152_GS%2Fs_Interlocked-009E73.svg" alt="RF-DAC: 2x 4.9152 GS/s Interlocked">
  <img src="https://img.shields.io/badge/Board-RFSoC_4x2-D55E00.svg" alt="Board: RFSoC 4x2">
  <img src="https://img.shields.io/badge/Vivado-2025.2-56B4E9.svg" alt="Vivado 2025.2">
  <a href="https://siderix.io"><img src="https://img.shields.io/badge/Compiled_with-Siderix-black.svg" alt="Compiled with Siderix"></a>
</p>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/sscope_hero_dark.png">
  <source media="(prefers-color-scheme: light)" srcset="docs/assets/sscope_hero.png">
  <img src="docs/assets/sscope_hero.png" alt="sScope Open-Source RFSoC 4x2 Direct-RF Instrument Suite" width="100%">
</picture>

**sScope** is an open-source, direct-RF **Spectrum Analyzer, 4-Channel Oscilloscope, and 2-Port Vector Network Analyzer (VNA)** targeting the **RealDigital / AMD RFSoC 4x2 (`xczu48dr-ffvg1517-2-e`)**. Its four persistent FPGA programmable-logic (PL) engines (`sscope_spec_pl`, `sscope_scope_pl`, `sscope_vna_pl`, and `sscope_display_pl`, with the 1080p60 display renderer built on **SGL 2D** from [`siderix/sgl`](https://github.com/siderix/sgl)) are compiled with [Siderix](https://siderix.io) and integrated with a 4.9152 GS/s Multi-Tile Synchronized (MTS) RFDC capture bridge, a dual-interlocked hardware TX safety gate, a 1080p60 hardware-rendered Mini-DisplayPort benchtop kiosk UI, and a native HTML5 Canvas web interface.


## Key Capabilities

| Instrument / Subsystem | Capabilities |
| :--- | :--- |
| **Real-Time Spectrum Analyzer (`sscope_spec_pl`)** | 16K-point real streaming SDF FFT (`8,193` bins, `2.4576 GHz` Nyquist span @ `4.9152 GS/s`), 5 window functions (Hann, Blackman-Harris, Flat-Top, Kaiser, Rectangular), composable per-channel **Live / Max Hold / Min Hold / Average / Frozen Ref** layers (`1,536` display columns), hardware `256×128` 2D **DPX** density histogram, waterfall spectrogram, Nyquist-zone unfolding (`NZ1–NZ4+`), peak markers, SFDR, OBW 99%, and noise floor readouts |
| **4-Channel Oscilloscope (`sscope_scope_pl`)** | Simultaneous MTS-coherent 4-channel `4.9152 GS/s` capture (`ADC A–D`), 16-sample/beat hardware edge trigger (Rising / Falling / Either / Free; Auto / Normal / Single; programmable holdoff & horizontal position), `512`-column min/max envelope persistence, hardware `512×128` **DPO** phosphor histogram, single-pass hardware measurements (`Vpp`, `Vrms`, frequency, duty cycle), XY Lissajous view, channel math (`CH1±CH2`, `CH1×CH2`), and interactive Δt / ΔV cursors |
| **2-Port VNA (`sscope_vna_pl` + `vna.py`)** | Hardware stepped-CW CORDIC DDS stimulus and 4-channel coherent I/Q correlator (`a1, b1, a2, b2` at `204.80 MS/s = 4.9152 GS/s / 24`, baseband `0.1–100.35 MHz`), dual hardware TX mute interlock, Touchstone `.s2p` export, and offline 12-term **SOLT** calibration via `scikit-rf` |
| **1080p60 PL Display Renderer (`sscope_display_pl`, SGL 2D)** | Dedicated `1920 × 1080` RGB565 hardware benchtop display engine built with **SGL 2D** ([`siderix/sgl`](https://github.com/siderix/sgl); `II = 1`, `2 pixels/cycle`, `9.71 ms/frame` = **`103.0 FPS`** @ `240 MHz`, `0` DSP48E2). Renders pixel-exact UI cards, buttons, axes, and **4-bit (16-level) antialiased TrueType typography** (`4` styles in BRAM), 4-ch dual-layer traces/envelopes/VNA phase, colormapped `256×128` DPX / `512×128` DPO / `256×256` XY density, an internal **64-row circular waterfall BRAM** (zero ARM scrolling), cursors, markers, and a `16×22` outlined hardware mouse cursor straight to PS `HP2` DDR4 via `axi_datamover` (`0%` ARM pixel rendering) |
| **Dual Hardware TX Safety Interlock** | Both RF-DACs (`DAC_A` / `DAC_B`) default to **hard digital zero** at power-on and reset through two independent hardware gates: (1) `ctrl_gpio[31]` (`tx_arm = 0`) forces `sscope_dac_tx_gate` outputs to `0`, and (2) `sscope_vna_pl` requires both `tx_enable == 1` and magic key `0x564E_4154` (`"VNAT"`). All host APIs and web endpoints are receive-only unless `--allow-tx` is explicitly passed on the CLI |
| **60 Hz DisplayPort Kiosk & Native Web UI** | Zero-copy DRM PRIME CMA double-buffered 1080p60 DisplayPort output driven directly by `sscope_display_pl` on RFSoC 4x2, lightweight pure-Python/NumPy/Pillow RGB565 fallback (`sw/canvas_sw.py`) for host `--demo` and `/frame.png` (zero Rust/C build step), USB mouse/keyboard `evdev` input, and binary `/api/trace` + CSV/NumPy/Touchstone export |


## Post-Route FPGA Implementation & Verification Summary

Built with **Vivado 2025.2** for **`xczu48dr-ffvg1517-2-e`** (`sscope_soc_wrapper`) directly via `./scripts/run_build.sh bitstream`, using an always-on **`240.0 MHz`** PS-derived PL clock for AXI/DMAs/DataMover/engines decoupled from the LMK04828 MTS **`409.6 MHz`** ADC and **`307.2 MHz`** DAC streams.

### Timing, DRC & CDC Sign-Off (Post-Route)

| Metric | Signed-Off Result | Target / Gate |
| :--- | :--- | :--- |
| **Worst Negative Slack (WNS)** | **`+0.026 ns`** (`0 / 439,031` failing) | `>= 0.000 ns` (`+0.026 ns` @ `240.0 MHz` PL, `+0.070 ns` @ `409.6 MHz` ADC, `+0.338 ns` @ `307.2 MHz` DAC, `+1.547 ns` @ `100.0 MHz` PS) |
| **Worst Hold Slack (WHS)** | **`+0.010 ns`** (`0 / 438,122` failing) | `>= 0.000 ns` |
| **Worst Pulse Width Slack (WPWS)** | **`+0.571 ns`** (`0 / 116,210` failing) | `>= 0.000 ns` |
| **Timing Constraint Completeness** | **`0 / 12`** `check_timing` issues | `0` `no_clock`, `0` `unconstrained_internal_endpoints` |
| **DRC & Clock / CDC Sign-Off** | **`0` DRC Errors · `0` Unsafe Clock Pairs** | `0` DRC Errors; all user CDCs via `xpm_cdc_single` / async `axis_data_fifo` |

### Post-Route Resource Utilization (`xczu48dr-ffvg1517-2-e`)

| Block | CLB LUTs | CLB Registers (FFs) | BRAM Tiles (`36K / 18K`) | URAM | DSP48E2 |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `sscope_spec_pl` (Spectrum + DPX) | `30,459` | `17,501` | `101.5` (`98 / 7`) | `0` | `193` |
| `sscope_scope_pl` (Scope + DPO) | `9,250` | `3,809` | `16.0` (`16 / 0`) | `0` | `7` |
| `sscope_vna_pl` (2T2R VNA) | `11,324` | `6,888` | `0.0` (`0 / 0`) | `0` | `18` |
| `sscope_display_pl` (1080p60 SGL 2D Renderer) | `31,907` | `8,973` | `24.0` (`22 / 4`) | `0` | `0` |
| Bridge, RFDC, DMAs, DataMover, FIFOs & SmartConnects | `29,687` | `44,152` | `58.0` (`55 / 6`) | `0` | `0` |
| **Total SoC (`sscope_soc_wrapper`)** | **`112,627` (`26.48%`)** | **`81,323` (`9.56%`)** | **`199.5` (`18.47%`)** | **`0` (`0.00%`)** | **`218` (`5.10%`)** |

### Verification Status (Honest Scope)

- **Cycle-Exact XSim L3 Verification (`./sim/run_xsim.sh`):** All five SystemVerilog testbenches pass bit-for-bit with **`0` errors** under both wire-speed (`+BP=0`) and randomized backpressure/stall (`+BP=1`):
  - `tb_sscope_spec`: `24,582` input beats, `17,440` output words, `errors=0`
  - `tb_sscope_scope`: `18,456` output words, `errors=0`
  - `tb_sscope_vna`: `1,584` DAC beats, `51` I/Q words, `tx_safe=1`, `errors=0`
  - `tb_sscope_display`: `3` full `1920 × 1080` RGB565 frames (Spectrum+Waterfall+DPX, Scope+Envelope+DPO+Math+Cursors, 2-Port VNA Mag+Phase) + `1` bad-address safety rejection (`48,694` cmd words, `204` DataMover S2MM commands, `1,555,200` 64-bit pixel beats, `0 / 6,220,800` pixel diffs, `2,329,481` cycles = `9.71 ms` @ `240 MHz` = `103.0 FPS`, `errors=0`)
  - `tb_sscope_rf_bridge` (3-clock integration): `raw=16384`, `spec=16388`, `scope_adc=516`, `vna_adc=64`, `tx_safe=1`, `errors=0`
- **Host Software & Encoder Tests:** `45/45` Python unit tests pass (covering PL DSP codecs, `PlDisplayEncoder` HUD diffing & all 4 view modes, mock `disp_dma` / RF DMAs, TX interlocks, DisplayPort HUD/evdev, survey, and 12-term SOLT VNA).
- **Live Silicon Status:** Panel (a) (`docs/assets/dp_spectrum_wf.png`) is hardware-rendered by `sscope_display_pl` (XSim-verified bit-exact `1920 × 1080`) from a genuine live RFSoC 4x2 receive-only capture (`4.9152 GS/s`, 48 simultaneous 4-channel `65,536`-sample records), alongside earlier live 1080p60 Mini-DisplayPort and browser validation on RFSoC 4x2. The final 4-engine standalone PS-clock-decoupled `sscope_rfsoc4x2.bit` bitstream integrating `sscope_{spec,scope,vna,display}_pl` has completed Vivado 2025.2 post-route sign-off, cycle-exact XSim cosimulation, and mock-DMA driver tests, and awaits final live on-board PL bring-up.
- **Known Scope Boundaries:** The PL VNA stepped-CW engine operates over coherent baseband `0.1–100.35 MHz` (`204.80 MS/s = 4.9152 GS/s / 24`); PL Scope hardware offload serves single-channel non-math spans `<= 8,192` samples (multi-channel, math, and XY automatically capture simultaneous 4-channel `16,384`-sample MTS bursts via `raw_dma`).


## Repository Layout

```text
sscope/
├── rtl/
│   ├── core/          # Siderix-compiled Verilog PL engines: sscope_{spec,scope,vna,display}_pl.v (CERN-OHL-S-2.0)
│   └── adapters/      # Structural RFDC bridge, gearbox, TX safety gate & AXI router (CERN-OHL-S-2.0)
├── constraints/       # RFSoC 4x2 differential MTS pins & strict CDC timing constraints (CERN-OHL-S-2.0)
├── scripts/           # Self-contained Vivado 2025.2 build scripts & repo audit gate (check_repo.py)
├── sim/               # Vivado XSim SystemVerilog testbenches, runner & golden .hex vectors (CERN-OHL-S-2.0)
├── sw/                # Python runtime, PL RF/display drivers, SW demo fallback, web UI & tests (GPL-3.0-or-later)
└── docs/              # Concise architecture, build/verification guides & XSim-verified 1080p screenshots
```


## Quick Start

### 1. Demo Mode on Any Linux Host (Zero Hardware / Zero Build Step)

```bash
# Launch synthetic demo web instrument on http://127.0.0.1:5000/ (requires numpy, pillow, flask)
python3 sw/sscope.py --demo --host 127.0.0.1 --port 5000
```

### 2. Offline Verification & Audit Gate

```bash
# Run full repository hygiene, SPDX, link, Verilog syntax, and Python unit-test audit
./scripts/check_repo.py

# Run Vivado 2025.2 XSim cycle-exact L3 cosimulation for bridge + all 4 PL engines
./sim/run_xsim.sh
```

### 3. Build or Load the RFSoC 4x2 Bitstream

Prebuilt FPGA bitstreams (`.bit`, `.hwh`, and sign-off reports) are **not** committed in Git; download `sscope-rfsoc4x2.tar.gz` from GitHub Releases or rebuild from `rtl/` with local **Vivado 2025.2**:

```bash
# Rebuild locally from Verilog RTL (outputs build/artifacts/sscope_rfsoc4x2.{bit,hwh})
./scripts/run_build.sh bitstream

# On AMD RFSoC 4x2 (PYNQ Linux): receive-only web + 1080p60 PL-rendered Mini-DisplayPort kiosk (TX hardware-muted)
# Note: use a native Mini-DP-to-DP cable or an *active* Mini-DP-to-HDMI adapter for HDMI monitors
sudo python3 sw/sscope.py --pl-bit sscope_rfsoc4x2.bit --dp --host 0.0.0.0 --port 5000

# Explicit conducted 2-port VNA sweep on a cabled bench (arms dual hardware TX interlock only during sweep)
sudo python3 sw/sscope.py --pl-bit sscope_rfsoc4x2.bit \
  --sweep 10 80 --points 101 --amplitude 0.25 --allow-tx
```

See [docs/architecture.md](docs/architecture.md), [docs/build-and-verification.md](docs/build-and-verification.md), and [SECURITY.md](SECURITY.md) for architecture details, PYNQ MTS setup, and RF TX safety guidelines.


## Licensing & Contributions

- **Hardware, RTL, Constraints, Simulation & SoC Build Scripts (`CERN-OHL-S-2.0`):** Distributed under the **CERN Open Hardware Licence Version 2 — Strongly Reciprocal** ([LICENSE](LICENSE), [LICENSE-HARDWARE](LICENSE-HARDWARE), and [LICENSES/CERN-OHL-S-2.0.txt](LICENSES/CERN-OHL-S-2.0.txt)). This strongly reciprocal open-hardware license covers `rtl/`, `constraints/`, `sim/`, `scripts/*.tcl`, `scripts/run_build.sh`, derived FPGA bitstreams, modified RTL, and fabricated ASICs / mask works.
- **Host Software, Web UI & DisplayPort Runtime (`GPL-3.0-or-later`):** Software under `sw/` and `scripts/check_repo.py` is distributed under the **GNU General Public License, version 3 or later** ([LICENSE-SOFTWARE](LICENSE-SOFTWARE) and [LICENSES/GPL-3.0-or-later.txt](LICENSES/GPL-3.0-or-later.txt)). See [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md) for the complete license matrix, upstream AMD/Xilinx `xrfdc` MTS patch provenance, and Vivado catalog IP notices.
- **Inbound Contributions (Apache-2.0-Based CLA + DCO 1.1):** External contributions are accepted under an Apache-2.0-based Contributor License Agreement ([CLA.md](CLA.md)) and DCO 1.1 (`git commit -s`); see [CONTRIBUTING.md](CONTRIBUTING.md).
- **Commercial Licensing:** Organizations seeking to incorporate sScope into proprietary FPGAs, ASICs, or closed-source products without copyleft obligations may contact the authors for commercial licensing.
