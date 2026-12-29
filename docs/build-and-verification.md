# Build, Verification & Board Deployment Guide

## 1. Offline Repository Hygiene, Syntax & Unit-Test Audit

No Rust or C build step is required on the host or board. Run the full automated audit gate directly:

```bash
# Audit SPDX headers, broken links, forbidden blobs/paths, Verilog syntax, and all Python unit tests
./scripts/check_repo.py
```

If Flask / `scikit-rf` live in a Python virtual environment, invoke `check_repo.py` with that interpreter (e.g., `/path/to/venv/bin/python scripts/check_repo.py`).

## 2. Vivado 2025.2 XSim Cycle-Exact L3 Verification (`sim/`)

Golden test vectors (`sim/vectors/*.hex`) and SystemVerilog testbenches (`sim/tb_sscope_*.sv`) are included so anyone with Vivado XSim can reproduce bit-exact `0`-error verification across both wire-speed (`+BP=0`) and randomized backpressure/stall (`+BP=1`):

```bash
# Run all 5 testbenches in parallel (rf_bridge, vna_pl, scope_pl, spec_pl, display_pl)
./sim/run_xsim.sh

# Or run a single target with explicit Vivado bin path
VIVADO_BIN=/path/to/Vivado/2025.2/bin ./sim/run_xsim.sh build/xsim sscope_display_pl

# Optional: dump raw XSim-verified 1920x1080 RGB565 frames from tb_sscope_display
SSCOPE_DISPLAY_DUMP_DIR=build/disp_frames ./sim/run_xsim.sh build/xsim sscope_display_pl
```

## 3. Rebuilding the RFSoC 4x2 Bitstream Locally (Vivado 2025.2)

No proprietary AMD/Xilinx IP netlists or prebuilt `.bit`/`.hwh` binaries are stored in Git (see [THIRD-PARTY-NOTICES.md](../THIRD-PARTY-NOTICES.md)). To synthesize, route, sign off, and generate `build/artifacts/sscope_rfsoc4x2.{bit,hwh}` from `rtl/`:

```bash
# Validate block design only
./scripts/run_build.sh validate

# Synthesis only
./scripts/run_build.sh synth

# Full synthesis, implementation, strict sign-off gate, and bitstream (.bit + .hwh)
./scripts/run_build.sh bitstream
```

Optional environment variables:
- `VIVADO_BIN`: path to `vivado` executable (default: `vivado`)
- `VIVADO_BOARD_REPO`: path to RealDigital RFSoC 4x2 board files if not installed globally
- `SSCOPE_THREADS`: Vivado thread count (default: `8`)
- `SSCOPE_IP_CACHE`: optional OOC IP cache directory

Alternatively, download the prebuilt `sscope-rfsoc4x2.tar.gz` release archive (containing `sscope_rfsoc4x2.bit`, `sscope_rfsoc4x2.hwh`, sanitized Vivado sign-off reports, and `SHA256SUMS`) from GitHub Releases and verify its checksum with `sha256sum -c sscope-rfsoc4x2.tar.gz.sha256`.

## 4. Running on Host (Demo) & on AMD RFSoC 4x2 (PYNQ Linux)

### Host Synthetic Demo Mode (Zero Hardware / Zero Build Step)

```bash
python3 sw/sscope.py --demo --host 127.0.0.1 --port 5000
```

### On-Board RFSoC 4x2 (Receive-Only 1080p60 PL Display Kiosk & Web UI)

1. Ensure AMD `xrfdc` Multi-Tile Synchronization (MTS) is available:
   - **PYNQ 4.0.0+:** Native system `xrfdc` MTS support is detected automatically by `sw/rfdc_binding.py`.
   - **PYNQ 3.0.1:** Prepare an isolated private MTS binding (never modifies system files) and export `SSCOPE_RFDC_BINDING`:
     ```bash
     python3 -c 'import sys; sys.path.insert(0, "sw"); import rfdc_binding; print(rfdc_binding.ensure_mts("/tmp/sscope_xrfdc")["private_root"])'
     export SSCOPE_RFDC_BINDING=/tmp/sscope_xrfdc
     ```
2. Launch receive-only capture with web UI and optional 1080p60 Mini-DisplayPort kiosk rendered directly in FPGA PL by `sscope_display_pl` (`--dp` requires root/DRM master access and a connected 1080p monitor via a native Mini-DP-to-DisplayPort cable or an **active** Mini-DP-to-HDMI adapter/cable — passive Mini-DP-to-HDMI adapters may fail to drive an HDMI screen):
   ```bash
   sudo -E python3 sw/sscope.py --pl-bit sscope_rfsoc4x2.bit --dp --host 0.0.0.0 --port 5000
   ```
3. To perform a conducted 2-port VNA sweep on a cabled 50 Ω bench with external directional couplers (and optional offline 12-term SOLT kit):
   ```bash
   sudo -E python3 sw/sscope.py --pl-bit sscope_rfsoc4x2.bit \
     --sweep 10 80 --points 101 --amplitude 0.25 --allow-tx --solt /path/to/solt_kit
   ```

### Offline Wideband Survey

Analyze saved 4-channel simultaneous `.npy` captures (recorded via `--records capture.npy`) offline without hardware:

```bash
python3 sw/survey.py capture.npy --output peaks.csv
```
