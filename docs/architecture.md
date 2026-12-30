# sScope System Architecture

sScope partitions real-time wideband RF acquisition, DSP accumulation, hardware TX safety, and 1080p60 benchtop display rendering into FPGA programmable logic (PL) on **AMD RFSoC 4x2 (`xczu48dr-ffvg1517-2-e`)**, while running lightweight scene control, USB `evdev` input, DRM/KMS DisplayPort page flips, HTML5 Canvas web streaming, and offline calibration/survey workflows on the embedded ARM Cortex-A53 Linux processor.

![sScope Four-Engine RFSoC 4x2 Overview](assets/sscope_hero.png)

## 1. Clock Domains & RFSoC 4x2 Partitioning

To guarantee that AXI-Lite control registers, AXI DMAs, `axi_datamover`, and PL engines can never stall the PS `M_AXI_HPM0_FPD` bus during RFDC Multi-Tile Synchronization (MTS) or `mts_clk_wiz` reset, sScope separates the always-on PS-derived PL fabric clock from the LMK04828 RF clock tree:

| Clock Domain | Frequency | Source | Responsibilities |
| :--- | :--- | :--- | :--- |
| `ps_clk_100m` | `100.0 MHz` | `ps/pl_clk0` | RFDC `s_axi`, `mts_clk_wiz` `s_axi_lite` & clock monitor `ref_clk`, SmartConnect control ingress |
| `clk_pl_240m` | `240.0 MHz` | `pl_clk_wiz` (`USE_RESET=false`) | All 4 Siderix-compiled PL engines (`sscope_spec_pl`, `sscope_scope_pl`, `sscope_vna_pl`, `sscope_display_pl`), `pl_router`, 5× AXI DMA (`spec_dma`, `scope_dma`, `vna_dma`, `raw_dma`, `disp_dma`), `disp_datamover`, 5× AXI-GPIO, HP0/HP1/HP2 SmartConnects |
| `clk_adc_409m6` | `409.6 MHz` | `mts_clk_wiz` (`clk_out1`, LMK04828 `122.88 MHz` ref) | `rfdc` 4× RF-ADC streams (`12` samples/beat × `4` ADCs = `4.9152 GS/s`), `sscope_adc_front` burst capture & exact `/24` VNA sampler |
| `clk_dac_307m2` | `307.2 MHz` | `mts_clk_wiz` (`clk_out2`, LMK04828 `122.88 MHz` ref) | `rfdc` 2× RF-DAC streams (`16` samples/beat × `2` DACs = `4.9152 GS/s`), `sscope_dac_tx_gate` (`×24` interpolator & hardware TX mute gate) |

Every clock-domain crossing uses Xilinx `axis_data_fifo` (`IS_ACLK_ASYNC=1`) or `xpm_cdc_single` synchronizers, closing Vivado 2025.2 post-route with `0` unsafe clock interactions and `0` unsafe user CDCs.

## 2. Structural RF Bridge & Dual Hardware TX Interlock (`rtl/adapters/sscope_rf_bridge.v`)

- **`sscope_adc_front` (`409.6 MHz`):** Never backpressures the RF-ADCs (`tready = 1`), negates RFSoC 4x2 Tile 0 inverted baluns (`ADC_C` / `ADC_D`), captures MTS-coherent `1,368`-beat (`16,416`-sample) 4-channel bursts into 4× async BRAM FIFOs (`rx_fifo_{a,b,c,d}`), and extracts exact `/24` (`204.80 MS/s`) coherent 4-channel VNA samples into `vna_rx_fifo`.
- **`sscope_dac_tx_gate` (`307.2 MHz`):** Interpolates `204.80 MS/s` VNA DAC samples by `×24` to `4.9152 GS/s` (`16` samples/beat) across `DAC_A` (`vout20`) and `DAC_B` (`vout00`) while enforcing hardware interlock #1: whenever synchronized `ctrl_gpio[31]` (`tx_arm`) is `0`, both RF-DAC streams are forced unconditionally to zero.
- **`sscope_pl_router` (`240.0 MHz`):** Routes captured bursts to `raw_dma` (`64`-bit packed `{ADC_D, ADC_C, ADC_B, ADC_A}`), `sscope_spec_pl`, `sscope_scope_pl` (with `12 -> 16` sample gearbox), and `sscope_vna_pl`, and exposes live hardware status bits on `ctrl_gpio` CH2.

## 3. Four Compiled PL Engines (`rtl/core/`)

1. **`sscope_spec_pl` (`rtl/core/sscope_spec_pl.v`):** Streaming 16K-point real-as-8K-complex Radix-2 SDF FFT (`8,193` bins), 5 selectable window functions, Q11.4 log-magnitude conversion, per-channel `1,536`-column **Live / Max / Min / Avg / Hold** accumulation, top-4 hardware peak search, and a `256×128` 2D **DPX** hit-density histogram.
2. **`sscope_scope_pl` (`rtl/core/sscope_scope_pl.v`):** 16-sample/beat hardware edge trigger (Rising / Falling / Either / Free; Auto / Normal; holdoff & horizontal position), `512`-column min/max envelope compression, `512×128` 2D **DPO** phosphor histogram, and single-pass `Vmin`/`Vmax`/`Vmean`/`Vrms`/frequency/duty measurements.
3. **`sscope_vna_pl` (`rtl/core/sscope_vna_pl.v`):** Stepped-CW CORDIC DDS generator and 4-channel coherent I/Q accumulator (`a1, b1, a2, b2`) with per-channel ADC clip flags and hardware interlock #2 (`tx_enable == 1` AND magic `0x564E_4154` `"VNAT"`, energizing only one selected DAC port at a time).
4. **`sscope_display_pl` (`rtl/core/sscope_display_pl.v`):** Dedicated `1920 × 1080` RGB565 benchtop display engine built with **SGL 2D** ([`siderix/sgl`](https://github.com/siderix/sgl)) and clocked at `240.0 MHz` (`II = 1`, `2 pixels/cycle` -> `2,329,481` cycles = `9.71 ms/frame` = `103.0 FPS`, `0` DSP48E2). Ingests a compact 32-bit scene/command stream over `disp_dma` MM2S (64-bit DDR4 framebuffer base address, incremental pixel-exact UI rectangles and **4-bit antialiased TrueType text spans** across `4` proportional/tabular font styles in BRAM, up to 4 dual-layer trace/envelope/VNA-phase series, `256×128` DPX / `512×128` DPO / `256×256` XY density plane, single-row pushes into an internal circular **64-row hardware waterfall BRAM**, measurement cursors, trigger/peak markers, and a crisp `16×22` outlined hardware mouse cursor) and streams 4 KiB-aligned 64-bit bursts (`67 × 61,440 B + 1 × 30,720 B`) via Xilinx `axi_datamover` (`disp_datamover`) straight into PS `S_AXI_HP2_FPD` DDR4, emitting a single `TLAST` completion word on `disp_dma` S2MM once all 68 S2MM status bytes confirm DDR4 commit.

## 4. AXI-Lite Register Map (`scripts/create_bd.tcl` & `sw/pl_rfsoc.py`)

| Base Address | Peripheral | Role |
| :--- | :--- | :--- |
| `0xA000_0000` (`256 KiB`) | `rfdc` | AMD RF Data Converter (`4× ADC` + `2× DAC`, `4.9152 GS/s`, MTS) |
| `0xA004_0000` (`64 KiB`) | `mts_clk_wiz` | LMK04828 MMCM (`409.6 MHz` ADC / `307.2 MHz` DAC) + clock monitor |
| `0xA005_0000` (`64 KiB`) | `ctrl_gpio` | CH1: router & `tx_arm` (`bit 31`); CH2: MTS/DMA/TX status readback |
| `0xA006_0000`–`0xA009_0000` | `{spec,scope}_cfg{0,1}_gpio` | 128-bit runtime configuration words for Spectrum & Scope PL engines |
| `0xA00A_0000`–`0xA00D_0000` | `{spec,scope,vna,raw}_dma` | Dedicated RF/DSP AXI DMAs mapped to PS `HP0` / `HP1` DDR4 |
| `0xA00E_0000` (`64 KiB`) | `disp_dma` | Display command/completion AXI DMA sharing PS `HP2` DDR4 with `disp_datamover` |

## 5. Host Runtime, 1080p60 PL DisplayPort Kiosk & Web UI (`sw/`)

- **Zero-ARM-Rendering Hardware Display Loop (`sw/pl_display.py`, `sw/sscope.py`, `sw/dp_display.py`):** On RFSoC 4x2 (`--pl-bit ... --dp`), `PlDisplayEncoder` diffs the pixel-exact UI rectangle/text lists and packs only changed UI geometry, active traces, optional DPX/DPO density, and 1-row waterfall updates into `disp_dma` MM2S (~1–20 KiB/frame), targeting the physical address of each triple-buffered DRM PRIME CMA framebuffer directly via `sscope_display_pl -> disp_datamover -> PS HP2` (**0% ARM pixel rendering, 0% 4 MiB framebuffer cache flush, 0% ARM waterfall scrolling**).
- **Zero-Build-Step Host `--demo` Fallback (`sw/canvas_sw.py`, `sw/panel.py`, `sw/ui_font.py`):** Pure-Python/NumPy/Pillow RGB565 software renderer for offline `--demo` sessions and on-demand `/frame.png` snapshots with zero native compilation step.
- **Native Web Console (`sw/index.html`):** Streams compact binary frames over `/api/trace` (with ETag `304` caching) and supports `.csv`, `.npy`, and Touchstone `.s2p` downloads.

### Full-Resolution 1080p Hardware-Rendered Views (`sscope_display_pl`, XSim-Verified)

| Real RFSoC 4x2 Spectrum + PL Waterfall & DPX | Oscilloscope (Envelope + DPO + Math + Cursors) | 2-Port VNA (Magnitude & Phase) |
| :---: | :---: | :---: |
| [![Spectrum + Waterfall + DPX](assets/dp_spectrum_wf.png)](assets/dp_spectrum_wf.png) | [![Oscilloscope + DPO](assets/dp_scope.png)](assets/dp_scope.png) | [![2-Port VNA](assets/dp_vna.png)](assets/dp_vna.png) |
