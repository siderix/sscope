# Third-Party Notices & Component Licensing

**sScope** uses a dual-license open-source model separating hardware from
userspace software:

- **Hardware, RTL, Constraints, Simulation & Vivado SoC Scripts (`CERN-OHL-S-2.0`):**
  Distributed under the **CERN Open Hardware Licence Version 2 — Strongly Reciprocal**
  ([LICENSE](LICENSE), [LICENSE-HARDWARE](LICENSE-HARDWARE), and [LICENSES/CERN-OHL-S-2.0.txt](LICENSES/CERN-OHL-S-2.0.txt)).
- **Host Software, Web UI & DisplayPort Runtime (`GPL-3.0-or-later`):**
  Distributed under the **GNU General Public License, version 3 or later**
  ([LICENSE-SOFTWARE](LICENSE-SOFTWARE) and [LICENSES/GPL-3.0-or-later.txt](LICENSES/GPL-3.0-or-later.txt)).

## License Matrix

| Path / Component | License (SPDX) | Copyright / Origin |
| :--- | :--- | :--- |
| `rtl/core/`, `rtl/adapters/`, `constraints/`, `sim/` | `CERN-OHL-S-2.0` | Copyright (c) 2026 sScope Contributors |
| `scripts/*.tcl`, `scripts/run_build.sh` | `CERN-OHL-S-2.0` | Copyright (c) 2026 sScope Contributors |
| `scripts/check_repo.py`, `sw/*.py`, `sw/index.html` | `GPL-3.0-or-later` | Copyright (c) 2026 sScope Contributors |
| `sw/xrfdc_mts.patch` | `MIT` / `BSD-3-Clause` | Upstream patch from [`Xilinx/RFSoC-MTS`](https://github.com/Xilinx/RFSoC-MTS) (Advanced Micro Devices / Xilinx, Inc.) |

---

## 1. Python Runtime Dependencies (Not Vendored)

The Python host software (`sw/`) imports standard open-source libraries at
runtime (not vendored in this repository):

- `numpy` (`BSD-3-Clause`)
- `Pillow` (`MIT-CMU`)
- `Flask` / `Werkzeug` (`BSD-3-Clause`, for HTTP/web UI mode)
- `scikit-rf` (`BSD-3-Clause`, optional for offline 12-term SOLT calibration)
- `pynq`, `xrfclk`, `xrfdc` (`BSD-3-Clause`, on-board RFSoC 4x2 PYNQ environment)

## 2. Upstream AMD/Xilinx `xrfdc_mts.patch` (`sw/xrfdc_mts.patch`)

`sw/xrfdc_mts.patch` is a minimal 2-file Python/CFFI hunk extracted from
`Xilinx/RFSoC-MTS` (`commit f8e93e7f89d0e80f0e4edf5a2ea4b45f0fcd6d3d`, upstream
`MIT` / `BSD-3-Clause`) used optionally by `sw/rfdc_binding.py` to expose AMD
Multi-Tile Synchronization (`mts_adc`, `mts_dac`) in a private non-system copy
on PYNQ 3.0.1 images. On PYNQ 4.0.0+, native system `xrfdc` MTS support is
used directly without applying the patch.

## 3. AMD/Xilinx Vivado Catalog IP Cores (Not Redistributed)

No proprietary AMD/Xilinx IP source files, encrypted netlists, `.xci` outputs,
generated IP wrappers, or precompiled FPGA bitstreams (`.bit`, `.hwh`, `.xsa`)
are redistributed in this Git repository:

- Running `./scripts/run_build.sh bitstream` invokes your local AMD Vivado
  installation (verified on **Vivado 2025.2**) to instantiate standard Vivado
  catalog IP cores under your AMD/Xilinx license agreement, including:
  - `xilinx.com:ip:usp_rf_data_converter:2.6` (RFSoC Direct-RF Data Converter)
  - `xilinx.com:ip:zynq_ultra_ps_e:3.5`, `axi_datamover:5.1`, `axi_dma:7.1`,
    `axi_gpio:2.0`, `axis_data_fifo:2.0`, `axis_subset_converter:1.1`,
    `clk_wiz:6.0`, `proc_sys_reset:5.0`, `smartconnect:1.0`, `util_ds_buf:2.2`,
    `xlconstant:1.1`, `xpm_cdc_gen:1.0`, and Xilinx Parameterized Macros
    (`XPM_CDC`, `XPM_FIFO`, `XPM_MEMORY`).
- Top-level block-design wrappers (`sscope_soc_wrapper.v`) are generated locally
  by Vivado (`make_wrapper`) during synthesis.
- Note on distributing compiled FPGA bitstreams: if you distribute precompiled
  bitstreams combining `CERN-OHL-S-2.0` sScope RTL with AMD/Xilinx Vivado IP
  cores (such as GitHub Release archives), ensure compliance with both
  `CERN-OHL-S-2.0` and your AMD/Xilinx tool and IP license terms.
