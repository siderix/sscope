# Contributing to sScope

Thank you for your interest in contributing to **sScope**.

## Licensing Model

sScope separates **outbound** strongly reciprocal open licenses from an **Apache-2.0-based inbound CLA**:

- **Hardware, RTL, Constraints, Testbenches & Vivado SoC Scripts (Outbound):** Distributed under **`CERN-OHL-S-2.0`** (*CERN Open Hardware Licence Version 2 — Strongly Reciprocal*; see [LICENSE](LICENSE), [LICENSE-HARDWARE](LICENSE-HARDWARE), and [LICENSES/CERN-OHL-S-2.0.txt](LICENSES/CERN-OHL-S-2.0.txt)). This strongly reciprocal open-hardware license applies to FPGA bitstreams, modified RTL, and fabricated ASICs / mask works derived from sScope hardware sources.
- **Host Software, Web UI & DisplayPort Runtime (Outbound):** Software under `sw/` and `scripts/check_repo.py` is distributed under **`GPL-3.0-or-later`** (see [LICENSE-SOFTWARE](LICENSE-SOFTWARE) and [LICENSES/GPL-3.0-or-later.txt](LICENSES/GPL-3.0-or-later.txt)).
- **Inbound External Contributions (Apache-2.0-Based CLA + DCO 1.1):**
  - External contributors must include a [DCO 1.1](https://developercertificate.org/) `Signed-off-by` trailer (`git commit -s`) and accept the Apache-2.0-based **[Contributor License Agreement](CLA.md)**.
  - Contributors retain copyright in their submissions while granting perpetual, irrevocable copyright and patent rights (under Apache-2.0 grant and patent-retaliation terms) so sScope can be distributed under both its open-source licenses (`CERN-OHL-S-2.0` / `GPL-3.0-or-later`) and alternative commercial licensing terms.

## File Headers & Repository Hygiene

- Include an `SPDX-License-Identifier` header (`CERN-OHL-S-2.0` for hardware/RTL/constraints/sim/Vivado scripts; `GPL-3.0-or-later` for software) and copyright line (`Copyright (c) 2026 sScope Contributors`) on newly added authored files.
- **Never commit** Vivado `.bit`, `.hwh`, `.xsa`, or `.dcp` binary blobs, proprietary AMD/Xilinx generated IP netlists or wrappers, Vivado license files, private signing keys, or personal workstation paths.

## Before Opening a Pull Request

```bash
./scripts/check_repo.py
```
