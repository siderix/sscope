# Security & RF Operational Policy

## Reporting a Vulnerability

Please report security issues responsibly via GitHub Security Advisories at
<https://github.com/siderix/sscope/security/advisories>. Include reproduction
steps and affected file paths rather than filing a public issue with exploit
details.

## Hardware TX Safety Interlocks & RF Compliance

- **Default Receive-Only Operation:** Both RF-DAC channels (`DAC_A` / `DAC_B`)
  default to hard digital zero on FPGA configuration and reset via two
  independent hardware interlocks:
  1. `ctrl_gpio[31]` (`tx_arm = 0`) forces `sscope_dac_tx_gate` outputs to `0`.
  2. `sscope_vna_pl` requires both `tx_enable == 1` and unlock magic
     `0x564E_4154` (`"VNAT"`) per sweep point, and only energizes the single
     selected port (`DAC_A` or `DAC_B`) while holding the idle port at `0`.
- **No Web-Initiated Transmission:** The Flask HTTP API (`/controls`,
  `/api/trace`, `/frame.png`, `/capture.npy`, `/network.s2p`) never exposes
  DAC arming or VNA sweep triggers. Transmitting requires explicitly passing
  `--allow-tx` with `--sweep` and `--amplitude` on the local CLI.
- **Conducted Bench Operation:** Only enable `--allow-tx` on a properly
  terminated, cabled 50 Ω bench setup with appropriate directional couplers and
  attenuation. Digital zero on an RF-DAC does not imply analog isolation or
  immunity from external LO/clock leakage. Users are solely responsible for
  regulatory compliance (e.g., FCC / ETSI conducted vs. radiated rules) and
  hardware input-power limits on RFSoC 4x2 ADC/DAC SMA ports.

## Network & Board Deployment Hygiene

- **Bind Locally by Default:** `sw/sscope.py` binds `--host 127.0.0.1` by
  default. Before binding `--host 0.0.0.0` on a shared network, place the web
  UI behind an isolated lab VLAN, SSH tunnel, or authenticated reverse proxy.
- **Board Credentials:** Change default OS credentials on RFSoC 4x2 PYNQ images
  before connecting the board to a shared network, and never embed credentials
  in scripts or Git history.
