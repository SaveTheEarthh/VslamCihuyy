# constraints — Vivado Timing & Device Constraints

Constraints for out-of-context synthesis on the Xilinx Kria K26 SOM (`xck26-sfvc784-2LV-c`).

## Files
| File | Role |
|---|---|
| `vslam_pl_top_ooc.xdc` | Provisional `200 MHz` (`5.000 ns`) OOC clock constraint on `aclk` (final board clock / physical I/O pins still undecided). |

## Essential Commands (PowerShell)
```powershell
# Run Vivado 2026.1 K26 OOC synthesis (writes reports to build/vivado_ooc/)
vivado -mode batch -source scripts/synth_k26_ooc.tcl
```
