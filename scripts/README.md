# scripts — Build, Regression & Synthesis Automation

Central compile list, multi-stage testbench runner, and Vivado K26 synthesis script.

## Files
| File | Role |
|---|---|
| `rtl.f` | Canonical SystemVerilog compile order (`common/rtl/vslam_cfg_pkg.sv` and `orb_match_pkg.sv` first, leaf modules next, `vslam_pl_top.sv` last). |
| `run_all.ps1` | Generates missing golden vectors and compiles/runs all Icarus Verilog testbenches (plus GCC `gen_sv_vectors`), printing per-TB `PASS`/`FAIL` and total. |
| `synth_k26_ooc.tcl` | Vivado K26 (`xck26-sfvc784-2LV-c`) OOC synthesis script reading `scripts/rtl.f` directly. Supports `top:<module>`, `outdir:<dir>`, and optional `impl` (`opt/place/route`). |

## Essential Commands (PowerShell)
```powershell
# Run full Icarus regression suite
.\scripts\run_all.ps1

# Vivado 2026.1 K26 OOC synthesis -> build/vivado_ooc_v2/
vivado -mode batch -source scripts/synth_k26_ooc.tcl -tclargs outdir:build/vivado_ooc_v2

# Optional OOC synthesis + Place & Route
vivado -mode batch -source scripts/synth_k26_ooc.tcl -tclargs impl
```
