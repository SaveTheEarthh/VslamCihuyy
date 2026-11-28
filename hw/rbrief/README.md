# rbrief — Rotated BRIEF-256 Descriptor

Computes 256-bit rotated BRIEF descriptors from a `37x37` Q6.0 (`g[7:2]`) Gaussian patch + keypoint sector (`{quadrant, sector}`), using OpenCV `bit_pattern_31_` and `pix_a < pix_b` polarity.

## Files
| Path | Role |
|---|---|
| `rtl/rbrief_fast.sv` | **Production** zero-DSP `64:1` pre-rotated LUT mux rBRIEF engine (`II=1`, `256` pairs/clk, uses `rbrief_lut.svh`). Instantiated once shared in `orb_frontend_top.sv`. |
| `rtl/rbrief_lut.svh` | Pre-rotated 64-angle constant pattern coordinate slices for OpenCV `bit_pattern_31_`. |
| `rtl/trig_decoder.sv` | Maps `(quadrant[1:0], sector[3:0])` -> signed Q1.7 `(cos, sin)`. |
| `rtl/rbrief.sv` | Original runtime-multiplier rBRIEF reference module (`rbrief_fast.sv` replaced it in top-level integration). |
| `rtl/rbrief_top.sv` | Top wrapper around `trig_decoder` + `rbrief`. |
| `model/trig_decoder.py` | Golden Q1.7 trig LUT generator (`sim/vectors/trig_decoder.hex`). |
| `model/rbrief_python.py` | Golden rBRIEF model (`make_pattern`, `rbrief`) + generator for `vectors/expected.hex` and `vectors/pattern_rom.hex`. |
| `tb/tb_trig_decoder.sv` | Verifies all 64 `(cos, sin)` trig sectors. |
| `tb/tb_rbrief.sv` | Unit testbench verifying 100 descriptors against `vectors/expected.hex`. |
| `tb/tb_rbrief_top.sv` | Top testbench verifying `trig_decoder + rbrief` + OpenCV `<` descriptor matching. |

## Essential Commands (PowerShell)
```powershell
# 1. Generate golden trig & rBRIEF vectors in hw\rbrief\sim\
Push-Location hw\rbrief\sim
python ..\model\trig_decoder.py
python ..\model\rbrief_python.py

# 2. Run all three Icarus testbenches
iverilog -g2012 -Wall -s tb_trig_decoder -o ..\..\..\build\tb_trig_decoder.out -c ..\..\..\scripts\rtl.f ..\tb\tb_trig_decoder.sv ; vvp ..\..\..\build\tb_trig_decoder.out
iverilog -g2012 -Wall -s tb_rbrief -o ..\..\..\build\tb_rbrief.out -c ..\..\..\scripts\rtl.f ..\tb\tb_rbrief.sv ; vvp ..\..\..\build\tb_rbrief.out
iverilog -g2012 -Wall -s tb_rbrief_top -o ..\..\..\build\tb_rbrief_top.out -c ..\..\..\scripts\rtl.f ..\tb\tb_rbrief_top.sv ; vvp ..\..\..\build\tb_rbrief_top.out
Pop-Location
```
