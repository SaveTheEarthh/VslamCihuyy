# pyramid — Multi-Scale Image Pyramid (`L0..L3`)

Bilinear `/1.2` image pyramid (`ROUND=1`, Q13.0 accumulator `(acc+12)*5243 >> 17`) producing 4 active RTL levels (`L0..L3`) from 32-bit packed AXI4-Stream pixels.

## Files
| Path | Role |
|---|---|
| `rtl/orb_input_fifo.sv` | Sync AXI-Stream pixel FIFO (`DEPTH=1024`) with `TLAST` pass-through. |
| `rtl/orb_pyr_scaler.sv` | Streaming `/1.2` bilinear resizer (`1 DSP48E2` per instance). |
| `rtl/orb_image_pyramid.sv` | 3-stage cascaded pyramid generator emitting `L0..L3` streams. |
| `rtl/orb_pyramid_top.sv` | Combines `orb_input_fifo` + `orb_image_pyramid` under AXI4-Stream `ready/valid`. |
| `model/orb_pyramid_golden.py` | Hardware bit-exact Python pyramid golden model & `.hex` vector generator. |
| `model/image_pyramid.py` | Standalone reference pyramid script. |
| `tb/tb_image_pyramid.sv` | Unit testbench (`TBImagePyramid`, `480x640`, checks L1/L2/L3 pixel-exact). |
| `tb/tb_orb_pyramid_top.sv` | Top testbench (`tb_orb_pyramid_top`, 2 frames + back-pressure stress). |
| `sim/` | `test.png`, golden `.hex`/`.npy` vectors, and `manifest.json`. |

## Essential Commands (PowerShell)
```powershell
# 1. Generate golden vectors in hw\pyramid\sim\
Push-Location hw\pyramid\sim
python ..\model\orb_pyramid_golden.py --input test.png --outdir .

# 2. Simulate both pyramid testbenches with Icarus Verilog
iverilog -g2012 -Wall -s TBImagePyramid -o ..\..\..\build\TBImagePyramid.out ..\..\..\common\rtl\vslam_cfg_pkg.sv ..\rtl\orb_pyr_scaler.sv ..\rtl\orb_image_pyramid.sv ..\tb\tb_image_pyramid.sv ; vvp ..\..\..\build\TBImagePyramid.out
iverilog -g2012 -Wall -s tb_orb_pyramid_top -o ..\..\..\build\tb_orb_pyramid_top.out ..\..\..\common\rtl\vslam_cfg_pkg.sv ..\rtl\orb_input_fifo.sv ..\rtl\orb_pyr_scaler.sv ..\rtl\orb_image_pyramid.sv ..\rtl\orb_pyramid_top.sv ..\tb\tb_orb_pyramid_top.sv ; vvp ..\..\..\build\tb_orb_pyramid_top.out
Pop-Location
```
