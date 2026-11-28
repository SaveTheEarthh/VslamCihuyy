# fast — 7x7 Window, FAST-9 Corner Score & 3x3 NMS

Streaming FAST-9 corner detector (`FAST_THR=20` default in `vslam_cfg_pkg.sv`) with Q12.0 SAD score (`0..4080`) and 3x3 non-maximum suppression.

## Files
| Path | Role |
|---|---|
| `rtl/orb_window7.sv` | Line-buffer 7x7 sliding pixel window generator. |
| `rtl/orb_fast_core.sv` | Pipelined 16-pixel circle FAST-9 evaluator + Q12.0 SAD score output. |
| `rtl/orb_nms3x3.sv` | 3x3 local-maximum corner suppression (`kp_valid`, `kp_x`, `kp_y`, `kp_score`). |

## Essential Commands (PowerShell)
No standalone `tb/` here; tested together with `gaussian/` via `hw/frontend_top/tb/tb_frontend.sv`:
```powershell
.\scripts\run_all.ps1
```
Or run `TB_Frontend` directly from `hw\frontend_top\sim\`:
```powershell
Push-Location hw\frontend_top\sim
iverilog -g2012 -Wall -s TB_Frontend -o ..\..\..\build\TB_Frontend.out -c ..\..\..\scripts\rtl.f ..\tb\tb_frontend.sv ; vvp ..\..\..\build\TB_Frontend.out
Pop-Location
```
