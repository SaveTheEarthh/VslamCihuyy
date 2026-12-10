# gaussian — 7x7 Binomial Gaussian Blur

Streaming 7x7 Gaussian filter (`[1 6 15 20 15 6 1]`, Q20.0 `>> 12` -> Q8.0) run in parallel with `fast/` at every pyramid level before orientation and rBRIEF.

## Files
| Path | Role |
|---|---|
| `rtl/orb_gauss7.sv` | Pipelined 7x7 binomial Gaussian blur with BRAM line buffers (interior `(IMG_W-6)x(IMG_H-6)` valid output). |

## Essential Commands (PowerShell)
No standalone `tb/` here; verified alongside `fast/` inside `TB_Frontend`:
```powershell
.\scripts\run_all.ps1
```
Or run `TB_Frontend` directly from `hw\frontend_top\sim\`:
```powershell
Push-Location hw\frontend_top\sim
iverilog -g2012 -Wall -s TB_Frontend -o ..\..\..\build\TB_Frontend.out -c ..\..\..\scripts\rtl.f ..\tb\tb_frontend.sv ; vvp ..\..\..\build\TB_Frontend.out
Pop-Location
```
