# common — Shared System Configuration

Single source of truth for PL RTL parameters and PS host/model constants.

## Files
| File | Role |
|---|---|
| `rtl/vslam_cfg_pkg.sv` | Master SystemVerilog package (`IMG_W`, `IMG_H`, `SIM_*`, `PL_SIM_*`, `FAST_THR`, `PYR_*`, `N_SECT`, `ORIENT_TAN_FRAC`, `BRIEF_CMP_LT`, `MAGIC_ORBK`, `MATCH_*`, `BACKEND_*`). Compiled first in `scripts/rtl.f`. |
| `model/vslam_cfg.py` | Parses `rtl/vslam_cfg_pkg.sv` into `CFG` for Python golden models & `sw/host/`, and checks sync against `hw/matcher/hls/orb_match.h` and `hw/orientation/rtl/orient_tan_table.svh`. |

## Essential Commands (PowerShell)
```powershell
# Verify RTL package stays in sync with static C and SVH headers
python common\model\vslam_cfg.py --check
# Expect: VSLAM_CFG_SYNC: PASS
```
