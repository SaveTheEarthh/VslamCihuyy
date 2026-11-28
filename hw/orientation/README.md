# orientation — Intensity-Centroid Keypoint Orientation (`IC_Angle`)

Circular radius-15 (`37x37`) patch orientation calculator producing 64 sectors (`{quadrant[1:0], sector[3:0]}`), plus BRAM keypoint FIFO with sideband `AUX_W` score forwarding.

## Files
| Path | Role |
|---|---|
| `rtl/orient_top.sv` | Top-level orientation wrapper (`orient_core` + `kp_fifo` + `kp_match`), also exposes `lb_col_*` 37-row column tap and `kp_in_aux -> out_aux` sideband. |
| `rtl/orient_core.sv` | Streaming orientation pipeline (`linebuf -> colsum -> moments -> quantizer`). |
| `rtl/orient_linebuf.sv` | 37-row circular BRAM line buffer shared with `orb_extractor_level` rBRIEF patch shift register. |
| `rtl/orient_colsum.sv` | Sliding column sum + signed moment accumulator inputs using `pipelined_adder_tree`. |
| `rtl/pipelined_adder_tree.sv` | Configurable pipelined adder tree helper. |
| `rtl/orient_moments.sv` | Computes signed `m_10` and `m_01` patch moments (`|m_10|`, `|m_01|`, signs). |
| `rtl/orient_quantizer.sv` | Compares moments against Q5.8 `TAN_TABLE` (`orient_tan_table.svh`) -> 64 sectors (`13 DSP48E2` per instance). |
| `rtl/orient_tan_table.svh` | Static 16-comparator Q5.8 tangent lookup constants (verified by `vslam_cfg.py --check`). |
| `rtl/kp_fifo.sv` | FWFT keypoint FIFO (`BRAM` inferred for `AW >= 8` with registered `rptr_p1` / `eq_one` and 1-word bypass). |
| `rtl/kp_match.sv` | Matches stream coordinates with queued keypoints, handling `stale` entries and `AUX_W` sideband. |
| `model/orientation_only.py` | Bit-exact Python golden model (`OrientationModule`). |
| `sim/gen_vectors.py` | Generates `expected_core.txt`, `expected_top.txt`, `kps.txt`, and `sim_params.svh` vectors. |
| `sim/patch_test.py` | Compares/plots RTL patch dump against Python patch (`tb_patch.sv`). |
| `sim/run_sim.ps1`, `sim/files.f` | Local ModelSim/Icarus orientation simulation helper & file list. |
| `tb/tb_orient.sv` | Self-checking orientation core + top testbench (supports `+gap=0` and `+gap=40` back-pressure). |
| `tb/tb_patch.sv` | Verifies patch extraction window alignment. |

## Essential Commands (PowerShell)
```powershell
# 1. Generate golden vectors
Push-Location hw\orientation\sim
python gen_vectors.py

# 2. Simulate tb_orient with gap=0 and gap=40 back-pressure
iverilog -g2012 -Wall -I . -s tb_orient -o ..\..\..\build\tb_orient.out -c ..\..\..\scripts\rtl.f ..\tb\tb_orient.sv
vvp ..\..\..\build\tb_orient.out
vvp ..\..\..\build\tb_orient.out +gap=40
Pop-Location
```
