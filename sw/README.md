# sw — Processing System (ARM PS) Software

Host-side Python backend and record-packing drivers for `vslam_pl_top` (standalone Python, no ROS required).

## Subfolders
| Folder | Role |
|---|---|
| `host/` | Active PS driver & VSLAM backend (`src/` core modules, `sim/` video/3D/overlay runners, `test/` backend tests, `data/` RTL binary fixtures, `results/` summary plots). |
| `orbslam3/` | Placeholder (`.gitkeep` only) reserved for future C++ ORB-SLAM3 integration patches on the KV260 ARM cores. |

## Essential Commands (PowerShell)
```powershell
# Run PS backend + Buffer-A/B verification tests
python sw\host\test\test_backend.py
```
See [host/README.md](host/README.md) for closed-loop video simulation, CloudCompare `.ply`/HTML 3D export, and comparison video commands.
