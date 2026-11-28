# sw — Processing System (ARM PS) Software

Host-side Python backend and record-packing drivers for `vslam_pl_top` (standalone Python, no ROS required).

## Subfolders
| Folder | Role |
|---|---|
| `host/` | Active PS driver & VSLAM backend (`orb_records.py`, `orb_backend.py`, unit tests, closed-loop Vivado `xsim` video runner, `.ply`/`.html` 3D map exporter, and 3D-overlay `.mp4` renderer). |
| `orbslam3/` | Placeholder (` .gitkeep` only) reserved for future C++ ORB-SLAM3 integration patches on the KV260 ARM cores. |

## Essential Commands (PowerShell)
```powershell
# Run PS backend + Buffer-A/B verification tests
python sw\host\test_backend.py
```
See [host/README.md](host/README.md) for closed-loop video simulation, CloudCompare `.ply`/HTML 3D export, and comparison video commands.
