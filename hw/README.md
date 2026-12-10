# hw — FPGA Programmable Logic (PL) Hardware Modules

SystemVerilog RTL, golden models, simulation vectors, and self-checking testbenches for the KV260 ORB front-end.

## Subfolders & Dataflow
`DMA0 MM2S (32b pixels)` -> `pyramid/` -> `fast/` + `gaussian/` -> `orientation/` -> `rbrief/` -> `frontend_top/` (`orb_record_writer` -> `DMA0 S2MM Buffer A` -> PS -> `Buffer B` -> `matcher/` -> `DMA1 S2MM`).

| Folder | Role |
|---|---|
| `pyramid/` | 4-level `/1.2` image pyramid scaler + input AXI-Stream FIFO (`L0..L3`). |
| `fast/` | `7x7` sliding window buffer, FAST-9 corner score, and `3x3` NMS. |
| `gaussian/` | `7x7` separable/binomial Gaussian blur (`Q8.0`). |
| `orientation/` | Intensity-centroid keypoint orientation (`IC_Angle`, 64 sectors) + BRAM `kp_fifo` + `kp_match`. |
| `rbrief/` | Zero-DSP `64:1` rotated BRIEF descriptor (`rbrief_fast.sv`, II=1, OpenCV `<` polarity). |
| `matcher/` | 8-lane Hamming + Lowe ratio + 1-to-1 + 30-bin orientation matcher (AXI-Lite + AXI-Stream). |
| `frontend_top/` | Per-level integration, aged round-robin shared rBRIEF, `orb_record_writer`, `orb_extractor_ip`, and `vslam_pl_top`. |

## Essential Commands (PowerShell)
```powershell
# Run all unit/subsystem Icarus testbenches
.\scripts\run_all.ps1
```
See `docs/integration.md` for full port/timing details and Vivado `xsim` commands.
