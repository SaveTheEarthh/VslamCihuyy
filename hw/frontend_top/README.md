# frontend_top — Full PL Integration (`vslam_pl_top`)

Wires pyramid -> 4x extraction levels -> aged round-robin shared `rbrief_fast` -> URAM `orb_record_writer` -> AXI-Lite/AXI-Stream `orb_extractor_ip`, and unifies it with `orb_match_top` inside `vslam_pl_top`.

## Files
| Path | Role |
|---|---|
| `rtl/vslam_pl_top.sv` | **Unified PL top level** for KV260 (`u_extractor` @ AXI-Lite `0x000..0x03F` + `u_matcher` @ `0x100..0x13F`, DMA0 pixels/Buffer-A + DMA1 Buffer-B/matches). |
| `rtl/orb_extractor_ip.sv` | AXI4-Lite + AXI4-Stream extractor wrapper: immediate `frame_id`/`ts` latch, `short_frame` early `tlast` exit, oversized `flush_extra` drain, and `ST_ABORT_LAST` safe abort. |
| `rtl/orb_frontend_top.sv` | Combines `orb_image_pyramid`, 4x `orb_extractor_level`, 4x 1-deep CE-only `hold_win`/`hold_meta` registers, aged round-robin arbiter, and shared `rbrief_fast`. |
| `rtl/orb_extractor_level.sv` | Per-level pipeline (`orb_frontend_level` + `orient_top` + shared 37x37x6b column tap). |
| `rtl/orb_frontend_level.sv` | Per-level parallel FAST/NMS + 7x7 Gaussian stream wrapper. |
| `rtl/orb_record_writer.sv` | Packs 64B `"ORBK"` header + 40B keypoint records into 10x URAM288 and streams 64-bit AXI4-Stream (`ST_ABORT_LAST`). |
| `model/orb_frontend_golden.py` | Bit-exact Python golden model (`480x640`) for FAST/Gaussian/NMS per level. |
| `model/orb_system_golden.py` | Full extractor golden model (`144x108` default) generating `sys_*` vectors and plots. |
| `model/vslam_pl_golden.py` | Unified PL extractor+matcher Python reference (`104x84` default) generating `pl_*` vectors. |
| `tb/tb_frontend.sv` | `TB_Frontend` (`480x640`, L0..L3 FAST/Gaussian/NMS check in Icarus). |
| `tb/tb_system_top.sv` | `144x108` 4-level extractor co-sim (`459` features, `arb_err=0`; Vivado `xsim` recommended). |
| `tb/tb_record_writer.sv` | Tests 1-5 on `orb_record_writer` + emits `sw/host/data/frame0_rtl.bin` for backend tests. |
| `tb/tb_vslam_pl_top.sv` | Full `vslam_pl_top` co-sim (`104x84`, extractor + matcher + AXI-Lite decode, `103/103` matches). |
| `tb/tb_sec2_bugs.sv` | Regression testbench (`10/10` with `-d POST_FIX`: frame/line resets, score FIFO, `tlast` errors). |
| `tb/tb_frontend_fixes.sv` | Regression checks `1, 3, 4, 5a-5e, 6, 7a-7d` (extractor + matcher abort/clamp/busy guard, `6/6` in `xsim -d POST_FIX`). |
| `tb/tb_ps_bufb_match.sv` | Verifies PS `pack_matcher_job_stream()` Buffer-B hex (`hw/matcher/sim/ps_bufb_*.hex`) against `orb_match_top`. |
| `tb/tb_vslam_video.sv` | Video frame extractor + batch matcher testbench driven by `sw/host/sim/run_full_system_video.py`. |

## Essential Commands (PowerShell)
```powershell
# Run full Icarus suite (generates vectors + runs tb_frontend, tb_record_writer, test_backend, tb_ps_bufb_match)
.\scripts\run_all.ps1

# Vivado xsim tests needing full SV / rbrief_lut.svh (run from hw\frontend_top\sim or scratch dir)
$ori = "$PWD\hw\orientation\rtl"; $rb = "$PWD\hw\rbrief\rtl"
Push-Location build
xvlog -sv -d POST_FIX -i $ori -i $rb -f ..\scripts\rtl.f ..\hw\frontend_top\tb\tb_frontend_fixes.sv ; xelab tb_frontend_fixes -s snap_fix ; xsim snap_fix -runall
xvlog -sv -i $ori -i $rb -f ..\scripts\rtl.f ..\hw\frontend_top\tb\tb_vslam_pl_top.sv ; xelab tb_vslam_pl_top -s snap_pl ; xsim snap_pl -runall
Pop-Location
```
*(In `hw/frontend_top/sim`, regenerate golden vectors anytime with `python ..\model\vslam_pl_golden.py gen --input input_custom.jpg --outdir .`.)*
