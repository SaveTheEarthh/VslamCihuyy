# docs — Architecture, Integration & Notes

Project integration specifications, hardware interface contracts, diagrams, and stage notes.

## Files & Folders
| Path | Role |
|---|---|
| `integration.md` | Living PL+PS integration map: module specs, dataflow, compatibility bridges, open parameters, regression results, and K26 OOC synth numbers (`build/vivado_ooc_v2/`). |
| `interfaces.md` | Buffer-A (`"ORBK"` v1) frame header and 40-byte keypoint/descriptor record binary contract. |
| `figures/fig1_dataflow.svg` | Top-level PL extractor + matcher dataflow diagram. |
| `figures/fig2_extractor_record.svg` | 64-byte header + 40-byte descriptor record layout diagram. |
| `notes/frontend_verilog_explanation.md` | RTL design walkthrough for the integrated frontend stages. |
| `notes/image_pyramid_workflow_guide.md` | Workflow guide for multi-scale image pyramid test vectors and sim. |
| `notes/pyramid_python_explanation.md` | Explanation of the Python pyramid golden model. |
| `notes/pyramid_verilog_explanation.md` | Explanation of the Verilog pyramid scaler and FIFO pipeline. |
| `results/` | Placeholder directory for post-route and evaluation summaries. |
