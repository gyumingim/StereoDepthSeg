# realism_20261129 — progress log

Plan: `scan3d_handoff/ideas/realism_loop_plan_20261129.md` (+ USER UPDATE: best map from 121801 alone, keep cycling, morning report
each day). Ruler: `RULER.md` (frozen before c02). n = 1 recording, 1 seed per arm unless stated. Estimates marked 추정/estimate.
Page: `scan3d_handoff/site/realism_progress.html`.

## Cycle table
| cycle | change | gate | key numbers (vs baseline) | Fable (a) numbers | Fable (b) meta | decision |
|---|---|---|---|---|---|---|
| c00 | appear E1/E2 (PPISP / bilateral grid on 2DGS, re-texture check) — separate agent | appear GATE.md | pending | pending | pending | pending |
| c01 | Spark viewer (walk2 / view_compare) — separate agent | fable direction #1 | pending | pending | pending | pending |

## Current baseline
base_s0 = ffsonly_ba2/b/gs (2DGS, seed 0).

## Licence checks (done 2026-11-29 19:45, sources)
- gsplat 1.5.3 installed (Apache-2.0): MCMCStrategy + rasterize_mode "antialiased" present -> no upgrade needed. PPISP not in 1.5.3;
  the appear agent's pure-torch port (gsm_isp.py, nv-tlabs/ppisp Apache-2.0) is used.
- DA3: our 11-25 runs used **DA3-LARGE-1.1 = non-commercial -> not used** (gsmap/depth_ai.py line 25).
- MoGe-2 `Ruicheng/moge-2-vitl-normal`: HF model card licence field = MIT (https://huggingface.co/Ruicheng/moge-2-vitl-normal); code MIT,
  DINOv2 part Apache-2.0 (https://github.com/microsoft/MoGe). -> allowed. Normals for the same 494 keyframes / same Kr already exist
  (`gsmap_20261125_121801_v2/depth_moge_n`, made 11-25).
- NVIDIA Fixer: weights NVIDIA Open Model License, "ready for commercial/non-commercial use", deployment geography global
  (https://huggingface.co/nvidia/Fixer); code Apache-2.0 (https://github.com/nv-tlabs/Fixer). Inference runs inside the Cosmos docker
  container (nvcr.io/nvidia/cosmos/cosmos-predict2-container:1.2); VRAM not stated; tested on H100/A100/H20/L40 only. Docker is not
  available inside WSL Ubuntu-22.04 (Docker Desktop on Windows, not integrated). -> decide at c06.
