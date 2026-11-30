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

## 2026-11-30 resume
- 11-29 ~20:21-20:23 power loss (Kernel-Power 41 at the 00:00 boot); nothing ran 20:23-07:27. appear agent died at bilagrid_s0 tex
  (started 20:20:26, no output). Checked: bilagrid_s0 gaussians.pt / summary.json load, v3fix / carve / e3c ply load with full
  vertex/face counts (trimesh); ppisp_s0 chain complete (.done markers). Incomplete = bilagrid_s0 tex onward, ppisp_s1, bilagrid_s1, judges, E2.
- Power safety: gsm_train --ckpt-every (full state, atomic replace, resume) used every 2500 steps by run_c.sh and appear run_e1.sh.
- c00 G1 (old R1 = new G1) 07:28: base_s0 LPIPS 0.15299 / PSNR 27.038; base_s1 0.15504 / 26.962; ppisp_s0 0.14776 / 27.745;
  bilagrid_s0 0.15335 / 26.015 (c00/heldout.json). Mixed variable: base = exposure 1 (per-image gain), ppisp/bilagrid = exposure 0 + ISP.
- **DECISION 07:50: ruler v2 adopted before any scored cycle, reason: R1 held-out frames are 1.2 cm from training keyframes; side-view
  flaws were unmeasured; z<=-2 is passed by seed noise alone (-0.068/0.027 = -2.5).** See RULER_v2.md, ORDER_v2.md.

## 2026-11-30 10:20 new orchestrator (previous one stalled after two power-offs; second power-off ~08:05, back 09:39)
- 07:57 failures: cmd_build_v2 = open3d 0.20 has no RaycastingScene.compute_squared_distance (-> compute_distance); cmd_score_a = only
  because SHA256.json did not exist (build had failed); after the build a 2nd bug: gsplat 1.5.3 rasterization_2dgs wants plain colours as
  [C, N, D] (needle render) -> colors[None]. Old logs/markers kept as *.0757 / *.1024 (queue/hist).
- Truncation check of 07:4x-08:05 artefacts: seed2 gaussians.pt (1 875 453 G, no NaN), splat.ply (same count), summary.json, train.done
  OK; seed3 ckpt.pt loads (step 5000, 2 488 032 G, no NaN) -> resumed (resumed run is not bit-identical; still a valid seed sample);
  ruler_v2/ffs_mesh.ply was rewritten by the 10:24 build; appear bilagrid_s0 tex had written no output file (dir has no glb).
- ruler v2 built 10:24:31 (459 624 v mesh, 300 side poses 0 skipped, open 200 / lock 100), frozen in ruler_v2/SHA256.json.
- Auto-resume: realism/queue_boot.sh (flock, exits if a queue runs) + Windows task scan3d_realism_queue (at logon + every 15 min,
  wscript hidden launcher site_tools/realism_queue_hidden.vbs). gsm_train --ckpt-every was already in 1e3a66ff (every 2500 steps).
- Queue order now: seed2 build score_a seed3 seed4 score_b appear_c00 score_c00 viewer_contrib twin0 twin1 g2_twins.
- 11-30 10:26 alive: fixes applied, seed3 training (resumed at 5000)
- 11-30 10:48 alive: seed3 done 10:47 (resumed run); score_a 3rd bug (numpy on grad tensor) fixed with no_grad, requeued after seed4
- 2026-11-30 10:50:03 ORCH alive (v3): took over from v2; seed4 training, score_a (no_grad fix) next
-  ORCH alive (v4): took over from v3. score_a bug #4 = DINOv2 via xformers has no fp32/sm_120 kernel -> XFORMERS_DISABLED=1 in r_v2.py (smoke test OK). score_b r_v2 part had failed silently too (s3/s4 added to score_a). cmd_test_s0 (base_s0 only) + score_a requeued after c00 (ppisp_s1 mesh running).
- 2026-11-30 12:05:11 ORCH alive (v4): took over from v3. score_a bug #4 = DINOv2 via xformers has no fp32/sm_120 kernel -> XFORMERS_DISABLED=1 in r_v2.py (DINO smoke test OK). score_b r_v2 part had failed silently too (rc hidden by r_heldout rc 0) -> s3/s4 added to score_a. cmd_test_s0 (base_s0 only) + score_a requeued, run after c00 (ppisp_s1 mesh running).
- 2026-11-30 12:15:48 ORCH alive (v4): c00 ppisp_s1 at eval_e2 (tex/atlas done); test_s0 + score_a queued next; karma rehearsal30 restarted 12:08
- 2026-11-30 12:26:35 ORCH alive (v4): c00 ppisp_s1 chain done 12:25, bilagrid_s1 next; remote_karma.sh fixed (ssh_ < /dev/null gave a 0-byte karma_run.sh), karma rehearsal30 re-started 12:25
- 2026-11-30 12:29:24 ORCH alive (v4): karma rehearsal30 FAIL at texture = OOM kill (karma 14 GB RAM, gsm_texture3 11 GB anon-rss; the 10:30 stop was the same OOM, not the user pause). train/mesh pass on karma; texture must run on the desktop or with lower memory. Laptop side jobs paused until a fit job exists. c00 bilagrid_s1 training (GPU 95 %).
- 2026-11-30 12:41:24 ORCH alive (v4): c00 bilagrid_s1 training (GPU 92 %); test_s0/score_a wait for c00
- 2026-11-30 12:56:12 ORCH alive (v4): c00 bilagrid_s1 train done 12:54, mesh/tex chain running (~25 min), then E2 steps
- 2026-11-30 13:08:21 ORCH alive (v4): c00 bilagrid_s1 at plane_measure; r4 + E1/E2 judge steps next
- 2026-11-30 13:20:21 ORCH alive (v4): c00 all 4 arms trained; E1 judge steps (e1_photo) running, E2 bake after
- 2026-11-30 13:31:59 ORCH alive (v4): c00 E2 bake done, e2_photo judging (last 3 steps)
- 2026-11-30 13:35:35 ORCH alive (v4): c00 queue item done 13:34. r_v2 score fix CONFIRMED: cmd_test_s0 (base_s0 only) rc 0 in 70 s (g3 0.1077 = floater 0.1066 + hole 0.0005 + needle 0.0006, g4_kid 0.312). score_a (8 maps) running
- 2026-11-30 13:50:51 ORCH alive (v4): c00 scored (score_a 13:42, score_c00 13:45). Numbers: PPISP G1 lpips -0.005/-0.007, psnr +0.71/+0.56 dB, g3 -0.0032 (s0 same) / -0.0065 (s1 better); bilagrid G1 psnr -1.0 dB -> FAIL. Fable a: numbers right, BUT ppisp G1/G4/R5 were scored WITH ISP (CRF+vignetting) that the export/viewer lacks. Fable b: lite400k control also 'improves' g3 (-3.2 SD) -> G3 can reward thinner maps; floater may be mesh see-through. Actions: R_NO_ISP=1 switch (r_v2, r_heldout) + cmd_score_c00_noisp; cmd_sanity_kf (G3 at training poses); c11 held (queue_hold.txt); queue reordered: sanity, c00 noisp, c09, viewer_contrib, twins+G2, c12, c10, c05, c13. c00 decision waits for the no-ISP rescore.
- 2026-11-30 13:55:02 ORCH alive (v4): c08 scored: FAIL (G1 lpips +0.0035 worse; 42 % pruned; branch B03 fail 1/2). c08ctl (2000-step refit, no prune): G1 lpips -0.0055 / psnr +0.63 dB but g3 same -> not promotable; Fable a: mixed variables (exposure reset, distortion/normal losses off, fresh Adam). SANITY: G3 at TRAINING poses: base_s0 floater 0.093 (side poses 0.107); 77 % of those floater px have no FFS depth in that keyframe -> G3 floater is mostly splat-vs-mesh disagreement in FFS-empty areas, not visible floaters (to verify by 2nd agent). sanity lite arg bug fixed, requeued.
- 2026-11-30 14:04:35 ORCH alive (v4): DECISIONS: c00 FAIL (no-ISP G1 psnr -2.43/-2.58 dB; bilagrid -1.0 dB), c08 FAIL (G1 lpips worse), c09 FAIL (G1 -1.41/-2.46 dB; SH layout verified). Correction of my 13:5x note (verifier: 'exaggerated'): floater is NOT mostly mesh error - rate 13 % in FFS-empty vs 4.3 % in FFS-valid px (x3 skew); conclusion kept only as 'G3 differences are weak evidence' (seed spread = cycle effects, lite control). New c14 (c08ctl split: seed-1 repeat / exposure 0 / --refit-reg 1, gate written before running), queued after twin0; c10 moved last, c05 before c13/c12. viewer_contrib fixed (PYTHONPATH gpu_guard) + requeued. c00 with-ISP verdicts restored, no-ISP ones = *_noisp.json. Reports site/cycle_c00/c08/c09.html linked from realism_progress.html.
- 2026-11-30 14:16:13 ORCH alive (v4): twin0 training (GPU 91 %); next viewer_contrib, c14 x3, score_c14, twin1, G2
2026-11-30 14:19:31 ORCH alive (v5): took over from v4; twin0 training, viewer_contrib already requeued (PYTHONPATH fix), c14 x3 next
2026-11-30 14:42:13 ORCH alive (v5): score_c14 done 14:36, judging c14 now; twin1 training
2026-11-30 14:47:09 ORCH alive (v5): c14 judged = HOLD (G1 gain repeats on seed 1, +1.08 dB with exposure off, but both Fable checks: likely colour/exposure matching; floater +1.4-2.0 SD). g2 lock-box bug fixed + psnr_al; c14t gate amended before running; c14x0r control queued. twin1 training
2026-11-30 14:56:00 ORCH alive (v5): c15-c18 (N1/N2/N3/person) gates + scripts done, queued after cmd_g2_c14t
2026-11-30 14:56:26 ORCH alive (v5): waiting for twin1; last: 2026-11-30 14:36:14 twin1 START train try 1; {"step": 23000, "n": 1872840, 
2026-11-30 15:02:08 ORCH alive (v5): waiting for cmd_g2_twins; last: 2026-11-30 15:02:05 c14t0 START train try 1; hold-frames /home/system/scann
2026-11-30 15:11:46 ORCH alive (v5): waiting for cmd_g2_c14t; last: 2026-11-30 15:09:48 QUEUE2 START cmd_g2_c14t; {"made": "2026-11-30 15:09:46"
2026-11-30 15:15:31 ORCH alive (v5): waiting for cmd_g2_c14t; last: 2026-11-30 15:15:24 QUEUE2 START cmd_c16; {"made": "2026-11-30 15:09:46"
2026-11-30 15:17:35 ORCH alive (v5): c14t G2 WORSE in both twins (lpips +0.016/+0.011, psnr_al -0.59/-0.29) -> refit branch FAIL (pending Fable); c15 ran, c16 running
2026-11-30 15:21:56 ORCH alive (v5): judged c14t FAIL, c15 DROP, c16 ADOPT(log), c17 borderline, c18 real people in ~14% kf (my first eye read was wrong); writing reports; c05 training
2026-11-30 15:24:23 ORCH alive (v5): reports c14t/c15/c16/c17/c18 written. c14t FAIL (G2 worse, refit branch stopped); c15 N1 DROP; c16 N2 logging; c17 borderline (9/12, 8/11 w/o broken pose 8, judge2 7/12) -> morning option only; c18 real people in ~68 kf (correction: my first 'all false positives' read was wrong) -> c19 masking next
2026-11-30 15:31:03 ORCH alive (v5): c19 (person masking) built+queued after cmd_score_c05; gsm_train --img-masks (off by default); c05 training
2026-11-30 15:40:41 ORCH alive (v5): waiting for cmd_score_c05; last: 2026-11-30 15:17:23 c05 START train try 1; {"step": 23000, "n": 1529619, 
2026-11-30 15:47:28 ORCH alive (v5): waiting for cmd_score_c05; last: 2026-11-30 15:47:28 QUEUE2 START cmd_c19_masks; {"made": "2026-11-30 15:45:52"
2026-11-30 15:51:22 ORCH alive (v5): c05 FAIL (G1/G4 better, G3 floater +0.071; MoGe fill 20 % free-space violations per Fable; eye 8:4 for c05). c05b gate written; c19 next in queue
2026-11-30 15:59:42 ORCH alive (v5): c05b built+queued after c19 (fill kept 28 % of c05, violations 20.7 % -> 1.6 % = FFS level); c19 training
2026-11-30 16:09:26 ORCH alive (v5): waiting for cmd_score_c19; last: 2026-11-30 15:47:29 c19 START train try 1; {"step": 24000, "n": 1883357, 
2026-11-30 16:16:13 ORCH alive (v5): waiting for cmd_score_c19; last: 2026-11-30 16:16:08 c05b START train try 1; [gpu_guard] torch memory cap 0
2026-11-30 16:20:46 ORCH alive (v5): c19 FAIL (eye 8/12 < 9, no-person G1 psnr -0.22); c19b (wider masks) queued after c10; c05b training
2026-11-30 16:30:37 ORCH alive (v5): waiting for cmd_score_c05b; last: 2026-11-30 16:16:08 c05b START train try 1; {"step": 13500, "n": 1874997, 
2026-11-30 16:40:24 ORCH alive (v5): waiting for cmd_score_c05b; last: 2026-11-30 16:16:08 c05b START train try 1; {"step": 26000, "n": 1808019, 
2026-11-30 16:45:36 ORCH alive (v5): waiting for cmd_score_c05b; last: 2026-11-30 16:45:19 c20t0 START train try 1; keyframes 494 (960x540) train 
2026-11-30 16:48:26 ORCH alive (v5): c05b near-miss (G3 same, behind +8.5 SD -> not passed; G1 lpips -0.013); c05bt (info-only twins G2) queued after c20; c20t0 training
- **DECISION 2026-11-30 16:50:10 (ORCH v5): c05b verdict corrected NOT PASSED -> STAGE-1 PASS.** RULER_v2.md line 14 defines G3 = hole + floater + needle;
  'behind' is computed by r_v2.py but is not a G3 term. c05b/GATE.md says "G3 NOT worse ... all G3 terms incl. floater" -> hole, floater,
  needle all 'same' (G3 0.1077 -> 0.1090 same). G1 better, hole same, eye 6:2 (>= base), no invented object (only garbled label text).
  I had wrongly counted 'behind' (+8.5 SD, 1.74 % -> 1.96 %) as a G3 term. Two independent agents (c05b checker + process critic) both
  pointed this out. 'behind' worse is reported as a caveat. The c05b gate then requires twins G2 + seed 1 before promotion: c05bt (twins)
  is re-gated from "info only" to the promotion test (amended before it ran) and c05s1 (seed 1) is queued. Queue reordered by visible
  gain per GPU hour (critic): c20 -> c05bt -> c05s1 -> c19b -> twin2 (3rd twin, G2 noise) -> c13 -> c12 -> c10.
2026-11-30 16:50:32 ORCH alive (v5): c05b corrected to stage-1 PASS; c05bt/c05s1 next after c20; c20t0 training
2026-11-30 16:58:16 ORCH alive (v5): waiting for cmd_score_c20; last: 2026-11-30 16:45:19 c20t0 START train try 1; {"step": 10000, "n": 3623827, 
2026-11-30 17:08:02 ORCH alive (v5): waiting for cmd_score_c20; last: 2026-11-30 16:45:19 c20t0 START train try 1; {"step": 18000, "n": 3127837, 
2026-11-30 17:18:11 ORCH alive (v5): waiting for cmd_score_c20; last: 2026-11-30 16:45:19 c20t0 START train try 1; {"step": 27000, "n": 3127837, 
2026-11-30 17:28:17 ORCH alive (v5): waiting for cmd_score_c20; last: 2026-11-30 17:22:11 c20t1 START train try 1; {"step": 5500, "n": 3354313, "
2026-11-30 17:38:28 ORCH alive (v5): waiting for cmd_score_c20; last: 2026-11-30 17:22:11 c20t1 START train try 1; {"step": 12500, "n": 3362297, 
2026-11-30 17:48:34 ORCH alive (v5): waiting for cmd_score_c20; last: 2026-11-30 17:22:11 c20t1 START train try 1; {"step": 21000, "n": 3134247, 
2026-11-30 17:58:56 ORCH alive (v5): waiting for cmd_score_c20; last: 2026-11-30 17:22:11 c20t1 START train try 1; {"step": 29999, "n": 3134247, 
2026-11-30 18:02:22 ORCH alive (v5): waiting for cmd_score_c20; last: 2026-11-30 18:02:11 c05bt0 START train try 1; hold-frames /home/system/scann
2026-11-30 18:04:30 ORCH alive (v5): c20 FAIL (G2 ~0, floater +0.025/+0.018 both twins; 4M cap hit at 6700). c05bt0 training
2026-11-30 18:14:28 ORCH alive (v5): waiting for cmd_score_c05bt; last: 2026-11-30 18:02:11 c05bt0 START train try 1; {"step": 11500, "n": 2013292, 
2026-11-30 18:24:34 ORCH alive (v5): waiting for cmd_score_c05bt; last: 2026-11-30 18:02:11 c05bt0 START train try 1; {"step": 24500, "n": 1836246, 
2026-11-30 18:34:38 ORCH alive (v5): waiting for cmd_score_c05bt; last: 2026-11-30 18:28:57 c05bt1 START train try 1; {"step": 5000, "n": 2455539, "
2026-11-30 18:44:35 ORCH alive (v5): waiting for cmd_score_c05bt; last: 2026-11-30 18:28:57 c05bt1 START train try 1; {"step": 16000, "n": 1817934, 
2026-11-30 18:54:30 ORCH alive (v5): waiting for cmd_score_c05bt; last: 2026-11-30 18:28:57 c05bt1 START train try 1; {"step": 29000, "n": 1817934, 
2026-11-30 18:58:15 ORCH alive (v5): waiting for cmd_score_c05bt; last: 2026-11-30 18:58:13 c05s1 START train try 1; 
2026-11-30 19:01:06 ORCH alive (v5): c05bt holds on G2 (lpips -0.016/-0.017, psnr_al +0.48/+0.53; 2 of 6 chunks carry ~90 %); leak found (held kf used as fill testers) -> c05bnl leak-free twins queued after c05s1; c05s1 training
2026-11-30 19:11:54 ORCH alive (v5): waiting for cmd_c05b_poses; last: 2026-11-30 18:58:13 c05s1 START train try 1; {"step": 12500, "n": 1923031, 
2026-11-30 19:21:51 ORCH alive (v5): waiting for cmd_c05b_poses; last: 2026-11-30 18:58:13 c05s1 START train try 1; {"step": 25000, "n": 1804319, 
2026-11-30 19:27:35 ORCH alive (v5): waiting for cmd_c05b_poses; last: 2026-11-30 19:27:26 QUEUE2 START cmd_c05bnl_fuse; {"made": "2026-11-30 19:25:47"
2026-11-30 19:28:11 ORCH alive (v5): c05s1 repeats c05b (G1 lpips -0.0143 / +0.67 dB vs base_s1, G3 terms same, behind worse); worst poses 199/104/112/102 rendered, no visible see-through (orch eye); c05bnl next
2026-11-30 19:38:17 ORCH alive (v5): waiting for cmd_score_c05bnl; last: 2026-11-30 19:28:42 c05bnl0 START train try 1; {"step": 9000, "n": 2161702, "
2026-11-30 19:48:24 ORCH alive (v5): waiting for cmd_score_c05bnl; last: 2026-11-30 19:28:42 c05bnl0 START train try 1; {"step": 22000, "n": 1811970, 
2026-11-30 19:58:30 ORCH alive (v5): waiting for cmd_score_c05bnl; last: 2026-11-30 19:54:47 c05bnl1 START train try 1; step 3800: 2547495 > max-gs 25
2026-11-30 20:08:37 ORCH alive (v5): waiting for cmd_score_c05bnl; last: 2026-11-30 19:54:47 c05bnl1 START train try 1; {"step": 14000, "n": 1886950, 
2026-11-30 20:18:44 ORCH alive (v5): waiting for cmd_score_c05bnl; last: 2026-11-30 19:54:47 c05bnl1 START train try 1; {"step": 27500, "n": 1844172, 
2026-11-30 20:23:50 ORCH alive (v5): waiting for cmd_score_c05bnl; last: 2026-11-30 20:23:46 c19b START train try 1; [gpu_guard] torch memory cap 0
2026-11-30 20:26:29 ORCH alive (v5): c05bnl: G2 mean holds (lpips -0.013/-0.017) but s0 3/6 chunks < 4 -> c05b NOT promoted by rule; top candidate for the user's morning pick. c19b training
2026-11-30 20:31:57 ORCH alive (v5): morning pick page (base_s0 vs c05b) built, renders queued after c19b; c19b training
2026-11-30 20:42:34 ORCH alive (v5): waiting for cmd_score_c19b; last: 2026-11-30 20:23:46 c19b START train try 1; {"step": 20500, "n": 1868048, 
- 2026-11-30 20:45:20 ORCH v5 corrections (main-session audit): (a) my 19:35 eye check of 'c05s1' was rendered from c05b seed 0 vs base_s0
  (cmd_c05b_poses), NOT c05s1 -> cmd_c05s1_poses queued (c05s1 vs base_s1 at poses 199/104/102/169/147/150/112). (b) R/c05s1/GATE.md is a
  verbatim copy of the c05bt gate; the rule that governs c05s1 is the c05bt0/GATE.md amendment (written before c05s1 ran): "c05s1 G1
  lpips/psnr better than base_s1 by > 3 SD and G3 (hole+floater+needle) not worse". (c) cmd_morning_pick held (controls, hidden captions,
  random scenes, licence note to add before rendering).
2026-11-30 20:46:30 ORCH v5 HANDOFF: DONE today = c14 HOLD->FAIL (c14t: refit gain does not reach unseen chunks), c15 N1 dropped, c16 N2 logging-only, c17 close-up borderline (morning option only), c18 real people in ~68 kf, c05 FAIL, c05b stage-1 pass (behind not a RULER_v2 G3 term; decided after results, disclosed), c05bt G2 holds, c05s1 G1 repeats, c05bnl leak-free G2 mean holds but s0 3/6 chunks < 4 -> c05b NOT promoted, top candidate for the user's morning pick; c19 FAIL (eye 8/12), c20 FAIL (cap 4M floaters). Best map = base_s0. Reports site/cycle_c14,c14t,c15..c20,c05,c05b,c05bt,c05bnl.html; cycle_summaries.md. HALF-DONE: c19b training/scoring in queue (verdict + report + 2 checkers pending; judge with r_c19_eval output c19b/eval_c19.json, note r_heldout alias c19=c19b; detector COCO weight licence unverified before any promotion). morning_pick fixes (2 controls: identical + seed pair base_s0/base_s1; hide direction captions/deltas until after pick; 3 random G1 frames + chunk-6 ~2218-2227 + max 2 best/2 worst; FFS non-commercial note) were SENT to builder agent a42f1beab531e9e54 (resumed, result not yet received); cmd_morning_pick is REMOVED from queue.txt and listed in queue_hold.txt - re-add after the fix is committed, render, then 1 independent page check. c05s1 re-render (c05s1 vs base_s1, poses 199/104/102/169/147/150/112) is QUEUED as cmd_c05s1_poses right after cmd_score_c19b -> then write cycle_c05s1.html, add c05s1 to cycles.json (summary line already corrected). PENDING queue: twin2 + cmd_g2_twin2, c13, c12, c10, c21t0/1 (+cmd_score_c21, gate c21t0/GATE.md, judge r_jtwin.py with min_chunks 0). Notes not acted on (per coordinator): behind as gate term, G2 chunk-rule rewrite, two-sided fuse check c05c.
2026-11-30 20:46:53 ORCH alive (v6): Fable lead took over after v5 HANDOFF; reading state, plan within 1 h; c19b training
- 2026-11-30 20:52:00 DECISION (ORCH v6, Fable lead; from the verified process critique 9/12 correct): (1) queue cut to cmd_score_c19b,
  cmd_c05s1_poses, twin2, cmd_g2_twin2; c13/c12/c10/c21 moved to queue_hold.txt (reasons there). (2) RULER_v2 "4 cycles without promotion ->
  viewer track" and "2 GPU-h per branch" were both exceeded without a DECISION (8 candidate FAILs, 0/15 promoted; c05 branch ~3.2 GPU-h).
  Executed now, amended: the training track shrinks to the c05 line (one more cycle c05c = two-sided fill check, aimed at the measured
  'behind' defect) + G2 noise (twin2) + a 10k-screen validation + the never-run ladder step c02; the viewer track (B11 limits, real-viewer
  morning pick) starts tonight. Full plan: scan3d_handoff/ideas/fable_lead_plan_20261130.md (gates for new cycles are written before runs).
2026-11-30 20:57:55 ORCH alive (v6): c22 viewer tooling + c05c fuse option built by workers; writing plan; queue check
2026-11-30 21:04:38 ORCH alive (v6): plan written (ideas/fable_lead_plan_20261130.md); checker ruled on HIGH1/HIGH2; twin2 training; c22 queued
- 2026-11-30 21:12:43 VERDICT c19b (ORCH v6): FAIL. G1 no-person same (lpips +0.0017, psnr -0.02), G3 all same; blind eye: judge 2 (controls right) 6/12
  c19b better, 6 same, 0 base (gate >= 9/12); judge 1 8/12 but missed the identical control -> void by rule. Branch "person masking" stops (2/2).
  Checker ruling on review HIGH 2: scoring followed the pre-registered gate text (valid); only the blind judging was missing. HIGH 1 (c05bnl
  FUSE_EXCLUDE): mixing is real (fill 0.73x in 175 trained kf near chunks) but direction unknown and not the cause of 3/6; no clean re-test
  exists (substitution lengthens baselines) -> c05bnl2 dropped from the plan; c05bnl stays "not promoted by its rule, mixed variable noted".
- 2026-11-30 21:12:43 c05s1 eye check (independent, c05s1 vs base_s1 at 7 worst 'behind' poses): 0 clear new defects, 5 slight, 3 poses clearly
  better (base fog gone at 169/147/150) -> part of the 'behind' increase may be fog removal (estimate). Report site/cycle_c05s1.html.
2026-11-30 21:12:43 ORCH alive (v6): c19b FAIL + c05s1 report done; twin2 training; next g2 noise freeze -> c22 -> c05c
- 2026-11-30 21:16:11 DECISION (ORCH v6): (a) gate T1 adopted for cycles starting after its commit (file commit 20:59; replaces the chunk-count rule with a
  pooled-noise mean rule and adds 'behind' as a guard). Disclosed conflict of interest: T1 drops exactly the rule c05bnl missed, and c05c is
  the same family - so c05c under T1 can at most become a morning-pick candidate, never an automatic promotion. (b) c05bnl2 cancelled (no
  clean re-test exists). (c) "c19b re-score" cancelled (scoring was valid; only the blind judging was missing; done, FAIL).
- 2026-11-30 21:16:11 META c19b (fresh Fable): acted on - c05c taken off the live queue until c22 (viewer) and c26 ('behind' decomposition, gate written) are
  judged; c27 (--exposure 0 twins, gate written) takes the GPU slot after c22; c25 (rolling-shutter 0-min test, gate written) runs on CPU now;
  plan + summaries corrected; c19b page gets: count by the original gate wording 7/12 (still FAIL), c19's -0.22 dB did not repeat, no-person
  LPIPS +0.0017 is 2.0 SD (paired z 3.6, subset SD assumed), "38 % outside the person range" comes from the checker's own script.
  Not acted on: none rejected. Note: gate header times typed by hand were 10-12 min ahead of the real clock (GATE_T1 "21:10" = 20:59 commit,
  c22 "21:00" = 20:48, c05cnl0 "21:15" = 21:05); git commit times are authoritative; from now on headers use date output.
2026-11-30 21:16:11 ORCH alive (v6): twin2 training; queue = g2 noise -> c22 export/capture -> c27 twins; c25/c26 tooling being built
- 2026-11-30 21:20:39 VERDICT c25 (ORCH v6, rule fixed in c25/GATE.md before the run; number check only): rolling shutter is NOT negligible. Gyro (499 Hz,
  agrees with BA pose rates r=0.95): 48.0 % of the 494 keyframes have a first-to-last-row shift > 1 px at 960x540 (median 0.98, p90 2.2,
  max 3.8 px; 33 % if the 6.54 ms skew covers the uncropped sensor height - assumption unverified). Rotation chunks: 100 % of frames, median
  2.4-3.3 px. Rule (>= 10 %) -> a correction cycle is opened (c28, gate to be written before any run). Mostly yaw (40.7 % > 1 px).
  Caveat: FFS depth here is temporal stereo from the same rolling-shutter frames, so depth is affected too (not measured).
2026-11-30 21:20:39 ORCH alive (v6): c25 done (RS real); queue = twin2 -> g2 noise -> c26 -> c22 export/capture -> c27 twins
2026-11-30 21:20:51 ORCH alive (v6): c22 capture running
2026-11-30 21:21:30 ORCH alive (v6): c22 capture running; viewer track V1+V2 gate written, worker building walk2_dev
2026-11-30 21:28:12 ORCH alive (v6): c22 capture running; walk2_dev (V1+V2) built, checks queued after c22
2026-11-30 21:34:39 ORCH alive (v6): c22 capture/score; morning pick Spark backend built (cmd_morning_pick2), to queue after v12 checks
2026-11-30 21:43:52 ORCH alive (v6): waiting for c22 capture
- 2026-11-30 21:48:28 VERDICT c28 stage A (ORCH v6, rule in c28/GATE.md, number check): FAIL A -> no training. Fast set (n=12 pairs with top+bottom patches of
  40; FFS depth covers ~10 % of a view): top-minus-bottom x residual U 0.093 px, C1 0.208 (x2.2), C0.75 0.142 (x1.5), wrong-sign N 0.372 (x4.0).
  The rolling-shutter signature is real (corr of yaw-rate difference vs residual -0.82 under U, -0.97 under N) but its fitted size is
  -1.56 px per rad/s = 37 % of the model's 4.21: both s=1.0 and s=0.75 over-correct. Cause unknown (BA poses / temporal-stereo depth made
  from the same frames may have absorbed part; readout may cover fewer rows) - estimate. Not re-tuned after the fact; a follow-up would be a
  NEW cycle with s fitted on one half of the pairs and tested on the other (low priority, small n).
2026-11-30 21:48:28 ORCH alive (v6): usage-saving mode (limit near); c22 capture finishing; c28 stage A FAIL logged
- 2026-11-30 21:52:48 VERDICT c22 (ORCH v6, rule in c22/GATE.md, clear -> number check only): controls hold - K1 re-export = existing viewer file
  (same raw bytes, captures identical), K2 repeat capture identical, K3 SD_GV (5 base seeds, 24 poses) lpips 0.00137 / psnr 0.092 dB.
  c05b HOLDS IN THE VIEWER: Spark capture vs photo, c05b - base_s0 lpips -0.0127 (-9.2 SD), psnr +0.69 dB; c05s1 - base_s1 lpips -0.0134
  (-9.8 SD), +0.59 dB. Spark itself costs every map about lpips +0.004 and -0.57 dB vs gsplat (36 dB Spark-vs-gsplat). Limits: the 24 photo
  poses are G1 frames (1-2 cm from training photos) - this is G1 seen through the viewer, not off-path quality; 1 capture per map.
  -> GV is adopted as a ruler; morning stills are Spark captures. c05b stays the user's pick (not promoted by rule).
  META for c22/c25/c28 not run: usage-saving mode ordered by the coordinator (limit 82 %+); to be done by the next orchestrator after reset.
- 2026-11-30 21:53:12 VERDICT c26 (ORCH v6, rule in c26/GATE.md, number check; reproduces the v2 'behind' values exactly): the 'behind' rise of the c05b
  family is REAL see-through, not fog removal. New-behind pixels classified by the base render: on-mesh (S) 93.8 % / 93.3 %, base floater
  (F, "fog removed") 5.0 % / 5.0 %, base hole 1.2 % / 1.7 % (seed 0 / seed 1 pairs); mean depth excess of S pixels 18-19 cm behind the mesh.
  Half as many pixels move the other way (churn). The earlier "maybe fog removal" reading from 3 pictures (c05s1 report) is withdrawn.
  -> rule: S >= 1/3 in both pairs -> c05c runs as gated. DECISION: c05c (fuse + 2 twins + score) released to queue.txt before c27.
2026-11-30 21:53:12 ORCH alive (v6): queue = v12 checks -> morning pick (Spark) -> c05c fuse/twins/score -> c27 twins/score
2026-11-30 21:56:23 ORCH alive (v6): v12 checks running; c05s1 page corrected with c26
- 2026-11-30 21:58:38 v12 checks, partial (ORCH v6, rules in v12/GATE.md): C1 (dev mv=0&lim=0 vs walk2) and C2 (dev default at rest vs walk2) =
  see pair files in v12/cap (identical captures expected = 100). C3 (lim=1 vs lim=0, on-path poses, masked): v01 40.6, v02 38.1, v03 44.7,
  v04 36.9, v05 28.4, v06 35.6 dB -> v05 is below the 35 dB line -> C3 NOT met as written. walk2_dev lim=1 is NOT linked on the morning page
  until an independent look at v05 (B vs D captures in v12/cap) says whether the 0.18 m near plane removes a real nearby object or only a
  smear; no threshold change after the fact. V1 (mv default, prCap 1.5) waits for C4 fps (running).
2026-11-30 22:08:45 ORCH alive (v6): v12 fps / morning pick render
- 2026-11-30 22:10:42 VERDICT v12 (ORCH v6, rules in v12/GATE.md, number check): V1 PASS - C1 and C2 identical captures (100 dB = same pixels, 12 poses),
  C4 fps on the headless iGPU 4.9 -> 13.6 mean (x2.8), 1 % low 1.5 -> 5.2 (2 reps each, 2560x1440 canvas). V2 (lim=1): C3 NOT met as written
  (on-path v05 28.4 dB < 35; side poses 27-35 dB) -> not linked for the user until an independent look at the B/D captures.
  DECISION: walk2.html itself is NOT switched tonight although the gate says V1 "becomes the default": mv=1 lowers quality while moving and
  its cost on the user's RTX 5080 (where fps may already be fine) is unmeasured -> walk2_dev.html (V1 on) is offered next to walk2.html in
  the morning report with one question; the blind live question keeps using walk2.html for both maps. (Deviation from the gate, conservative.)
2026-11-30 22:10:42 ORCH alive (v6): morning pick (Spark) rendering; then c05c fuse/twins, c27 twins run unattended
- 2026-11-30 22:13:11 morning pick (ORCH v6): rendered with Spark captures (21 still pairs, 41 captures; 2 fly videos gsplat, labelled) + blind
  live-viewer question (walk2/pick_ga|na). Independent Fable check: blinding holds on screen (c05b side 9 A / 10 B; controls #10 identical,
  #11 seed pair correct), numbers match c22/summary.json. Fixed now: "clear all" was still active after the reveal (could re-pick) -> blocked.
  Left for the next orchestrator (cosmetic, listed by the checker): post-reveal wording (오케스트레이터 / SD_GV / c05s1 -> plain words,
  duplicated heading), note that pair 06 is very dark like its photo, move the gv_*.spz file-name footer behind the reveal, hidden
  captions are in the HTML source (CSS-hidden), pick_ga/na file sizes equal their sources.
2026-11-30 22:13:11 ORCH alive (v6): c05c fuse/twins running unattended, then c27 twins
2026-11-30 22:14:24 ORCH v6 HANDOFF: (stopped by the usage limit; queue keeps running unattended) DONE tonight = plan ideas/fable_lead_plan_20261130.md (section 7 = current state, read it first); queue cut (c13/c12/c10/c21 held); gate T1 + frozen G2 noise (v2/base/g2_noise.json, lpips SD 0.00148); c19b FAIL (blind eye 6/12, branch closed); c05s1 report (own renders); c22 GV viewer ruler ADOPTED and c05b HOLDS in the Spark viewer (lpips -0.0127 / +0.69 dB, 9 SD; c05s1 -0.0134 / +0.59); c25 rolling shutter real (48 % kf > 1 px); c28 stage A FAIL (model over-corrects, no training); c26 'behind' = real see-through (94 %); viewer V1 PASS in walk2_dev.html (fps 4.9 -> 13.6 iGPU, stills identical; walk2.html NOT switched), V2 held (C3 v05 28.4 dB); morning pick rendered with Spark captures + blind live-viewer question, independently checked, reset-after-reveal fixed; morning report draft site/morning_20261201.html. Best map = base_s0; c05b = user's morning pick (not promoted by rule). RUNNING UNATTENDED (queue.txt): cmd_c05c_fuse -> c05cnl0 -> c05cnl1 -> cmd_score_c05c (writes c05cnl0/verdict_c05c.json via realism/r_jt1.py, gate c05cnl0/GATE.md + GATE_T1.md) -> c27t0 -> c27t1 -> cmd_score_c27 (c27t0/verdict_c27.json, gate c27t0/GATE.md); ends about 00:20. PENDING for the next orchestrator: (1) judge c05c and c27 by T1 from those verdict files, report pages + 3-line summaries + cycles.json, fresh Fable META each; (2) overdue META checks for c22, c25, c26, c28, v12; (3) independent look at v12/cap B vs D pose v05 before linking walk2_dev lim=1; (4) morning pick cosmetics listed in progress.md 22:13 (plain words after reveal, dark pair 06 note, footer file names); (5) append c05c/c27 results to site/morning_20261201.html section "밤사이 추가" and add its link to the report index; (6) when the queue is empty: write gates first for c24 (10k-step screen validation) then c02 (3DGS; walk2 zeroes the 3rd scale axis - viewer fix first); if c05c passes T1 -> full maps seed 0/1 with inputs/fused_moge_c + GV. Rules: Fable decides, Opus workers build; gates before runs; headers use date output; FFS = research only.
2026-12-01 00:13:42 ORCH alive (v7): resumed after usage pause; queue empty, GPU idle; reading c05c/c27 verdict files (both pass_by_numbers=false)
2026-12-01 00:19:57 ORCH alive (v7): c05c + c27 FAIL confirmed by fresh checker; META for c22/c25/c26/c28/v12 received; writing c24 gate to refill the queue
- 2026-12-01 00:20:48 DECISION (ORCH v7): c24 gate written (c24/GATE.md), 10 x 10k-step runs + cmd_score_c24 queued (twin, c05bnl, c27, c05c, c20; seeds 0/1). Screen rule + S1-S5 fixed before the runs.
- 2026-12-01 00:21:25 VERDICT c05c (ORCH v7, rule GATE_T1.md + c05cnl0/GATE.md, recomputed by a fresh Fable checker from the g2/v2/heldout json): FAIL on
  the primary. G2 open mean d_lpips -0.0005 (limit -0.0044; arms -0.0013 / +0.0003), floater guard WORSE (+0.0040 / +0.0041 = 3.6 SD,
  limit +0.0033), behind mean +0.0002 ok but arms disagree (-0.0004 / +0.0008). Fixed readings vs c05bnl: G2 gain -0.0151 -> -0.0005
  (about 3 % kept; the gate predicted 50-90 % = prediction missed), fill share 0.142 -> 0.072, init points twin 300,655 / c05bnl 665,293 /
  c05c 350,919, G1 lpips -0.0148 -> -0.0014. What can be said: the c05b gain comes from the fill that no other view confirms; the confirmed
  half duplicates surfaces FFS already had and adds almost nothing. NOT shown: that gain pixels and see-through pixels are the same or
  inseparable (the two-sided rule also drops surfaces that are legitimately occluded in the neighbour view; dropped behind-distance median
  0.25 m). Floater vs c05bnl (+0.0020, ~1.8 SD) not established. -> by the gate text the c05 branch STOPS until the user's pick on c05b.
- 2026-12-01 00:21:25 VERDICT c27 (ORCH v7, rule GATE_T1.md + c27t0/GATE.md, same checker): FAIL on the primary. G2 open mean d_lpips +0.0055 (arms +0.0061 /
  +0.0050, both worse), chunks 0 and 6 worse than 3 SD_chunk in both arms (look moot after the primary fail; G2 saves no renders), guards ok.
  G1 improves: psnr +0.91 dB, lpips -0.0033 - real (neither r_heldout nor r_v2 applies the exposure module, twins are scored as the viewer
  shows them) but local: +1.07 / +1.01 dB on the 135 G1 frames next to training photos, +0.31 / +0.24 dB on the 26 inside held chunks; side
  KID worse (0.363 vs 0.314-0.321, not a gate). Reading: better colour level near training photos, worse structure away from them (same
  pattern as c14). The module explains only 1.3-1.7 dB of chunk 1's 5.7 dB raw-vs-aligned gap. -> no full map; --exposure 0 closed as-is.
  Possible later cycle (new gate, low priority): keep the module but force zero-mean gain / bake the mean gain at export.
- 2026-12-01 00:21:25 META c05c/c27 (fresh Fable, read-only): run integrity confirmed (own-seed twins, same 30 G2 frames, args differ only in the one
  change, rc 0, 30000 steps, step-0 loss identical, gates 20:59-21:16 before runs 22:13/23:07). Applied: (1) c05c wording limited as above
  (HIGH: "same pixels / inseparable" was over-claimed in my draft), (2) missed prediction disclosed, (3) c27 G1 gain reported with the
  135/26 split, (4) plan-order slip disclosed: c23 (5-min no-training brightness test) was skipped and c27 (50 GPU-min) ran instead,
  (5) LOW: candidates ran on gsm_train.py of 20:32, twins on the ~14:00 version (3 new flags default off, step 0 identical; no code diff done).
- 2026-12-01 00:21:25 META c22/c25/c26/c28/v12 (overdue, one fresh Fable, read-only; gates all written before results, no threshold moved). Applied:
  c22: verdict stands; "9 SD" is the seed SD of one map - as a paired test over the 24 poses the gain is 3.3 SE (c05b) / 3.7 SE (c05s1) and
   LPIPS is better at 17/24 and 19/24 poses; user text must say "only at places right next to training photos".
  c25: 6.54 ms is recorded by the phone per frame (rolling_shutter_skew_ns, constant). Assumption = it spans the 1080 output rows; if it
   spans the sensor rows (x0.75) the share > 1 px is 33 % (13 % at x0.5). Gate (>= 10 %) holds unless the true scale < ~0.45.
  c28: CORRECTION - "37 % of the model" was wrong: the denominator ignored that the top/bottom patches are 0.75 H apart; fitted scale is
   about 0.5 (0.52-0.58), bootstrap 95 % range 0.16-0.90 with n = 12, and the test is confounded by fixed BA poses (they may have absorbed
   shear as roll). Supported: s = 1.0 over-corrects; s = 0.75 is NOT excluded. FAIL by the gate as written stands. Not disclosed before:
   frame selection = top-120 by shift (not chunk neighbourhoods), 12 of 40 pairs usable, U residual 0.09 px = noise floor.
   Re-open only as a CPU test (>= 40 pairs, re-fit relative rotation per variant, split-half s); plausible gain small (estimate).
  c26: verdict stands (>= 1/3). 93-94 % uses tol max(5 cm, 5 %); with the gate's literal 5 cm it is 74.6 % / 72.9 %. It is a depth measure
   (net rise 1.74 -> 1.96 % of pixels; half of the gross is churn); the earlier eye check found 0 clear defects.
   Rule slip: c05c (GPU) was released on this verdict before its META.
  v12: CORRECTION of the V2 reason - pose v05 (28.4 dB) is NOT a clipped nearby object: on all 12 poses the differing pixels are brighter
   and fit D = B + (1 - alpha) x background, i.e. the grey background shows through holes / thin smear; the mask (B > 8) misses
   semi-transparent pixels. C3 stays "not met as written". lim=1 may be offered as an OPTION (not default) with caveats: keep-out /
   corridor / pitch limits themselves untested (locked capture poses bypass them). "Stills identical" holds at pixel ratio 1 only (dev caps
   desktop ratio at 1.5, walk2 at 2); "x2.8 fps" mixes two changes on a DPR-2 headless iGPU - on a DPR-1 monitor the gain is unmeasured.
  Not sent to a second refuting agent (usage); every applied point only narrows a claim or replaces a number the checker recomputed.
2026-12-01 00:21:25 ORCH alive (v7): c05c/c27 verdicts + 6 META logged; c24 10k runs in queue; next = pages + morning report via worker
2026-12-01 00:27:07 ORCH alive (v7): pages done (cycle_c05c, cycle_c27, morning report, progress page, pick cosmetics); c24 10k runs training; next = gates for B08 dense init / B07 pose diagnosis
- 2026-12-01 00:27:48 DECISION (ORCH v7): next branches after c05c/c27 = c29 dense start (B08, gate c29k0/GATE.md, stage A 10k screen queued after c24; stage B 30k twins c29t0/1 prepared, NOT queued until the c24 + stage A outcome) and c30 pose-residual diagnosis (B07 step 0, no training; gate to be written before its script runs). c02 3DGS stays behind the viewer 3rd-axis fix.
2026-12-01 00:28:25 ORCH alive (v7): c29 + c30 gates committed; c24 run 2/10 training; worker to write the c30 script
2026-12-01 00:34:06 ORCH alive (v7): c30 script written by worker (r_c30_posediag.py, GPU-untested) and queued after c29 stage A. Note: gate text says 0.10 deg yaw ~1.5 px; real value with fx 643 is 1.12 px (thresholds unchanged). Interpretations by the worker: K1 score = median |dPSNR| < 0.05 dB; pixel shift = 5x5 grid at median depth.
- 2026-12-01 00:34:37 DECISION (ORCH v7): c02t (3DGS twins, T1; gate c02t0/GATE.md) queued after c30. The viewer 3rd-axis fix is needed only after a T1 pass, so it no longer blocks the test itself.
2026-12-01 00:34:58 ORCH alive (v7): plan section 8 written; queue filled to ~03:45 (c24 -> c29 stage A -> c30 -> c02t); waiting for c24 runs
- 2026-12-01 00:42:20 CRITIC (outside Fable, read-only, on goal / rulers / order / hygiene) -> DECISIONS (ORCH v7):
  accepted: (a) c29 dense start WITHDRAWN before running (c05c already showed duplicate points on FFS surfaces add nothing; cap mixed
  variable; own prediction below the line). (b) c30 gate AMENDED before its first run: fit on half the pixel tiles / score on the other
  half, decision on G1 only, G2 = ruler reading, null floor from a control; c30 moved to the end of the queue (GPU-untested script).
  (c) c02t gate AMENDED before running: a tie on gsplat G2 does not close the 3DGS rung without a viewer (GV) check. (d) control twin0r
  queued (same seed / args as twin0 on the current gsm_train.py: code drift + same-seed nondeterminism, never measured). (e) viewer-track
  zero-GPU items next: where the Spark-vs-gsplat loss (+0.004 lpips / -0.57 dB, every map) comes from = c31 (gate first), background colour.
  noted, not changed: c24 gate stays as written although the critic expects a structural "dropped" (S4 floater at 10k: cap may not be
  reached; S2 needs both c27 arms > 0 at about noise size; only one clear gain in the set) - no edit while its runs are going.
  ruler limits to tell the user: G2 is a forward-gap test (chunks sit 17-20 cm ahead/behind training frames), about 90 % of the c05b gain
  comes from two chunks, off-path improvements have no promotion route except the user's eye; on-path gains (c14, c27: +0.7..1.1 dB next to
  training photos) were closed by this ruler -> the user is asked whether they stay on the recorded path or wander sideways.
  hygiene slips logged: META points applied without a second refuting agent (usage); c05c released before the c26 META; c23 skipped;
  both stop rules ("4 without promotion -> viewer track", "2 GPU-h per branch") broken yesterday; predictions poorly calibrated
  (c05c predicted 50-90 % kept, got 3 %).
2026-12-01 00:42:20 ORCH alive (v7): queue = c24 runs (3/10) -> twin0r control -> c02t -> c30; worker next: c30 script amendment + c31 viewer-gap script
2026-12-01 00:49:58 ORCH alive (v7): c30 script amended to the gate amendment, c31 script written (both GPU-untested), cmd_c31 queued right after cmd_score_c24; morning page: new first question (on-path vs wandering) + ruler limits / broken rules block
2026-12-01 01:00:27 ORCH alive (v7): c24 10k runs in progress (5/10 expected ~01:05); waiting
2026-12-01 01:14:23 ORCH alive (v7): c24 10k runs in progress (6/10); waiting
2026-12-01 01:28:21 ORCH alive (v7): c24 10k runs in progress (7/10); waiting
2026-12-01 01:42:20 ORCH alive (v7): c24 10k runs in progress (8/10); waiting
2026-12-01 01:56:07 ORCH alive (v7): c24 10k runs in progress (9/10); waiting
2026-12-01 02:09:59 ORCH alive (v7): c24 scored; c31 running
- 2026-12-01 02:11:04 VERDICT c24 (ORCH v7, rule c24/GATE.md as written, clear -> number check): screen NOT ADOPTED (S4 failed; "all must hold").
  S1 true: c05bnl 10k -0.0160 / -0.0171, mean -0.0165 (30k -0.0151) -> advances. S2 true: c27 +0.0045 / +0.0019 (30k +0.0055), no advance.
  S3 true: c05c -0.0009 (arms +0.0017 / -0.0036), c20 -0.0005 (arms +0.0025 / -0.0036), no advance. S5 true: SD10 0.00166 (5 df; 30k 0.00148).
  S4 FALSE: c20's floater defect (30k +0.021) is invisible at 10k (+0.0057 / -0.0003): the 4M cap is never reached in 10k steps
  (capped_at_step null) - the mixed variable named in the gate. Spearman of the 4 mean effects 0.8. Wall time 10 min per run (30k: 25).
  Reading (no rule change): on G2 lpips the 10k runs classified 4/4 like 30k and kept the effect size, but guard-type / cap-type defects
  do not show. DECISION: no candidate is rejected or advanced by a 10k run; every verdict stays at 30k T1. 10k numbers may only be used to
  ORDER the queue. A re-validation would need a new gate (primary-only screen, with >= 1 small-gain case) - not opened now.
- 2026-12-01 02:11:04 VERDICT c31 (ORCH v7, rule c31/GATE.md, clear -> number check; controls pass: decoder bound check, K 100 dB, A and C reproduce the
  stored c22 numbers exactly): the viewer loss is in the RENDERER, not the file. base_s0, 24 GV poses, vs photo: A gsplat trained 26.884 dB
  / lpips 0.15396; B gsplat on the decoded viewer file 26.871 / 0.15457 (quantisation loss 0.013 dB, +0.0006); C Spark capture 26.311 /
  0.15797 (renderer loss 0.56 dB, +0.0034). Image to image: A-B 48.9 dB, B-C 36.9 dB. No single group matters (largest: scales +0.005 dB).
  -> open_renderer_cycle. DECISION: before a blind Spark-settings sweep, c33 asks the cheaper question first: is the loss the 2DGS
  (ray-plane surfel) vs flat-3DGS (what Spark draws) projection mismatch? (gate c33/GATE.md, written before its script).
2026-12-01 02:15:44 ORCH alive (v7): c24/c31 pages + summaries done; c33 script written (GPU-untested), queued after twin0r; twin0r training
- 2026-12-01 02:19:55 META c24/c31 (fresh Fable, read-only; both verdicts recomputed from raw json and reproduced; gates committed before runs, none edited).
  Applied: c24 - "classified 4/4 like 30k" was over-read: it is ONE clear gain reproduced (c05bnl, ~10 SD) plus three "did not advance"
  that noise alone would also give (c05c / c20 arm signs are identical because they share the twins; c27 arm 2 is 1.1 SD10). S4 was
  structurally untestable (30k c20 reached 4M at step 6700, the 10k refine stops at 5000) = a gate design error of mine, not evidence
  about 10k. Unnamed implicit differences at 10k: pruning stops at 5000 (final 2.52M vs 1.89M points), 1 opacity reset instead of 4,
  normal loss active 30 % vs 77 % of the run. Verdict (not adopted) and decision (30k only) unchanged.
  c31 - trivial causes excluded by the checker on stored images (no sub-pixel shift, gamma slope 0.99-1.00, not blur, per-pose affine
  gain does not recover it, capture repeatable); the error is LOCALISED (top 1 % of pixels = 43-63 % of squared error; pose h19: Spark
  draws content where gsplat is 0). "Same on every map" narrowed: split measured on base_s0 only (total gap 0.54-0.57 dB base seeds,
  0.62-0.63 c05b family). c33 PREMISE WRONG: the viewer runs Spark's 2DGS mode (walk2.html enable2DGS: true), not flat 3DGS -> c33 is
  demoted to a reading (note appended to c33/GATE.md before its run) and c35 (Spark x gsplat matrix incl. gs=3d and near/far arms,
  gate c35/GATE.md) is the deciding step. Page boxes that called my own number check "independent" are relabelled.
2026-12-01 02:19:55 ORCH alive (v7): META c24/c31 applied; c33 demoted to a reading, c35 gate written; twin0r training
2026-12-01 02:27:05 ORCH alive (v7): c35 script written (untested: captures + GPU scoring), queued after cmd_score_twin0r; page corrections for c24/c31 done
2026-12-01 02:36:07 ORCH alive (v7): twin0r done?; c33/score/c35 next
- 2026-12-01 02:38:48 VERDICT twin0r control (ORCH v7, rule twin0r/GATE.md as written): LINE EXCEEDED by a hair - twin0r vs twin0 (same seed, same args)
  G2 open d_lpips +0.00453 (line 0.00444); chunks 1 / 4 +0.0128 / +0.0142; psnr_al +0.008 dB; G3 terms all inside 3 SD.
  Cause looked up as the rule demands: NOT code drift - git diff 98a65bc5..HEAD of gsm_train.py is a no-op with the new flags off
  (img-masks / grow-grad2d paths only), step-0 loss identical, losses differ from step 500 on = GPU run-to-run nondeterminism.
  So "same seed" does not reproduce a run: a same-seed re-run differs as much as another seed (2.2 x the frozen SD of a difference).
  The 4 baseline runs (twin s0, s1, s2, twin0r) G2 lpips 0.2149 / 0.2163 / 0.2163 / 0.2194: SD 0.0019 (frozen pooled SD 0.00148, 6 df).
  My line in the twin0r gate was mis-scaled (a difference of two runs has sqrt(2) x SD; 3 x that = 0.0063) - disclosed, not re-judged.
  Consequences: (1) c05c and c27 re-read against the pooled 4-run baseline: c05c -0.0016, c27 +0.0044, c05bnl -0.0162 -> both FAIL verdicts
  stand (no gain), but c27 "clearly worse" is softened to "not better; worse by about the run-to-run noise" (2.3 SD of one run).
  (2) seed pairing in T1 carries no information; the mean rule is unaffected. (3) forward-only, written into c02t0/GATE.md BEFORE c02t
  starts: c02 must pass T1 as written AND the pooled-baseline reading (mean of arms - mean of the 4 baseline runs < -0.0047 =
  3 x updated pooled SD 0.00179 x sqrt(1/2 + 1/4)). The frozen noise file is not edited.
- 2026-12-01 02:38:48 READING c33 (demoted before its run, opens nothing): gsplat flat-3DGS of the viewer file does NOT reproduce the Spark capture
  (D-vs-C 33.6 dB classic, 35.6 antialiased, 37.8 with eps2d 0; B-vs-C is 36.9). Useful side fact: the default 0.3 px dilation costs the
  flat render a lot (lpips 0.170 -> 0.159 without it). c35 (Spark x gsplat matrix) is running.
2026-12-01 02:38:49 ORCH alive (v7): twin0r verdict logged (run-to-run noise, not code drift); c35 captures running; c02t next
2026-12-01 02:48:00 ORCH alive (v7): c35 captures running
- 2026-12-01 02:57:07 VERDICT c35 (ORCH v7, rule c35/GATE.md; controls pass: S0 re-capture identical to the stored one, B = c31 B): no Spark setting
  recovers the loss (S1 flat-3DGS mode -0.15 dB / +0.019 lpips = worse; S2 near/far: captures byte-identical to S0; S3 max std-dev 4:
  -0.003 dB), no gsplat arm reproduces Spark at 42 dB (best 36.9) -> rule (3): independent Fable look at the stored images. Its findings:
  76 % of the gap is plain deviation from the renderer the map was fitted to; top 1 % of differing pixels = 45 % of the gap; luminance not
  colour (88 %); Spark darker on bright detail (-19/255 there), same in Spark 2D and 3D modes, absent in both gsplat rasterizers
  (table-sheen crop h16: Spark 0.465 / 0.466, gsplat 0.510 / 0.509, photo 0.708) -> colour path. Ranked: (1) per-splat colour clamped /
  8-bit before blending (supported, not proven), (2) no screen-space low-pass in Spark's 2DGS path (supported; Spark slightly sharper).
  Refuted: SH degree, max std-dev, dither. Caveat: S2's projection patch was not read back from the page (only byte-identical output).
  Checker's judgement: barely visible (0.0034 lpips = 1.8 run-to-run SD) - one cheap test, no refit cycle. -> c36 gate written.
- 2026-12-01 02:57:07 META twin0r/c33/c35 (same fresh Fable): gates all before runs (twin0r 00:42 < 02:10; c02t addendum 02:38:49 < c02t0 start 02:47:58;
  c33 demoted 02:19:55 < run 02:36; c35 gate < script < run). Applied: (a) "not code drift" reworded: NO CODE DIFFERENCE FOUND, but one
  re-run cannot separate drift from noise (twin0 started 13:58, before the 14:04 commit, so its exact code state is unpinned; libraries
  not checked; log interval 500) -> a second same-seed run twin0r2 is queued to separate them. (b) the frozen SD is not shown to be too
  small (0.00148 at 6 df vs 0.0019 at 3 df is within estimation error). (c) I did not follow my own twin0r rule literally (it said
  "mark c05c / c27 UNCERTAIN"; I re-read them against the pooled baseline) - recorded: until twin0r2 is in, c05c and c27 carry the label
  "FAIL, baseline under check"; against twin0r alone c05c would be -0.0043 (line -0.0044; still a fail, borderline).
2026-12-01 02:57:07 ORCH alive (v7): c35 verdict + META logged; c36 gate; twin0r2 queued after c02t1; c02t0 training
2026-12-01 03:13:00 ORCH alive (v7): c36 script written (option name probed at run time; untested), queued before c30; cycle_c35 page + summaries + morning page updated; c02t training
2026-12-01 03:24:19 ORCH alive (v7): c02t1 / twin0r2 training; waiting
2026-12-01 03:38:06 ORCH alive (v7): twin0r2 training; waiting
- 2026-12-01 03:47:33 READING twin0r2 (rule twin0r2/GATE.md): G2 open lpips 0.21441 = inside the accepted range (it is the LOWEST of the five) -> run-to-run
  noise accepted, no drift: early runs {0.2149, 0.2163}, current-code runs {0.2163, 0.2194, 0.2144}. Baseline for the pooled reading = mean
  of the 5 runs 0.21626, SD 0.00195 (4 df); updated pooled SD 0.00183. The label "baseline under check" is removed from c05c / c27:
  vs the 5-run mean c05c is -0.0012, c27 +0.0049, c05bnl -0.0157. Same-seed runs differ by up to 0.005 (twin0 0.2149 / 0.2194 / 0.2144).
- 2026-12-01 03:47:33 VERDICT c02 (ORCH v7, rule c02t0/GATE.md incl. the amendment + addendum written before the runs): FAIL, rung closed. 3DGS instead of
  2DGS: G2 open d_lpips +0.0066 / +0.0056 vs own twins (mean +0.0061), +0.0054 vs the 5-run baseline (line for "clear loss" +0.0047) ->
  clear loss, so the tie rule does not apply; floater guard +0.032 (29 SD), hole +0.0014, behind +0.0081 all WORSE; chunk 6 +0.022 /
  +0.031. G1 again better on the path (psnr +0.49 / +0.47 dB, lpips -0.003 / -0.001), G2 psnr_al +0.06 / +0.18. 2.2M points, cap at step
  5200, 15 min per run. Reading: third cycle with "on-path better, held-out worse" (c14, c27, c02). c03 MCMC (3DGS only) is closed with it.
- 2026-12-01 03:47:33 DECISION (ORCH v7): next twins = c12t (DropGaussian 0.1, regulariser against exactly that over-fit pattern; gate c12t0/GATE.md) and
  c40 (--depth-w 0.3; gate c40t0/GATE.md), both T1 + pooled 5-run baseline condition, queued after c36 / c30.
2026-12-01 03:47:33 ORCH alive (v7): c02 FAIL + twin0r2 logged; c12t / c40 gates + queue; c36 running
- 2026-12-01 03:55:59 VERDICT c36 (ORCH v7, rule c36/GATE.md; controls pass: S0 = stored capture, B = c31 B, precomputed-colour path = B at 100 dB; option
  read back from the page: accumExtSplats exists in Spark 2.4.0, default false, set true via the existing opt= parameter of the page):
  NEAR MISS, by the gate as written NOT a viewer candidate. S4 (accumExtSplats: true) vs S0: PSNR +0.2782 dB (line +0.28 - missed by
  0.002 dB), lpips -0.0035 (line -0.0017, met twice over; S4 lpips 0.15445 = gsplat 0.15457). Rule (2) holds instead: gsplat with
  per-splat clamped 8-bit colour (Bc) reproduces the default Spark image at 40.4 dB (B: 36.9; line 40) -> MECHANISM CONFIRMED: the
  viewer clamps / quantises the view-dependent colour of each splat before blending; darkening on the top-1 % pixels -19.5 -> -11.4 /255
  with the option. Remaining 0.28 dB = other renderer differences (no low-pass in the Spark 2DGS path etc.). The line is NOT moved and
  nothing becomes a default. Because the option is free and the user decides what the viewer shows, c37 (gate c37/GATE.md) only checks
  whether it is safe to OFFER the link with these numbers (side views by an independent look, fps, replication reading on c05b).
- 2026-12-01 03:55:59 META c02/twin0r2 (fresh Fable, read-only; numbers recomputed and matching; rules before runs: twin0r2 gate 02:57 < run 03:17).
  Applied: (1) c02 was NOT a fair 3DGS test - the baseline anti-needle penalty acts on all 3 axes for 3DGS and pinned the Gaussians
  thick (max/min median 3.93, p99 4.98). "Rung closed" is withdrawn -> "3DGS as configured failed"; c03 MCMC not closed with it; a fair
  re-test c02b (penalty on the two largest axes) is gated now (c02bt0/GATE.md) - one run pair, then the rung closes or goes on.
  Floaters in c02 are real and visible in side renders (dark haze over the left cabinet, grey fog blobs on the floor).
  (2) The "on-path better, held-out worse" pattern was over-stated: in c27, c02 (and c14t) the held-out loss is CHUNK 6 (5 frames,
  one viewpoint: +0.02..+0.03 there; without it c27 / c02 are about +0.002 = noise), it holds on LPIPS only (c02 G2 PSNR improved),
  and c05b improved both. Honest claim: "three failed cycles lose on chunk 6". The c12t gate rests on the weaker claim - noted in
  its file before it starts; the run stays (cheap, clean flag). (3) The pooled-baseline condition never binds (T1 needs < 0.21115, pooled
  < 0.21166) - it is redundant, not an extra hurdle; kept only as a reading. (4) "no drift detected" (a drift < ~0.003 cannot be
  excluded) instead of "no drift". (5) The T1 chunk-6 look for c02 was not done (moot after the floater-guard fail; said so).
2026-12-01 03:55:59 ORCH alive (v7): c36 near miss + mechanism confirmed; META c02 applied; gates c37 (offer safety) + c02b (fair 3DGS); c30 running
2026-12-01 04:06:25 ORCH alive (v7): usage-saving mode (coordinator: limit 88 %+). Queue to ~07:00 unattended: c30 -> c12t0/1 -> score -> c40t0/1 -> score -> c02bt0/1 -> score -> c37. --aniso-axes flag added to gsm_train.py (default off, CPU-checked equal).
- 2026-12-01 04:15:46 VERDICT c30 (ORCH v7, rule c30/GATE.md amendment; controls K1 / K2 pass, null spread 0.005 dB; number check only, clear): B07 NOT opened -
  poses are not the limiter. G1 (decides, base_s0, 161 frames): median shift 0.125 px (line 0.5), held-out-tile PSNR gain +0.111 dB
  (line 0.20). G2 reading: shift 0.34 / 0.36 px, gain +0.07 / +0.08 dB, lpips -0.0006 -> no ruler note (line 0.3 dB). META not run (usage).
2026-12-01 04:15:46 ORCH v7 HANDOFF: (stopped by the usage limit at 93 %; the queue keeps running unattended to about 07:00) DONE this session = c05c FAIL, c27 FAIL (not better), overdue META c22/c25/c26/c28/v12 with 4 corrections (c28 "37 %" -> ~0.5; V2 cause = background colour; c22 9 SD -> 3.3 SE, 17/24 poses; c26 94 % -> 73-75 % by the literal gate), c24 10k screen NOT adopted (S4 = my gate design error; verdicts stay at 30k), c29 withdrawn before running, c31 viewer loss 0.56 dB = renderer not file, c33 demoted to a reading, c35 no Spark setting recovers it, c36 MECHANISM CONFIRMED (Spark clamps per-splat colour before blending; option accumExtSplats gives +0.278 dB / lpips -0.0035, missed my +0.28 line by 0.002 dB -> not a viewer candidate, line not moved), twin0r / twin0r2 controls (same-seed re-runs differ up to 0.005 lpips = run-to-run noise, no drift detected; 5-run baseline mean 0.21626, SD 0.00195), c02 3DGS FAIL as configured (arm was handicapped by the 3-axis anti-needle penalty -> fair re-test c02b gated), c30 pose diagnosis -> B07 not opened. Outside critic applied. Best map still base_s0; c05b = the user's pick candidate. Pages: site/cycle_c05c, c27, c24, c31, c35, c36, c02 .html; cycle_summaries.md; morning_20261201.html "밤사이 추가" (items to 12, new first question: on-path vs wandering); plan ideas/fable_lead_plan_20261130.md section 9 = current state, READ IT FIRST. HALF-DONE: c30 has only the verdict line above - no summary entry, no page, no cycles.json row, no META; c36 has no independent META (number check only); c02 chunk-6 look not done (moot). RUNNING UNATTENDED (queue.txt): c12t0 (started 04:10) -> c12t1 -> cmd_score_c12t (c12t0/verdict_c12.json) -> c40t0 -> c40t1 -> cmd_score_c40 (c40t0/verdict_c40.json) -> c02bt0 -> c02bt1 -> cmd_score_c02b (c02bt0/verdict_c02b.json; uses the new --aniso-axes 2 flag, GPU-untested) -> cmd_c37 (c37/offer.json + site/realism/c37/c37_v*.png; script untested end to end, about 30 min). PENDING for the next orchestrator: (1) judge c12, c40, c02b by T1 from the verdict files (gates c12t0 / c40t0 / c02bt0 GATE.md; pooled 5-run value is a reading only); c40 clearly worse -> gate the opposite arm --depth-w 0.03; (2) c37: C2 from offer.json + a fresh Fable look at the 6 side pairs (C1) -> if both hold add ONE option link walk2.html?opt={"accumExtSplats":true} to the morning page (PC only, phone untested; defaults unchanged); (3) write the c30 summary / page / cycles.json row; META for c30, c36, c12, c40, c02b, c37; (4) if a queue item failed (queue/*.failed): fix, move the .failed / .tries to queue/hist, re-run; (5) fold in the user's answers (pick c05b vs base; on-path vs wandering; fps on the real PC / phone); (6) next gates: ruler v3 (more held-out chunks - chunk 6 with 5 frames drives the G2 mean), rolling-shutter CPU re-test c28b, zero-mean exposure, phone file. Rules: Fable decides, Opus workers build; gates before runs, never moved; FFS = research only.
