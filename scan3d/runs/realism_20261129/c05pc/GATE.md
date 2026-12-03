# c05pc GATE (written 2026-12-03 KST, BEFORE any c05pc depth/fuse/training/score result) — EXPLORATORY (탐색용)

Status: EXPLORATORY. c05p (c05p/GATE.md, c05p/honesty.json) stopped method C at its honesty gate: C passed flying pixels (0.30 vs MoGe-3 0.42)
and BA2-points-in-FFS-empty (median/p90 0.021/0.104 vs 0.026/0.149) but FAILED block-hide p90 (0.043-0.051 vs <= 0.04). The user asked to
train C anyway ("학습 해봐", OK 2026-12-03). The c05p gate is NOT moved and stays failed; every c05pc result is labelled 탐색용.
Promotion would need BOTH the training gate below AND a user eye check of the viewer file; no cycles.json edit by this worker.

Experiment: c05b3r (FFS ffsonly_ba3/fused + AI fill, realism/r_fuse_moge_b.py with FUSE_FFS_DIR=ffsonly_ba3/fused) with ONLY the AI fill
depth swapped: MoGe-3 vitg (inputs/depth_moge3_vitg) -> method C = PromptDA-L (DepthAnything/PromptDA git 9161547, weights
depth-anything/prompt-depth-anything-vitl, Apache-2.0) with prompt = conditioned MapAnything depth (CC-BY-NC 4.0, 연구용(비상업)), exactly the
c05p C run (realism/r_c05p_honesty.py Models.run "C": prompt NaN nearest-filled, INTER_AREA to 518x294; RGB INTER_AREA to 952x532;
output bilinear back to 960x540; raw PromptDA output saved, the fuse does the per-view robust fit as for every fill).
Depth dirs (new, realism/r_c05pc_promptda.py):
  inputs/depth_pda_cond   = prompt inputs/depth_mapany_cond   (all frames, full map)
  inputs/depth_pda_condnl = prompt inputs/depth_mapany_condnl (leak-free: held-out frames were never MapAnything inputs and have no
                            MapAnything depth -> they get no C depth (all NaN) either).
  (c05p/full_C was built from the FULL inputs/depth_mapany_cond -> NOT used for the twins; it is only compared with depth_pda_cond.)
Fills: inputs/fused_pdanl (leak-free, FUSE_EXCLUDE=ruler_v3/hold_frames.txt, --no-measure) and inputs/fused_pda (full map).
Everything else identical to c05b3r: fuse rules, FUSE_EXCLUDE, training args, seeds.
Pre-fuse sanity (decided now): 3 frames, C vs FFS on FFS-valid px: median |rel err| raw should be ~1 % (stop if > 5 %), no NaN/inf
where the prompt had any finite value.

## Training gate (copied unchanged from c05b3r)
Rule = RULER_v3.md point 4 + Amendment 2 (gate T2), computed by realism/r_jt2.py with the SAME frozen ruler_v3/g2_noise.json
(sha256 fbc9ce4fcbd87ffafd90570f40ec09845ed0996f191f7f195f4347a38d87dfb2), baselines tw3_s0..s3, arms c05pcnl_s0 / c05pcnl_s1
(= c05b3rnl0/1 override with ONLY --fused changed to inputs/fused_pdanl).
PASS = verdict pass_by_numbers true (primary mean dLPIPS below limit with both arms below base, and no guard worse:
g2_psnr_al, g3 hole/floater/needle/behind, g1 lpips/psnr). c05b3nl itself failed guards g3_floater and g3_behind.

## Comparison against c05b3rnl (reported, decided now; c05m2nl shown alongside)
Side by side with c05b3rnl: D_new, per-arm dLPIPS (all 10 chunks), chunks better in both arms, g2_psnr_al, g1, g3 floater, g3 behind.
"c05pc better than c05b3r" only if its mean dLPIPS is lower by more than 1 x g2 SD (0.0027) AND no guard is worse than c05b3rnl's by more
than its limit margin; otherwise "no clear difference" (n = 2 seeds per arm, one recording).
No promotion, no cycles.json edit; verdict reported as "판정 전 (탐색용, 사용자 눈 확인 필요)".
