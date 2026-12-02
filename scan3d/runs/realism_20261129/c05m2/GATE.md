# c05m2 GATE (written 2026-12-02 21:21 KST, AFTER the step-2 honesty test, BEFORE any c05m2 depth/fuse/training/score result)

Experiment: c05b3r (FFS ffsonly_ba3/fused + AI fill, realism/r_fuse_moge_b.py with FUSE_FFS_DIR=ffsonly_ba3/fused) with ONLY the AI fill
depth swapped: MoGe-3 vitg (inputs/depth_moge3_vitg) -> MapAnything CONDITIONED on our measured data (facebook/map-anything rev a1d87e90,
CC-BY-NC 4.0, research use only / 연구용(비상업)): inputs per view = keyframe image + Kr intrinsics + BA2 poses (ba_partners2 dump_ba,
cam->world OpenCV, relative to the window's first view) + FFS depth of ffsonly_ba3/fused where F == 1 (finite, Z > 0.05; else 0) +
metric flag; realism/r_mapany.py win 32 stride 16 (same as c05m), new env MAPANY_FFS_DIR=ffsonly_ba3/fused (unset = old c05m behaviour).
Outputs: inputs/depth_mapany_cond (all frames, full map) and inputs/depth_mapany_condnl (--exclude ruler_v3/hold_frames.txt: held-out
frames are never MapAnything inputs and get no depth).  Fills: inputs/fused_mapany2nl (leak-free) and inputs/fused_mapany2 (full map).
Everything else identical to c05b3r: fuse rules, FUSE_EXCLUDE=ruler_v3/hold_frames.txt (leak-free), training args, seeds.
Note: c05m (2026-12-01) already fed MapAnything images + Kr + BA poses + FFS depth (on the older ffsonly_ba2 FFS); c05m2 = the same
conditioning on the new ffsonly_ba3 FFS, compared against c05b3r (same FFS).

## Step 2 (honesty test, done before this file; c05m2/honesty.json)
Rule fixed in r_c05m2_honesty.py before it ran: ma_cond_fit median-of-view-medians <= 0.8 x vitg_fit in rand20, blk64 and blk64w AND
pooled p90 not larger -> PASS = true (ratios 0.54 / 0.58 / 0.60).  Caveat recorded: on 64-px blocks a plain nearest-visible-FFS copy is
about as good in the median (0.0072 vs 0.0067), MapAnything only wins in the tail (p90 0.032 vs 0.046).

## Training gate (copied unchanged from c05b3r)
Rule = RULER_v3.md point 4 + Amendment 2 (gate T2), computed by realism/r_jt2.py with the SAME frozen ruler_v3/g2_noise.json
(sha256 fbc9ce4fcbd87ffafd90570f40ec09845ed0996f191f7f195f4347a38d87dfb2), baselines tw3_s0..s3, arms c05m2nl_s0 / c05m2nl_s1
(= c05b3rnl0/1 override with ONLY --fused changed to inputs/fused_mapany2nl).
PASS = verdict pass_by_numbers true (primary mean dLPIPS below limit with both arms below base, and no guard worse:
g2_psnr_al, g3 hole/floater/needle/behind, g1 lpips/psnr). c05b3nl itself failed guards g3_floater and g3_behind.

## Comparison against c05b3rnl (reported, decided now)
Side by side with c05b3rnl: D_new, per-arm dLPIPS (all 10 chunks), chunks better in both arms, g2_psnr_al, g1, g3 floater, g3 behind.
"c05m2 better than c05b3r" only if its mean dLPIPS is lower by more than 1 x g2 SD (0.0027) AND no guard is worse than c05b3rnl's by more
than its limit margin; otherwise "no clear difference" (n = 2 seeds per arm, one recording).
No promotion, no cycles.json edit; verdict reported as "판정 전 (사용자 아침 확인)".
