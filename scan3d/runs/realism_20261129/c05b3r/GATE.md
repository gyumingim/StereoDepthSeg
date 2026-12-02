# c05b3r GATE (written 2026-12-02, BEFORE any c05b3r training/score result)

Experiment: c05b3 (FFS + MoGe-3 vitg fill, realism/r_fuse_moge_b.py, FUSE_MOGE_DIR=inputs/depth_moge3_vitg) with ONLY the FFS source swapped:
ffsonly_ba2/fused -> ffsonly_ba3/fused (gsmap/gsm_ffs_ba3.py: ALL FFS pairs (pairs2, pairs3, wide, relax) and every fuse judge re-run with the
FINAL BA2 poses ba_partners2; before, 332 of 494 keyframes' depth came from pairs built on the older ba_partners poses, wide partners
VIO-anchored on them). Swap done with the new env override FUSE_FFS_DIR (unset = old behaviour, unchanged code path).
Everything else identical: MoGe-3 vitg depth, fuse rules, FUSE_EXCLUDE=ruler_v3/hold_frames.txt (leak-free), training args.

## Training gate (copied unchanged from c05b3nl)
Rule = RULER_v3.md point 4 + Amendment 2 (gate T2), computed by realism/r_jt2.py with the SAME frozen ruler_v3/g2_noise.json
(sha256 fbc9ce4fcbd87ffafd90570f40ec09845ed0996f191f7f195f4347a38d87dfb2), baselines tw3_s0..s3, arms c05b3rnl_s0 / c05b3rnl_s1
(= c05b3nl0/1 override with ONLY --fused changed to inputs/fused_moge3brnl3).
PASS = verdict pass_by_numbers true (primary mean dLPIPS below limit with both arms below base, and no guard worse:
g2_psnr_al, g3 hole/floater/needle/behind, g1 lpips/psnr). c05b3nl itself failed guards g3_floater and g3_behind.

## Comparison against c05b3nl (reported, decided now)
Side by side with c05b3nl: D_new, per-arm dLPIPS (all 10 chunks), chunks better in both arms, g2_psnr_al, g1, g3 floater, g3 behind.
"c05b3r better than c05b3nl" only if its mean dLPIPS is lower by more than 1 x g2 SD (0.0027) AND no guard is worse than c05b3nl's by more
than its limit margin; otherwise "no clear difference" (n = 2 seeds per arm, one recording).
No promotion, no cycles.json edit; verdict reported as "판정 전 (사용자 아침 확인)".
