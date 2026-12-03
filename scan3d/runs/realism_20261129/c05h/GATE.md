# c05h GATE (written 2026-12-03 09:55 KST, BEFORE any c05h honesty / depth / fuse / training / score result)

Experiment: c05b3r (FFS ffsonly_ba3/fused + AI fill, realism/r_fuse_moge_b.py with FUSE_FFS_DIR=ffsonly_ba3/fused) with ONLY the AI fill
depth swapped: MoGe-3 vitg (inputs/depth_moge3_vitg) -> HYBRID depth = MoGe-3 vitg SHAPE (high frequencies) with low-frequency PLACEMENT
taken from a target = FFS (ffsonly_ba3/fused, F == 1, finite, Z > 0.05) where present, else conditioned MapAnything (c05m2 depth,
facebook/map-anything rev a1d87e90, CC-BY-NC 4.0, research use only / 연구용(비상업)), FFS weighted 4 : MapAnything 1.
New script realism/r_hybrid_depth.py (CPU), new output dirs only (never overwrite):
  variant A: per-view weighted robust affine fit Z_target ~ a * Z_moge + b (r_fuse_moge_b.robust_fit protocol: relative residuals,
             80 % trim, 6 Huber IRLS steps, weights w_src * w_huber / Z^2).  Z_A = a Z_moge + b.
  variant B: A, then a smooth multiplicative correction in log depth: r = log Z_target - log Z_A, fitted with a bilinear 8 x 6 control
             grid over the image (separable bilinear basis), weighted (4:1) Huber IRLS on target px (stride-4 subsample, 10 % trim),
             first-difference smoothness + small ridge towards 0 (= towards A where there is no target).  Z_B = Z_A * exp(field).
             The field has 48 degrees of freedom, so MoGe's high frequencies (edges, detail) stay; only low frequencies move.
  The fuse then does exactly what it does to any fill depth (robust_fit to the view's FFS, edge rule, cross-view free-space cleaning);
  FFS px stay exactly FFS (F = 1) in the fused output as before.
Leak-free: hybrid for the twins uses inputs/depth_mapany_condnl (held-out kfs were never MapAnything inputs; their MapAnything depth is
NaN, so for those 147 kfs the target is their own FFS only = the same information c05b3rnl's fit used), and the fuse uses
FUSE_EXCLUDE=ruler_v3/hold_frames.txt exactly as c05b3rnl / c05m2nl.  Full map: inputs/depth_mapany_cond, no FUSE_EXCLUDE.

## Step 3 honesty test (rule fixed now, before running; realism/r_c05h_honesty.py -> c05h/honesty.json)
Same protocol as r_c05m2_honesty.py: SAME 20 target keyframes (>= 30000 FFS px, evenly spaced), SAME hide masks (rand20 rng 7777+kf;
blk64 4 cells of 64x64 with >= 1500 FFS px rng 8888+kf; blk64w = blk64 + hidden surface removed from all other window views' FFS,
9x9 dilated).  Hidden FFS px are removed from the target's own FFS AND from the MapAnything input: conditioned MapAnything is re-run
per mode with the masked FFS (window 32, as c05m2's test; no saved masked outputs exist).  Error = |Zpred - Z| / Z on hidden px only,
same scored px set for all methods (hidden px where MoGe and MapAnything are valid).
Methods: vitg_fit (MoGe-3 + robust_fit on visible FFS = c05b3r), ma_cond_fit (anchored MapAnything + robust_fit on visible FFS = c05m2),
hyb_A_fit, hyb_B_fit (hybrid built from visible FFS + masked-run MapAnything, then robust_fit on visible FFS = what the fuse does).
Diagnostics only (not eligible): nn_ffs (nearest visible FFS copy), hyb_B16_fit (16 x 9 grid).
Edge metrics (reported, not part of the pass rule): (1) error on hidden px within a depth-discontinuity band (true FFS 7x7 max/min > 1.10);
(2) shape kept = per-view median of |grad log Z_method| / |grad log Z_moge| (Sobel) on MoGe's top-5 % gradient px (1.0 = MoGe's
sharpness kept, < 1 = blunter), plus the correlation of the two gradient fields there.
PASS rule: a variant (A or B) passes if its pooled p90 <= 0.6 x vitg_fit's pooled p90 in ALL three modes AND its median-of-view-medians
<= vitg_fit's in all three.  Choose the passing variant with the lower p90 (mean over the three modes); B if tied (within 0.001).
If none passes: stop, no c05h depth/fuse/training.

## Training gate (copied unchanged from c05b3r / c05m2)
Rule = RULER_v3.md point 4 + Amendment 2 (gate T2), computed by realism/r_jt2.py with the SAME frozen ruler_v3/g2_noise.json
(sha256 fbc9ce4fcbd87ffafd90570f40ec09845ed0996f191f7f195f4347a38d87dfb2), baselines tw3_s0..s3, arms c05hnl_s0 / c05hnl_s1
(= c05b3rnl0/1 override with ONLY --fused changed to the c05h leak-free fill).
PASS = verdict pass_by_numbers true (primary mean dLPIPS below limit with both arms below base, and no guard worse:
g2_psnr_al, g3 hole/floater/needle/behind, g1 lpips/psnr). c05b3rnl failed guards g3_floater and g3_behind; c05m2nl failed primary + floater.

## Comparison against c05b3rnl (reported, decided now; c05m2nl shown alongside)
Side by side with c05b3rnl (and c05m2nl): D_new, per-arm dLPIPS (all 10 chunks), chunks better in both arms, g2_psnr_al, g1, g3 floater,
g3 behind.  "c05h better than c05b3r" only if its mean dLPIPS is lower by more than 1 x g2 SD (0.0027) AND no guard is worse than
c05b3rnl's by more than its limit margin; otherwise "no clear difference" (n = 2 seeds per arm, one recording).
No promotion, no cycles.json edit; verdict reported as "판정 전 (사용자 아침 확인)".
