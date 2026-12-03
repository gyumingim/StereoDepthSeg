# c05pl GATE (written 2026-12-03 15:05 KST, BEFORE any c05pl SAM / plane / depth-check / fuse / training / score result) — A안 "여러 장 평면 채우기"

User approved 2026-12-03. Worker: Opus. No promotion, no cycles.json edit; verdict reported as "판정 전 (사용자 확인)".

## Experiment
Start from c05b3r exactly (FFS ffsonly_ba3/fused + MoGe-3 vitg fill, realism/r_fuse_moge_b.py, outputs inputs/fused_moge3brnl3 (leak-free) and
inputs/fused_moge3br_vitg (full map)). Arm P1 (the ONLY arm trained): inside SAM 3.1 planar masks (floor / wall / ceiling / door, score >= 0.5,
eroded 3 px), pixels that c05b3r filled with MoGe (F == 2) get their depth REPLACED by the depth of a globally fitted plane (ray ∩ plane).
FFS pixels (F == 1) unchanged, empty pixels (F == 0) stay empty, F flags unchanged (replaced px stay F == 2, trained with --fill-w as before).
Lesson from c05m2 / c05pc: more / different fill made floaters, so P1 adds NO new fill pixel.
A replaced plane value is REVERTED to the c05b3r MoGe value when it fails the same cross-view free-space rule r_fuse_moge_b uses
(neighbours -12/-6/+6/+12, tester = neighbour FFS px, drop if z_proj < Z_ffs_nb - max(3 cm, 3 %); FUSE_EXCLUDE frames never testers) or when
it has no testable neighbour. (Decided now.)
New code: realism/r_c05pl_sam.py (SAM masks), realism/r_c05pl_planes.py (lift, fit, assign, depth check, P1 fuse). r_fuse_moge_b.py unchanged.

Planes (fit in world coords of ba_partners2 dump_ba cams.npz, T cam->world, Kr pinhole, same backprojection as r_fuse_moge_b):
points = FFS F == 1 px inside the 5-px-eroded planar masks of all keyframes (subsampled) + BA2 sparse points (w5/sparse, BA2 tracks) on mask px.
Floor: RANSAC dominant plane on floor points (2nd floor plane only if >= 20 % of floor points and >= 3 keyframes); ceiling: same, normal
within 10 deg of the floor normal; walls (+door): sequential RANSAC, normal within 10 deg of perpendicular to the floor normal, Manhattan-snap
to the dominant wall direction when within 5 deg, inlier tol 3 cm, keep plane only with >= 3 keyframes and >= 1500 voxel points.
Assignment per pixel: plane of the mask's class whose hit lies within the plane's inlier extent (+0.3 m) with 0.1 < depth <= 6 m; planes
supported by the mask's own points (>= 30 points within 5 cm) preferred, nearest hit among them; unsupported pixels take the nearest hit only if
it is not behind in-mask FFS depth in a 31x31 neighbourhood by more than max(5 cm, 5 %); otherwise skipped.
Leak-free planes (for c05plnl twins): refit with NO data (FFS, BA sparse, SAM) from ruler_v3/hold_frames.txt keyframes.

## Pre-training depth check (pass rule set now; stop before training if it fails)
Hold-out by 3D blocks: 20 % of 0.5 m world voxels (rng seed 0) are HIDDEN; planes are refit (same algorithm, leak-free data) without any FFS or
BA point inside hidden voxels. Scored points (inside planar masks, plane assigned):
 (a) BA2 sparse px (w5/sparse) inside hidden voxels that are FFS-EMPTY in that keyframe (inside the 7x7-eroded undistortion mask);
 (b) FFS px (F == 1) inside hidden voxels (= the hidden 20 %, block hidden in every view at once).
Reference = the c05b3r MoGe fill on the same points: MoGe-3 vitg aligned by r_fuse_moge_b.robust_fit per view on that view's FFS px OUTSIDE
hidden voxels (for (a) and (b) alike). Error = |depth - truth| / truth (truth = BA depth for (a), FFS depth for (b)).
PASS = for BOTH (a) and (b): plane median <= MoGe median AND plane p90 <= MoGe p90 (same points). Reported also: subset of (a) on px c05b3r
actually filled (F == 2), counts, and planarity = per mask instance RMS distance (cm) of the c05b3r fill 3D points to their own best-fit plane
vs the same for the plane fill (median over instances), plus RMS of c05b3r fill points to the assigned global plane.
If FAIL: no fuse for training, no training; report.

## Training gate (copied unchanged from c05b3r)
Rule = RULER_v3.md point 4 + Amendment 2 (gate T2), computed by realism/r_jt2.py with the SAME frozen ruler_v3/g2_noise.json
(sha256 fbc9ce4fcbd87ffafd90570f40ec09845ed0996f191f7f195f4347a38d87dfb2), baselines tw3_s0..s3, arms c05plnl_s0 / c05plnl_s1
(= c05b3rnl0/1 override with ONLY --fused changed to inputs/fused_plnl).
PASS = verdict pass_by_numbers true (primary mean dLPIPS below limit with both arms below base, and no guard worse:
g2_psnr_al, g3 hole/floater/needle/behind, g1 lpips/psnr). c05b3nl itself failed guards g3_floater and g3_behind.

## Comparison against c05b3rnl (reported, decided now)
Side by side with c05b3rnl: D_new, per-arm dLPIPS (all 10 chunks), chunks better in both arms, g2_psnr_al, g1, g3 floater, g3 behind, fill share.
"c05pl better than c05b3r" only if its mean dLPIPS is lower by more than 1 x g2 SD (0.0027) AND no guard is worse than c05b3rnl's by more
than its limit margin; otherwise "no clear difference" (n = 2 seeds per arm, one recording).
Full map c05pl (seed 0, inputs/fused_pl, not leak-free, like c05b3r) -> site/walk2/gv_c05pl_sh3.spz (realism/r_export.py --flat).
