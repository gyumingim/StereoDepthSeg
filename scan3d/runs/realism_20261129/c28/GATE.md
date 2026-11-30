# c28 - rolling-shutter correction of the input photos (written 2026-11-30 21:41:38 ORCH v6, BEFORE any computation). Opened by the c25 rule.
Model: row v of the 960x540 photo was read at t_mid + (v/(H-1) - 0.5) x skew x s, skew = 6.54075 ms (recorded), s in {1.0, 0.75} (0.75 = the
skew covers the uncropped sensor height; unverified). Rotation-only correction (walking 0.37 m/s x 3.3 ms = 1.2 mm, ignored): each row is
re-projected to the camera orientation at t_mid with the gyro-integrated rotation (499 Hz, device->camera axes from the c25 Procrustes fit):
x_out = K R_row K^-1 x_in, applied as one inverse warp per image (bilinear), the same warp (nearest) for per-keyframe depth maps.

STAGE A - physics check, CPU only, no training (must pass before any GPU time):
 Data: 40 keyframes spread over the 3 open rotation / fast chunks' neighbourhoods and 20 from slow parts (fixed list = every k-th keyframe,
 written to c28/stageA_frames.json before measuring). For each keyframe i and its next keyframe j: reproject i into j with the FUSED FFS
 depth of i and the BA poses, and measure the median absolute x/y offset of matched patches (phase correlation or ECC on a 6x4 grid of
 patches with valid depth; photometric only, no learning) -> residual per grid ROW band (top / middle / bottom).
 Variants: U = uncorrected; C1 = corrected s=1.0; C075 = corrected s=0.75; N = corrected with the WRONG sign (s=-1.0, negative control).
 Reading fixed now: the rolling-shutter signature is a residual that differs between the top and bottom bands in proportion to the
 yaw-rate difference of the two frames. PASS A = for the fast-rotation set, the top-minus-bottom residual difference (median |.|) drops by
 >= 30 % for the better of C1 / C075 vs U, AND the wrong-sign variant N is worse than U (>= +15 %). The better of C1 / C075 becomes the
 model (ties within 5 % -> s = 1.0). FAIL A (no drop, or N not worse) -> the correction model is not verified; c28 stops, no training.
 Limit named now: BA poses and FFS depth were themselves estimated from uncorrected frames; stage A only shows the image warp is physical.

STAGE B - training (only after PASS A; its exact arms are fixed here):
 Inputs: a corrected copy of the training dump photos (all frames used by keyframes, G1 and G2 tests) + the fused depth warped the same way.
 Arms: c28t0 / c28t1 = twin0 / twin1 args with the corrected inputs. Gate T1 (GATE_T1.md) with ONE declared difference: both the candidate
 twins and the base twins (twin_s0, twin_s1, unchanged maps) are scored against the CORRECTED test photos (the corrected photo is the
 physically right target); the base twins' scores against the original photos are reported next to it. Noise: frozen g2_noise.json.
 Mixed variables named: bilinear resampling blur of the corrected photos (control: base twins are scored on the same resampled photos);
 depth and poses still come from uncorrected frames.
 Prediction (estimate): G2 lpips -0.003..-0.010 in rotation chunks, ~0 in slow chunks; 35 % chance of a T1 pass.
Licence: own code. FFS depth = NVIDIA non-commercial -> research only.
