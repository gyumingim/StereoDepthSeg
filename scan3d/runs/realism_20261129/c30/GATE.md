# c30 - pose-residual diagnosis (B07 step 0, NO training of the map) (written 2026-12-01 00:28:22 ORCH v7 Fable lead, BEFORE the script exists / runs)
Question: how much of the held-out error is a camera-pose error (BA residual, rolling shutter absorbed as pose) rather than map quality?
Method (scene frozen, nothing saved back into any map): for each test photo optimise a 6-DoF correction of its camera (se3, start 0,
Adam, 150 steps, loss = the training photo loss L1 + D-SSIM on valid pixels) and score before / after with the ruler's own LPIPS / PSNR.
 Set G2: twin_s0 and twin_s1 maps on the 30 G2 frames (chunks never trained).  Set G1: base_s0 on the 161 G1 frames.
Controls first (physical test, must hold or the result is void):
 K1 known offset: add a yaw of 0.10 deg (~1.5 px at fx) to 10 G1 frames, optimise -> recovered to within 0.03 deg median, and the score
    returns to within 0.05 dB of the unperturbed-then-optimised score.
 K2 no drift on a perfect pose: render a view from the map at the BA pose, use the RENDER as the "photo", optimise -> median shift < 0.1 px.
Readings: per frame pose shift (mm, deg) and the pixel shift it causes at the frame's median depth; d_lpips, d_psnr (after - before), per
 chunk and overall; correlation of shift with gyro yaw rate (c25 file) if cheap.
DECISION RULE (fixed now):
 open B07 (camera refinement during training, both arms scored with test-pose alignment) iff on G2 the mean aligned gain is
 d_lpips <= -0.0044 (3 x SD_G2) in BOTH twin maps AND the median pixel shift is >= 0.5 px. Otherwise B07 is closed ("poses are not the
 limiter") and the aligned score is only kept as a side reading.
 Separate reading (no decision): if G1 gains >= 0.3 dB by alignment, note that G1 / GV numbers contain that much pose error.
Limits named now: 6 parameters per frame can also absorb a little non-pose error (exposure is NOT fitted, so brightness errors stay);
G2 frames of one chunk share a viewpoint (n = 6 chunks, not 30). Licence: FFS depth = research only. GPU ~5 min (estimate).

## AMENDMENT 2026-12-01 00:42:05 (ORCH v7, BEFORE the script has ever run; after an outside Fable critic) - this section replaces the DECISION RULE above
Why: (1) fitting 6 DoF on the test photo itself always gains, and on held chunks it also absorbs map geometry error; (2) 3 x SD_G2 is seed
noise, not the null of a before/after fit; (3) wrong G2 test poses are a RULER problem, B07 fixes TRAINING poses; (4) 0.10 deg = 1.12 px.
New method detail: split the valid pixels into 32 px checkerboard tiles; FIT on the "black" tiles only, SCORE (PSNR, and L1) on the "white"
tiles only; full-image LPIPS before / after is a reading. Null floor = the same fit+score run in control K2b: 10 G1 frames, target = the
photo, but start AND end compared after a fit from a pose perturbed by 0 (plain fit) vs the K1 perturbed fit -> spread of white-tile dPSNR.
DECISION RULE (replaces the old one): the decision is made on G1 (base_s0, 161 frames = non-trained frames 1-2 cm from training photos,
poses from the same BA): open B07 iff median pixel shift >= 0.5 px AND mean white-tile PSNR gain >= 0.20 dB AND the gain is > 3 x the K2b
spread. G2 numbers (twin_s0 / twin_s1) are a ruler reading only: if G2 white-tile gain >= 0.3 dB, note "G2 contains that much test-pose
error" and consider scoring G2 with aligned poses in a NEW ruler version (forward-only); G2 never opens B07.
K1 tolerance stays 0.03 deg (0.34 px); because that is close to the 0.5 px line, a median shift between 0.4 and 0.7 px counts as "unclear"
-> no B07, repeat with 300 steps before any decision.
