# c35 - localise the viewer's renderer loss with a Spark x gsplat matrix (written 2026-12-01 02:19:55 ORCH v7 Fable lead, BEFORE its script exists / runs)
Why: META c24/c31 found the c33 premise wrong - walk2 / the GV capture run Spark with enable2DGS: true (not a flat 3DGS disc), and the
B-vs-C error is localised and low-frequency (top 1 % of pixels carry 43-63 % of the squared error; on pose h19 Spark draws content where
gsplat is exactly 0), not a blur / gamma / shift / gain effect. Capture and gsplat cameras also differ in near / far (Spark 0.03 / 80,
gsplat 0.02 / 20). c33's numbers are therefore a READING only; it opens nothing by itself.
Arms (base_s0 viewer file, the 24 GV photo poses, same mask / metrics as c31; no training):
 Spark captures: S0 = stored C (2DGS mode, defaults).  S1 = gs=3d (flat 3DGS mode).  S2 = 2DGS mode with far 20 / near 0.02 (as gsplat).
                 S3 = 2DGS mode with max std-dev raised one step (the page's std= parameter, e.g. 3 -> sqrt(8) or the next value the
                 page allows; record the exact values).  Each arm = one change vs S0. K: S0 re-captured now must equal the stored C (>= 45 dB).
 gsplat renders: B (2DGS, 0.02 / 20, c31), Bf = B with near 0.03 / far 80, D1 = flat 3DGS classic (from c33).
Readings: every Spark arm vs photo (PSNR, lpips); the Spark x gsplat image-to-image PSNR matrix; for the best-matching pair the share of
squared error in the top 1 % pixels; the 3 worst poses' difference images saved as PNG for an independent look.
DECISION RULE (fixed now):
 (1) a Spark arm S* recovers >= half the loss vs the photo (PSNR >= S0 + 0.28 dB AND lpips <= S0 - 0.0017) -> S* becomes viewer candidate
     V4 in walk2_dev.html; before it is offered to the user: the 12 view_compare poses (6 side) captured with S0 and S*, an independent
     Fable look must find the side views not worse, and fps (headless) not lower by > 10 %.
 (2) no Spark arm recovers it, but a gsplat arm reproduces a Spark arm at >= 42 dB image to image -> the loss is that renderer model;
     open c34 (viewer-matched refit with that gsplat arm, twin design, T1 + GV gain >= 0.28 dB).
 (3) neither -> the 3 worst difference images go to an independent Fable look to name the mechanism; no cycle is opened blind.
Limits: 24 on-path poses next to training photos; 960x540 at pixel ratio 1 on the headless iGPU; one map (the total gap is 0.54-0.57 dB
on the base seeds and 0.62-0.63 dB on c05b / c05s1 - the split itself was measured on base_s0 only). Licence: Spark MIT; FFS = research only.
