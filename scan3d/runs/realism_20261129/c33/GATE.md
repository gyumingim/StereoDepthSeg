# c33 - is the viewer's renderer loss the "2DGS surfel vs flat 3DGS disc" mismatch? (written 2026-12-01 02:11:04 ORCH v7 Fable lead, BEFORE the script exists)
Known (c31): Spark shows base_s0 0.56 dB / +0.0034 lpips worse vs the photo than gsplat does, and none of it is file quantisation
(B-C image to image 36.9 dB). The map is trained with gsplat's 2DGS rasterizer (ray-surfel intersection); Spark draws a 3DGS Gaussian whose
3rd scale is 0 (projected flat disc, EWA) with its own low-pass / cut-off. If that is the cause, no Spark setting can remove it, but a
short "viewer-matched" refit (or native 3DGS training, c02t) could.
Method (base_s0, same 24 poses / mask / metrics as c31; no training, no new captures):
 D1 = gsplat 3DGS rasterization (rasterize_mode classic) of the decoded viewer-file parameters with the 3rd scale set to a tiny value
      (1e-6 m; Spark's 0), SH degree 3, same near / far / background as r_gv.  D2 = the same with rasterize_mode antialiased.
 D3 = D1 with gsplat's eps2d low-pass set to 0 (if the installed gsplat exposes it) - how much the 0.3 px dilation matters.
 Readings: image-to-image PSNR D-vs-C (Spark capture) and D-vs-B (2DGS render); D vs photo (PSNR, lpips).
Control K: D1 rendered twice is identical; B recomputed equals c31's stored B within 0.01 dB (else void).
DECISION RULE (fixed now), using the best of D1 / D2 / D3 = D*:
 (a) "mismatch explains it": D*-vs-C >= 42 dB AND D* vs photo within 0.15 dB of C vs photo (i.e. gsplat-3DGS-flat reproduces the Spark
     loss) -> open c34 = viewer-matched refit (start from the trained map, a few thousand steps with the D* rasterizer, twin design:
     gate T1 on gsplat-D* renders + GV must improve by >= 0.28 dB on the 24 poses); c02t's tie rule gets the same reading.
 (b) "partly": D*-vs-C between 38.9 and 42 dB (better than B-C by >= 2 dB) -> c34 is still opened, but a Spark-settings sweep (blur amount,
     max std-dev, pre-blur, focal adjustment, sort mode; one at a time, GV on the same poses) is queued as c35 as well.
 (c) "not the mismatch": D*-vs-C < 38.9 dB -> no refit; only the Spark-settings sweep c35.
Limits: 24 on-path poses next to training photos, 960x540 at pixel ratio 1, one map; the user's screens run at higher pixel ratios where
the low-pass part weighs differently (unmeasured). Licence: gsplat Apache, Spark MIT; FFS depth = research only.
Clarification 2026-12-01 02:15:44 (before the first run): if D*-vs-C >= 42 dB but D* vs photo is NOT within 0.15 dB of C vs photo, the case is (b) partly (the script records it as uncovered; the lead reads it as b).

## DEMOTED 2026-12-01 02:19:55 (ORCH v7, BEFORE the first run; META c24/c31): the premise above is wrong - the viewer and the GV capture use Spark with
enable2DGS: true. The D-vs-C numbers are kept as a reading for c35 (c35/GATE.md); cases (a)/(b)/(c) open NOTHING by themselves.
