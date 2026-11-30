# c36 - does Spark's per-splat colour path (clamp / 8-bit before blending) cause the viewer loss? (written 2026-12-01 02:57:07 ORCH v7 Fable lead, BEFORE its script)
From c35 (rule 3, independent Fable look on stored images): the Spark-vs-gsplat difference is luminance (88 %), Spark is DARKER on bright
detail / edges (top 1 % pixels: -19/255, they carry 45 % of the 0.56 dB), identical in Spark's 2D and 3D modes and absent in both gsplat
rasterizers -> a colour-path effect, not footprint / sort / projection. Hypothesis: view-dependent colour is clamped to [0,1] / 8 bit per
splat before blending (Spark option accumExtSplats default false - option name to be verified in the Spark build the page loads).
Arms (base_s0 viewer file, 24 GV poses, same mask / metrics; no training):
 S4 = Spark defaults + the option that keeps extended / unclamped splat colour (one change vs S0; exact option recorded; if no such option
      exists in this build, S4 is "not available" and only the gsplat arm runs).
 Bc = gsplat 2DGS render of the same file with SH colour evaluated per splat for the pose, clamped to [0,1] and rounded to 8 bit, then blended.
Control K: S0 re-capture = stored (>= 45 dB); B = c31's B (0.01 dB).
DECISION RULE (fixed now):
 (1) S4 recovers >= half the loss vs the photo (PSNR >= S0 + 0.28 dB AND lpips <= S0 - 0.0017) -> viewer candidate V4: then the 12
     view_compare poses with S0 and S4, an independent Fable look (side views not worse), headless fps not lower by > 10 %, and only then a
     walk2_dev.html option for the user. walk2.html itself is not touched.
 (2) S4 does not recover it (or is not available) but Bc-vs-S0 >= 40 dB (B-vs-S0 is 36.9) -> mechanism confirmed without a viewer fix:
     recorded; a "train with per-splat clamped colour" cycle is NOT opened tonight (the independent look rated the 0.56 dB as barely
     visible: 0.0034 lpips = 1.8 run-to-run SD) - it goes to the backlog with this evidence.
 (3) neither -> viewer-loss branch closed for now ("0.56 dB, mechanism not found, barely visible"); no refit cycle.
Limits: 24 on-path poses, 960x540, pixel ratio 1, one map. Licence: Spark MIT; FFS depth = research only.
