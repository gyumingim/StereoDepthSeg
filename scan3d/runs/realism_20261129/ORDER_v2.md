# realism_20261129 — cycle order and gate amendments under RULER v2 (2026-11-30 ~07:55, before any v2 score)

Order (coordinator 11-30, from fable_ruler_critique section 5):
0. Ruler v2 build + controls + seeds 2-4 + G2 twins (queue: seed2 build score_a seed3 seed4 score_b twin0 twin1 g2_twins).
1. 0-5 GPU-min items: B03 weak-Gaussian removal (+2k-step refit), B02 lower SH degree at export (no retrain), then B17 (--aniso-max 3, retrain).
2. Side-view candidates: B06 fake side cameras with depth-only loss vs the FFS mesh (training poses >= 10 cm / 5 deg from every ruler pose),
   B05 / c05 (MoGe-2 normals / depth on FFS-empty pixels), B16 random Gaussian drop.
3. Ladder: c02 (3DGS), c03a (+MCMC), c03b (+antialiased), c04 (+PPISP) - each stacked ONLY on the last promoted baseline;
   c03 split into two one-change cycles (amends c03/GATE.md; c04/GATE.md's "build on c03 or c02 if better" is withdrawn).
4. On-path sharpness: B01 (growth cap), c07 extra views (must also exclude lock G1 frames and G2 chunk frames; judged by G2/G3 only,
   never by G1), B08, B12. 5. Fixer only with the user's OK.
Every cycle's gate = RULER_v2.md promotion rule; its GATE.md is (re)written and committed before its run, with the RULER_v2 sha.
Viewer track (no training; runs separately, never mixed with a training cycle): GL_RENDERER display + iGPU warning, maxStdDev sqrt(8),
minSortIntervalMs 33, no backdrop-filter, pixel-ratio cap 1.5 (1.0 + SH1 while moving), phone file rebuild (0.8-1M, contribution
importance, SH1 refit, fade baked) - E0-E6 of fable_viewer_perf_20261129.md; fps mean + 1 % low and 12-view PSNR, GL_RENDERER logged.
