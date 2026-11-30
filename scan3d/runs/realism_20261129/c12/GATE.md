# c12 - B16 DropGaussian --drop-gs 0.1 (written 2026-11-30 10:30:52, before running)
Hypothesis: a forward walk lets single Gaussians explain single views; hiding 10 % at random each step (opacity of the rest / 0.9) spreads
the fit and reduces side-view artefacts (DropGaussian idea; own code). Eval / export / ruler use all Gaussians.
One change: --drop-gs 0.1 (everything else = base_s0 args).
Ruler: RULER_v2.md (sha256 prefix 44a1c971aef0b2f4), artefacts ruler_v2/SHA256.json (checked by every score call). Noise: 5 baseline seeds (SD_X),
better / worse = |diff| > 3 x SD_X. Promotion = (G3 better OR G2 better) AND G1 no-worse AND no eye veto; repeated on seed 1 in the same
direction. Stacks on the last PROMOTED baseline only (now base_s0 unless a cycle before this one was promoted - then this GATE is re-written).
Prediction: G3 small gain, G1 PSNR small loss (estimate).
