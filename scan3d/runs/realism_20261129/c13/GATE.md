# c13 - B05 MoGe-2 normal prior --normals depth_moge_n --normal-w 0.05 (written 2026-11-30 10:30:52, before running)
Hypothesis: on white walls / floor where FFS has no depth, MoGe-2 normals (MIT, already computed for the same 494 keyframes, 11-25) hold the
2DGS surfels flat -> fewer bumps / floaters seen from the side. gsm_train applies the normal loss only where fused depth exists (edge-cut
pixels) and only for --surfel 1 (the baseline is 2DGS).
One change: --normals runs/gsmap_20261125_121801_v2/depth_moge_n --normal-w 0.05.
Ruler: RULER_v2.md (sha256 prefix 44a1c971aef0b2f4), artefacts ruler_v2/SHA256.json (checked by every score call). Noise: 5 baseline seeds (SD_X),
better / worse = |diff| > 3 x SD_X. Promotion = (G3 better OR G2 better) AND G1 no-worse AND no eye veto; repeated on seed 1 in the same
direction. Stacks on the last PROMOTED baseline only (now base_s0 unless a cycle before this one was promoted - then this GATE is re-written).
Prediction: G3 hole / floater small gain on walls (estimate). Licence: MoGe-2 vitl-normal MIT (HF card), DINOv2 part Apache-2.0.
