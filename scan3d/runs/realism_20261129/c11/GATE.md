# c11 - B06 fake side cameras, depth-only loss vs the FFS mesh (written 2026-11-30 10:30:52, before running)
Hypothesis: side views have no photo but the FFS geometry is known; rendering 400 fake side cameras (realism/r_sidecams.py, seed 20261201)
every 4th step and penalising |expected depth - FFS-mesh depth| on covered pixels (alpha > 0.5) removes floaters / needles seen from the side.
One change: --side-depth inputs/side_train.npz --side-w 0.1 --side-every 4 (from step 500), everything else = base_s0 args.
Ruler separation: every fake pose is >= 10 cm (any angle) from all 300 ruler v2 side poses (open + lock) and the 12 R2 views
(min distance logged in inputs/side_train.json).
**Self-deception risk stated before running:** the depth target is the SAME FFS-only TSDF mesh that G3 measures against, so a G3 floater /
behind gain is partly by construction. Therefore this cycle is promoted only if, in addition to the normal rule, G4 (DINOv2 KID, record
only) is not worse than base_s0 by > 3 x SD and the independent eye check of the side gallery sees fewer smears (not only "not worse").
Ruler: RULER_v2.md (sha256 prefix 44a1c971aef0b2f4), artefacts ruler_v2/SHA256.json (checked by every score call). Noise: 5 baseline seeds (SD_X),
better / worse = |diff| > 3 x SD_X. Promotion = (G3 better OR G2 better) AND G1 no-worse AND no eye veto; repeated on seed 1 in the same
direction. Stacks on the last PROMOTED baseline only (now base_s0 unless a cycle before this one was promoted - then this GATE is re-written).
Prediction: G3 floater clearly down, needle down, hole same; G1 same (estimate).
