# c10 - B17 stronger needle suppression --aniso-max 3 (baseline 5), full 30k retrain seed 0 (written 2026-11-30 10:28:08, before running)
Hypothesis: side-view streaks are elongated Gaussians; a tighter anisotropy cap lowers the G3 needle term (and floaters) at no G1 cost.
One change: --aniso-max 3 (everything else = base_s0 args, train_args.txt).
Ruler: RULER_v2.md (sha256 prefix 44a1c971aef0b2f4), artefacts ruler_v2/SHA256.json (checked by every score call). Noise: 5 baseline seeds s0-s4
(SD_X per metric from v2/base/*.json, cmd_score_b) - better / worse = |diff| > 3 x SD_X. Promotion = (G3 better OR G2 better) AND G1 no-worse
(LPIPS and PSNR) AND no eye veto (independent agent, new hole / invented object); a promotion is repeated on base_s1 in the same direction.
Training / ruler pose check: no training poses are added (only the 494 keyframes), so the 10 cm / 5 deg rule is met by construction.
Prediction: G3 needle clearly down, G1 LPIPS slightly worse but within 3 SD (estimate). Risk: thin objects blunted.
