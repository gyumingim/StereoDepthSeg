# c08 - B03 weak-Gaussian removal + 2k-step refit (written 2026-11-30 10:28:08, before running)
Hypothesis: side-view smears come from weakly supported Gaussians (fable_backlog B03). Dropping the gsm_train floater_mask Gaussians plus
those visible (centre, unoccluded, valid area) in < 3 training keyframes, then a 2000-step refit without densification, lowers G3
(hole + floater + needle at the 200 open side poses) with G1 unchanged.
One change: realism/r_prune.py (min-views 3) on base_s0, then gsm_train --init-gs (means lr x 0.01, SH full, no densification) 2000 steps.
Control arm c08ctl = the same 2000-step refit WITHOUT pruning (separates the refit effect from the pruning effect; the verdict is c08 vs
base_s0 AND c08 vs c08ctl both in the same direction).
Ruler: RULER_v2.md (sha256 prefix 44a1c971aef0b2f4), artefacts ruler_v2/SHA256.json (checked by every score call). Noise: 5 baseline seeds s0-s4
(SD_X per metric from v2/base/*.json, cmd_score_b) - better / worse = |diff| > 3 x SD_X. Promotion = (G3 better OR G2 better) AND G1 no-worse
(LPIPS and PSNR) AND no eye veto (independent agent, new hole / invented object); a promotion is repeated on base_s1 in the same direction.
Training / ruler pose check: no training poses are added (only the 494 keyframes), so the 10 cm / 5 deg rule is met by construction.
Prediction: G3 floater/needle down (better), hole slightly up; G1 LPIPS same within 3 SD (estimate). Risk: thin objects removed (eye veto).
