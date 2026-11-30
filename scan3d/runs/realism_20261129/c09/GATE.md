# c09 - B02 lower SH degree at export, no retrain (written 2026-11-30 10:28:08, before running)
Hypothesis: with a forward-only walk each Gaussian is seen from a narrow cone, so SH bands 2-3 produce colour smears off-path; zeroing
them (arm deg2: band 3 zeroed; arm deg1: bands 2-3 zeroed) looks more natural from the side at a small on-path cost.
Note stated before running: SH colour does not change geometry, so G3 is identical by construction and this cycle can NOT be promoted by
the v2 rule. It is scored for G1 (no-worse), G4 (record only) and goes to the user's morning blind pairs (side views) - the user decides.
Ruler: RULER_v2.md (sha256 prefix 44a1c971aef0b2f4), artefacts ruler_v2/SHA256.json (checked by every score call). Noise: 5 baseline seeds s0-s4
(SD_X per metric from v2/base/*.json, cmd_score_b) - better / worse = |diff| > 3 x SD_X. Promotion = (G3 better OR G2 better) AND G1 no-worse
(LPIPS and PSNR) AND no eye veto (independent agent, new hole / invented object); a promotion is repeated on base_s1 in the same direction.
Training / ruler pose check: no training poses are added (only the 494 keyframes), so the 10 cm / 5 deg rule is met by construction.
Prediction: G1 PSNR down 0.1-0.3 dB (deg1 more), G4 slightly better (estimate).
