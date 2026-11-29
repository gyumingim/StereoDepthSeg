# realism_20261129 — RULER v2 (adopted 2026-11-30 ~07:50, before any gate verdict; replaces RULER.md v1)

DECISION: ruler v2 adopted before any scored cycle. Reason: R1 held-out frames are 1.2 cm from training keyframes (median 1.16 cm /
0.57 deg, recomputed by an independent check); side-view flaws were unmeasured; z <= -2 is passed by seed noise alone (-0.068/0.027 = -2.5).
Source: scan3d_handoff/ideas/fable_ruler_critique_20261129.md. Note: c00 G1 numbers (old R1) were computed at 07:28, before this
decision; they are used only as G1 "no-worse" data, never as a promotion reason.
Code: `scan3d/realism/r_v2.py` (G2/G3/G4/R5/R6, lock box), `scan3d/realism/r_heldout.py` (G1). Artefacts frozen in
`runs/realism_20261129/ruler_v2/SHA256.json` right after `r_v2.py build`; every score call checks the hashes and stops on a mismatch.

| ruler | what | role |
|---|---|---|
| G1 | 161 held-out partner frames, LPIPS / PSNR (r_heldout.py) | gate, **no-worse only** |
| G2 | twin training without 9 one-second chunks (6 open, 3 lock); 5 BA test frames per chunk | gate (better) for on-path candidates |
| G3 | 200 open side poses (15-40 cm, 10-25 deg, seed 20261130): hole + floater + needle vs the FFS-only TSDF mesh | **main side-view gate** (better or no-worse) |
| G4 | DINOv2 ViT-B/14 patch KID, side renders vs 400 real photos | record only; promoted to a gate only if its controls pass |
| R5 | 600-frame side-swaying walk: warp error + luminance jump | record only |
| R6 | grad_ratio on G1 frames, n Gaussians, ply size | record only |
| U | morning blind 12 pairs (6 side views, 4 walk clips, 2 controls: identical pair, seed pair) | final (user) |
| lock box | 100 lock side poses + lock G1 frames (BA non-kf [3::6]) + 3 lock G2 chunks | opened once per morning only |

G4 controls (all must hold or G4 stays record-only): (a) baseline on-path renders score better than its side renders; (b) seed pair
within noise; (c) the 400k "lite" subset (known bad, 19 dB) scores worse than the full map.

## Noise
5 baseline seeds (s0 = ffsonly_ba2/b/gs, s1 = noise_floor seed1, s2-s4 = runs/realism_20261129/seedN, same args, --seed only).
SD_X = sample SD over the 5 seeds per metric. **Better / worse = |diff| > 3 x SD_X.** se / z of frames are reported, never gated.
G2 noise: twin seeds 0 and 1 (twin0, twin1); until more twin seeds exist, G2 "better" needs diff > 3 x |twin1 - twin0|.

## Promotion rule
Promote only when (G3 better OR G2 better) AND every other gate is no-worse (G1, G3/G2, no new hole / invented object by the eye veto).
A G1-only gain is not a promotion. The agent's own eye check has veto power only. Each promotion is repeated with seed 1 in the same
direction (else FAIL); that pair is added to the noise samples. Candidates stack only on the last PROMOTED baseline.
The exported file is what the user sees: if a map uses an ISP, the export bakes the per-camera part or the map is scored without it.

## Stops / switches
Branch stop: 2 consecutive FAILs or 2 GPU-hours without a promotion. Global switch to the viewer track: 4 cycles in a row without a
promotion, or 8 GPU-hours with a cumulative lock-box gain below 3 SD ("recording limit" goes into the morning report; work continues).
