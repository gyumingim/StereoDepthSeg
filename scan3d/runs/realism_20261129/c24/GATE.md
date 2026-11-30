# c24 - is a 10k-step run a valid SCREEN for the 30k-step twin test? (written 2026-12-01 00:20:47 ORCH v7 Fable lead, BEFORE any 10k run)
Why: 18 verdicts, 0 promotions, each twin test costs ~55 GPU-min. If 10k-step twins (~1/3 cost; schedule scales with --steps: refine
stops at steps/2, lr decay over steps; opacity reset stays every 3000 = known difference) rank known results like 30k, later candidates are
screened at 10k first. A screen can only REJECT early; a promotion always needs the full 30k T1 + GV.
Known 30k results (G2 open mean lpips, candidate - own twin, mean of seed 0/1; frozen SD_G2 0.00148):
 c05bnl -0.0151 (clear gain) | c27 +0.0055 (clear loss) | c05c -0.0005 (null) | c20 -0.0011 (null; floater guard +0.021 = clearly worse)
Runs (one change each = "--steps 10000" added to the exact 30k override; seeds 0 and 1): k10t0/1 (twin), k10b0/1 (c05bnl),
k10e0/1 (c27), k10c0/1 (c05c), k10m0/1 (c20). 10 runs, estimate 90-100 GPU-min. Scoring: r_v2.py g2 (all), r_v2.py score (G3) for
k10t and k10m only. Judge: realism/r_c24.py -> c24/verdict_c24.json.
SD10 = pooled within-group sample SD of the open-mean lpips over the 5 seed pairs at 10k (5 df; stated as weak).
SCREEN RULE under test (fixed now): "a candidate goes on to 30k iff its 10k mean d_lpips < -2 x SD10 and both arms < 0".
GATE (all must hold -> the screen is adopted for later cycles; else dropped and every candidate keeps running at 30k):
 S1 c05bnl advances under the rule, and its 10k gain is >= half of the 30k gain (mean <= -0.0075).
 S2 c27 does not advance and both arms are > 0 (loss sign reproduced).
 S3 c05c and c20 do not advance (nulls are not turned into gains).
 S4 c20 floater (G3, vs k10t same seed) worse in both arms by > +0.010 (half the 30k effect) - a guard-type defect is visible at 10k.
 S5 SD10 <= 2 x SD_G2(30k) = 0.0030 (else the screen is too noisy to be useful -> dropped even if S1-S4 hold).
Not gates, recorded: rank correlation of the 4 mean effects 10k vs 30k; per-chunk signs; wall time per run.
Limits named now: 4 known cases, only one clear gain (all from this recording) -> "adopted" means "use to reject early", nothing more.
Mixed variable: c20's cap (4M) may not be reached in 10k steps - then S4 fails honestly and screens cannot judge cap-type changes.
Licence: FFS depth = NVIDIA non-commercial -> research only.
