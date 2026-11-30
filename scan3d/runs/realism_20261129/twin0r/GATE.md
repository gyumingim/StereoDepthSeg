# twin0r - control: re-run twin0 (seed 0, identical args) on the CURRENT gsm_train.py (written 2026-12-01 00:42:05 ORCH v7, BEFORE running)
Why: candidates since 20:32 (c05c, c27, k10*, c02t) ran on a newer gsm_train.py than twin0/1/2 (~14:00); three flags were added (default
off), no code diff was done, and same-seed run-to-run nondeterminism has never been measured here.
Reading: G2 open mean lpips / psnr_al and G3 terms of twin0r vs twin0 (same seed).
RULE: |d_lpips| <= 3 x SD_G2 (0.0044) and every G3 term within 3 x its seed SD -> "no code drift beyond seed noise", past verdicts stand.
Otherwise: c05c and c27 are marked UNCERTAIN, the cause is found (git diff of gsm_train.py) before any further twin verdict.
Also recorded: |d_lpips| itself = same-seed nondeterminism (compare with the between-seed SD 0.0015).
