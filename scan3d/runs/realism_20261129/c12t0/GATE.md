# c12t - DropGaussian as twins (B16, --drop-gs 0.1) (written 2026-12-01 03:47:33 ORCH v7 Fable lead, BEFORE running; replaces the never-run c12/GATE.md)
Why now: three cycles in a row (c14 refit, c27 exposure off, c02 3DGS) fit the on-path photos better (G1 +0.5..+1 dB) and the held-out
chunks worse - an over-fit pattern. DropGaussian (hide 10 % of the Gaussians at random each step) is a regulariser aimed at exactly
that; v6 held c12 because its old gate judged it on G3 terms. Here it is judged on the held-out chunks.
One change: --drop-gs 0.1. Arms: c12t0 = twin0 args + --drop-gs 0.1 (seed 0), c12t1 = twin1 args + --drop-gs 0.1 (seed 1); scored c12_s0 / c12_s1.
Gate: (i) GATE_T1.md as written (r_jt1.py c12 v2/c12 c12t0/heldout.json c12t0/verdict_c12.json) AND (ii) pooled-baseline condition:
mean G2 open lpips of the two arms minus the mean of the FIVE baseline runs (twin_s0, s1, s2, twin0r, twin0r2 = 0.21626) < -0.0046
(3 x pooled SD 0.00183 x sqrt(1/2 + 1/5)). Both must hold (ii can only make passing harder).
Named risk: G1 (on-path) gets worse - the G1 guards decide; a G1 loss with a G2 gain is reported to the user as a trade-off, not hidden.
If it passes: full maps seed 0/1, G1/G3 guards vs base_s0/base_s1, GV no-worse -> candidate for the user's pick.
Prediction (estimate): G2 lpips -0.002..-0.005; 30 % chance to pass both. Licence: own code (DropGaussian idea); FFS depth = research only.

Note 2026-12-01 03:55:59 (before c12t0 starts; META c02): the over-fit pattern quoted above is weaker than stated - the held-out loss of c27 / c02 / c14t
sits in chunk 6 alone and on LPIPS only. The run stays as gated; the prediction is lowered to a 20 % chance.
