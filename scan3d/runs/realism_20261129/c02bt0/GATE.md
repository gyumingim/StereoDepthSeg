# c02b - fair 3DGS re-test: anti-needle penalty on the two largest axes only (written 2026-12-01 03:55:59 ORCH v7 Fable lead, BEFORE the code change / runs)
Why: META c02 found the c02 arm handicapped: with --surfel 0 the baseline --aniso-max 5 penalises max/min over all 3 axes, so the 3DGS
Gaussians were pinned thick (max/min median 3.9, p99 4.98; they cannot become thin discs) - a 2DGS-tuned setting, named in the c02 gate
only as a "side effect". The c02 FAIL stands for "3DGS as configured"; this asks the fair question once.
Code change (worker, default off = old behaviour unchanged): new flag --aniso-axes 2 -> for 3DGS the anisotropy penalty uses
largest / second-largest axis (the ruler needle definition); the smallest axis is free.
One change vs c02: --aniso-axes 2. Arms: c02bt0 = twin0 args + --surfel 0 --aniso-axes 2 (seed 0), c02bt1 = twin1 args + same (seed 1).
Gate: GATE_T1.md as written vs the twins (the pooled 5-run condition is redundant with T1 and is only a reading: T1 needs the arm mean
< 0.21115, the pooled line is 0.21166). Judge: r_jt1.py c02b v2/c02b c02bt0/heldout.json c02bt0/verdict_c02b.json.
Chunk rule 3 of T1 applies (chunk 6 was the whole of the c02 loss: +0.022 / +0.031; without it +0.0035 / +0.0005).
Fixed readings: max/min ratio distribution (did the Gaussians flatten), floater / behind vs c02 and vs twins, G1.
If T1 passes: the viewer path for 3DGS (export without zeroing the 3rd axis + ?gs=3d + GV control) is its own gated step; a pass alone
promotes nothing. If it fails on the primary or on the floater guard again: the 3DGS rung is closed for this recording (c03 MCMC with it).
Prediction (estimate): floater still worse than 2DGS (no surface prior); 15 % chance of a T1 pass. Licence: gsplat Apache; FFS = research only.
