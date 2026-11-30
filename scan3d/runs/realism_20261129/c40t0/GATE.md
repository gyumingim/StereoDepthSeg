# c40 - stronger depth weight (--depth-w 0.3 instead of 0.1) twins (written 2026-12-01 03:47:33 ORCH v7 Fable lead, BEFORE running)
Why: the only gain so far came from more geometry supervision (c05b fill); the held-out chunks punish photo over-fit. One flag asks whether
leaning harder on the FFS depth (3x weight; fill weight unchanged at 0.1 and unused here since the baseline has no fill) helps the
held-out chunks. Opposite risk (B10): FFS depth disagrees between frames by ~3.6 cm at the cabinet, so a stronger pull may blur.
One change: --depth-w 0.3. Arms: c40t0 / c40t1 = twin0 / twin1 args + --depth-w 0.3; scored c40_s0 / c40_s1.
Gate: (i) GATE_T1.md as written (r_jt1.py c40 v2/c40 c40t0/heldout.json c40t0/verdict_c40.json) AND (ii) mean G2 open lpips of the two
arms minus the 5-run baseline mean 0.21626 < -0.0046. Both must hold.
Fixed reading: if it is clearly WORSE (mean d > +0.0046 vs the pooled baseline) the opposite arm --depth-w 0.03 becomes the next cycle
(gate first); if null, the depth weight is closed as a lever.
Prediction (estimate): null to slightly better; 20 % chance to pass. Licence: FFS depth = research only.
