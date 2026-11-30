# c29 - denser start (B08): --voxel 0.0125 instead of 0.025 (written 2026-12-01 00:27:48 ORCH v7 Fable lead, BEFORE any run and BEFORE the c24 result)
Origin: the map starts from ~0.30M points (voxel 2.5 cm) and relies on densification for everything else; c05c META: the c05b gain tracked
new start points / coverage (0.30M -> 0.67M), not depth agreement. B08 asks the part of that which is OUTSIDE the stopped c05 branch:
does a denser start on the FFS surfaces alone (no fill, no new coverage) help the held-out chunks?
One change: --voxel 0.0125 (about 4x start points, estimate 1.0-1.2M; cap stays --max-gs 2.5M). Nothing else.
Stage A (screen, 10k steps): c29k0 / c29k1 = twin args + --voxel 0.0125 + --steps 10000, compared with k10t0 / k10t1 (c24's 10k twins),
 judged by the c24 screen rule (mean d_lpips < -2 x SD10 and both arms < 0) - VALID ONLY IF c24 adopts the screen (c24/verdict_c24.json
 adopted = true). If c24 does not adopt it, stage A numbers are recorded only and stage B runs regardless.
Stage B (the verdict, 30k): c29t0 / c29t1 = twin args + --voxel 0.0125, gate GATE_T1.md as written, judge realism/r_jt1.py c29 v2/c29
 c29t0/heldout.json c29t0/verdict_c29.json. Runs only if stage A advances (screen adopted) or the screen was not adopted.
Fixed readings (not gates): start points, final count, step at which the cap is reached, floater / needle (denser start may cut floaters).
Risk named now: the cap is reached earlier -> less room for densification where photos need it; needles from tiny start scales.
If T1 passes: full maps seed 0/1, G1/G3 guards vs base_s0/base_s1, GV no-worse -> candidate for the user's blind pick.
Prediction (estimate): G2 lpips -0.001..-0.004 (inside or near noise); 25 % chance of a T1 pass. Licence: FFS = research only.

## WITHDRAWN 2026-12-01 00:42:05 (ORCH v7, before any c29 run): outside critic + c05c evidence - c05c added 50k start points on FFS-confirmed surfaces and gained
nothing (-0.0005); a 4x start would hit the 2.5M cap almost at once (mixed variable); my own prediction sat below the pass line. Not run,
not judged; B08 stays in the backlog behind a cap / strategy change.
