# c05c - two-sided cleaned MoGe-2 fill, twins (written 2026-11-30 21:15 ORCH v6 Fable lead, BEFORE the fuse and the runs)
Origin: every c05b-family run worsened the side-view 'behind' (see-through) term (+8 SD, same poses). r_fuse_moge_b drops fill pixels that
lie IN FRONT of another keyframe's FFS depth but keeps fills BEHIND it (audit: ~38 % of kept fill is behind a neighbour's FFS).
One change vs c05bnl: FUSE_TWOSIDED=1 - a fill pixel that >= 1 tester sees behind its FFS depth (same tolerance max(3 cm, 3 %)) is kept
only if >= 1 tester agrees within the tolerance. Same FUSE_EXCLUDE=hold_frames as c05bnl -> inputs/fused_moge_cnl.
Arms: c05cnl0 = twin0 args + fused_moge_cnl (seed 0), c05cnl1 = twin1 args (seed 1); scored as c05c_s0 / c05c_s1 in v2/c05c.
Gate: GATE_T1.md as written (primary G2 mean lpips vs own twin with the frozen pooled noise; guards incl. 'behind'). Judge: realism/r_jt1.py
c05c v2/c05c c05cnl0/heldout.json c05cnl0/verdict_c05c.json.
Extra fixed readings (not gates): (a) behind and G2 lpips vs c05bnl_s0/s1 (does the new rule remove the behind cost, and how much of
c05bnl's G2 gain (-0.015) is kept); (b) fill share before/after the new rule (fuse log).
Known mixed variable (checker 11-30): FUSE_EXCLUDE removes testers near held chunks without replacement, so fill is thinner in trained
keyframes next to the G2 chunks (0.73x in c05bnl); no clean fix exists (substitution lengthens baselines). It is the SAME in c05bnl and
c05c, so the c05c-vs-c05bnl reading is like-for-like; the vs-twin reading carries it, direction unknown.
If T1 passes: full maps c05c seed 0 and seed 1 (fused_moge_c), G1/G3 guards vs base_s0/base_s1, GV no-worse (if c22 controls held), then
the user's blind pick (c05c replaces c05b as the candidate only if behind is no-worse AND it keeps >= half of c05b's G1 lpips gain).
If T1 fails on the primary: the c05 branch stops until the user's pick on c05b (branch budget rule, DECISION 20:52).
Prediction (estimate): behind back to twin level; G2 gain 50-90 % of c05bnl's. Licence: MoGe-2 MIT; FFS NVIDIA non-commercial (research only).
