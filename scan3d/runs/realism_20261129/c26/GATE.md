# c26 - what is the 'behind' increase of the c05b family? (written 2026-11-30 21:16:11 ORCH v6, BEFORE any computation; renders only, no training)
Origin: 'behind' (splat depth behind the FFS mesh, side poses) rose +8 SD in c05b and c05s1. The independent look at the 7 worst poses of
c05s1 found 0 clear new defects and 3 poses where base fog in front of the far room is gone -> the rise may be fog removal, not see-through.
gate T1 uses 'behind' as a guard, and c05c is built to reduce it, so this must be known before c05c spends GPU.
Test (base_s0 vs c05b AND base_s1 vs c05s1, the 200 open side poses, same r_v2 rendering): for every pixel that is 'behind' in the candidate
but not in the base, classify by the BASE render at that pixel: (F) base had a floater there (base depth in front of the mesh by > 5 cm, the
G3 floater definition) = "fog removed"; (S) base depth was on the mesh (|d| <= 5 cm) = "new see-through"; (H) base was a hole (alpha < 0.5).
Fixed reading: if class S is < 1/3 of the new-behind pixels in BOTH seed pairs -> 'behind' is mostly fog removal: it stays in T1 as written
(no gate change after the fact) but c05c is not run for the purpose of lowering it, and reports say so. If S >= 1/3 in both -> the see-through
is real and c05c runs as gated. Mixed (one pair each side) -> c05c runs. Also record the share of new-behind pixels whose mesh pixel has
FFS support in < 2 keyframes (mesh itself doubtful) if r_v2 exposes it; else state "not measured".
