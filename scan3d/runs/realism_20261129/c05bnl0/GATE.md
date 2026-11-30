# c05bnl - leak-free twin test of c05b (written 2026-11-30 19:01:03 ORCH v5, BEFORE running)
Origin: c05bt held on G2 (lpips -0.016 both seeds) but a checker found the fill cleaning used the 91 held keyframes' FFS depth as free-space
testers: 11.9 % of kept fill pixels had a held keyframe as their ONLY tester. Also the gain sits in 2 of 6 chunks (translation chunks 3, 4).
One change vs c05bt: fill built with FUSE_EXCLUDE=ruler_v2/hold_frames.txt (held keyframes never used as testers) -> inputs/fused_moge_bnl.
Arms c05bnl0 (twin0 args + fused_moge_bnl, seed 0), c05bnl1 (twin1 args, seed 1). Same rule as c05bt ("holds on G2": both arms lpips
lower by > 3 x 0.00084, psnr_al not lower by > 3 x 0.047, >= 4/6 chunks better; G3 hole/floater/needle not worse). Per-chunk table reported.
c05b is promoted only if c05s1 (seed 1) agrees AND this leak-free test holds AND the worst 'behind'/floater side poses (199, 104, 112) show
no visible see-through in a render check.
