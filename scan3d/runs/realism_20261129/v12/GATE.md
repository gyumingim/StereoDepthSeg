# V1 + V2 viewer track (written 2026-11-30 21:21:27 ORCH v6, BEFORE any viewer code change). No training; never mixed with a training cycle.
Origin: real-viewer audit 11-30: prCap 1.5 "adopted" but walk2.html still has 2; mv=1 (lower pixel ratio + SH1 while moving) measured 5 -> 13
fps on the iGPU but is off; B11 (hide what the recording never saw) is not implemented: walls 12 cm grid only, no pitch / path limits,
near 0.03, dark solid background.
Work is done in a COPY site/walk2_dev.html; site/walk2.html is not touched until the user picks (and never while a c22 capture runs).
V1 (performance defaults, in walk2_dev): pixel-ratio cap 1.5 really applied; mv=1 on by default (URL can still turn it off).
V2 (B11 limits, in walk2_dev behind ?lim=1, default 0): keep-out 0.40 m from mesh surfaces (instead of the 12 cm grid), pitch limit +-27 deg,
 camera near plane 0.18 m, background = mean scene colour instead of dark, stay within 0.6 m of the recorded path (soft wall).
Checks fixed now (headless Spark captures with r_gv.py machinery, as queue cmds, after c22 has finished):
 C1 walk2_dev with mv=0&lim=0 vs walk2.html at the 12 view_compare poses: >= 45 dB (no accidental change of the still picture).
 C2 walk2_dev default (mv=1, lim=0) STILL frames (camera at rest) vs walk2.html: >= 40 dB at the 12 poses (mv must only act while moving).
 C3 walk2_dev lim=1 at the 6 on-path view_compare poses vs lim=0: >= 35 dB inside the non-background area (near plane / background may differ);
    at the 6 side poses (30 cm off path) it must still render (they are inside the 0.6 m corridor).
 C4 fps: gsm_viewer_perf.py on walk2_dev default vs walk2.html (iGPU headless; mean and 1 % low) - reported; "better" = mean fps +30 % or more.
 All of C1-C3 must hold before the morning page links walk2_dev. C4 is reported only (iGPU is not the user's GPU).
Decision rule: V1 becomes the walk2 default if C1, C2 hold and C4 is not lower. V2 (lim=1) default is the USER's choice in the morning
(two links, same map: free / limited); numbers cannot decide taste. fps on the real RTX 5080 and the real phone can only be measured by
the user -> asked in the morning.
Licence: Spark MIT. Maps = FFS depth (NVIDIA non-commercial) -> research only.
