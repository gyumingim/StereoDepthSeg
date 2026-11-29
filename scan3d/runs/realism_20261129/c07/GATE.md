# c07 — more training views: photo-only BA partner frames (new candidate from the USER UPDATE list; written before running)

Hypothesis: the display splat is trained on 494 keyframes only; 1591 BA frames have ba2 poses. Adding the non-keyframe BA frames as
photo-only views (no depth, no init) gives more viewing directions per surface -> sharper, fewer view-dependent smears.
Input: `scan3d/realism/r_extra.py inputs/extra_gap3.npz 3` = 608 frames: BA frames not keyframes, not ruler frames and > 3 frame indices
away from every one of the 161 ruler partner frames (so held-out photos keep no near-duplicate training neighbour).
Change: `--extra-views inputs/extra_gap3.npz` on top of the current baseline config. Same 30k steps (fewer steps per view; stated).
Ruler caution (self-deception risk): the ruler frames are interleaved in time with the extra frames, so R1 gains are partly
"interpolation between close frames"; off-path eye check is weighted equally. Gate: RULER.md template vs the current baseline.
