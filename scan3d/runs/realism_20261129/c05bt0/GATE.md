# c05bt - c05b recipe on the twin maps, G2 (written 2026-11-30 16:48:23 ORCH v5, BEFORE running). INFORMATION ONLY.
c05b did not pass its gate (G3 'behind' +8.5 SD; strict reading of "all G3 terms"). This run CANNOT turn c05b into a pass. It measures
whether the c05b G1 gain (lpips -0.013) also holds on unseen 1-s chunks (G2), for the user's morning pick (the user's choice is final).
Arms: c05bt0 = twin0 args + --fused inputs/fused_moge_b (seed 0, same --hold-frames); c05bt1 = twin1 args + same (seed 1).
Known leak (stated now): fused_moge_b's cross-view cleaning used FFS depth of ALL keyframes, including the 91 held ones (geometry only,
no photos). Report it next to the result.
Reported (rule of c14t0 amendment, vs own twin): G2 lpips, psnr_al, raw psnr, chunks better; G3 all terms; G1.
"Holds on G2" = both arms lpips lower by > 3 x 0.00084 and psnr_al not lower by > 3 x 0.047 and >= 4/6 chunks lpips better.

## Amendment 2026-11-30 16:50:10 (ORCH v5, BEFORE c05bt ran) - promotion test, not info-only
c05b passed its stage-1 gate on the RULER_v2 G3 definition (hole+floater+needle); see progress.md DECISION 2026-11-30 16:50:10. This run is now the
G2 step of c05b/GATE.md: "Holds on G2" (rule above, unchanged) is REQUIRED for promotion, together with c05s1 (seed 1, base_s1 args +
fused_moge_b) showing G1 lpips/psnr better than base_s1 by > 3 SD and G3 (hole+floater+needle) not worse. The leak note stays.
