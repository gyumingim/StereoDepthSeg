# Unified twin gate T1 (written 2026-11-30 21:10 ORCH v6 Fable lead; forward-only: applies to cycles whose runs start after this commit,
# first c05bnl2 and c05c. Past verdicts are not re-judged by it.)
Noise file v2/base/g2_noise.json is frozen right after cmd_g2_twin2 by realism/r_g2_noise.py and BEFORE any T1 cycle is scored:
 SD_G2[m] = pooled within-group sample SD of the open-chunk mean of m (lpips, psnr_al) over same-method seed groups
 {twin_s0,s1,s2}, {c05bt_s0,s1}, {c05bnl_s0,s1}, {c14t_s0,s1}, {c20t_s0,s1} (whichever g2 json exist at freeze time; list recorded in the file);
 SD_chunk[k] = the same pooled SD per chunk for lpips.
1. PRIMARY: mean over arms (seed 0, seed 1) of G2 open lpips (candidate - own twin) < -3 x SD_G2[lpips], and both arms < 0.
2. GUARDS, each "not worse by > 3 x SD" on the mean over arms: G2 psnr_al (SD_G2[psnr_al]); G3 hole, floater, needle, behind (seed SD of
   base_s0..s4); G1 lpips, psnr vs own twin (G1 seed SD).
3. Chunks: no count rule. A chunk whose lpips is worse by > 3 x SD_chunk in BOTH arms triggers an independent Fable look at that chunk's
   renders vs photos (veto power only).
4. After T1: full maps seed 0 and 1 (G1 / G3 guards vs base_s0 / base_s1), then GV no-worse (c22, if its controls held) -> "best candidate"
   for the user's blind pick. The user's pick is final.
Disclosure: under T1 the earlier c05bnl result (mean d_lpips -0.015) would have passed; under a 'behind' guard c05b stage 1 (+8.5 SD) would
have failed. Neither is applied backwards; both are shown on the morning page after the reveal.
