# c31 - where does the viewer lose quality? Spark capture vs gsplat render, split into file quantisation vs renderer (written 2026-12-01 00:42:44
# ORCH v7 Fable lead, BEFORE the script exists / runs). Viewer track, no training.
Known (c22): at the 24 GV poses every map loses about +0.004 lpips / -0.57 dB vs the photo when shown by Spark instead of gsplat
(Spark-vs-gsplat 36.2 dB). That loss applies to whatever map the user finally walks in, so removing it lifts every candidate.
Method (base_s0, the 24 GV photo poses of c22/poses.json, same mask and metrics as r_gv.py):
 A = gsplat render of the trained parameters (c22 has it; recompute and assert equal to the stored numbers within 0.02 dB).
 B = gsplat render of the parameters DECODED from the exported viewer file (site/walk2 base_s0 export: 24-bit positions, u8 scale / alpha /
     colour, 8-bit SH, rotation v3, alpha cut, 3rd scale 0) - same rasterizer call as A.
 C = the stored Spark captures (c22/cap/base_s0).
 Quantisation loss = score(B) - score(A) vs the photo; renderer loss = score(C) - score(B). Also PSNR A-vs-B, B-vs-C image to image.
 One-at-a-time variants of B (only if cheap): original value restored for one group at a time (positions / scales / alpha / SH0 / SHN /
 rotation / alpha-cut points put back) -> which group carries the quantisation loss.
Control: K = decode(encode) with every group restored must equal A (>= 60 dB image to image), else the decoder is wrong and the run is void.
DECISION RULE (fixed now): quantisation loss >= 0.28 dB (half the gap) or >= +0.002 lpips -> open an export cycle aimed at the group(s)
that carry it (gate first; GV must improve by > 3 x SD_GV = 0.28 dB / 0.0041 lpips ... judged on the same 24 poses + file size reported).
Otherwise the loss is in the renderer -> open a Spark-settings capture cycle (antialias / blur amount / max std-dev / sort / pixel ratio at
capture), each setting one at a time with GV.  If both parts are < 0.15 dB the remainder is called "mixed, not worth a cycle" and closed.
Limits: 24 on-path poses next to training photos; 960x540 capture at pixel ratio 1 on the headless iGPU; one map. Licence: Spark MIT.
