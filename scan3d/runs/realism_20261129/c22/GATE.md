# c22 - real-viewer ruler "GV" + c05b in the real viewer (written 2026-11-30 21:00 ORCH v6 Fable lead, BEFORE any export / capture)
Origin: real-viewer audit 11-30: no cycle was ever scored in what the user sees (walk2 = Spark, base_s0 only). realism/r_export.py encodes
differently from gsmap/gsm_walk2_export.py (rot v2 + bucketed SH + alpha-0 kept vs rot v3 + 8-bit SH + alpha cut); a 4-image diagnosis put that
at about -1.4 dB, more than c05b's gain. Spark itself costs about LPIPS +0.007 vs gsplat.
Change (tooling, no training): r_export.py writes through gsm_walk2_export.write_spz (one encoder). Exports under site/walk2/:
base_s0..s4, c05b, c05s1 (sh3). Headless Spark captures (gsm_walk2_shots.py machinery, no window) at a FIXED pose list written before any
capture: 24 G1 held-out frame poses (every 7th of the 161, photos exist) + the 12 view_compare poses (6 on-path, 6 side; no photos for side).
Metrics GV: LPIPS / PSNR of the Spark capture vs the photo at the 24 poses (same border mask as r_heldout); plus Spark-vs-gsplat PSNR per map.
Controls (all must hold or GV is not a ruler yet):
 K1 encoder: re-exported base_s0 vs the existing walk2/gs2d_sh3.spz: Spark captures >= 40 dB apart on all 12 view_compare poses (or same bytes).
 K2 repeat: the same file captured twice: >= 45 dB (capture determinism).
 K3 noise: SD_GV = sample SD over base_s0..s4 of the 24-pose mean (LPIPS, PSNR). Reported; better / worse = |diff| > 3 x SD_GV.
Verdict for c05b (fixed now): "holds in the viewer" = c05b vs base_s0 AND c05s1 vs base_s1 both LPIPS lower by > 3 x SD_GV and PSNR not lower
by > 3 x SD_GV. "lost in the viewer" = either pair not better. Either result goes on the morning page next to the gsplat numbers.
This does not promote c05b (user's morning pick decides); it decides which renderer the morning pairs use: if K1-K3 hold, the morning
pairs are Spark captures; if not, the page is labelled "gsplat render, not the viewer".
From now on every training candidate that passes its twin gate must also pass GV (no-worse, 3 x SD_GV) before it is called best.
Mixed variables: Spark sort/SH quantisation, capture resolution, pixel ratio fixed to the view_compare settings; recorded in the result json.
Licence: Spark MIT. FFS (depth source of every map here) = NVIDIA non-commercial -> research only.
