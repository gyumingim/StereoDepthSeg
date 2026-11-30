# c16 - N2 edge-overlap ruler (written 2026-11-30 14:49:03 ORCH v5, BEFORE any code/run; user-approved 11-30)
Hypothesis: edge agreement between photo and render at fixed poses catches blur / double edges that PSNR averages away.
Metric: on the 161 G1 held-out frames (r_heldout frame list, same masks), Canny edges of photo and render (grey, fixed thresholds),
edge F1 with 1-px tolerance (distance transform). Light GPU render only, no training.
Controls on base_s0 (both must hold): (a) render shifted by 2 px scores lower; (b) render downsampled x4 and upsampled (= 1/4 resolution
texture-like blur) scores lower; each by > 3 x the 5-seed SD of base_s0..s4.
Adopt for LOGGING ONLY (never a gate in this loop) if both controls pass; otherwise drop N2. Also recorded: c14x0, c08ctl.
