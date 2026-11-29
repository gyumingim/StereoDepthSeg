# realism_20261129 — fixed ruler (frozen 2026-11-29 ~19:40, before any loop cycle ran; never changed during the loop)

Recording 121801 only (n = 1 recording). Training views = the 494 keyframes (`ba_partners2/run/dump_ba`, ba2 poses, `--hold 0`).

## R1 held-out photo ruler — `scan3d/realism/r_heldout.py`
- 161 held-out partner frames (appear/common.partner_frames "partner" list = gsm_rjudge rule; never used in training), ba2 poses,
  undistorted 960x540 photos `w1/ba3/cache/rec/...`.
- True gsplat render of the map (2DGS if trained with --surfel 1, else 3DGS; `antialiased` mode if trained with it; per-image ISP
  maps rendered as novel views = per-camera effects only; per-image --exposure gain never applied).
- Per frame: **LPIPS(alex)** (primary), PSNR on the valid area (blank counts), SSIM, psnr_common (alpha > 0.99 in every map of the call).
- Paired diff vs base_s0 (mean, se, z) over the 161 frames.
- Noise floor: base_s0 (ffsonly_ba2/b/gs) vs base_s1 (noise_floor_20261128/seed1/gs), the only seed pair = one sample, not an SD.
  floor_X = |base_s1 − base_s0| on this ruler; for PSNR floor = max(that, 0.068 dB from 11-28).

## R2 12-view gallery — `scan3d/realism/r_views.py`
- `runs/realism_20261129/ruler/views.json` = frozen copy of `site/view_compare/views.json` from the Spark step (6 on-path keyframe
  poses, 6 off-path +-30 cm sideways + 20 deg yaw). True gsplat render, 960x540, sheet `thumbs.jpg`.
- Off-path views have no photo: judged by eye only (independent Fable agent per cycle; the user's morning pick is final).

## Gate template (each cycle's GATE.md fixes its numbers before running)
PASS (new baseline) when ALL hold vs the current baseline:
1. LPIPS diff <= −2 x floor_LPIPS and paired z <= −2, **or** PSNR diff >= +0.3 dB with LPIPS diff <= +floor_LPIPS.
2. PSNR diff >= −2 x floor_PSNR (no hidden blur/colour loss).
3. Off-path gallery: the independent eye check finds the candidate not worse (no new floaters / holes / smears) in >= 5 of 6 off-path views.
Otherwise FAIL (log, revert, no loosened retry). Two consecutive FAILs in one branch drop the branch.
