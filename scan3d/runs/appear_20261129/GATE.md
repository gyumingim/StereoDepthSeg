# appear_20261129 — acceptance gate (written 2026-11-29, BEFORE any E1 training or E2 bake)

Two experiments on the frozen 121801 comparison set, run one after the other (E1 then E2), GPU one job at a time.
Basis: `scan3d_handoff/ideas/research_relight_20261129.md` rec. 1, 3, 4; `runs/compo2_20261129` (+2.52 dB re-texture claim, desk window,
24 kf, 47 % unseen texels mean-filled). n = 1 recording. Old runs are read only.

## Fixed rulers (code: `scan3d/appear/`, built and checked on the two baseline seeds only, before this gate)
- **ROIs** (`a1_rois.py`, `roi/rois.json`): built once from the baseline seed-0 mesh (w9 GLB) + the 494 keyframe photos, never from an arm.
  White-wall patches: 16 patches / 4385 points (40 cm voxel planes, photo median luminance >= 130, saturation <= 0.25).
  Dark ROI (black desk / monitor / printers / chairs in the compo desk window, photo p20 luminance <= 60, not floor): 30 903 points,
  desk_top subset 3 193. Bright-spot threshold Tb = 61.8 (photo median + 2 x 1.4826 MAD).
- **W_tex** (`a2_texroi.py`, wall blotch of a textured mesh) = mean over wall patches of the luminance std after removing a planar ramp.
  **W_gs** (`a4_gsjudge.py`, wall blotch of the 2DGS splat itself) = same rule on the splat render at the 161 partner frames (fixed visibility).
  **bright_share** = share of dark-ROI points with texture luminance > Tb (all / desk_top). **wall_mean_lum** for brightness change.
- **Photo** (`a3_photo.py`) = gsm_rjudge photo rule (same 161 held-out partner frames + 123 kf, ba2 poses, nearest texel, 480x270, common
  pixels of all maps in the call) + **grad_ratio** (mean Sobel magnitude render / photo, eroded common mask; PSNR is blur-tolerant),
  **psnr_rgrad** (PSNR of the Sobel images), **psnr_seen** (common pixels whose texel is 'seen' in every map that has a seen mask).
- Splat photo (`a4_gsjudge.py`): novel-view render (ppisp: vignetting + CRF, identity per-frame; bilagrid / baseline: none), psnr_common,
  colourfit (per-image 3x3 + bias = colour-corrected comparison), grad_ratio.
- Also reported: eval2 newcams2 P3 (baseline 84.82 / 84.85), plane_diag stages d (2DGS) / e (mesh), I_kf (keyframe exposure inconsistency).

Ruler check on the baseline seeds (seed 0 = ffsonly_ba2/b/gs + w9 f2, seed 1 = noise_floor_20261128), `ruler_check/`:
| ruler | seed 0 | seed 1 | spread |
|---|---|---|---|
| textured partner psnr_common (dB) | 19.881 | 19.821 | 0.060 (se 0.027) |
| textured grad_ratio | 1.133 | 1.138 | 0.005 |
| W_tex | 11.24 | 11.32 | 0.08 |
| bright_share all / desk_top | 0.131 / 0.426 | 0.157 / 0.438 | 0.026 / 0.012 |
| splat partner psnr_common (dB) | 28.126 | 28.071 | 0.055 |
| W_gs (splat) | 6.762 | 6.752 | 0.010 |
Photo reference: W of the keyframe-photo median 5.37; W on the real partner photos 7.06; I_kf 0.046.
Known before running: the splat's W_gs (6.76) is already BELOW the real photos' level (7.06), so a 30 % drop of W_gs is unlikely; the blotch
lives in the texture (W_tex 11.2 vs 5.4 for the photo median). The plain chain bakes the raw keyframe photos, so E1 can change the texture
only through geometry - unless rec. 4 (R4) applies the learned corrections to the keyframes. Therefore R4 is run for every E1 arm
regardless of the E1 splat result (deviation from the brief "R4 only if E1 passes": without R4 the texture gate can not be reached by
construction). Baseline seeds = means over seed 0 and 1 below ("base").

## E1 — per-photo correction during 2DGS training
gsplat 1.5.3 (installed, latest release) has neither ppisp nor bilateral grid. `gsm_train.py --isp ppisp|bilagrid` (default off, old runs
reproduce): ppisp = pure-torch port of the nv-tlabs/ppisp official torch reference (Apache-2.0; no controller, no CUDA kernel - building the
downloaded extension was not allowed here), bilagrid = own re-write of the BilaRF / gsplat lib_bilagrid scheme (`gsmap/gsm_isp.py` doc).
Arms: ppisp s0, ppisp s1, bilagrid s0, bilagrid s1; 30k steps, everything as the baseline except `--exposure 0 --isp X`
(mixed variable stated: the ISP replaces the baseline's per-image RGB gain + offset). Same mesh chain, w9 f2 texture, eval2, plane_diag.
R4 (`a5_gain.py` + `gsm_texture3.py --img-gain`, default off): per keyframe G = blur(canonical render) / blur(corrected render), clip
0.5..2, multiplied into the 1920 keyframe photo before the same w9 f2 bake.
Criteria (2-seed means vs the 2-seed baseline mean; thresholds fixed now):
| product | pass when ALL hold |
|---|---|
| E1-splat | W_gs <= 0.70 x base; splat partner psnr_common >= base - 0.055 dB; splat grad_ratio >= base - 0.03 |
| E1-tex (plain chain) | W_tex <= 0.70 x base; textured partner psnr_common >= base - 0.060 dB; grad_ratio >= base - 0.03 |
| E1-R4 | same three as E1-tex on the R4 textures |
A method (ppisp / bilagrid) passes E1 when any product passes; each product is reported separately. psnr_common_colourfit, P3 and
plane_diag are reported; a P3 drop > 0.5 %p or a plane_diag e combined RMS rise > 2x the baseline seed spread is flagged (not a gate).
Prediction (stated now): E1-splat fail (see above), E1-tex fail (raw photos), E1-R4 open.

## E2 — is the +2.52 dB re-texture real?
Same mesh, same UV atlas (8192^2), same JPEG q88, only texel colours change (`a6_e2bake.py`): all 493 keyframes (index 0 dropped as w9),
dump_ba 960x540 photos (the compo texturer's source; w9 uses the 1920 frames - part of the method difference, stated).
Arms: `B_w9` (current map), `Tcx` (exact compo rule: top-4 by cos^2/dist^2, first visible, unseen -> mean colour), `Tc` (+ valid-image-area
mask), `Tcw` (Tc, unseen -> w9 colour), `Tr` (rec. 3 reflection filter: top-8 visible views, weighted 30 % luminance quantile,
weights cos^2/dist^2, unseen -> w9 colour). 161 held-out partner frames, common pixels of all arms (identical: same mesh).
- **Q1 "+2.52 dB real on the whole mesh"** — YES only when Tcx (and Tc) vs B_w9: psnr_common diff >= +0.5 dB with z >= 2, AND psnr_seen
  diff >= +0.5 dB, AND grad_ratio >= B_w9 - 0.03, AND the crops (wall, desk) show no visible blur / grey fill. If psnr_common rises but
  psnr_seen or grad_ratio fail -> "inflated"; if psnr_common < +0.5 dB -> "not reproduced on the whole mesh".
- **Tr (rec. 3) pass** — bright_share (dark ROI) <= 0.5 x B_w9 and <= 0.5 x Tcw, wall_mean_lum within +-5 % of B_w9, partner psnr_common
  >= B_w9 - 0.2 dB, grad_ratio >= B_w9 - 0.03. Also reported: desk_top bright_share, W_tex, coverage, crops.

## After the verdict
One independent read-only Fable check of the numbers vs the files before any verdict text; only findings that hold up are applied.
A passing product is wired into `gsmap/newrec/` as a default step with the old behaviour behind a flag (coordinator instruction); a
failing one is not.
