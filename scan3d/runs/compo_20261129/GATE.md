# compo_20261129 — acceptance gate (written 2026-11-29 15:30, BEFORE any run)

Experiment: first "compositional reconstruction" prototype on 121801 desk area (research
`scan3d_handoff/ideas/research_compositional_recon_20261129.md` §5–6). 121801 is frozen: this is a comparison/dev
dataset only; no old-pipeline file or old run is modified or retuned. n = 1 recording, 1 run, no seed repeat
(generation seed fixed = 0). Noise floor for photo PSNR = 0.068 dB (seed swing, `runs/noise_floor_20261128`).

## Inputs (fixed)
- Keyframes / cams: `runs/gsmap_20261125_121801_v2/ba_partners2/run/dump_ba` (960×540 undistorted, `Kr`), all poses
  `ba_partners2/poses_all.npz` (src == "ba").
- Desk window: the 22 keyframes **2539 … 2652** (dump_ba/img). Measured depth = `ffsonly_ba2/fused/<kf>.npz` (Z, F == 1).
- Baseline ("current") = `w9/f2/tex_121801_ffsonly2_w9.glb` (= e3c mesh `ffsonly_ba2/b/e3c.ply` + w9 f2 texture).
- Region R = axis-aligned box around the desk-window measured points (defined once from fused points, saved to
  `region.json` before any comparison). Baseline and compo are both cropped to R for every ruler.

## Objects (chosen from the photos before running; final IDs fixed after step 2, no swapping after step 3 starts)
Target 8–10: office chair (centre, **hard**), white cable on desk (**hard**), red gas can(s), projector (white),
3D printer left (black box), 3D printer right (black box), black suitcase, power strip, filament spool / small carton.
Planes: floor, desk top (black, shiny), wall if enough points in R.

## Criteria (pass = all of G1, G3, G4; G2 judged on the non-hard objects; G5 is recorded)
| id | criterion | pass threshold | how measured |
|---|---|---|---|
| G1 tracking | objects tracked with the same ID | ≥ 80 % of objects tracked in ≥ 70 % of the keyframes where they are expected visible | expected visible in kf = the object's final 3D points projected into the kf with a z-test against fused depth (±5 cm) give ≥ 300 px; tracked = mask with the object's ID of ≥ 200 px there. Plus eye check of 4 overlay sheets. |
| G2 geometry | fitted generated mesh vs measured depth | per object: **held-out** median distance measured point → mesh surface ≤ 1.0 cm, and size error ≤ 5 %. Pass if ≥ 60 % of the non-hard objects meet both. | fit (scale + pose, robust ICP) uses points from the even desk keyframes only; distance is evaluated on points from the odd keyframes (not used in the fit). Size reference = **measured-depth extents, no tape measure** (self-referential): object frame = fitted mesh frame; extents = 2–98 percentile of the measured points vs of mesh samples on faces visible from the desk cameras; error = max over axes with measured extent ≥ 10 cm of abs(Δ)/measured. The same distance is also reported for the baseline scan piece (context, not a gate). |
| G3 appearance | textured render vs real photos | compo `psnr_common` ≥ baseline − 0.5 dB on the **held-out partner frames** in the desk window (non-keyframes, never used for texturing); also reported on keyframes (not held out). Differences below 0.068 dB = no difference. | rule copied from `gsm_rjudge.py photo`: ray-cast at 960×540, nearest texel, area-downsample to 480×270, own (ba2) poses, `common` = pixels hit by both maps inside the valid-undistort mask. Paired per-frame diff ± se. Eye check: printed labels / text on printers, projector, power strip look like the photo (no generated text). |
| G4 structure | planar surfaces | floor and desk-top residual SD (mesh first-hit points in the plane footprint at desk keyframes → robust plane fitted to pooled fused FFS points) compo ≤ baseline | a replaced plane scores ~0 SD by construction, so also report: plane-vs-measured bias and SD of fused points inside the footprint (if the fused points sit > 1 cm RMS off the replaced plane, G4 fails regardless). |
| G5 failures | hard objects | recorded, not pass/fail | count of objects rejected → "keep scan piece" (cable, chair, shiny/thin), and check that every rejected object's scan piece is in the output GLB (no hole). |

## Per-object accept rule (step 3, fixed now)
accept generated mesh ⇔ held-out median ≤ 1.0 cm AND held-out p90 ≤ 3.0 cm AND size error ≤ 5 %; else keep the baseline
scan piece (faces of the baseline mesh within 2 cm of the object's points, original w9 texture).
Generated textures are always discarded; accepted meshes and planes are re-textured only from real keyframe photos.

## v2 — revisions after the independent Fable review (2026-11-29 15:55, still BEFORE any run). These OVERRIDE the table above.
- Desk window = **24** keyframes 2539…2652 (not 22); IDs written to `region.json`.
- **Frozen object list = denominator** (`clicks.json`, 10 objects): chair_black, cable, gas_can_a, suitcase, printer_left,
  printer_right, power_strip, spool_desk, carton, projector. Hard set = exactly {chair_black, cable}. No object is dropped or
  swapped later; an object that fails any step counts as a fail / "keep scan piece".
- **G1 (replaces the self-defined visibility):** clicks by eye in 6 spread keyframes (2539, 2558, 2580, 2599, 2620, 2647), made
  before segmentation. The segmenter gets only the click of `prompt_kf`; G1 scores the other clicks: tracked = the mask with the
  object's ID contains the click (±3 px) and no other ID owns it. Per object ratio = hits / scored clicks. Pass: ≥ 80 % of the 10
  objects have ratio ≥ 70 %. The click-free coverage (mask present in kf) is reported too.
- **G2 held-out = independent depth:** fit on fused FFS (`ffsonly_ba2/fused`, which is multi-view fused across neighbouring
  keyframes, so even/odd is NOT independent); evaluate on `eval2/ref/gold_ffs.npz` (old-run FFS on VIO-anchored pairs, in nobody's
  training set; 480×270) lifted with ba2 poses, inside the object mask (eroded 3 px). Report gold→fused distance on the same pixels
  as the depth-noise floor.
  Two-way: (a) gold point → mesh median ≤ 1.0 cm and p90 ≤ 3.0 cm, (b) visible mesh samples (faces visible from desk kfs) →
  nearest gold/fused point median ≤ 1.0 cm, (c) free space: share of object-mask pixels where the fitted mesh's depth is > 2 cm
  in front of gold depth ≤ 5 %. **Size error (measured extents) is consistency only, reported, NOT pass/fail** (scale is fitted to
  the same depth; no tape measure; depth axis one-sided). G2 pass: ≥ 60 % of the 8 non-hard objects accepted.
  Robust ICP fixed now: isotropic scale, init = PCA/bbox alignment over 24 axis permutations/flips + yaw sweep, trimmed (keep the
  80 % closest), max 60 iterations; scoring uses untrimmed held-out points.
- **G3:** all desk-window partner frames (src == "ba", not keyframes, no subsampling) and all 24 keyframes. K / valid mask from
  ba2 `dump_ba/cams.npz`; photos from `w1/ba3/cache/rec/*.jpg` (same images the ruler uses); poses = ba2 `poses_all.npz`.
  Gates: (i) psnr_common paired diff ≥ −0.5 dB (user threshold) AND ≥ −2·se, (ii) hit_share inside projected R compo ≥ baseline −
  1 %, (iii) psnr on the union hit mask with misses counted black ≥ baseline − 0.5 dB. Per-object-mask PSNR reported.
  The 0.068 dB floor is a whole-recording 2DGS seed swing and does NOT transfer; the per-frame paired se of this window is the
  noise to read against. Confound stated: baseline texture = w9 f2 (all kf), compo re-texture = new code on desk keyframes, so a
  difference mixes geometry and texturer; a second baseline (baseline geometry re-textured with the compo texturer) is made if time allows.
- **G4 (replaces self-scoring):** plane fitted on fused points of even keyframes; scored on gold points (independent) inside the
  plane footprint: RMS point→surface for BOTH baseline mesh and compo plane on the same points. Pass: compo ≤ baseline. < 2000
  gold points in a footprint → "not measurable".
- **Region R:** world frame of ba2 cams; box = 2–98 percentile of fused points of the 24 desk kf with Z ≤ 4 m, + 10 cm margin.
  Compo GLB inside R = accepted objects + planes + the baseline remainder (all other baseline faces in R with their w9 texture).
- **Seed repeat:** generation run with seed 0 and seed 1; accept/reject flips reported.
- **Saved artifacts:** masks (png per kf/object), per-object fused/gold points (npz), scan piece (ply), raw generated mesh (glb),
  fitted Sim3 (json), per-object metrics json with inputs + time, both GLBs, renders. Share of compo surface in R never seen by a
  desk kf reported. Eye checks: fixed views, done by a second agent where possible.

## Not done / known limits (stated before running)
- No tape-measure ground truth → G2 size is consistency with our own depth, not absolute truth.
- Unseen faces (backs, undersides) are invented by the generator; they are not judged by any ruler here.
- G3 partner frames sit a few cm from keyframes, so "held out" is weak.
- Model licences allowed: SAM 3 / SAM 2.1 (SAM licence / Apache-2.0), TRELLIS v1 (MIT) or TripoSG (MIT code, weight licence checked).
  Not used: Hunyuan3D, FoundationPose, SpatialLM, SceneScript, GEN3C, SAM 3D Objects.

## v3 — amendment after step 2 (lift), 2026-11-29 16:10, BEFORE any generation or fit
Found in `obj/lift.json`: measured depth does not cover every frozen object (fused FFS stops ~3 m; gold FFS is sparse, ~1.5 % of pixels).
gold points inside the eroded masks: chair 0, cable 0, gas_can_a 0 (no fused depth at all, no baseline face in R either), suitcase 0
(fused 810), printer_right 58, power_strip 848, carton 794, spool_desk 922, projector 1485, printer_left 5015.
Rule fixed now: an object with < 300 gold points is **"not measurable on the independent ruler"** → it cannot be accepted (keep scan
piece) and counts as a G2 fail; for it a secondary, NOT independent number is reported (fused points of odd desk kf after fitting on
even desk kf). An object with < 200 fused points is not fitted at all. Nothing else in the gate changes. Masks used downstream = `seg2`
(extra points only on the prompt kf, `prompts_extra.json`); the G1 verdict stays on `seg` (run 1). seg run 1 had a bug: reverse
propagation started at frame 0 (no effect on frames ≥ the prompt frame; projector prompt at frame 5); fixed for seg2.
Gold depth is rescaled by one global factor 1/(1−0.0059) (median gold−fused relative offset over all 24 desk kf, `region.json`).
