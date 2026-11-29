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

## Not done / known limits (stated before running)
- No tape-measure ground truth → G2 size is consistency with our own depth, not absolute truth.
- Unseen faces (backs, undersides) are invented by the generator; they are not judged by any ruler here.
- G3 partner frames sit a few cm from keyframes, so "held out" is weak.
- Model licences allowed: SAM 3 / SAM 2.1 (SAM licence / Apache-2.0), TRELLIS v1 (MIT) or TripoSG (MIT code, weight licence checked).
  Not used: Hunyuan3D, FoundationPose, SpatialLM, SceneScript, GEN3C, SAM 3D Objects.
