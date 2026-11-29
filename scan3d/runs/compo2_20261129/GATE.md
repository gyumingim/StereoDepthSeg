# compo2_20261129 — acceptance gate (written 2026-11-29, BEFORE any run of this experiment)

Goal: find what can replace the failed "free TRELLIS generation" of `runs/compo_20261129` (G2 seed 0: 0/8 accepted).
Three arms on the SAME 121801 desk area, scored with the SAME ruler as `runs/compo_20261129/GATE.md` (v1+v2+v3) and the
(b) fix of `compo/c4b_bfix.py`. Research basis: `scan3d_handoff/ideas/research_compositional_more_20261129.md` §5 rank 1–3.
121801 is frozen; no old run or file is modified (compo_20261129 is read only; its texturer / scorer / judge code is imported or
copied, never edited). n = 1 recording, 1 run. M1/M2 deterministic; M3 seed 0 decides, seed 1 only reports flips.

## Fixed inputs (identical to compo_20261129)
- Desk window: 24 keyframes 2539…2652 (`runs/compo_20261129/region.json`), region R from the same file.
- Objects (frozen denominator, `clicks.json`): chair_black, cable, gas_can_a, suitcase, printer_left, printer_right, power_strip,
  spool_desk, carton, projector. Hard = {chair_black, cable}. G2 denominator = the 8 non-hard objects.
- Masks = `compo_20261129/seg2/labels`; per-object fused (fit) and gold (held-out) points = `obj/<name>/points.npz`;
  gold scale = `obj/lift.json` gold_scale; scan pieces = `obj/<name>/scan_piece.npz`; planes = `planes/planes.npz/json`.
- Held-out photos: the same 34 desk-window partner frames (+ 24 keyframes reported, not held out), `c8_photo.py` rule.
- Consequence fixed now (from lift.json): objects with < 300 gold points are "not measurable" and cannot be accepted
  (chair_black 0, cable 0, gas_can_a 0, suitcase 0, printer_right 58). Only printer_left, power_strip, spool_desk, carton,
  projector can be accepted, so **G2 pass (>= 60 % of 8, i.e. >= 5) needs all 5 measurable objects accepted** in an arm.
  gas_can_a has no fused depth -> no arm can build it (keep scan piece / nothing).

## Arms
- **M1 measured hull** (no generation). Per object, voxel 4 mm in a gravity-aligned box (yaw = min-area rectangle of the fused
  points on the floor plane, extent = 2–98 % of fused points + 3 cm margin). Field from the 24 desk kf (fused FFS F==1, ba2 poses):
  TSDF (trunc 2 cm) from depth pixels inside the object mask; silhouette carving: a voxel is carved when in >= 2 kf it projects
  inside the image, outside the 2 px-dilated mask, and is not occluded (occluded = fused depth there is > 2 cm nearer, or the
  pixel has no depth and belongs to another object's mask). Field: carved -> outside; TSDF observed -> mean TSDF; else -> inside
  (unseen interior/back fill). Objects resting on the desk/floor plane (2nd-percentile height within 5 cm of it) are cut at that
  plane. Gaussian blur sigma = 1 voxel, marching cubes at 0, largest component, Taubin smoothing 10 iterations, <= 30k faces.
- **M2 primitive code.** No Anthropic API key is configured on this machine (checked: env var absent in Windows and WSL), so no
  VLM; deterministic primitive fitting. Candidates in the gravity frame, initialised from the M1 hull's gravity-aligned box:
  box, chamfered box (chamfer = min(8 % of the smallest side, 1.5 cm)), upright cylinder, horizontal cylinder along each of the
  two box axes. Cost J = median(fused point -> primitive surface, cm) + 2 x (1 - mean mask IoU over the 24 desk kf, 240x135
  ray-cast silhouette vs seg2 mask). 3 rounds of render-vs-mask comparison (coordinate descent over centre xyz, the 3 sizes, yaw;
  steps 1 cm / 3 deg halved each round), a move is kept only if J drops. Clamp (LiteReality-style): sizes within +-15 % of the
  initial measured extents, centre within 5 cm of the initial centre. Best candidate = lowest J.
- **M3 shape-locked TRELLIS v1** (MIT, image-large, already installed). The M1 hull is placed in TRELLIS's unit cube (z-up = world
  up, longest side = 0.95), voxelised to 64^3 occupied voxels (surface shell + interior of the hull) as coords, and only stage 2 is
  run: `sample_slat(cond, coords)` with the object's same 4 RGBA crops (`obj/<name>/crop_*.png`, multi-image stochastic mode,
  default steps), then `decode_slat(..., ['mesh'])`. The mesh is mapped back with the inverse of the same placement (no ICP, no
  scale fit: geometry stays locked to the measurement). Generated colours discarded. Seeds 0 (decides) and 1 (flip report). The
  API split is clean (`trellis_image_to_3d.py` sample_sparse_structure / sample_slat / decode_slat). If the coordinate convention
  cannot be verified (decoded mesh vs input voxels, median offset <= 1 voxel), M3 is reported as "skipped".
- All arms: built for every object with >= 200 fused points (9 objects; gas_can_a skipped). Hard objects are built and scored for
  information but cannot count for G2.

## Texturing (one method for every arm and for the baseline re-score)
`compo/c6_texture.texture_mesh` rule unchanged (xatlas, texel 2.5 mm, top-4 views by cos^2/dist^2, first-hit visibility 1 cm, real
desk-keyframe photos, no gain), copied into compo2 with only the output path changed. Maps judged:
- `B_w9` = baseline R crop with its original w9 texture (= compo_20261129 ruler, continuity only; texturer differs).
- `B_tx` = baseline R geometry re-textured with the compo texturer (visibility scene = baseline). **Primary reference.**
- `P_tx` = planes (re-textured) + remainder (B_tx texture on the faces not replaced) — "planes only", isolates the object effect.
- `<arm>_acc` = P_tx minus the scan pieces of the arm's accepted objects + those objects re-textured. (0 accepted -> = P_tx.)
- `<arm>_all` = same but with every built object of the arm (diagnostic only, not a gate; shows the method's look).
- `compo2` = final assembly (below).
Remaining mix stated: the remainder keeps B_tx texels computed with baseline-geometry visibility.

## Criteria per arm (same thresholds as compo_20261129 v2/v3)
| id | criterion | pass |
|---|---|---|
| G1 | same segmentation (seg run 1 verdict) | carried over: 8/10 (pass, margin 0) — not re-run |
| G2 | per object accept <=> >= 300 gold pts AND (a) gold->mesh median <= 1.0 cm and p90 <= 3.0 cm AND (b, fixed: no mask limit) visible mesh samples -> nearest fused+gold point median <= 1.0 cm AND (c) gold free-space violation <= 5 % | >= 60 % of 8 non-hard accepted |
| G3 | 34 held-out partner frames, `<arm>_acc` vs `B_tx`: (i) psnr_common diff >= -0.5 dB and >= -2 se, (ii) hit_share_R >= B_tx - 1 %p, (iii) psnr_union_black diff >= -0.5 dB. Also reported: vs `B_w9`, vs `P_tx`, `_all` variants, keyframes, per-object kf PSNR | all of (i)–(iii) |
| G4 | planes unchanged from compo_20261129 -> carried over (desk: plane+remainder 0.417 vs 0.706 cm, plane alone 1.15 cm; floor not measurable) | carried over, "not confirmed" |
| G5 | rejected objects keep their scan piece, no hole | recorded |
Arm pass = G1 and G2 and G3 (G4 is common to all arms). Also reported per object: (a)/(b)/(c) for the baseline scan piece alone
(same scorer) as context.

## Final assembly `121801_compo2`
Per object: among arms whose seed-0 result is accepted, the one with the lowest (a) gold->mesh median; else keep the scan piece.
GLB = planes + chosen objects + remainder, all with the compo texturer (B_tx remainder). Judged with the same G3.

## Independent check before the verdict
One read-only Fable agent compares the numbers on the page / verdict with the json files and this gate. Only findings that
hold up are applied; changes after it are listed.

## Known limits (stated before running)
- No tape measure; held-out depth (gold FFS) is sparse (about 1.5 % of pixels) and covers 5 of 8 non-hard objects only.
- M1 backs/undersides are unseen hull fill (blunt), not judged by any ruler. M2 primitives can't represent open frames / curves.
- M3: TRELLIS stage 2 was not trained on externally supplied coords (추정: results unknown).
- Partner frames sit a few cm from keyframes -> "held out" for G3 is weak.

## v2 — amendment 2026-11-29, still BEFORE any run (M3 voxel shell)
TRELLIS v1 training voxels are the **surface shell only** (`dataset_toolkits/voxelize.py`: open3d
`VoxelGrid.create_from_triangle_mesh_within_bounds`, voxel 1/64, index = grid_index; `sparse_structure.py`:
coords = (position + 0.5) * 64). M3 therefore uses exactly that voxelisation of the placed M1 hull (shell only, no interior),
replacing "surface shell + interior" above. Nothing else changes.

## v3 — amendment after M1 v1 was built AND scored (2026-11-29). Stated honestly: the v1 G2 numbers were already seen.
M1 v1 result (kept and reported as is): 0/8 accepted. Diagnosis on **construction data only** (fused points + seg2 masks, not gold):
the v1 hull does not contain its own input points — spool_desk fused→hull median 8.1 cm (thin flanges vanish under the sigma-1
blur, the largest component is a spurious blob); projector: 39 % of its fused points carved because seg2 masks are empty/partial
in kf 2539–2583 (any 2 bad masks carve real object). Change (rule only, no threshold touched): **M1 v2** = carve only when carve
votes >= 2 AND carve votes > views that see the voxel inside the dilated mask (majority), blur sigma 0.5 voxel. Everything else
identical. v2 is scored once on the unchanged ruler; no further M1 change after that. M2 and M3 use M1 v2 as their input
(initial box / voxel shell); M1 v1 stays in the tables as "M1 v1 (gate rule)". A construction check (fused→mesh median,
NOT held out) is reported for both.
