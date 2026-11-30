# c17 - N3 close-up duel: textured mesh vs splat at 30-60 cm (written 2026-11-30 14:49:03 ORCH v5, BEFORE any code/run; user-approved 11-30)
Question: up close (walls, cabinets), does the textured FFS mesh (ffsonly_ba2/b/tex_121801_ffsonly2.glb) look better than the splat
(base_s0)? 12 fixed close-up poses: from 12 evenly spaced path keyframes, cast a ray along the view axis (and +-60 deg yaw if no hit within
2 m) to the FFS mesh, place the camera 0.30-0.60 m from the hit along the surface normal, looking at it; same K as the ruler. Poses saved
to c17/poses.npz before any render. Mesh render = CPU raycast + barycentric texture lookup (no window); splat = gsplat render.
Judge: an independent agent (not the builder), blind, left/right randomised per pair, plus 2 control pairs (identical images; one image
blurred) - if a control is judged wrong the duel is void.
Rule: >= 9 / 12 "mesh better" -> "mesh up close" becomes a viewer candidate (user picks in the morning page). Else keep B11 (viewer
limits near surfaces). No promotion of any map from this cycle.
