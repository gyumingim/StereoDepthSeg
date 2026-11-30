# c15 - N1 floater ruler "opacity mass off the FFS mesh" (written 2026-11-30 14:49:03 ORCH v5, BEFORE any code/run; user-approved 11-30, ideas/fable_tweets_20261130.md)
Hypothesis: a render-free floater measure is less noisy than G3 floater: fm5 = sum(opacity x surfel area) of Gaussians whose centre is
> 5 cm from ruler_v2/ffs_mesh.ply, divided by the same sum over all Gaussians inside the mesh bounding box (+10 cm). Also recorded: fm5
counting opacity only, and fm10 (> 10 cm). CPU only (open3d RaycastingScene.compute_distance), no training.
Maps: base_s0..s4 (5 seeds), known-bad = base_s0 + synthetic floaters (2 % of Gaussians copied, moved 10-30 cm in a random direction,
numpy seed 0, written to c15/bad_floaters.pt), and record c08 (pruned map, expected lower) and c14x0.
Adopt (as a RECORD metric next to G3, not a gate; old verdicts unchanged) only if: 5-seed SD (ddof 1) <= (bad - base_s0) / 3, AND c08 <= base_s0.
Otherwise: drop N1. Known limit stated now: FFS-empty areas (white walls without FFS depth) also count as "off mesh", same bias as G3.
