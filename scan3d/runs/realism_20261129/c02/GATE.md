# c02 — ladder rung 1: display splat 2DGS -> 3DGS (written before running)

Hypothesis: for viewing, plain 3DGS (gsplat `rasterization`, DefaultStrategy) gives sharper, more natural novel views than the 2DGS
surfels of the baseline (2DGS trades novel-view quality for clean surfaces; 2DGS paper table, estimate). Mesh/skeleton layer unchanged.
Exactly one change: `--surfel 0` (everything else = baseline ffsonly_ba2/b/gs args, seed 0; see `train_args.txt`).
Side effects of the same switch (stated, not separate changes): no 2DGS normal/distortion losses; aniso penalty acts on 3 axes
instead of 2; densification gradient key = 3DGS default.
Run: `scan3d/realism/run_c.sh c02 "--surfel 0"` (train, heldout, views, export). ~35 min GPU (estimate).
Ruler: RULER.md (R1 + R2), vs baseline base_s0; floors from c00 (base_s0 vs base_s1 on R1).
Gate: RULER.md template (LPIPS <= −2 floor with z <= −2, or PSNR >= +0.3 dB with LPIPS <= +floor; PSNR >= −2 floor_PSNR;
off-path eye check not worse in >= 5/6).
Prediction: PASS on LPIPS (estimate); risk: more floaters off-path (3DGS has no surface prior).
