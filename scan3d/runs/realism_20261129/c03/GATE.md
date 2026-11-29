# c03 — ladder rung 2: + MCMC densification + antialiased rasterization (written before running)

Hypothesis: MCMC (gsplat MCMCStrategy, relocation of dead Gaussians, noise exploration) removes floaters / blobs and antialiased
(Mip-Splatting 2D filter, gsplat rasterize_mode "antialiased") removes aliasing/stair edges, so off-path and on-path views look cleaner.
Change vs rung 1 (c02 config): `--strategy mcmc --antialiased 1` (on top of `--surfel 0`). The plan defines this rung as ONE step
with two parts (mixed variable, stated). MCMC recipe = gsplat simple_trainer defaults: cap_max = --max-gs after the area cap
(same Gaussian budget as the baseline), refine 500..25000 every 100, noise_lr 5e5, opacity_reg 0.01, scale_reg 0.01; init unchanged.
Run: `scan3d/realism/run_c.sh c03 "--surfel 0 --strategy mcmc --antialiased 1"`.
Compared vs the CURRENT baseline (base_s0, or c02 if c02 passed) with the RULER.md gate; also reported vs c02 for attribution.
Prediction: LPIPS better than c02 (estimate); open whether it beats the baseline.
