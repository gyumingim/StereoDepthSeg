# c20 - B01 densification cap 2.5M -> 4M, tested directly on the twin maps (written 2026-11-30 16:31:18 ORCH v5, BEFORE running)
Origin: backlog B01 (rank 1). base_s0 / twins hit the 2.5M Gaussian cap at step ~4300 of 30000 (summary capped_at_step 4300), after
which growth stops for good (gsm_train: grow_grad2d = inf). Fine texture (floor pattern, drawer labels) may lack Gaussians.
One change: --max-gs 4000000 (4M, not 5M: gpu_guard caps torch at 11.9 GB; twin0 used 6.3 GB at 1.9M, estimate ~10 GB at 4M).
Arms: c20t0 = twin0 args + --max-gs 4000000 (seed 0, same --hold-frames); c20t1 = twin1 args + --max-gs 4000000 (seed 1).
Lessons applied (c14 / c14t): G1 alone can reward fitting near training frames -> on-path candidates are judged on G2 (held 1-s chunks)
by training the candidate AS twins. Compared to its own twin (twin_s0 / twin_s1, v2/base/twin_s*_g2.json and v2/c14t/twin_s*.json):
PASS = in BOTH arms: G2 lpips lower by > 3 x 0.00084 AND G2 psnr_al not lower by > 3 x 0.047 AND >= 4 of 6 open chunks lpips better,
AND G3 (r_v2 score, all terms) not worse by 3 x seed SD, AND G1 (r_heldout, 161 frames) lpips/psnr not worse vs own twin, AND no eye
veto (blind side duel, r_duel_side.py, c20t0 vs twin_s0). Then a full-data run (base_s0 args + --max-gs 4000000) becomes the new
baseline candidate. Predicted (estimate): G2 lpips -0.003..-0.01, more Gaussians (~3.5-4M), ply ~2x (phone file unaffected: B14).
Mixed variables: none intended; the larger cap also changes when / whether opacity resets prune (same schedule).
