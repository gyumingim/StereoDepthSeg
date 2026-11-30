# c14 - separate the c08ctl effect (2000-step refit of a finished map) (written 2026-11-30 v4, BEFORE running)
Origin: c08ctl (2000-step refit of base_s0, no pruning) gave G1 LPIPS -0.0055 and PSNR +0.63 dB (> 3 seed SD) with G3 same. Fable check (a)
listed the mixed variables: (1) +2000 steps, (2) per-image exposure gain restarted from 0 (not stored in gaussians.pt), (3) 2DGS distortion /
normal-consistency losses OFF (step counter restarts at 0, they start at 3000 / 7000), (4) fresh Adam state, means lr x0.01, no densification.
Hypothesis: part of the c08ctl G1 gain is a real fidelity gain that will also show in G2 (held-out chunks, twin maps) - not only the
viewer-free exposure absorption.
Arms (2000 steps each, same as c08ctl unless named; one change per arm vs c08ctl):
- c14     = c08ctl recipe on base_s1 (--seed 1, init base_s1): seed-1 repeat of the c08ctl effect.
- c14x0   = c08ctl recipe on base_s0 with --exposure 0 (no per-image gain during the refit).
- c14reg  = c08ctl recipe on base_s0 with --refit-reg 1 (new flag, off by default: distortion + normal losses ON from refit step 0).
Ruler: RULER_v2 unchanged (G1 r_heldout, G3/G4/R5 r_v2 score; 5 seeds; 3 x SD). G1-only gains are NOT a promotion (RULER_v2). A promotion
needs G2 better: the winning recipe is then applied to twin0 / twin1 (--hold-frames) and judged with r_v2 g2 against BOTH twins.
Predictions (estimate): c14 G1 better again (same direction as c08ctl); c14x0 keeps most of the gain if it is not the exposure;
c14reg keeps G1 and lowers needle / floater slightly.
Stop rule: if c14 (seed repeat) is not G1-better, the c08ctl effect is noise/one-off -> drop the branch.
