# c14t - G2 test of the c14x0 recipe (written 2026-11-30 14:42:53 ORCH v5, BEFORE running)
Origin: c14 verdicts (14:4x): the 2000-step refit effect repeats on seed 1 (c14 vs base_s1: G1 lpips -0.0067, psnr +0.67 dB, both > 3 SD);
c14x0 (refit with --exposure 0) is the largest G1 gain (lpips -0.0062, psnr +1.08 dB vs base_s0). G3 same for all arms. Per c14/GATE.md,
G1-only gains are NOT a promotion; the winning recipe must show G2 better on the twin maps.
Change (one, vs the twin maps): c14x0 recipe = --init-gs twinN/gs/gaussians.pt --steps 2000 --exposure 0, same --hold-frames as the twins.
Arms: c14t0 (twin0 init, seed 0), c14t1 (twin1 init, seed 1). Score: r_v2 g2 on the held chunk frames -> v2/c14t, vs twin_s0 / twin_s1.
Gate (fixed now): PASS = BOTH arms G2 lpips lower AND G2 psnr higher than their own twin, each by more than 3 x the twin-pair spread
(|twin_s0 - twin_s1| used as the only G2 noise sample, stated as weak), AND G3 not worse (r_v2 score on c14t0 vs twin_s0 seed SD rule),
AND no eye veto. If only one metric / one arm passes -> 'not proven', no promotion. Predicted (estimate): G2 psnr +0.3..+0.8 dB.
Mixed variables (stated before running): +2000 steps, exposure gain off, distortion/normal losses off, fresh Adam, lr means x0.01.

## Amendment 2026-11-30 14:46:10 (ORCH v5, BEFORE any c14t / c14x0r run; reason = 2 Fable checks of c14)
Both checkers: the c14 G1 gain is confounded with colour matching - G1/G2 render without per-image gain, base maps were trained with
--exposure 1, so a refit that bakes the average exposure into colour scores higher with no fidelity change (inference, r5_warp_err worse
in all arms fits it). Also floater rose 1.4-2.0 SD in all three regulariser-off refits (each "same").
Changes to the gate (replaces the PASS rule above):
- r_v2 g2 now scores only the 6 OPEN chunks (the old code also scored the 3 lock chunks on every call = lock box opened; fixed) and adds
  psnr_al = PSNR after a per-frame per-channel affine colour fit (exposure/tint removed). Raw psnr is reported only.
- PASS = in BOTH arms vs their own twin: G2 lpips lower by > 3 x 0.00084 (G1 seed SD floor) AND psnr_al higher by > 3 x 0.047 dB,
  AND at least 5 of 6 open chunks better in lpips, AND G3 floater not worse (3 x seed SD) in both arms (G3 scored for both arms),
  AND no eye veto. Anything less = "not proven", no promotion.
- Control arm c14x0r (base_s0 init, --exposure 0 --refit-reg 1, 2000 steps): separates exposure-off from regulariser-off. Record only
  (G1 + G3); if c14x0r keeps the G1 psnr gain but not the floater rise, the next follow-up uses --refit-reg 1.
- Extra mixed variable not listed above: with --init-gs the means lr also decays x0.01 over the 2000 steps (ExponentialLR).
