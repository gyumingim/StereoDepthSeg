# c21 - slower densification at the same 2.5M cap (written 2026-11-30 20:32:24 ORCH v5, BEFORE running). Branch B01 "more/better-placed Gaussians" = fail 1/2 (c20).
Origin: c20 (cap 4M) hit the cap at step 6700 and added floaters; the c20 checker suggested keeping the 2.5M cap but spreading growth so
the cap is reached later (~15000), i.e. testing WHEN/WHERE Gaussians grow, not how many. Base twins hit 2.5M at step 4300.
One change: --grow-grad2d 0.0004 (gsplat DefaultStrategy default 0.0002; new gsm_train flag, off by default). Trained as twins:
c21t0 = twin0 args + flag (seed 0), c21t1 = twin1 args + flag (seed 1).
Rule (forward-only simplification after the 17:00 process critique: one primary "better" + at most three no-worse terms; the chunk count is
REPORTED, not gated): PASS = both arms G2 lpips lower than own twin by > 3 x 0.00084, AND G3 hole/floater/needle not worse (3 x seed SD),
AND G1 lpips/psnr not worse vs own twin, AND G2 psnr_al not lower by > 3 x 0.047. Judge: realism/r_jtwin.py c21t v2/c21 c21t0/heldout.json
c21t0/verdict_c21.json 0  (last arg 0 = no chunk-count gate). Record capped_at_step. If c21 fails, branch B01 stops (2/2).
Predicted (estimate): cap reached later, fewer floaters than c20, G2 +-0.
