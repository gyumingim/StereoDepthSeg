# c02t - ladder rung 1 as twins: display splat 2DGS -> 3DGS (written 2026-12-01 00:34:37 ORCH v7 Fable lead, BEFORE running; replaces the never-run
# c02/GATE.md which used the retired RULER.md)
Hypothesis: plain 3DGS gives sharper novel views than 2DGS surfels (2DGS trades view quality for clean surfaces). Never tested here.
One change: --surfel 0. Arms: c02t0 = twin0 args + --surfel 0 (seed 0), c02t1 = twin1 args + --surfel 0 (seed 1); scored as c02_s0 / c02_s1.
Side effects of the same switch (stated, not separate changes): no 2DGS normal / distortion losses; aniso penalty on 3 axes; densification
gradient key = 3DGS default.
Gate: GATE_T1.md as written (frozen noise). Judge: realism/r_jt1.py c02 v2/c02 c02t0/heldout.json c02t0/verdict_c02.json.
Ruler caveats named now: (1) G3 'needle' is defined on 2 surfel axes for 2DGS and on 3 axes for 3DGS -> not like-for-like; the needle guard
is reported but a needle-only guard failure goes to an independent look at the side renders instead of an automatic fail (fixed now).
(2) hole / floater / behind use each rasterizer's own expected depth. (3) The frozen noise comes from 2DGS seed pairs.
Not run at 10k: the c24 screen (if adopted) was validated on 2DGS changes only.
If T1 passes: BEFORE any full map / GV, the viewer path must draw 3DGS (r_export writes the 3rd scale as 0 and walk2 surfelize() zeroes
it; ?gs=3d exists) - export flag + GV control (Spark vs gsplat >= the 2DGS level of 36 dB) as its own gated step. A T1 pass alone
promotes nothing. If T1 fails on the primary: rung closed for this recording (MCMC c03 stays a separate rung).
Prediction (estimate): G2 lpips -0.003..-0.008, floater worse; 35 % chance of a T1 pass. Licence: gsplat Apache; FFS depth = research only.

## AMENDMENT 2026-12-01 00:42:05 (ORCH v7, BEFORE the runs start; after an outside Fable critic)
Tie rule added: Spark loses about +0.004 lpips / -0.57 dB on surfel exports (c22), the size of the T1 line, and that loss may differ for
3DGS. So if the primary is NOT met but the mean G2 d_lpips is within +-3 x SD_G2 (|d| < 0.0044) and no guard other than needle fails, the
rung is NOT closed on gsplat numbers alone: a 3DGS export + GV comparison (c02_s0 vs twin... full-map question stays open) is specified
as its own gated step first. A clear loss (mean d_lpips > +0.0044) or a floater-guard failure closes the rung as written.
Code-drift note: twins were trained on the ~14:00 gsm_train.py, this run uses the current file; control run twin0r (same args as twin0,
current code) is queued before c02t and judged by twin0r/GATE.md.

## ADDENDUM 2026-12-01 02:38:48 (ORCH v7, BEFORE c02t0 starts; from the twin0r control)
A same-seed re-run (twin0r) differs from twin0 by +0.0045 lpips = GPU run-to-run noise; seeds do not pair runs. Forward-only extra condition,
it can only make passing harder: c02 passes only if (i) T1 as written holds AND (ii) mean G2 open lpips of the two c02 arms minus the mean of
the four baseline runs (twin_s0, twin_s1, twin_s2, twin0r) < -0.0047 (3 x pooled SD 0.00179 incl. twin0r x sqrt(1/2 + 1/4)).
The tie rule uses the same pooled-baseline difference (|d| < 0.0047).
