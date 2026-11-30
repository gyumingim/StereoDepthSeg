# c27 - train without the per-photo exposure module (--exposure 0), twins (written 2026-11-30 21:16:11 ORCH v6, BEFORE running)
Origin: provenance audit 11-30: exposure time and ISO are fixed for the whole recording; only AWB drifts slowly (<= 1.2 %/frame). Yet the
baseline trains with --exposure 1 (per-photo RGB gain + offset), which is NOT exported: the viewer shows the map without it. In G2 chunk 1
the render is ~25 % brighter than the photo and the module presses neighbouring training photos to ~0.91x. c14x0 (refit, exposure off)
gained +1.08 dB G1 but its refit did not generalise (c14t) - a different question from training 30k steps without the module.
One change: --exposure 0. Arms: c27t0 = twin0 args + --exposure 0 (seed 0), c27t1 = twin1 args + --exposure 0 (seed 1); scored as c27_s0 / c27_s1.
Gate: GATE_T1.md as written. Judge: realism/r_jt1.py c27 v2/c27 c27t0/heldout.json c27t0/verdict_c27.json.
Extra fixed readings (not gates): G2 raw psnr per chunk (chunk 1 especially), psnr_al - psnr gap (should shrink if the module was the cause).
Risk named now: without the module the slow AWB drift is baked into colour blotches / floaters -> the floater guard and LPIPS decide.
If T1 passes: full maps seed 0/1, guards, GV (c22) - GV matters most here because this change targets exactly the viewer look.
Prediction (estimate): raw PSNR up in chunk 1, LPIPS within noise; 40 % chance of a T1 pass.
