# c37 - safety checks before OFFERING the viewer option accumExtSplats (written 2026-12-01 03:55:59 ORCH v7 Fable lead, BEFORE its script exists)
Background: c36 - Spark option accumExtSplats: true (default false) gave base_s0 +0.2782 dB / -0.0035 lpips vs the photo at the 24 GV poses.
My pre-set line for "viewer candidate" was +0.28 dB AND -0.0017 lpips: PSNR missed it by 0.002 dB, so by the c36 gate it is NOT a viewer
candidate and nothing becomes a default. The line is not moved. But the option costs nothing, is reachable by a URL parameter that
walk2.html already accepts (opt=), and the user decides what the viewer shows - so this cycle only checks whether it is SAFE to show the
user the link next to the numbers. It does not promote anything.
Checks (base_s0 viewer file unless noted; S0 = defaults, S4 = S0 + opt={"accumExtSplats":true}):
 C1 side views: the 12 view_compare poses (6 on-path, 6 side; no photos) captured with S0 and S4 -> an independent Fable look at the 6
    side pairs: S4 "not worse" in all 6 (new artefacts, banding, holes) - any clear new defect = not offered.
 C2 speed: headless fps (same protocol and script as v12 check C4) S4 not lower than S0 by > 10 % (mean) and 1 % low not lower by
    > 15 %; 2 repeats each.
 C3 replication reading (no line; reported to the user): the same S0 / S4 pair on c05b (the user pick candidate) at the 24 GV poses.
 C4 phone path: the page non-desktop branch loads without extended splats (EXT false) - record what the option does there by reading
    the page code; if it cannot be said from code, the link is labelled "PC only, phone untested".
DECISION (fixed now): C1 and C2 hold -> the morning page gets ONE link "viewer with brighter highlights (option)" with the measured
numbers incl. the near miss and C3; walk2.html and walk2_dev.html defaults stay unchanged until the user says so. C1 or C2 fails -> not
offered; recorded in the backlog.
Limits: on-path poses next to training photos for the numbers; side views judged by eye only; headless iGPU fps. Licence: Spark MIT.
