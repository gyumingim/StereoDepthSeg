# c25 - rolling-shutter zero-minute test (written 2026-11-30 21:16:11 ORCH v6, BEFORE any computation; CPU only, no training)
Origin: provenance audit 11-30: sensor rolling-shutter skew 6.54 ms is never corrected; estimate 3-4 px top-to-bottom in rotation chunks.
Test: from the recording's gyro (or, if no gyro stream, from BA/VIO pose differences between neighbouring frames) compute per keyframe the
angular rate and the image shift between the first and last row = rate x 6.54 ms x focal (px at the 960-wide training size).
Fixed rule: if >= 10 % of the 494 keyframes have a shift > 1.0 px -> open a correction cycle (gate to be written then);
if < 10 % -> drop rolling shutter for 121801. Also reported (not gating): the same share for the frames of each G2 chunk, median and p90.
Stated assumption to verify in the result: 6.54 ms is the full-frame readout at the recorded mode, and which axis rows run along.
