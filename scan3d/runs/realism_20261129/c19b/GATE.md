# c19b - person masking, wider masks (written 2026-11-30 16:20:28 ORCH v5, BEFORE run). Branch "person masking" = fail 1/2 (c19).
Origin: c19 FAIL: eye 8/12 masked better (gate 9/12), G1 no-person psnr -0.22 dB (cause unknown, far from masks), floater borderline.
The blind judge saw a solid seated person left in several views -> detections missed (score < 0.5) / boxes too tight.
One change vs c19: masks from every c18 person box with score >= 0.3 and area >= 0.2 %, dilated 25 % (MASK_SCORE=0.3 MASK_AREA=0.002
MASK_DIL=0.25 in r_c19_masks.py). Training args = c19 (base_s0 args + --img-masks c19b/masks), seed 0.
Gate: identical to c19/GATE.md (no-person G1 no-worse, G3 no-worse, blind eye >= 9/12 masked better with no new hole veto, then seed 1).
Also recorded (not gating): masked pixel share, and whether the c19 no-person psnr drop repeats (if it repeats with a similar size, the
masking itself costs fidelity; if not, c19's drop was trajectory noise).
If c19b fails, the branch stops (2/2).
