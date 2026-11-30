# c05b - cleaned MoGe fill (written 2026-11-30 15:51:22 ORCH v5, BEFORE any code/run). Branch "AI depth fill" = fail 1/2 (c05).
Origin: c05 FAIL (G3 floater 0.107 -> 0.179). Fable check: 20.5 % of MoGe fill pixels violate free space seen by FFS in keyframes +-6/+-12
(FFS control 1.5 %); per-view median scale only, no shift term -> scale error.
One change vs c05 (input only, training args identical to c05): inputs/fused_moge_b = (1) per-view robust scale + shift fit of MoGe depth
to FFS depth on the FFS-valid pixels of that view (least squares on inverse depth or depth, Huber/trimmed), (2) drop every fill pixel that
fails a cross-view FFS free-space check (reprojected into keyframes +-6, +-12: in front of FFS depth there by > max(3 cm, 3 %)) or that
has no testable neighbour view, (3) keep z <= 6 m and the c05 edge rule. Record the kept fill share and the violation rate after cleaning.
Gate (fixed now, RULER_v2 unchanged): PASS needs G3 NOT worse than base_s0 (3 x seed SD, all G3 terms incl. floater) AND G1 lpips and psnr
not worse AND hole not worse AND blind eye side-view duel (same 16-pair design as c05/duel, 2 controls) c05b >= base in count, no
invented-object veto. Report the 3 side poses 186/189/190 separately. A PASS is then tested on twins (G2, rule of c14t0 amendment) and
seed 1 before any promotion. If G3 is still worse -> branch "AI depth fill" stops (2/2).
