# c05 — AI depth prior on FFS-empty pixels only (backlog #3; written before running)

Hypothesis: white walls / ceiling / aisle where FFS has no depth get floaters and holes; a WEAK MoGe-2 depth target on exactly those
pixels (FFS pixels keep FFS) holds them on a surface, so the map looks more solid and natural off-path, without hurting held-out photos.
Model: MoGe-2 `Ruicheng/moge-2-vitl-normal` (HF card licence MIT; code MIT) — depth already computed on the same 494 keyframes
(`depth_moge_n`, 11-25). DA3 is NOT used (our only DA3 run is DA3-LARGE-1.1 = non-commercial). MapAnything not needed.
Input: `scan3d/realism/r_fuse_moge.py` -> `runs/realism_20261129/inputs/fused_moge` (F=1 FFS unchanged; F=2 = per-view median-scaled
MoGe depth on FFS-empty valid pixels, z <= 6 m, edge-inconsistent pixels dropped).
Change: `--fused <fused_moge>` on top of the best display config so far (the current baseline config); fill pixels use the existing
`--fill-w 0.1` weight (baseline value, unchanged). Mixed effect stated: the init also back-projects the fill pixels (gsm_train rule:
init from all finite fused depth), so the new depth adds init points in empty regions AND a weak loss.
Gate: RULER.md template vs the current baseline. Extra eye focus (Fable eye check): white-wall / ceiling / floor off-path views.
Generative-invention rule does not apply (depth prior, no image generation).

## Amendment 2026-11-30 10:30:52 (before running; RULER v2 adopted 07:50)
The gate above (RULER.md v1 template) is replaced by the RULER_v2 promotion rule: Ruler: RULER_v2.md (sha256 prefix 44a1c971aef0b2f4), artefacts ruler_v2/SHA256.json (checked by every score call). Noise: 5 baseline seeds (SD_X),
better / worse = |diff| > 3 x SD_X. Promotion = (G3 better OR G2 better) AND G1 no-worse AND no eye veto; repeated on seed 1 in the same
direction. Stacks on the last PROMOTED baseline only (now base_s0 unless a cycle before this one was promoted - then this GATE is re-written).
Run: cmd_c05_fuse (r_fuse_moge.py -> inputs/fused_moge) then c05 = --fused inputs/fused_moge on base_s0 args, seed 0.
