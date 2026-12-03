# c05p GATE (written 2026-12-03, BEFORE any c05p run / result)

Plan: C:\Users\a3162\scan3d_handoff\ideas\depth_completion_survey_20261203.md ("가장 간단한 시험 계획" + "판정 규칙 (미리 정함)").
Question: does a depth-completion model that takes measured depth (PromptDA-L fed with conditioned MapAnything, or PriorDA v1.1 fed with
the visible FFS) give a fill depth that is as honest as MapAnything (hidden-pixel p90 <= 0.04) AND has no more "flying" pixels at depth
edges than MoGe-3 aligned (method A, = c05b3r)?

## Step 2: honesty test (no training)
Script realism/r_c05p_honesty.py (+ realism/r_c05p_mapany_cache.py for the MapAnything runs). Same 20 target keyframes, same window (32),
same preprocessing and same hide masks as c05h/c05m2 (rand20 rng 7777+kf; blk64 / blk64w = 4 random 64 px grid cells with >= 1500 FFS px,
rng 8888+kf), PLUS one new mode:
  blk128w : 2 random 128 px grid cells with >= 6000 FFS px (rng 9999+kf), all their FFS px hidden, and the hidden 3D surface removed from
            every other window view's FFS exactly like blk64w (mimics a white wall: big area, no neighbour FFS of it either).
Hidden FFS px are removed from EVERY method's input (target FFS for A/D, MapAnything input of all window views as in c05h for B/C).
Methods (each finished with r_fuse_moge_b.robust_fit on the target's VISIBLE FFS px = what the fuse does to any fill depth; "_fit"):
  A  MoGe-3 vitg (inputs/depth_moge3_vitg)                                        (= c05b3r)
  B  conditioned MapAnything, masked run, window anchor, bilinear to 960x540      (= c05m2 / c05h ma_cond_fit)
  C  B -> PromptDA-L (B as prompt depth, holes in B nearest-filled, full-res RGB)
  D1 PriorDA v1.1 vitb, prior = visible FFS (0 = missing), coarse depth = its default DAv2-B
  D2 PriorDA v1.1 vitb, prior = visible FFS, coarse depth = our MoGe-3 vitg (only if the code accepts an external depth; else reported n/a)
Scored px = hidden px where every method is valid (same set for all).  Error = |Zpred - Z| / Z.
Metrics: pooled median and pooled p90 of the error on hidden px (per mode); also median-of-view-medians.
  Flying-pixel ratio: true (full, unmasked) target FFS; edge px = FFS px whose 3x3 FFS-valid neighbourhood has max/min > 1.05; band =
  edge px dilated by 3 px (7x7); front = 9x9 min, back = 9x9 max of the FFS around each band px (needs back/front > 1.05). A predicted
  px in the band is FLYING if it is > 3 % off both front and back.  Counted on band px that were NOT an input of the method (hidden FFS px
  + FFS-empty px; the fuse keeps FFS where it exists, so the fill only matters there), pooled over all views and all 4 modes = the ONE
  number used by the rule.  (Per mode and "all band px" also reported, diagnostic.)
  Boundary F1 (2 px tolerance): inside the FFS-valid area (true FFS, 3x3 eroded); GT edges = FFS 3x3 max/min > 1.05, predicted edges =
  prediction 3x3 max/min > 1.05; precision/recall with 2 px distance; pooled per mode.  Reported (not part of the rule).  Note: methods
  that copy the visible FFS (PriorDA) get an easy F1 on visible px, so a hidden-px-only F1 is also reported (block modes).
  Time per frame (s) and peak VRAM (torch max allocated) per method.
## Pass rule (fixed now, from the survey)
A method among B, C, D1, D2 PASSES if its pooled hidden-px p90 <= 0.04 in ALL four hide modes AND its pooled flying-pixel ratio <= method A's.
(B is the reference for "honest"; it is eligible but it is the c05m2 input already trained/scored — if only B passes, nothing new is
trained and that is reported.)  If C and D both pass, only the one with the lower flying-pixel ratio is trained.  If none passes: stop
after step 2 (no new depth dirs, no training).  Repeats: 1.  Mixed variables: C depends on the MapAnything run (B).

## AMENDMENT 1 (2026-12-03 ~12:05, from the main session / coordinator; written BEFORE any metric was computed.
## At that time only the MapAnything masked-run cache (r_c05p_mapany_cache.py, no scoring) had started.)
Reason: the 11-27 PriorDA probe (gsmap/gsm_dc.py, commit bbad39e0, runs/gsmap_20261125_121801_v2/dc/verdict.json) found hidden-FFS-px
scores MISLEADING: completions that won on hidden FFS px were WORSE on BA2 sparse points in FFS-EMPTY regions (where the fill is used).
Added metric (all methods A, B, C, D1, D2), same definition as gsm_dc.py probe "ba_empty":
  targets = runs/gsmap_20261125_121801_v2/w5/sparse/<kf>.npz Z (BA2 tracks >= 3 obs, reproj < 1 px, tri > 2 deg, 3x3 splat), scored
  only on px where the FFS (ffsonly_ba3/fused) has F != 1 (FFS-empty), inside the 7x7-eroded undistortion mask, where every method is valid.
  Methods run with the FULL FFS (nothing hidden; that is the real fill situation, BA points are never an input): A = MoGe-3 fit on all FFS,
  B = production conditioned MapAnything inputs/depth_mapany_cond (fit), C = PromptDA-L with that B as prompt (fit), D1/D2 = PriorDA with
  the full FFS prior (fit).  All keyframes that have a w5 sparse file (more points than the 20 targets).  Error = |Zpred - Zba| / Zba,
  pooled median and p90; also the aisle subset (kf index 314..331, gsm_dc.py AISLE) and the 20 honesty targets only.
  Reference: FFS itself vs the same BA points on FFS px (sanity level).
REQUIRED extra pass condition: a method passes only if ALSO its pooled BA-empty median <= A's AND its pooled BA-empty p90 <= A's
(all keyframes).  Aisle subset reported, not part of the rule.
Downloads note: PriorDA v1.1 weights had already been downloaded once on 11-27 (HF cache / ~/scanner/priorda_env); the new copies in
~/scanner/models_dc/priorda_v1_1 were downloaded before this note arrived; their sha256 equal the 11-27 HF-cache blobs (same files).

## Step 3 (only if C or D passes): map
New depth dirs inputs/depth_c05p_<m> (all keyframes c05b3r used) and inputs/depth_c05p_<m>nl (leak-free: hold frames never an input;
for C the prompt is inputs/depth_mapany_condnl), fuse with realism/r_fuse_moge_b.py (FUSE_FFS_DIR=ffsonly_ba3/fused, FUSE_MOGE_DIR=<new
dir>, FUSE_EXCLUDE=ruler_v3/hold_frames.txt for the nl input), twins c05pnl0/1 = c05b3rnl0/1 override with ONLY --fused changed,
full map c05p (= c05b3r override with only --fused changed), export site/walk2/gv_c05p_sh3.spz.

## Training gate (copied unchanged from c05b3r)
Rule = RULER_v3.md point 4 + Amendment 2 (gate T2), computed by realism/r_jt2.py with the SAME frozen ruler_v3/g2_noise.json
(sha256 fbc9ce4fcbd87ffafd90570f40ec09845ed0996f191f7f195f4347a38d87dfb2), baselines tw3_s0..s3, arms c05pnl_s0 / c05pnl_s1
(= c05b3rnl0/1 override with ONLY --fused changed to the new leak-free fused input).
PASS = verdict pass_by_numbers true (primary mean dLPIPS below limit with both arms below base, and no guard worse:
g2_psnr_al, g3 hole/floater/needle/behind, g1 lpips/psnr).

## Comparison against c05b3rnl (reported, decided now)
Side by side with c05b3rnl: D_new, per-arm dLPIPS (all 10 chunks), chunks better in both arms, g2_psnr_al, g1, g3 floater, g3 behind.
"c05p better than c05b3rnl" only if its mean dLPIPS is lower by more than 1 x g2 SD (0.0027) AND no guard is worse than c05b3rnl's by more
than its limit margin; otherwise "no clear difference" (n = 2 seeds per arm, one recording).
No promotion, no cycles.json edit; verdict reported as "판정 전 (사용자 아침 확인)".

Licenses: PromptDA code+weights Apache-2.0; PriorDA code+weights (vitb v1.1, DAv2-B) Apache-2.0; MapAnything weights CC-BY-NC 4.0
(연구용(비상업)).
