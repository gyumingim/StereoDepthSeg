# c19 - person masking in training (written 2026-11-30 15:24:51 ORCH v5, BEFORE any code/run; follows c18: ~68 of 494 keyframes (2590-3058) show 2 real people)
Hypothesis: the seated people (possibly moving) are baked into the map as blurred / ghost splats and their FFS depth adds init points and
depth targets; ignoring person pixels in training (photo loss, depth loss, init back-projection) gives a cleaner, more natural room.
One change: --img-masks c19/masks (new gsm_train flag, default off = no change): per keyframe, pixels inside c18 person boxes (score >= 0.5,
area >= 0.5 %, every hit incl. the 26 false positives - they only lose a little supervision) dilated by 10 % of the box size are ignored.
Everything else = base_s0 args, full 30k retrain, seed 0.
Score (fixed now):
- G1 on the 161 frames, split: "no-person" frames (no c18-style person box when the detector is run on that G1 frame) must be no-worse
  (lpips and psnr, 3 x seed SD, from r_heldout per-frame npz); "person" frames are reported only (the photo has the person, the map should not).
- G3 (r_v2 score) not worse (3 x seed SD).
- Eye (independent blind judge, left/right random, 2 controls): renders at the 8 person keyframe poses (spread over 2590-3058) and 4 side
  poses looking at the same desks, base_s0 vs c19. Question: which looks like a more natural empty room (no ghost / smear where the person
  sat, no new hole). PASS needs >= 9/12 c19 better or same-with-no-ghost, and no new hole veto.
PASS = all three; then a seed-1 repeat (base_s1 args + masks) in the same direction before promotion. Prediction (estimate): G1 no-person
same, G3 same or slightly better around the desks, eye clearly better at the person spot.
Licence: torchvision detector BSD-3 (c18). FFS code NVIDIA non-commercial (research).
