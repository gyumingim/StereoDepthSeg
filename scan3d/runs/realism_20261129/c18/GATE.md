# c18 - 0-minute person test on the 494 keyframes (written 2026-11-30 14:49:03 ORCH v5, BEFORE any run; user-approved 11-30)
Question: are there people in the training keyframes (would need masking)? Detector: torchvision fasterrcnn_mobilenet_v3_large_fpn COCO
weights (torchvision code BSD-3; weights from download.pytorch.org - weight licence follows torchvision BSD-3, COCO annotations CC-BY 4.0:
stated as assumption). No Ultralytics / AGPL. Person class, score >= 0.5, box area >= 0.5 % of the image.
Rule: if < 1 % of the 494 keyframes have a person -> drop person masking (log only). If >= 1 % -> a masking cycle goes into the backlog.
Output: c18/persons.json (per-frame boxes) + contact sheet of hits.
