#!/bin/bash
set -e
cd ~/scanner/StereoDepthSeg-gsmap/scan3d
R=runs/compo2_20261129
git add compo2/*.py compo2/*.sh $R/text.json $R/verdict_numbers.json $R/judge/photo2.json $R/judge/side_*.jpg $R/tex2/*.json $R/logs/*.log $(find $R/obj -name '*.json')
git commit -q -m "compo2_20261129: measured hull / primitives / shape-locked TRELLIS arms, same G2/G3 ruler, independent check applied" -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
git log --oneline -1
git push origin gsmap-20261125 2>&1 | tail -1
