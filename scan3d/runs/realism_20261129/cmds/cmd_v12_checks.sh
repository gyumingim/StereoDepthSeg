cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; V=$R/v12; CAP=$V/cap; W=/mnt/c/Users/a3162/scan3d_handoff/site/walk2; SITE=/mnt/c/Users/a3162/scan3d_handoff/site; GV="$PY realism/r_gv.py"; set -e; set -o pipefail
WINPY=${GV_WINPY:-/mnt/c/Users/a3162/AppData/Local/Microsoft/WindowsApps/python.exe}
# v12 checks C1-C4 of v12/GATE.md (V1 + V2 viewer track, walk2_dev.html). Headless Spark captures (Windows python + Playwright + Edge,
# no window; site must be up at http://127.0.0.1:8821/) at the 12 view_compare poses (--set=views) of walk2/gs2d_sh3.spz:
#   A = walk2.html (reuse c22/cap/k1_gs2d if it was captured, else captured here)   B = walk2_dev mv=0&lim=0
#   C = walk2_dev default (mv=1, lim=0)                                                D = walk2_dev mv=0&lim=1 (like-for-like with B, per gate C3)
# C1 = pair B-A, C2 = pair C-A, C3 = pair D vs B (full frame + bgmask=8: pixels where B is not near-black; + per-pose scene fraction).
# C4 = gsm_viewer_perf.py fps (iGPU headless, 1280x720 dsf 2, 2 reps) walk2.html?q=full vs walk2_dev.html?q=full -> v12/fps.txt.
# Run only after c22 has finished (one headless Edge at a time). Captures already done (capture.json present) are skipped on a re-run.
# Pair files are written next to the FIRST dir (v12/cap/), never into c22/. Numbers only; judging is done elsewhere.
{
echo "$(date '+%F %T') v12 checks start"
[ -e $SITE/walk2.html ] && [ -e $SITE/walk2_dev.html ] && [ -e $W/gs2d_sh3.spz ]
sha256sum $SITE/walk2.html $SITE/walk2_dev.html
if [ -e $R/c22/cap/k1_gs2d/capture.json ]; then A=$R/c22/cap/k1_gs2d; echo "A reused: $A"
else A=$CAP/A_walk2; $GV capture A_walk2 $W/gs2d_sh3.spz $A --set=views; fi
$GV capture B_dev_mv0_lim0 $W/gs2d_sh3.spz $CAP/B_dev_mv0_lim0 --set=views --page=walk2_dev.html --query='mv=0&lim=0'
$GV capture C_dev_default $W/gs2d_sh3.spz $CAP/C_dev_default --set=views --page=walk2_dev.html
$GV capture D_dev_lim1 $W/gs2d_sh3.spz $CAP/D_dev_lim1 --set=views --page=walk2_dev.html --query='mv=0&lim=1'
echo "== C1 walk2_dev mv=0&lim=0 vs walk2.html (full-frame PSNR per pose)"
$GV pairpsnr $CAP/B_dev_mv0_lim0 $A
echo "== C2 walk2_dev default (mv=1, lim=0) still frames vs walk2.html"
$GV pairpsnr $CAP/C_dev_default $A
echo "== C3 walk2_dev lim=1 vs mv=0&lim=0: full frame (background colour and near plane differ by design)"
$GV pairpsnr $CAP/B_dev_mv0_lim0 $CAP/D_dev_lim1
echo "== C3 masked: only pixels where B (black background) has max channel > 8"
$GV pairpsnr $CAP/B_dev_mv0_lim0 $CAP/D_dev_lim1 --bgmask=8
echo "== C3 render check: per pose, fraction of pixels whose max |pixel - modal colour of the image| > 8 (modal colour = background)"
$PY - $CAP/B_dev_mv0_lim0 $CAP/D_dev_lim1 <<'PYEOF'
import json, sys
from pathlib import Path
import cv2, numpy as np
for d in map(Path, sys.argv[1:]):
    ids = json.load(open(d / "capture.json"))["pose_ids"]; row = {}
    for i in ids:
        im = cv2.imread(str(d / f"{i}.png")).astype(np.int16); flat = im.reshape(-1, 3)
        u, c = np.unique(flat, axis=0, return_counts=True); mode = u[c.argmax()]
        row[i] = dict(scene_frac=round(float((np.abs(im - mode).max(-1) > 8).mean()), 4), modal_bgr=[int(x) for x in mode], mean=round(float(im.mean()), 2))
    print(d.name, json.dumps(row), flush=True)
PYEOF
echo "== D page info (bgLim, lim, near) from win.json"
$PY -c "import json,sys; w=json.load(open(sys.argv[1])); print(json.dumps({'splat_info': w.get('splat_info'), 'errors_js': w.get('errors_js'), 'page_errors': w.get('page_errors')}))" $CAP/D_dev_lim1/win.json
echo "$(date '+%F %T') v12 captures done, fps (C4)"
echo "== C4 fps (gsm_viewer_perf.py fps, cycle v12; rows also appended to $R/viewer/fps.jsonl)"
PERF=$(wslpath -w gsmap/gsm_viewer_perf.py)
{ $WINPY -X utf8 "$PERF" fps v12 walk2_base 'walk2.html?q=full'
  $WINPY -X utf8 "$PERF" fps v12 walk2_dev_default 'walk2_dev.html?q=full'; } 2>&1 | tee $V/fps.txt
echo "$(date '+%F %T') v12 checks done"
} 2>&1 | tee $V/checks.txt
