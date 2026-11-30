cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; set -e
# c36 Spark colour path (GATE: $R/c36/GATE.md): headless Spark captures of base_s0 at the 24 GV photo poses -> $R/c36/cap/<arm>/
# (Windows python + Playwright + Edge headless, like c22 / c35; the site must be up at http://127.0.0.1:8821/). S0 = defaults (+ a probe
# of the page's SparkRenderer: is there an accumExtSplats option, its default), control K right after S0 (S0 vs stored c22 capture
# >= 45 dB min, else void + stop). S4 = S0 + opt={"accumExtSplats":true} if the option exists and reads back true; else the copy page
# site/walk2_c36.html (one added line) + its control S0c; else "not available" ($R/c36/cap/S4_status.json). Then GPU scoring: gsplat
# B / Bk (control, precomputed colours == B >= 55 dB) / Bc (per-splat colour clamped + 8 bit), LPIPS, matrix, decision.
# Complete capture sets are skipped on a re-run. ~3 min per Spark arm (S0 + S4: ~6 min; copy route: ~12 min) + < 2 min GPU.
[ -e $R/c36/GATE.md ]
[ -e $R/c22/cap/base_s0/capture.json ]
[ -e $R/c31/gap.json ]
M="$PY realism/r_c36_colour.py"
echo "$(date '+%F %T') c36 capture start"
$M capture S0 timeout=1800
$M kcheck
$M capture S4 timeout=1800
cat $R/c36/cap/S4_status.json | head -c 2000; echo
echo "$(date '+%F %T') c36 captures done, scoring"
R_NO_ISP=1 $M score
[ -e $R/c36/colour.json ]
cat $R/c36/summary.txt
echo "$(date '+%F %T') c36 done"
