cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; set -e
# c35 Spark x gsplat matrix (GATE: $R/c35/GATE.md): headless Spark captures of base_s0 at the 24 GV photo poses for S0 (defaults),
# S1 (gs=3d), S2 (near 0.02 / far 20), S3 (std=4) -> $R/c35/cap/<arm>/ (Windows python + Playwright + Edge headless, like c22; the site
# must be up at http://127.0.0.1:8821/), control K right after S0 (S0 vs stored c22 capture >= 45 dB min, else void + stop), then GPU
# scoring (gsplat B / Bf / D1, LPIPS, matrix, triptychs). Complete capture sets are skipped on a re-run. ~10-12 min captures + < 2 min GPU.
[ -e $R/c35/GATE.md ]
[ -e $R/c22/cap/base_s0/capture.json ]
[ -e $R/c31/gap.json ]
M="$PY realism/r_c35_matrix.py"
echo "$(date '+%F %T') c35 capture start"
$M capture S0 timeout=1800
$M kcheck
for a in S1 S2 S3; do $M capture $a timeout=1800; done
echo "$(date '+%F %T') c35 captures done, scoring"
R_NO_ISP=1 $M score
[ -e $R/c35/matrix.json ]
cat $R/c35/summary.txt
echo "$(date '+%F %T') c35 done"
