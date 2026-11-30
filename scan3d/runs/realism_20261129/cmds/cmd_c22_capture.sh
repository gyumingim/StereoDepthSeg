cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; C=$R/c22; CAP=$C/cap; W=/mnt/c/Users/a3162/scan3d_handoff/site/walk2; GV="$PY realism/r_gv.py"; set -e
# c22 GV: headless Spark captures (Windows python + Playwright + Edge, no window; site must be up at http://127.0.0.1:8821/) at the fixed
# 36 poses of c22/poses.json, controls K2 / K1, then GPU scoring (gsplat render + LPIPS) of all 7 maps, then the numbers-only summary.
# Captures / scores already done (capture.json / gv_NAME.json present) are skipped on a re-run.
[ -e $C/poses.json ] && [ -e $W/gv_c05s1_sh3.json ]
echo "$(date '+%F %T') c22 capture start"
# K2 repeat: the same file captured twice
$GV capture base_s0 $W/gv_base_s0_sh3.spz $CAP/base_s0
$GV capture base_s0_rep $W/gv_base_s0_sh3.spz $CAP/base_s0_rep
$GV pairpsnr $CAP/base_s0 $CAP/base_s0_rep
# K1 encoder: re-exported base_s0 vs the existing walk2/gs2d_sh3.spz (raw bytes, then captures at the 12 view_compare poses)
$GV rawsame $W/gv_base_s0_sh3.spz $W/gs2d_sh3.spz
$GV capture k1_gs2d $W/gs2d_sh3.spz $CAP/k1_gs2d --set=views
$GV pairpsnr $CAP/k1_gs2d $CAP/base_s0
for m in base_s1 base_s2 base_s3 base_s4 c05b c05s1; do $GV capture $m $W/gv_${m}_sh3.spz $CAP/$m; done
echo "$(date '+%F %T') c22 captures done, scoring"
for m in base_s0 base_s1 base_s2 base_s3 base_s4 c05b c05s1; do [ -e $CAP/$m/gv_$m.json ] || $GV score $m $CAP/$m; done
$GV summary > $C/summary.txt
cat $C/summary.txt
echo "$(date '+%F %T') c22 capture done"
