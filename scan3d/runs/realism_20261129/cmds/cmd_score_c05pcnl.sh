cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
# 2026-12-03 c05pc (EXPLORATORY): copy of cmd_score_c05m2nl.sh, arms c05pcnl_s0 / c05pcnl_s1 (items c05pcnl0 / c05pcnl1, fill inputs/fused_pdanl).
# SAME frozen ruler_v3/g2_noise.json (sha256 checked); r_jt2.py unchanged; abort if g2_noise5.json exists.
R=runs/realism_20261129; set -e
[ -e $R/ruler_v3/g2_noise.json ] && [ -e $R/v3/tw3/heldout_tw3.json ]
[ ! -e $R/ruler_v3/g2_noise5.json ] || { echo "ABORT: ruler_v3/g2_noise5.json exists -> r_jt2.py would not use the frozen g2_noise.json"; exit 1; }
echo "fbc9ce4fcbd87ffafd90570f40ec09845ed0996f191f7f195f4347a38d87dfb2  $R/ruler_v3/g2_noise.json" | sha256sum -c -
C="c05pcnl_s0=$R/c05pcnl0/gs/gaussians.pt c05pcnl_s1=$R/c05pcnl1/gs/gaussians.pt"
$PY realism/r_v3.py g2 $R/v3/c05pcnl $C
$PY realism/r_v2.py score $R/v3/c05pcnl $C
$PY realism/r_heldout.py $R/c05pcnl0/heldout.json $C
$PY realism/r_jt2.py c05pcnl v3/c05pcnl c05pcnl0/heldout.json c05pcnl0/verdict_c05pcnl.json
