cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
# 2026-12-03 c05pl extra reading (asked by coordinator): FFS-independent floater check r_c43_floater.py (unchanged) on c05b3rnl0/1 vs c05plnl0/1.
# Own out dir c05pl/c43 (c43/ untouched). Reading only, no gate.
R=runs/realism_20261129; set -e; mkdir -p $R/c05pl/c43; echo "c43 start $(date '+%F %T')"
$PY realism/r_c43_floater.py $R/c05pl/c43 c05b3rnl0=$R/c05b3rnl0/gs/gaussians.pt c05b3rnl1=$R/c05b3rnl1/gs/gaussians.pt c05plnl0=$R/c05plnl0/gs/gaussians.pt c05plnl1=$R/c05plnl1/gs/gaussians.pt
echo "c43 end $(date '+%F %T')"
