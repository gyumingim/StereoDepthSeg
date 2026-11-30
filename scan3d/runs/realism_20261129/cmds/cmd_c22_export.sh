cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; N=runs/gsmap_20261125_121801_v2; W=/mnt/c/Users/a3162/scan3d_handoff/site/walk2; set -e
# c22 GV: 7 maps -> site/walk2/gv_<name>_sh3.spz (+ .json meta) through gsm_walk2_export.write_spz (r_export.py --flat). CPU only. A map whose .json exists is skipped.
ex() { if [ -e $W/gv_$1_sh3.json ]; then echo "skip $1 (exists)"; else echo "$(date '+%F %T') export $1 <- $2"; $PY realism/r_export.py $2 --flat $W/gv_$1_sh3.spz; fi; }
ex base_s0 $N/ffsonly_ba2/b/gs/gaussians.pt
ex base_s1 runs/noise_floor_20261128/seed1/gs/gaussians.pt
ex base_s2 $R/seed2/gs/gaussians.pt
ex base_s3 $R/seed3/gs/gaussians.pt
ex base_s4 $R/seed4/gs/gaussians.pt
ex c05b $R/c05b/gs/gaussians.pt
ex c05s1 $R/c05s1/gs/gaussians.pt
echo "$(date '+%F %T') c22 export done"
