cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
A=runs/appear_20261129/e1; R=runs/realism_20261129; N=runs/gsmap_20261125_121801_v2
G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt
set -e
[ -e $R/v2/base/ppisp_s1.json ] || $PY realism/r_v2.py score $R/v2/base ppisp_s1=$A/ppisp_s1/gs/gaussians.pt bilagrid_s1=$A/bilagrid_s1/gs/gaussians.pt
$PY realism/r_heldout.py $R/c00/heldout_v2.json base_s0=$G0 base_s1=$G1 ppisp_s0=$A/ppisp_s0/gs/gaussians.pt ppisp_s1=$A/ppisp_s1/gs/gaussians.pt bilagrid_s0=$A/bilagrid_s0/gs/gaussians.pt bilagrid_s1=$A/bilagrid_s1/gs/gaussians.pt
