# 11-30 v4 (Fable c00 checks a+b): PPISP was scored WITH its CRF + vignetting, which the exported splat / Spark viewer do not apply.
# Re-score the ppisp arms without the ISP (R_NO_ISP=1) = what the user sees. Same ruler, same frames; base maps have no ISP (unchanged).
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
A=runs/appear_20261129/e1; R=runs/realism_20261129; N=runs/gsmap_20261125_121801_v2
G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt
set -e
export R_NO_ISP=1
$PY realism/r_v2.py score $R/v2/c00_noisp ppisp_s0=$A/ppisp_s0/gs/gaussians.pt ppisp_s1=$A/ppisp_s1/gs/gaussians.pt
$PY realism/r_heldout.py $R/c00/heldout_v2_noisp.json base_s0=$G0 base_s1=$G1 ppisp_s0=$A/ppisp_s0/gs/gaussians.pt ppisp_s1=$A/ppisp_s1/gs/gaussians.pt
