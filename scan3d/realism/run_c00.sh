#!/bin/bash
# realism c00: fixed ruler on baseline seeds + appear E1 splats (noise floor for LPIPS), 12-view galleries
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d
R=runs/realism_20261129; C=$R/c00; mkdir -p $C/logs
N=runs/gsmap_20261125_121801_v2; A=runs/appear_20261129/e1
G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1
source $HOME/scanner/gsplat_env/env.sh
PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
st() { local n=$1; shift; [ -e $C/logs/$n.done ] && return 0; echo "$(date '+%F %T') c00 START $n" >> $R/run.log; "$@" > $C/logs/$n.log 2>&1; rc=$?; echo "$(date '+%F %T') c00 END $n rc $rc" >> $R/run.log; [ $rc = 0 ] && date > $C/logs/$n.done; }
st heldout $PY realism/r_heldout.py $C/heldout.json base_s0=$G0 base_s1=$G1 ppisp_s0=$A/ppisp_s0/gs/gaussians.pt bilagrid_s0=$A/bilagrid_s0/gs/gaussians.pt
st views_base $PY realism/r_views.py $C/views_base_s0 $G0
st views_base1 $PY realism/r_views.py $C/views_base_s1 $G1
st views_ppisp $PY realism/r_views.py $C/views_ppisp_s0 $A/ppisp_s0/gs/gaussians.pt
st views_bila $PY realism/r_views.py $C/views_bilagrid_s0 $A/bilagrid_s0/gs/gaussians.pt
echo "$(date '+%F %T') c00 ALLDONE" >> $R/run.log
