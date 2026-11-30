cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
# c26 (GATE: runs/realism_20261129/c26/GATE.md): classify the NEW 'behind' pixels (cand vs base) by the base render: F fog removed / S see-through / H hole.
# Renders only. R_NO_ISP left unset exactly as cmd_score_c05b.sh (all four maps have isp=None, so it changes nothing; behind uses depth+alpha only).
R=runs/realism_20261129; N=runs/gsmap_20261125_121801_v2; G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt; set -e
$PY realism/r_c26_behind.py $R/c26/pair_s0.json BASE=$G0 CAND=$R/c05b/gs/gaussians.pt
$PY realism/r_c26_behind.py $R/c26/pair_s1.json BASE=$G1 CAND=$R/c05s1/gs/gaussians.pt
for p in s0 s1; do $PY -c "import json;j=json.load(open('$R/c26/pair_$p.json'));print('$p',{k:j[k] for k in ('behind_base','behind_cand','n_new','shares','S_share_lt_1_3','S5_abs_5cm_share','n_rev','mean_excess_m','mesh_support_lt2_share')})"; done
echo "reference behind (v2 json): s0 base 0.017392935735469447 c05b 0.019578856272417754 | s1 base 0.017673042264113786 c05s1 0.019717173987422246"
