cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; N=runs/gsmap_20261125_121801_v2; G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt; set -e
$PY - <<'PY'
import torch, json
src="runs/gsmap_20261125_121801_v2/ffsonly_ba2/b/gs/gaussians.pt"; ck=torch.load(src,map_location="cpu",weights_only=False)
from pathlib import Path
for nm, k0 in (("deg2", 8), ("deg1", 3)):
    o=Path("runs/realism_20261129/c09")/nm; o.mkdir(parents=True, exist_ok=True); c=dict(ck); p=dict(ck["params"]); s=p["shN"].clone(); s[:, k0:] = 0; p["shN"]=s; c["params"]=p
    c["b02"]=dict(src=src, zeroed_from_coef=k0); torch.save(c, o/"gaussians.pt"); print(nm, "ok")
PY
