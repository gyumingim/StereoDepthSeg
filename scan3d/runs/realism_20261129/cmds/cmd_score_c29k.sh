cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; set -e
$PY realism/r_v2.py g2 $R/v2/c29k c29k_s0=$R/c29k0/gs/gaussians.pt c29k_s1=$R/c29k1/gs/gaussians.pt
$PY realism/r_v2.py score $R/v2/c29k c29k_s0=$R/c29k0/gs/gaussians.pt c29k_s1=$R/c29k1/gs/gaussians.pt
$PY - <<'PY'
import json
from pathlib import Path
R = Path("runs/realism_20261129"); L = lambda p: json.loads(Path(p).read_text())
v = L(R / "c24/verdict_c24.json"); sd = v["sd10"]
arms = [L(R / f"v2/c29k/c29k_s{i}_g2.json")["open"]["lpips"] - L(R / f"v2/c24/k10t_s{i}_g2.json")["open"]["lpips"] for i in (0, 1)]
g3 = {m: [L(R / f"v2/c29k/c29k_s{i}.json")[m] - L(R / f"v2/c24/k10t_s{i}.json")[m] for i in (0, 1)] for m in ("hole", "floater", "needle", "behind")}
m = sum(arms) / 2; adv = bool(m < -2 * sd and all(a < 0 for a in arms))
out = dict(arms=arms, mean=m, sd10=sd, advance=adv, screen_adopted=v["adopted"], g3=g3)
(R / "c29k0/screen_c29.json").write_text(json.dumps(out, indent=1)); print(json.dumps(out))
PY
