cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; set -e
$PY realism/r_v2.py g2 $R/v2/twin0r2 twin0r2=$R/twin0r2/gs/gaussians.pt
$PY realism/r_v2.py score $R/v2/twin0r2 twin0r2=$R/twin0r2/gs/gaussians.pt
$PY - <<'PY'
import json
from pathlib import Path
R = Path("runs/realism_20261129"); L = lambda p: json.loads(Path(p).read_text())
a, b = L(R / "v2/twin0r2/twin0r2_g2.json")["open"], L(R / "v2/base/twin_s0_g2.json")["open"]
ga, gb = L(R / "v2/twin0r2/twin0r2.json"), L(R / "v2/c14t/twin_s0.json")
out = dict(d_lpips=a["lpips"] - b["lpips"], d_psnr_al=a["psnr_al"] - b["psnr_al"], d_psnr=a["psnr"] - b["psnr"],
           chunks={k: a["chunks_mean"][k]["lpips"] - b["chunks_mean"][k]["lpips"] for k in b["chunks_mean"]},
           g3={m: ga[m] - gb[m] for m in ("hole", "floater", "needle", "behind")})
(R / "twin0r2/control.json").write_text(json.dumps(out, indent=1)); print(json.dumps(out))
PY
