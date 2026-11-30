cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
# ORCH v6 morning blind pick v2: same plan as cmd_morning_pick (R/morning/key.json, NOT re-planned), but every STILL pair = headless Spark
# captures of site/walk2/gv_<map>_sh3.spz (r_gv capture machinery, one Edge session per map; ~41 captures) + gsplat fly-through (GPU) +
# blind live-viewer question: site/walk2/pick_ga_sh3.spz / pick_na_sh3.spz = byte copies (order in key.json "live" only; never printed).
# Needs the site at http://127.0.0.1:8821/. Writes site/realism/morning/pair_NN.jpg, fly_A/B.mp4, pairs.json, site/morning_pick.html.
set -e; export R_NO_ISP=1
W2=/mnt/c/Users/a3162/scan3d_handoff/site/walk2
for m in base_s0 base_s1 c05b; do test -s $W2/gv_${m}_sh3.spz || { echo "missing $W2/gv_${m}_sh3.spz"; exit 1; }; done
echo "gv files: 3/3 present, bytes $(stat -c %s $W2/gv_base_s0_sh3.spz $W2/gv_base_s1_sh3.spz $W2/gv_c05b_sh3.spz | tr '\n' ' ')"
# 1) plan check (CPU): recomputed plan must equal key.json; adds key.json "live" (seed + 1 draw); writes the page (placeholders)
$PY realism/r_morning_pick.py plan --backend=spark > /dev/null
# 2) neutral copies for the live question (reads key.json; prints counts / total size only, not which is which)
$PY - <<'EOF'
import json, shutil, filecmp
from pathlib import Path
k = json.load(open("runs/realism_20261129/morning/key.json"))["live"]
site = Path("/mnt/c/Users/a3162/scan3d_handoff/site"); n = 0; tot = 0
for s in ("ga", "na"):
    src, dst = Path(k["src"][s]), site / k["files"][s]
    assert src.parent == dst.parent == site / "walk2" and src.exists()
    if not (dst.exists() and dst.stat().st_size == src.stat().st_size and filecmp.cmp(src, dst, shallow=False)):
        tmp = dst.with_name(dst.name + ".part"); shutil.copyfile(src, tmp); tmp.replace(dst)
    assert filecmp.cmp(src, dst, shallow=False); n += 1; tot += dst.stat().st_size
print(f"live copies: {n}/2 byte-identical to their sources, total {tot} bytes")
EOF
# 3) Spark stills + gsplat fly-through + composed pairs + page
$PY realism/r_morning_pick.py render --backend=spark > runs/realism_20261129/morning/render_spark.log 2>&1 || { echo "render failed, see runs/realism_20261129/morning/render_spark.log"; tail -n 5 runs/realism_20261129/morning/render_spark.log; exit 1; }
O=/mnt/c/Users/a3162/scan3d_handoff/site/realism/morning
echo "pairs: $(ls $O/pair_*.jpg | wc -l) jpg, $(du -cb $O/pair_*.jpg | tail -1 | cut -f1) bytes; videos: $(ls $O/fly_*.mp4 | wc -l), $(du -cb $O/fly_*.mp4 | tail -1 | cut -f1) bytes"
echo "spark captures: $(ls runs/realism_20261129/morning/spark/*/p*.png | wc -l) png; page: $(stat -c %s /mnt/c/Users/a3162/scan3d_handoff/site/morning_pick.html) bytes"
