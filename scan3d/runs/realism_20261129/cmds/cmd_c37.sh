cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; set -e
# c37 safety checks before OFFERING the Spark option accumExtSplats (GATE: $R/c37/GATE.md). Nothing becomes a default.
# Headless Spark captures (Windows python + Playwright + Edge headless, c36 machinery + probe; the site must be up at http://127.0.0.1:8821/):
#  C1 base_s0 at the 12 view_compare poses: S0v (control K1 vs stored c22/cap/base_s0 >= 45 dB) and S4v -> side-by-side PNGs in
#     site/realism/c37/ (judged later by an independent look, not here).
#  C3 c05b at the 24 GV photo poses: S0c05b (control K3 vs stored c22/cap/c05b >= 45 dB) and S4c05b -> PSNR / LPIPS vs photo.
#  C2 fps: gsm_viewer_perf.py fps (v12 C4 protocol), 4 browser sessions x 1 rep, order S0, S4, S4, S0 (iGPU headless).
#  C4 phone path: from the walk2.html code. -> $R/c37/offer.json + summary.txt (offer exits 1 if C2 is incomplete, after writing).
# Complete capture sets / fps runs already in viewer/fps.jsonl (cycle c37) are skipped on a re-run.
# ~2 min per view set, ~3 min per photo set (~10 min), fps ~4-5 min per session (~18 min), scoring < 1 min: ~30 min in all.
[ -e $R/c37/GATE.md ]
[ -e $R/c22/cap/base_s0/capture.json ] && [ -e $R/c22/cap/c05b/capture.json ] && [ -e $R/c36/colour.json ]
M="$PY realism/r_c37_offer.py"
echo "$(date '+%F %T') c37 start"
$M selftest
$M capture S0v timeout=1800
$M capture S4v timeout=1800
$M capture S0c05b timeout=1800
$M capture S4c05b timeout=1800
$M kcheck
$M sides
echo "$(date '+%F %T') c37 captures done, fps"
$M fps timeout=1800
echo "$(date '+%F %T') c37 fps done, offer"
R_NO_ISP=1 $M offer
[ -e $R/c37/offer.json ]
echo "$(date '+%F %T') c37 done"
