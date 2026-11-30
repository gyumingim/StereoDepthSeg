cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
# viewer track V5: per-splat contribution (max blend weight over the 494 training cams) + SH0/SH1 normal equations. Inference only, no training.
[ -e runs/realism_20261129/viewer/phone/contrib.npz ] && { echo "contrib.npz exists, skip"; exit 0; }
$PY gsmap/gsm_viewer_phone.py contrib
