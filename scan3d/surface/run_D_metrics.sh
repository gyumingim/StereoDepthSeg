#!/bin/bash
# surface_20261205 task D: the plane_v1 mesh metrics, unchanged code, one mesh at a time (CPU):
#   m_mesh.py holes (area of 10 cm cells within 5 cm of each c05pl plane + support coverage + open boundary length),
#   m_mesh.py flatarea (3 M area samples: area within 1/3/10 cm of the c05pl planes, rms/median),
#   p_meshflat.py (own plane per region: median |d|, area within 1 cm of the mesh's OWN plane).
#   bash run_D_metrics.sh NAME MESH.ply
M=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205/metrics; mkdir -p $M
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d/mvsa
PY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1
$PY m_mesh.py holes $M/$1_holes.json $2 > $M/$1_holes.log 2>&1 || echo "$1 holes FAILED" >> $M/metrics.log
$PY m_mesh.py flatarea $M/$1_flatarea.json $2 > $M/$1_flatarea.log 2>&1 || echo "$1 flatarea FAILED" >> $M/metrics.log
$PY p_meshflat.py $M/$1_meshflat.json $2 > $M/$1_meshflat.log 2>&1 || echo "$1 meshflat FAILED" >> $M/metrics.log
echo "$(date '+%F %T') $1 done $2" >> $M/metrics.log
