#!/bin/bash
# surface_20261205 task D: metrics for the four meshes that already exist (sequential, CPU)
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; RN=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs
bash run_D_metrics.sh c05pl $RN/realism_20261129/c05pl/mesh/c05pl_tsdf.ply
bash run_D_metrics.sh mvsa_chk $RN/mvsa_20261205/mesh/mvsa_chk_tsdf.ply
bash run_D_metrics.sh mvsa_plane $RN/mvsa_20261205/plane_v1/mesh2/mvsa_plane2_tsdf.ply
bash run_D_metrics.sh gs2d $RN/surface_20261205/gs2d/gs2d_tsdf.ply
