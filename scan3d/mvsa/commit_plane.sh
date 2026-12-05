#!/bin/bash
cd ~/scanner/StereoDepthSeg-gsmap; R=scan3d/runs/mvsa_20261205/plane_v1
git add scan3d/room1/r1_common.py scan3d/room1/r1_shell.py scan3d/mvsa/m_metrics.py scan3d/mvsa/p_refit.py scan3d/mvsa/p_snap.py scan3d/mvsa/p_segscatter.py scan3d/mvsa/p_snapba.py scan3d/mvsa/p_meshflat.py scan3d/mvsa/p_figs.py scan3d/mvsa/p_page.py scan3d/mvsa/p_page_conclusion.html scan3d/mvsa/run_plane_refit.sh scan3d/mvsa/run_plane.sh scan3d/mvsa/run_plane_abl.sh scan3d/mvsa/run_plane2.sh scan3d/mvsa/run_plane_mesh.sh scan3d/mvsa/commit_plane.sh \
  $R/planes.json $R/snapba.json $R/room1/segs.json $R/room1/surfaces.json $R/room1/segscatter.json $R/room1_g5/surfaces.json $R/room1_g8/surfaces.json \
  $R/depth_pe/meta.json $R/depth_pe2/meta.json $R/met/metrics.json $R/met2/metrics.json $R/met2/metrics_per_frame.json $R/met_abl/metrics.json \
  $R/mesh/holes.json $R/mesh/flatarea.json $R/mesh/mvsa_plane_tsdf.json $R/mesh2/holes.json $R/mesh2/flatarea.json $R/mesh2/meshflat.json $R/mesh2/mvsa_plane2_tsdf.json $R/mesh2/chain.log || exit 1
git diff --cached --stat | tail -2
git commit -q -m "mvsa plane_v1: MVSA + plane snapping + SAM-edge cleanup depth (v1, v2 strict), room1 plane refit with MVSA (verbatim + anchored), metrics/ablation, TSDF meshes + self-flatness, figures, page section (independent-check corrections)

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>" && git push origin HEAD 2>&1 | tail -1; git log --oneline -1
