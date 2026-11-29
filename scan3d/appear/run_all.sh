#!/bin/bash
# appear_20261129 unattended queue: E1 (4 arms, each full chain + R4), E1 judges, then E2 bake + judges. Resumable (step .done markers).
cd "$HOME/scanner/StereoDepthSeg-gsmap/scan3d/appear"
R=../runs/appear_20261129; V2=../runs/gsmap_20261125_121801_v2; NF=../runs/noise_floor_20261128
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1
PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
source $HOME/scanner/gsplat_env/env.sh
log() { echo "$(date '+%F %T') ALL $*" >> $R/run.log; }
step() { local st=$1; shift; [ -e $R/logs/all.$st.done ] && return 0; log "START $st"; "$@" > $R/logs/all.$st.log 2>&1; rc=$?; log "END $st rc $rc"
         [ $rc = 0 ] && date '+%F %T' > $R/logs/all.$st.done; return $rc; }
for a in "ppisp 0" "bilagrid 0" "ppisp 1" "bilagrid 1"; do bash run_e1.sh $a || log "arm $a stopped"; done
B0=$V2/w9/f2/tex_121801_ffsonly2_w9.glb; B1=$NF/seed1/tex_121801_ffsonly2_s1_w9.glb
G0=$V2/ffsonly_ba2/b/gs/gaussians.pt; G1=$NF/seed1/gs/gaussians.pt
E=$R/e1; SAVE=537,619,837,2579,2607,2641,827
TEX=""; R4=""; GSS=""
for t in ppisp_s0 ppisp_s1 bilagrid_s0 bilagrid_s1; do
  [ -e $E/$t/tex_121801_$t.glb ] && TEX="$TEX $t=$E/$t/tex_121801_$t.glb"
  [ -e $E/$t/tex_121801_${t}_r4.glb ] && R4="$R4 ${t}_r4=$E/$t/tex_121801_${t}_r4.glb"
  [ -e $E/$t/gs/gaussians.pt ] && GSS="$GSS $t=$E/$t/gs/gaussians.pt"
done
step e1_gs $PY a4_gsjudge.py $R/e1_gs.json base_s0=$G0 base_s1=$G1 $GSS
step e1_photo $PY a3_photo.py $R/e1_photo --save $SAVE base_s0=$B0 base_s1=$B1 $TEX $R4
step e1_texroi $PY a2_texroi.py $R/e1_texroi.json base_s0=$B0 base_s1=$B1 $TEX $R4
# ---- E2
step e2_bake $PY a6_e2bake.py
D=$R/e2
step e2_photo $PY a3_photo.py $R/e2_photo --save $SAVE B_w9=$B0 Tcx=$D/tex_121801_Tcx.glb:$D/seen_Tcx.png Tc=$D/tex_121801_Tc.glb:$D/seen_Tc.png \
     Tcw=$D/tex_121801_Tcw.glb Tr=$D/tex_121801_Tr.glb
step e2_photo_seenTc $PY a3_photo.py $R/e2_photo_seenTc B_w9=$B0 Tc=$D/tex_121801_Tc.glb:$D/seen_Tc.png Tcw=$D/tex_121801_Tcw.glb Tr=$D/tex_121801_Tr.glb
step e2_texroi $PY a2_texroi.py $R/e2_texroi.json B_w9=$B0 Tcx=$D/tex_121801_Tcx.glb Tc=$D/tex_121801_Tc.glb Tcw=$D/tex_121801_Tcw.glb Tr=$D/tex_121801_Tr.glb
log "QUEUE DONE"
