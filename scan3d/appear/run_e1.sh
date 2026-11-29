#!/bin/bash
# appear_20261129 E1: ffsonly2 2DGS retrained with --isp ppisp|bilagrid (and --exposure 0: the ISP replaces the per-image gain+offset),
# everything else = noise_floor_20261128/scripts/run_nf.sh (same inputs/args as the baseline ffsonly_ba2/b/gs, 30k steps), then the same
# mesh chain (mesh v3fix carve prune e3c), the w9 f2 texture (texture3 SM2 + --seam-occl 1, atlas8k), eval2 (newcams2 P3) and plane_diag.
# R4: per-keyframe gain maps from the learned corrections (a5_gain.py) -> texture3 --img-gain (same recipe otherwise) -> atlas8k.
# Step-level checkpoint: logs/<arm>.<step>.done is skipped. One step at a time, GPU alone, nice 10, cores 0-7, <= 8 threads.
# usage: run_e1.sh ARM SEED [step ...]      ARM = ppisp | bilagrid
cd "$HOME/scanner/StereoDepthSeg-gsmap"
ARM=$1; SEED=$2; shift 2
N=$PWD/scan3d/runs/gsmap_20261125_121801_v2; O0=$N/ffsonly_ba2; E2=$O0/evalrun_newcams2; E=$N/ffsonly_ba/evalrun_newcams
NEWDUMP=$N/ba_partners2/run/dump_ba; DUMP2=$NEWDUMP
R=$PWD/scan3d/runs/appear_20261129; S=$R/e1/${ARM}_s$SEED; mkdir -p $S $R/logs
NF=$PWD/scan3d/runs/noise_floor_20261128
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 NUMEXPR_NUM_THREADS=8 PYTHONUNBUFFERED=1
GS="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
SM2="--seam-level 1 --seam-soft 0.5"
TAG=${ARM}_s$SEED
log() { echo "$(date '+%F %T') $TAG $*" >> $R/run.log; }
wait_free() {
  while true; do
    g=$(nvidia-smi --query-compute-apps=pid --format=csv,noheader 2>/dev/null | grep -c .)
    p=$(pgrep -af python | grep -E 'gsm_[a-z0-9_]+\.py|train|ffs[a-z0-9_]*\.py|kf_ba|plane_diag|appear/a[0-9]' | grep -c .)
    [ "$g" = 0 ] && [ "$p" = 0 ] && return
    echo "$(date '+%F %T') wait: gpu procs $g, heavy python $p" >> $R/logs/wait.log; sleep 30
  done
}
run_step() {
  local st=$1; shift
  [ -e $R/logs/$TAG.$st.done ] && { log "SKIP $st (done)"; return 0; }
  for try in 1 2; do
    wait_free; log "START $st try $try"
    "$@" >> $R/logs/$TAG.$st.log 2>&1; rc=$?
    log "END $st rc $rc"
    [ $rc = 0 ] && { date '+%F %T' > $R/logs/$TAG.$st.done; return 0; }
  done
  log "STOP: $st failed twice"; exit 1
}
steps="$*"; [ -z "$steps" ] && steps="train mesh v3fix carve prune e3c tex eval plane r4"
source $HOME/scanner/gsplat_env/env.sh
for st in $steps; do
  case $st in
    train) # realism c00: no rm, gsm_train resumes from $S/gs/ckpt.pt (power safety)
           run_step train $GS scan3d/gsmap/gsm_train.py $NEWDUMP --fused $O0/fused --out $S/gs --surfel 1 --mask-border 1 --fill-w 0.1 --aniso-max 5 --aniso-w 1.0 \
             --max-scale 0.05 --voxel 0.025 --max-gs 2500000 --steps 30000 --exposure 0 --isp $ARM --depth-sigma fused --hold 0 --seed $SEED --ckpt-every 2500 ;;
    mesh) run_step mesh env GSMAP_RUN=$N GSMAP_WELD=1 GSMAP_TRUNC=0.04 GSMAP_ZMAX=5.0 GSMAP_ZSIG=1 $GS scan3d/gsmap/gsm_mesh2d.py $S/gs $S/gs/mesh.ply ;;
    v3fix) run_step v3fix env GSMAP_RUN=$E2 $GS scan3d/gsmap/gsm_v3fix.py $S/gs/mesh.ply $S/v3fix.ply ;;
    carve) run_step carve env GSMAP_RUN=$E2 $GS scan3d/gsmap/gsm_carve.py $S/v3fix.ply $S/carve.ply --min-viol 5 --island-area 0 --min-tri 0 ;;
    prune) run_step prune env GSMAP_RUN=$E2 $GS scan3d/gsmap/gsm_ffs_support.py $S/carve.ply $S/support --fused $O0/fused --cams $NEWDUMP/cams.npz --n 1,2 --island 0.01
           run_step prunec env GSMAP_RUN=$E2 $GS scan3d/gsmap/gsm_ffs_support.py $S/carve.ply $S/support --fused $O0/fused --cams $NEWDUMP/cams.npz \
             --votes $S/support/support_votes.npz --comp-area 0.25 ;;
    e3c) run_step e3c env GSMAP_RUN=$E2 $GS scan3d/gsmap/gsm_e3c.py $S/support/support_NC.ply $S/e3c.ply --ceil-y -1.855 ;;
    tex) G=$S/tex_121801_$TAG.glb
         run_step tex env GSMAP_RUN=$E2 $GS scan3d/gsmap/gsm_texture3.py --dump $DUMP2 --rec $N/rec --gt lensonly --chunk 0.75 --fill-all 1 --drop-views 0 --no-gain 1 $SM2 --seam-occl 1 $S/e3c.ply $G
         run_step atlas env GSMAP_RUN=$E2 $GS scan3d/gsmap/gsm_atlas8k.py $G ;;
    eval) run_step eval_e2 env GSMAP_RUN=$E2 $GS scan3d/gsmap/gsm_eval2.py $S/tex_121801_$TAG.glb $S/eval_newcams2.json --tex-json $S/tex_121801_$TAG.json ;;
    plane) run_step plane_render env NF_GS=$S/gs/gaussians.pt NF_MESH=$S/e3c.ply NF_E3C=$S/e3c.json NF_OUT=$S/plane $GS $NF/scripts/plane_diag_nf.py render
           run_step plane_measure env NF_GS=$S/gs/gaussians.pt NF_MESH=$S/e3c.ply NF_E3C=$S/e3c.json NF_OUT=$S/plane $GS $NF/scripts/plane_diag_nf.py measure ;;
    r4) run_step r4gain bash -c "cd scan3d/appear && $GS a5_gain.py $S/gs/gaussians.pt $S/r4gain"
        G=$S/tex_121801_${TAG}_r4.glb
        run_step r4tex env GSMAP_RUN=$E2 $GS scan3d/gsmap/gsm_texture3.py --dump $DUMP2 --rec $N/rec --gt lensonly --chunk 0.75 --fill-all 1 --drop-views 0 --no-gain 1 $SM2 --seam-occl 1 --img-gain $S/r4gain $S/e3c.ply $G
        run_step r4atlas env GSMAP_RUN=$E2 $GS scan3d/gsmap/gsm_atlas8k.py $G ;;
    *) log "unknown step $st"; exit 2 ;;
  esac
done
log "DONE $steps"
