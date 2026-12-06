#!/bin/bash
# surface_20261205 overnight ablation chain (2026-12-06 -> 07): does plane snapping / do normals help MonoSDF?  One GPU job at a time.
#  0 fixed render cameras (s_abl_cams.py, once)
#  1 wait for the running v3 chain (monosdf_v3/chain.log "chain end" or FAILED) - v3 is not touched
#  2 post v2 (bake exists -> floor on cull mesh + renders only), post v3 (cull + bake + floor + renders + site copy); page
#  3 arms in order, all = v2 settings except the named factor:
#      v4_plane_nonormal : depth pe2 (plane ON)  + normals none (weights 0)
#      v5_noplane_normal : depth chk (plane OFF) + MoGe-2 normals (0.05 + 0.05)
#      v6_plane_moge3n   : depth pe2 (plane ON)  + MoGe-3 vitg normals (0.05 + 0.05)
#    each: data (s_monosdf_data_abl.py, centre/r from v1 meta) -> train 90k (resume from the latest checkpoint if a run was cut) -> run_G_post.sh -> page
# Re-run safe: every step checks its own output, so after a power loss just run again:
#   setsid nohup bash ~/scanner/StereoDepthSeg-gsmap/scan3d/surface/run_G_chain.sh > runs/surface_20261205/ablation/chain.out 2>&1 &
SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205; A=$R/ablation
mkdir -p $A/renders; LOG=$A/chain.log
log() { echo "$(date '+%F %T') $*" >> $LOG; }
MPY="nice -n 10 $HOME/scanner/monosdf_env/venv/bin/python -W ignore"; GPY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
export PYTHONUNBUFFERED=1 OMP_NUM_THREADS=8
page() { cd $SF; $MPY s_abl_page.py >> $A/page.log 2>&1 && log "page updated" || log "page FAILED (see page.log)"; }
log "chain start (pid $$)"
[ -f $A/cams/cams.json ] || { cd $SF; $MPY s_abl_cams.py $A/cams > $A/cams.log 2>&1 || { log "cams FAILED"; exit 1; }; }
log "cams ready"

# 1 wait for v3
V3=$R/monosdf_v3; n=0
until grep -q "chain end" $V3/chain.log || ! pgrep -f chain_v3.sh > /dev/null; do
  [ $((n % 3)) -eq 0 ] && log "waiting v3: $(tail -1 $V3/chain.log | cut -c1-160)"
  n=$((n + 1)); sleep 600
done
log "v3 chain finished: $(tail -1 $V3/chain.log | cut -c1-200)"

# 2 v2 / v3 post
bash $SF/run_G_post.sh v2 $LOG
[ -f $V3/mesh_nocull/monosdf_v3_nocull.ply ] && bash $SF/run_G_post.sh v3 $LOG || log "v3 nocull mesh missing - v3 bake skipped"
page

# 3 arms
train_arm() {  # ARM NW
  local ARM=$1 NW=$2 O=$R/monosdf_$1 tries=0
  while ! grep -q "end full rc 0" $O/train_runs.log 2>/dev/null; do
    tries=$((tries + 1)); [ $tries -gt 3 ] && { log "$ARM train FAILED 3x"; return 1; }
    # a cut run: keep it, move empty timestamp folders (no checkpoint) aside so --is_continue finds the last real checkpoint
    local RES=""
    if ls $O/exps/full_1/*/checkpoints/ModelParameters/latest.pth >/dev/null 2>&1; then
      mkdir -p $O/exps/_nockpt
      for t in $O/exps/full_1/*/; do [ -f $t/checkpoints/ModelParameters/latest.pth ] || mv $t $O/exps/_nockpt/; done
      RES=resume
    fi
    log "$ARM train start ${RES:-fresh} (try $tries)"
    ( while sleep 600; do log "progress $ARM $(grep -h v2loss $(ls -t $O/full*.log | head -1) | tail -1)"; done ) & local PG=$!
    bash $SF/run_G_train.sh $ARM $NW full 90000 $RES; local rc=$?
    kill $PG 2>/dev/null
    log "$ARM train end rc $rc; $(grep -h v2loss $(ls -t $O/full*.log | head -1) | tail -1)"
  done
}
for spec in "v4_plane_nonormal pe2 none 0" "v5_noplane_normal chk moge2 1" "v6_plane_moge3n pe2 moge3 1"; do
  set -- $spec; ARM=$1; O=$R/monosdf_$ARM
  [ -f $O/bake/bake.json ] && [ -f $A/renders/${ARM}_cam2.png ] && { log "$ARM already done"; continue; }
  if [ ! -f $O/data/scan1/meta.json ]; then
    log "$ARM data start (depth $2, normals $3)"; mkdir -p $O/data
    [ -d $O/data/scan1 ] && mv $O/data/scan1 $O/data/scan1_partial_$(date +%H%M)   # a cut build: keep it, start fresh
    cd $SF; $GPY s_monosdf_data_abl.py $O/data/scan1 $R/monosdf/data/scan1 --depth $2 --normals $3 > $O/data.log 2>&1 || { log "$ARM data FAILED"; continue; }
  fi
  log "$ARM data done $(tail -1 $O/data.log)"
  train_arm $ARM $4 || continue
  bash $SF/run_G_post.sh $ARM $LOG
  page
done
log "chain end"
