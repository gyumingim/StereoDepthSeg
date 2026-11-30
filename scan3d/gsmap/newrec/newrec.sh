#!/bin/bash
# One command for a NEW recording (night 11-27 item 4; 11-30 fixes from ideas/fable_newrec_review_20261129.md):
#   pre-check -> VIO -> keyframes -> pair plans (short + 4 m wide) -> stage A -> partner BA -> BA check -> FFS short + wide -> stage B
#   -> fuse (s12) -> fuse4 (s4m, depth to 4 m) -> [2DGS -> mesh -> texture -> Spark splat export]
# No 121801 paths. Resumable: every step has a completion marker written LAST (files are written under temp names and renamed).
# One heavy job at a time (power-offs): EVERY heavy step (CPU or GPU) waits until no other heavy job runs (gpu.lock held by a live pid,
# nvidia-smi compute apps, or heavy python processes); the wait never gives up (log line every 10 min). CPU nice 19, 8 threads.
#
#   bash newrec.sh REC OUT [--cfg auto|c4f60|c4|DIR] [--ffs-kf N] [--stop-after STEP] [--steps N] [--name NAME] [--force]
#     REC = phone recording folder (cam5.mp4, frames_cam5.csv, imu.csv, meta.json)
#     STEP = precheck|plan|check|ba|ffs|fuse|train|mesh|tex|export (default fuse; for a map: --stop-after export)
#     --cfg auto  = VIO config by fps (60 -> c4f60; otherwise CFG30 = c4, see below)
#     --ffs-kf N  = FFS only on N keyframes spread over the recording (rehearsal / quick look); 0 = all keyframes (default).
#                   Rehearsal mode ignores a stage A FAIL (the subset is chosen among keyframes WITH partners).
#     --force     = continue past stage A / partner-BA check / stage B FAILs and a changed FFS plan. Never skips the pre-check.
#     --steps N   = 2DGS steps (default 30000); scoring build: --hold 8 in training AND --skip-held 1 in texture (judge_criteria.json)
#     --name NAME = Spark export name (site/newrec_NAME); default = basename of REC (+ _ffsN in rehearsal mode)
# Pair profile is always "new" (low-angle backdoors off). kf-win = round(4 * fps / 60) (2 at 30 fps, 4 at 60 fps).
# Outputs: OUT/precheck.json, OUT/scan, OUT/run/dump_ba/cams.npz (VIO poses), OUT/plan/{plan.json, plan_wide.json}, OUT/check_a.json,
#          OUT/bag (partner BA: manifest.json, ba/, poses_all.npz, post.json, run/dump_ba/cams.npz with BA poses, ffs/{pairs,s1,wide,s12,s4m}),
#          OUT/check_ba.json, OUT/check_b.json, OUT/newrec.log (--ffs-kf N: OUT/run_ffsN, OUT/plan_ffsN, OUT/bag_ffsN)
#          after fuse: bag/fused (mkdump from s4m), bag/gs (2DGS + mesh.ply/mesh.json), bag/tex.glb (+ tex.done), site/newrec_NAME (Spark)
# Not included: v3fix / carve / support prune / e3c (121801 coordinates), the all-views viewing build (--hold 0).
set -uo pipefail
[ $# -ge 2 ] || { sed -n '2,/^set -uo/p' "$0" | grep '^#'; exit 2; }
REC=$(realpath "$1"); OUT=$(realpath -m "$2"); shift 2
CFGSEL=auto; FFSKF=0; STOP=fuse; FORCE=0; STEPS=30000; NAME=""
while [ $# -gt 0 ]; do case $1 in
  --cfg) CFGSEL=$2; shift;; --ffs-kf) FFSKF=$2; shift;; --stop-after) STOP=$2; shift;; --steps) STEPS=$2; shift;; --name) NAME=$2; shift;;
  --force) FORCE=1;;
  *) echo "unknown arg $1" >&2; exit 2;; esac; shift; done
case $STOP in precheck|plan|check|ba|ffs|fuse|train|mesh|tex|export) ;; *) echo "--stop-after must be precheck|plan|check|ba|ffs|fuse|train|mesh|tex|export, not '$STOP'" >&2; exit 2;; esac
[[ $FFSKF =~ ^[0-9]+$ ]] && [[ $STEPS =~ ^[0-9]+$ ]] || { echo "--ffs-kf / --steps must be integers" >&2; exit 2; }
G=$HOME/scanner/StereoDepthSeg-gsmap; N=$G/scan3d/gsmap/newrec; FX=$HOME/scanner/StereoDepthSeg-fixes; RS=$FX/scan3d/scanA/run_scanner.sh
NICE=${NEWREC_NICE:-19}; [[ $NICE =~ ^[0-9]+$ ]] || { echo "NEWREC_NICE must be 0-19" >&2; exit 2; }
PYB=$HOME/scanner/gsmap_env/venv/bin/python; PY="nice -n $NICE $PYB -W ignore"
SITE=${NEWREC_SITE:-/mnt/c/Users/a3162/scan3d_handoff/site}
CFG30=c4        # decided 11-27 night (runs/night_20261127/rehearsal30/vio_choice.json): c4 = c4f60 with track 30 Hz; on the 30 fps video c4 == c4f60 (identical poses), fps30 (640x360) ATE 8.3 vs 3.4 cm to the 60 fps VIO
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1
mkdir -p "$OUT"; L=$OUT/newrec.log
log() { echo "$(date '+%F %T') $*" | tee -a "$L"; }
# ---- one newrec per OUT (review B1)
LK=$OUT/newrec.lock
LP=$(cat "$LK" 2>/dev/null)   # held = that pid is alive AND is a newrec.sh (a pid number left by a power cut may be reused)
if [ -n "$LP" ] && [ "$LP" != $$ ] && { tr '\0' ' ' < /proc/$LP/cmdline; } 2>/dev/null | grep -q 'newrec\.sh'; then echo "another newrec (pid $(cat "$LK")) runs on $OUT" >&2; exit 2; fi
echo $$ > "$LK.part" && mv -f "$LK.part" "$LK"
# ---- heavy-job wait (review B1/B2): gpu.lock held by a live pid, any nvidia-smi compute app, or a heavy python process
HEAVY='gsm_[a-z0-9_]+\.py|kf_ba|ffs[a-z0-9_]*\.py|lib_ffs|ba_partners|train[a-z0-9_]*\.py|colmap|xatlas|lp_replay|lensonly_gt|make_reduced|mkdump\.py|mkcams\.py|walk2_export|scan_offline'
busy() {
  local lp g p
  if [ -e "$HOME/scanner/gpu.lock" ]; then   # same staleness rule as gpu_guard: < 2 h old (a pid number survives a reboot in the file)
    lp=$(python3 -c "import json,time; d=json.load(open('$HOME/scanner/gpu.lock')); print(d.get('pid','') if time.time() - float(d.get('time', 0)) < 7200 else '')" 2>/dev/null)
    [ -n "$lp" ] && kill -0 "$lp" 2>/dev/null && { echo "gpu.lock held by pid $lp"; return 0; }
  fi
  g=$(nvidia-smi --query-compute-apps=pid --format=csv,noheader 2>/dev/null | grep -c .)
  [ "$g" != 0 ] && { echo "nvidia-smi: $g compute app(s)"; return 0; }
  p=$(pgrep -af python | grep -E "$HEAVY" | grep -v -E 'pgrep|grep ' | head -1)
  [ -n "$p" ] && { echo "heavy python: $(echo "$p" | cut -c1-160)"; return 0; }
  return 1
}
GPUSTEPS=" ba ffs ffs4 train mesh "
wait_free() {   # $1 = step name; waits forever, one log line every 10 min.
  # NEWREC_WAIT=gpu: only the GPU steps wait (CPU steps run at nice 19 next to another job; use only when that was decided)
  # NEWREC_NO_GPU=1: stop (exit 5, "PENDING") at the first GPU step that is not done yet (desktop GPU ban 11-30; run the rest elsewhere)
  # NEWREC_NICE: CPU priority of the python steps (default 19)
  local n=0 why
  [ "${NEWREC_NO_GPU:-0}" = 1 ] && [[ $GPUSTEPS == *" $1 "* ]] && { log "PENDING: GPU step $1 not run (NEWREC_NO_GPU=1); everything before it is done"; exit 5; }
  [ "${NEWREC_WAIT:-all}" = gpu ] && [[ $GPUSTEPS != *" $1 "* ]] && return 0
  while why=$(busy); do
    [ $((n % 20)) = 0 ] && log "wait before $1: $why (waited $((n / 2)) min)"
    sleep 30; n=$((n + 1))
  done
}
# ---- 0. recording pre-check (review A3; CPU, seconds; FAIL = stop, even with --force)
$PY "$N/rec_precheck.py" "$REC" --out "$OUT/precheck.json" > "$OUT/precheck.log" 2>&1; rc=$?
if [ $rc != 0 ]; then
  log "PRECHECK FAIL rc $rc: $(python3 -c "import json; print('; '.join(json.load(open('$OUT/precheck.json'))['fails']))" 2>/dev/null || tail -3 "$OUT/precheck.log")"
  exit 3
fi
FPS=$(python3 -c "import json; print(int(round(float(json.load(open('$OUT/precheck.json'))['fps_meta']))))" 2>/dev/null)
[[ $FPS =~ ^[0-9]+$ ]] && [ "$FPS" -gt 0 ] || { log "FAIL no frame rate (precheck.json fps_meta = '$FPS')"; exit 3; }
PW=$(python3 -c "import json; print(' | '.join(json.load(open('$OUT/precheck.json'))['warnings']))")
[ -n "$PW" ] && log "PRECHECK WARN: $PW"
KW=$(( (4 * FPS + 30) / 60 )); [ $KW -lt 1 ] && KW=1
case $CFGSEL in auto) if [ "$FPS" -ge 55 ] && [ "$FPS" -le 65 ]; then CFG=c4f60; else CFG=$CFG30; fi;; *) CFG=$CFGSEL;; esac
case $CFG in /*) CFGD=$CFG;; *) CFGD=$HOME/scanner/build_livepose/cfg_gen/$CFG;; esac   # name under cfg_gen or an absolute dir
[ -e "$CFGD/remap_1920x1080.bin" ] || { log "FAIL VIO config $CFGD has no remap_1920x1080.bin (lp_replay needs it)"; exit 2; }
VIOARGS=""; [ "$FPS" -le 40 ] && VIOARGS="--fps $FPS"
[ -z "$NAME" ] && NAME=$(basename "$REC") && [ "$FFSKF" -gt 0 ] && NAME=${NAME}_ffs$FFSKF
CFGSHA=$(cat "$CFGD"/*.yaml 2>/dev/null | sha256sum | cut -c1-12)
log "START newrec REC $REC fps $FPS kf-win $KW vio cfg $CFG (yaml sha $CFGSHA) ffs-kf $FFSKF stop-after $STOP force $FORCE gsmap $(git -C "$G" rev-parse --short HEAD) fixes $(git -C "$FX" rev-parse --short HEAD)"
[ "$STOP" = precheck ] && { log "STOP after precheck"; exit 0; }
# ---- 1. VIO + lensonly + keyframes (CPU). Done = scan_summary.json with status ok (review A5d)
scan_ok() { python3 -c "import json,sys; sys.exit(0 if json.load(open('$OUT/scan/scan_summary.json')).get('status') == 'ok' else 1)" 2>/dev/null; }
if ! scan_ok; then
  [ -e "$OUT/scan/scan_summary.json" ] && log "scan_summary.json present but status not ok -> scan again"
  wait_free scan; log "step scan (VIO + keyframes)"
  # keyframe selection from the vendored copy newrec/kfsel (kf_select.py + make_reduced.py, source commit in kfsel/SOURCE.txt);
  # VIO + lensonly still come from StereoDepthSeg-fixes run_scanner.sh
  nice -n $NICE env P="$N/kfsel/py_redirect.sh" bash "$RS" "$REC" "$OUT/scan" --stop-after reduce --cfg "$CFGD" --kf-win $KW ${VIOARGS:+--vio-args "$VIOARGS"} > "$OUT/scan.log" 2>&1 || { log "FAIL scan (see scan.log)"; exit 1; }
  scan_ok || { log "FAIL scan_summary.json status not ok"; exit 1; }
fi
# review B8: the reduce step must have used the vendored kf_select (py_redirect prints this line into the reduce step's log)
grep -q '\[newrec kfsel\]' "$OUT/scan/reduce.log" 2>/dev/null || { log "FAIL scan did not use the vendored keyframe selection (no [newrec kfsel] line in scan/reduce.log; py_redirect pattern?)"; exit 1; }
VIO=$OUT/scan/vio/B_o0.poses.jsonl.gz; RED=$(ls -d "$OUT"/scan/red/*_kf 2>/dev/null | head -1)
[ -e "$VIO" ] && [ -d "$RED" ] || { log "FAIL no VIO poses or keyframe folder"; exit 1; }
PLANARGS="--min-perp 40 --dir-deg 10 --n-pairs 4 --k 2 --profile new"
# ---- 2. cams (VIO poses, no BA) + short plan (CPU)
if [ ! -e "$OUT/run/dump_ba/cams.npz" ]; then wait_free mkcams; $PY "$N/mkcams.py" "$RED" "$REC" "$VIO" "$OUT/run" >> "$L" 2>&1 || { log "FAIL mkcams"; exit 1; }; fi
if [ ! -e "$OUT/plan/plan.json" ]; then
  wait_free plan; log "step plan"
  (cd "$G" && $PY scan3d/gsmap/gsm_ffs_pairs2.py plan "$OUT/run" --vio "$VIO" --rec "$REC" --out "$OUT/plan" $PLANARGS > "$OUT/plan.log" 2>&1) \
    || { log "FAIL plan (see plan.log)"; exit 1; }
fi
[ "$STOP" = plan ] && { log "STOP after plan"; exit 0; }
# ---- 3. stage A check (CPU, before FFS)
$PY "$N/postrec_check.py" plan --plan "$OUT/plan/plan.json" --rec "$REC" --vio "$VIO" --scan "$OUT/scan" --run "$OUT/run" --out "$OUT/check_a.json" > "$OUT/check_a.log" 2>&1; rc=$?
if [ $rc = 0 ]; then log "CHECK A PASS"; elif [ $rc = 3 ]; then log "CHECK A FAIL: $(python3 -c "import json; print('; '.join(json.load(open('$OUT/check_a.json'))['fails']))")"
  [ $FORCE = 1 ] || [ "$FFSKF" -gt 0 ] || { log "STOP: stage A failed (use --force to continue)"; exit 3; }; else log "FAIL check_a crashed rc $rc"; exit 1; fi
AW=$(python3 -c "import json; print(' | '.join(json.load(open('$OUT/check_a.json'))['warnings']))"); [ -n "$AW" ] && log "CHECK A WARN: $AW"
[ "$STOP" = check ] && { log "STOP after check"; exit 0; }
# ---- 4. partner BA (ba_partners_generic.py; 11-27 night: FFS on VIO-relative partner poses disagrees ~1.4-1.7 px per keyframe,
#    with partner BA 0.33-0.41 px, runs/night_20261127/bafps), short AND 4 m wide partners (review A1) in one BA
FR=$OUT/run; PDIR=$OUT/plan; BAO=$OUT/bag
if [ "$FFSKF" -gt 0 ]; then
  [ $rc = 3 ] && log "rehearsal mode (--ffs-kf $FFSKF): stage A FAIL ignored"
  FR=$OUT/run_ffs$FFSKF; PDIR=$OUT/plan_ffs$FFSKF; BAO=$OUT/bag_ffs$FFSKF
  [ -e "$FR/dump_ba/cams.npz" ] || $PY "$N/mkcams.py" "$RED" "$REC" "$VIO" "$FR" --subset $FFSKF --plan "$OUT/plan/plan.json" >> "$L" 2>&1 || { log "FAIL mkcams subset"; exit 1; }
  if [ ! -e "$PDIR/plan.json" ]; then wait_free plan_subset
    (cd "$G" && $PY scan3d/gsmap/gsm_ffs_pairs2.py plan "$FR" --vio "$VIO" --rec "$REC" --out "$PDIR" $PLANARGS > "$OUT/plan_ffs$FFSKF.log" 2>&1) || { log "FAIL subset plan"; exit 1; }; fi
fi
if [ ! -e "$PDIR/plan_wide.json" ]; then
  wait_free plan4; log "step plan4 (4 m wide partners, B 15-35 cm)"
  (cd "$G" && $PY scan3d/gsmap/gsm_ffs_pairs2.py plan4 "$FR" --vio "$VIO" --rec "$REC" --out "$PDIR" $PLANARGS > "$PDIR/plan4.log" 2>&1) || { log "FAIL plan4 (see $PDIR/plan4.log)"; exit 1; }
fi
log "wide plan: $(python3 -c "import json; d=json.load(open('$PDIR/plan_wide.json')); print({k: d[k] for k in ('kf_with_wide','n_wide_pairs','B_cm_median','src')})")"
X="--run $FR --plan $PDIR/plan.json --plan-wide $PDIR/plan_wide.json --rec $REC --vio $VIO --out $BAO"; [ $FORCE = 1 ] && X="$X --force"; mkdir -p "$BAO"
FFSPY="nice -n $NICE $HOME/scanner/StereoDepthSeg/venv_ffs/bin/python -W ignore"
bastep() {   # bastep STEP MARKER
  [ -e "$2" ] && return 0
  wait_free "$1"; log "step $1 (partner BA)"
  (cd "$G" && source $HOME/scanner/host.env 2>/dev/null; FFS_ROOT=$HOME/scanner/StereoDepthSeg $FFSPY "$N/ba_partners_generic.py" $1 $X > "$BAO/$1.log" 2>&1); local r=$?
  [ $r = 4 ] && { log "STOP $1: the FFS plan rebuilt from the run differs from the saved plan (same partners = False); use --force"; exit 3; }
  [ $r = 0 ] && [ -e "$2" ] || { log "FAIL $1 rc $r (see $BAO/$1.log)"; exit 1; }
}
bastep frames "$BAO/manifest.json"
bastep ba "$BAO/ba/BA_DONE.json"
bastep post "$BAO/post.json"
log "partner BA: $(tr -d '\n ' < "$BAO/post.json" | cut -c1-260)"
# ---- 4b. partner-BA check (review A4; CPU)
$PY "$N/postrec_check.py" ba --post "$BAO/post.json" --out "$OUT/check_ba.json" > "$OUT/check_ba.log" 2>&1; rc=$?
if [ $rc = 0 ]; then log "CHECK BA PASS"; elif [ $rc = 3 ]; then log "CHECK BA FAIL: $(python3 -c "import json; print('; '.join(json.load(open('$OUT/check_ba.json'))['fails']))")"
  [ $FORCE = 1 ] || { log "STOP: partner BA check failed (use --force to continue)"; exit 3; }; else log "FAIL check_ba crashed rc $rc"; exit 1; fi
[ "$STOP" = ba ] && { log "STOP after ba"; exit 0; }
# ---- 5. FFS short (2 m) + wide (4 m), BA poses for keyframe and partner (GPU)
bastep ffs "$BAO/ffs/s1/ffs_info.json"
bastep ffs4 "$BAO/ffs/wide/ffs_info.json"
# ---- 6. stage B check (CPU) on the short pairs; FAIL stops (review A2)
$PY "$N/postrec_check.py" ffs --pairs "$BAO/ffs/pairs" --out "$OUT/check_b.json" > "$OUT/check_b.log" 2>&1; rc=$?
if [ $rc = 0 ]; then log "CHECK B PASS"; elif [ $rc = 3 ]; then log "CHECK B FAIL: $(python3 -c "import json; print('; '.join(json.load(open('$OUT/check_b.json'))['fails']))")"
  [ $FORCE = 1 ] || { log "STOP: stage B failed (use --force to continue)"; exit 3; }; else log "FAIL check_b crashed rc $rc"; exit 1; fi
[ "$STOP" = ffs ] && { log "STOP after ffs"; exit 0; }
A="$BAO/run --vio $VIO --rec $REC --out $BAO/ffs $PLANARGS"
# ---- 7. fuse s12 (short) then fuse4 s4m (wide beyond 1.5 m, cap 4 m) (CPU)
if [ ! -e "$BAO/ffs/s12/fuse_info.json" ]; then
  wait_free fuse; log "step fuse"; (cd "$G" && $PY scan3d/gsmap/gsm_ffs_pairs2.py fuse $A > "$OUT/fuse.log" 2>&1) || { log "FAIL fuse (see fuse.log)"; exit 1; }
fi
if [ ! -e "$BAO/ffs/s4m/fuse_info.json" ]; then
  wait_free fuse4; log "step fuse4 (z-split 1.5, zmax 4)"
  (cd "$G" && $PY scan3d/gsmap/gsm_ffs_pairs2.py fuse4 $A --zmax 4.0 --z-split 1.5 > "$OUT/fuse4.log" 2>&1) || { log "FAIL fuse4 (see fuse4.log)"; exit 1; }
fi
log "fused FFS: $BAO/ffs/s4m (to 4 m), cams with BA poses: $BAO/run/dump_ba/cams.npz"
[ "$STOP" = fuse ] && { log "DONE newrec (stop after fuse)"; exit 0; }
# ---- 8. 2DGS input (CPU) + training (GPU, scoring build --hold 8)
if [ ! -e "$BAO/fused/info.json" ]; then wait_free mkdump; $PY "$N/mkdump.py" "$BAO/run" "$REC" "$BAO/ffs/s4m" "$BAO/fused" >> "$L" 2>&1 || { log "FAIL mkdump"; exit 1; }; fi
if [ ! -e "$BAO/gs/summary.json" ]; then
  wait_free train; log "step train (2DGS $STEPS steps, hold 8; no checkpoints: a power cut restarts training)"
  (cd "$G" && source $HOME/scanner/gsplat_env/env.sh && $PY scan3d/gsmap/gsm_train.py "$BAO/run/dump_ba" --fused "$BAO/fused" --out "$BAO/gs" --surfel 1 --mask-border 1      --fill-w 0.1 --aniso-max 5 --aniso-w 1.0 --max-scale 0.05 --voxel 0.025 --max-gs 2500000 --steps $STEPS --exposure 1 --depth-sigma fused --hold 8 > "$OUT/train.log" 2>&1)     || { log "FAIL train (see train.log)"; exit 1; }
fi
log "train: $(python3 -c "import json; d=json.load(open('$BAO/gs/summary.json')); print({k: d.get(k) for k in ('n_train','n_test','n_gauss','test_psnr','train_psnr','train_s')})")"
[ "$STOP" = train ] && { log "DONE newrec (stop after train)"; exit 0; }
# ---- 9. mesh (GPU render + CPU TSDF); done = gs/mesh.json (written after mesh.ply)
if [ ! -e "$BAO/gs/mesh.json" ]; then
  wait_free mesh; log "step mesh"
  (cd "$G" && source $HOME/scanner/gsplat_env/env.sh && env GSMAP_RUN="$BAO/run" GSMAP_WELD=1 GSMAP_TRUNC=0.04 GSMAP_ZMAX=5.0 GSMAP_ZSIG=1 $PY scan3d/gsmap/gsm_mesh2d.py "$BAO/gs" "$BAO/gs/mesh.ply" > "$OUT/mesh.log" 2>&1)     || { log "FAIL mesh (see mesh.log)"; exit 1; }
  [ -e "$BAO/gs/mesh.json" ] || { log "FAIL mesh: no gs/mesh.json"; exit 1; }
fi
[ "$STOP" = mesh ] && { log "DONE newrec (stop after mesh)"; exit 0; }
# ---- 10. texture (CPU, the ffsonly2_tex recipe: SM2 seam levelling + seam occlusion) + atlas; scoring build: held-out keyframes
#      (index % 8 == 0) are NOT used for texture (review B3); done = tex.done (written after the atlas, review A5c)
if [ ! -e "$BAO/tex.done" ]; then
  wait_free texture; log "step texture (skip-held 1)"
  (cd "$G" && env GSMAP_RUN="$BAO/run" $PY scan3d/gsmap/gsm_texture3.py --dump "$BAO/run/dump_ba" --rec "$REC" --gt lensonly --chunk 0.75 --fill-all 1 --skip-held 1 --no-gain 1      --seam-level 1 --seam-soft 0.5 --seam-occl 1 "$BAO/gs/mesh.ply" "$BAO/tex.glb" > "$OUT/tex.log" 2>&1 && env GSMAP_RUN="$BAO/run" $PY scan3d/gsmap/gsm_atlas8k.py "$BAO/tex.glb" >> "$OUT/tex.log" 2>&1)     || { log "FAIL texture (see tex.log)"; exit 1; }
  echo "{\"made\": \"$(date '+%F %T')\", \"glb\": \"$BAO/tex.glb\", \"skip_held\": 1}" > "$BAO/tex.done.part" && mv -f "$BAO/tex.done.part" "$BAO/tex.done"
fi
log "textured mesh: $BAO/tex.glb"
[ "$STOP" = tex ] && { log "DONE newrec (stop after tex)"; exit 0; }
# ---- 11. Spark splat export (CPU; review 5: the default screen = splats, the mesh stays for collision / minimap / measuring)
ED=$SITE/newrec_$NAME
if [ ! -e "$ED/export.json" ]; then
  wait_free export; log "step export (Spark spz -> $ED)"
  (cd "$G" && $PY scan3d/gsmap/gsm_walk2_export.py --gs "$BAO/gs/gaussians.pt" --dump "$BAO/run/dump_ba" --site "$SITE" --name "newrec_$NAME" --recording "$NAME" > "$OUT/export.log" 2>&1) \
    || { log "FAIL export (see export.log)"; exit 1; }
fi
log "DONE newrec (splats: $ED/gs2d_sh3.spz, views: $ED/view_compare/views.json; textured mesh: $BAO/tex.glb)"
