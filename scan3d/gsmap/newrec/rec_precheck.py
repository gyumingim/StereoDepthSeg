#!/usr/bin/env python3
"""Recording pre-check for newrec (review 11-29 A3). CPU, seconds. Runs BEFORE any VIO / FFS step.

  python rec_precheck.py REC --out OUT.json        exit 0 = PASS (warnings allowed), 3 = FAIL, 2 = usage

FAIL (newrec stops; --force does NOT skip this):
  meta.json missing / unreadable; save_fps (else fps) not a positive number; frame-timestamp rate (median t_mid interval) off the meta
  rate by > 5 %; width/height missing or not 1920x1080 (kf_ba.py in the fixes worktree, make_reduced and the lp_replay remap assume
  1920x1080; newrec's own scripts read the size from meta but the fixes steps cannot); meta complete != true; frames_cam5.csv rows
  != meta frames; mp4 frame count (container) differs from the CSV by > 2 frames.
WARN (logged, run continues): color_lock missing / not confirmed, share of color_locked = 1 rows; res_matched share / frames_unmatched;
  rolling_shutter_skew_ns missing or != 121801 (6.54 ms, the lens/VIO calibration was made with it) by > 2 %; frame_duration_ns vs 1/fps;
  focus_dpt_request != 0.5; exposure != 2 ms.
"""
import csv, json, sys, time
from pathlib import Path

import numpy as np

SKEW_REF_NS = 6540750          # 121801 std60 frames_cam5.csv rolling_shutter_skew_ns (the lens file + VIO config were made on this mode)
W_REQ, H_REQ = 1920, 1080


def num(x):
    try:
        v = float(x)
        return v if np.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def check(rec):
    rec = Path(rec); fails, warns = [], []; r = dict(rec=str(rec))
    try:
        m = json.loads((rec / "meta.json").read_text())
    except Exception as e:
        return dict(r, PASS=False, fails=[f"meta.json unreadable: {type(e).__name__}: {e}"], warnings=[])
    fps = num(m.get("save_fps")) or num(m.get("fps"))
    r["fps_meta"] = fps
    if not fps or fps <= 0:
        fails.append(f"no frame rate in meta.json (save_fps={m.get('save_fps')!r}, fps={m.get('fps')!r})")
    w, h = num(m.get("width")), num(m.get("height")); r["size"] = [w, h]
    if w is None or h is None:
        fails.append("width/height missing in meta.json")
    elif (int(w), int(h)) != (W_REQ, H_REQ):
        fails.append(f"resolution {int(w)}x{int(h)} != {W_REQ}x{H_REQ} (fixes kf_ba.py / make_reduced / lp_replay remap are 1920x1080 only)")
    if m.get("complete") is not True:
        fails.append(f"meta complete = {m.get('complete')!r} (recording not closed cleanly)")
    rows = []
    try:
        with open(rec / "frames_cam5.csv", newline="") as f:
            rows = list(csv.DictReader(f))
    except Exception as e:
        fails.append(f"frames_cam5.csv unreadable: {e}")
    r["csv_rows"] = len(rows); r["meta_frames"] = m.get("frames")
    if rows and num(m.get("frames")) is not None and len(rows) != int(m["frames"]):
        fails.append(f"frames_cam5.csv rows {len(rows)} != meta frames {m['frames']}")
    if rows:
        key = "t_mid_ns" if "t_mid_ns" in rows[0] else "physical_ts_ns"
        t = np.array([int(x[key]) for x in rows if num(x.get(key))], np.int64); dt = np.diff(t); dt = dt[dt > 0]
        meas = 1e9 / float(np.median(dt)) if len(dt) else None; r["fps_timestamps"] = meas
        if fps and meas and abs(meas / fps - 1) > 0.05:
            fails.append(f"meta {fps:g} fps but frame timestamps {meas:.2f} fps (> 5 % apart)")
        if len(dt):
            r["dt_max_ms"] = float(dt.max() * 1e-6)
            if fps and dt.max() * 1e-9 > 3.0 / fps:
                warns.append(f"largest frame gap {dt.max() * 1e-6:.1f} ms (> 3 frame intervals: dropped frames)")
    try:
        import cv2
        cap = cv2.VideoCapture(str(rec / "cam5.mp4")); nmp4 = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)); vw, vh = int(cap.get(3)), int(cap.get(4)); cap.release()
        r["mp4_frames"] = nmp4; r["mp4_size"] = [vw, vh]
        if nmp4 <= 0:
            fails.append("cam5.mp4 missing or unreadable")
        else:
            if rows and abs(nmp4 - len(rows)) > 2:
                fails.append(f"cam5.mp4 has {nmp4} frames but frames_cam5.csv {len(rows)}")
            elif rows and nmp4 != len(rows):
                warns.append(f"cam5.mp4 {nmp4} frames vs csv {len(rows)} (<= 2 apart)")
            if w and h and (vw, vh) != (int(w), int(h)):
                fails.append(f"cam5.mp4 is {vw}x{vh} but meta says {int(w)}x{int(h)}")
    except ImportError:
        warns.append("cv2 not available: mp4 frame count not checked")
    # ---- warnings (sensor mode, colour lock, focus, exposure)
    cl = m.get("color_lock"); r["color_lock"] = cl
    if not isinstance(cl, dict):
        warns.append("no color_lock in meta.json (app <= 0.6.42: white balance / tone curve not locked)")
    elif cl.get("confirmed") is not True:
        warns.append(f"color_lock not confirmed (method {cl.get('method')}, error {cl.get('error')})")
    if rows and "color_locked" in rows[0]:
        sh = float(np.mean([x.get("color_locked") == "1" for x in rows])); r["color_locked_share"] = sh
        if sh < 0.98:
            warns.append(f"only {100 * sh:.1f} % of frames color_locked = 1")
    if rows and "res_matched" in rows[0]:
        sh = float(np.mean([x.get("res_matched") == "1" for x in rows])); r["res_matched_share"] = sh
        if sh < 0.98:
            warns.append(f"only {100 * sh:.1f} % of frames res_matched = 1 (per-frame capture values reused)")
    if num(m.get("frames_unmatched")):
        warns.append(f"meta frames_unmatched = {m.get('frames_unmatched')}")
    sk = [num(x.get("rolling_shutter_skew_ns")) for x in rows] if rows and "rolling_shutter_skew_ns" in rows[0] else []
    sk = [v for v in sk if v is not None and v > 0]
    if not sk:
        warns.append("rolling_shutter_skew_ns missing / -1 in frames_cam5.csv (sensor mode unknown)")
    else:
        med = float(np.median(sk)); r["rolling_shutter_skew_ns_med"] = med
        if abs(med / SKEW_REF_NS - 1) > 0.02:
            warns.append(f"rolling shutter skew {med * 1e-6:.3f} ms != 121801 {SKEW_REF_NS * 1e-6:.3f} ms: different sensor mode (crop / readout) -> "
                         "lens file and VIO config may not fit; check the lens before trusting the map")
    if rows and "frame_duration_ns" in rows[0]:
        fd = [num(x.get("frame_duration_ns")) for x in rows]; fd = [v for v in fd if v and v > 0]
        if fd:
            r["frame_duration_ns_med"] = float(np.median(fd))
            if fps and abs(np.median(fd) * 1e-9 * fps - 1) > 0.05:
                warns.append(f"frame_duration {np.median(fd) * 1e-6:.2f} ms vs 1/fps {1e3 / fps:.2f} ms (sensor runs at another rate than saved)")
    fo = num(m.get("focus_dpt_request")); r["focus_dpt_request"] = fo
    if fo is None or abs(fo - 0.5) > 1e-6:
        warns.append(f"focus_dpt_request {m.get('focus_dpt_request')!r} != 0.5 (lens calibration made at 0.5 dpt)")
    ex = num(m.get("exposure_ns_set")) or num(m.get("exp_us_request") and float(m["exp_us_request"]) * 1000); r["exposure_ns"] = ex
    if ex is None or abs(ex - 2e6) > 1e4:
        warns.append(f"exposure {ex} ns != 2 ms")
    return dict(r, PASS=not fails, fails=fails, warnings=warns)


def main():
    if len(sys.argv) < 2 or sys.argv[1].startswith("-"):
        print(__doc__); sys.exit(2)
    rec = sys.argv[1]; out = sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else None
    r = check(rec); r["made"] = time.strftime("%F %T"); r["script"] = str(Path(__file__).resolve())
    if out:
        Path(out).parent.mkdir(parents=True, exist_ok=True); tmp = Path(str(out) + ".tmp"); tmp.write_text(json.dumps(r, indent=1, default=float))
        tmp.replace(out)
    print(json.dumps(r, indent=1, default=float))
    sys.exit(0 if r["PASS"] else 3)


if __name__ == "__main__":
    main()
