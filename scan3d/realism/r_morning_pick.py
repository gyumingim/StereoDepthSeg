#!/usr/bin/env python3
"""realism 11-30 ORCH v5: material for the user's morning blind pick  base_s0  vs  c05b  (the user's pick is final).

Pairs (same pose, one render per map, left/right randomised with a fixed seed, hidden key in R/morning/key.json):
 (a) 8 photo positions (third panel = the real photo, REC_IMG), shuffled: 2 best + 2 worst G1 partner frames by per-frame LPIPS in
     R/c05b/heldout.npz (c05b - base_s0, >= 30 frames apart), 3 random G1 frames (fixed seed, one per third of the path), and the G2
     chunk-6 location (ruler_v2/chunks.json chunk 6 test_frames, first one that is not a training keyframe; c05b slightly worse there).
 (b) open side poses 199, 104, 112, 102, 186, 189, 190 (ruler_v2/side_poses.npz T[open], as r_pose_render.py), no photo, plus the 2
     RULER_v2 rule-U controls at 2 random unused open poses: identical pair (base_s0 both sides) and seed pair (base_s0 vs base_s1).
     Shuffled within the section. Captions are neutral until every choice is made (page 'reveal' button, then choices lock).
 (c) 4 white-wall / ceiling close-ups: training keyframes with the largest MoGe fill share (inputs/fused_moge_b F == 2), at least 25
     keyframes apart; camera moved 0.3 m along the horizontal camera-right and yawed 15 deg about the world vertical (ba2 y) back toward
     the original target (step right -> turn left), side alternating R, L, R, L (same rule as ruler/views.json off-path views).
 (d) off-path fly-through: 120 frames, 30 fps, 960x540; the 41-keyframe window with the largest mean fill share, positions and
     rotations smoothed (Gaussian, sigma 2 keyframes), interpolated uniformly in keyframe index, then shifted 25 cm along the horizontal
     camera-right (no yaw). H.264 via the imageio_ffmpeg ffmpeg binary (libx264, yuv420p, crf 18); fallback cv2 'mp4v'.
Renders: r_v2.Map (2DGS / 3DGS as trained, SH 3, near 0.02, far 20); R_NO_ISP=1 is set by the cmd (= what the viewer shows; neither map
has an ISP). No border fill: the raw render is shown (photo panel = undistorted photo).
Outputs: site/realism/morning/pair_NN.jpg (A | B [| photo]), fly_A.mp4, fly_B.mp4, pairs.json (captions, NO key); R/morning/key.json;
R/morning/raw/<map>/*.png (unlabelled renders); site/morning_pick.html.
  python r_morning_pick.py plan     CPU only: selection + key + pairs.json + HTML (placeholders until rendered)
  python r_morning_pick.py render   GPU: everything
v2 (11-30, ORCH: the user looks at the Spark viewer, not gsplat):  [--backend=gsplat|spark]  (default gsplat = everything above unchanged)
  --backend=spark (plan and render): every STILL image (photo-spot pairs, side poses, close-ups, both controls) is a headless Spark capture
  (realism/r_gv.py capture machinery: walk2.html?cmp=1&q=full&fade=0, pixel ratio 1, 960x540, camera-to-world T, off-axis projection from K)
  of site/walk2/gv_<map>_sh3.spz at exactly the planned pose / K (asserted: K == cams Kr, size 960x540, else STOP). Pose list for all
  still views -> R/morning/poses_spark.json, per map subset -> R/morning/spark/poses_<map>.json, captures -> R/morning/spark/<map>/p<NN>.png
  (one Edge session per map; identical control = ONE base_s0 capture shown twice). The plan is NOT redone: the recomputed plan must equal
  the existing R/morning/key.json (pairs, left/right, controls, fly) or the run stops; key.json keeps its 'made'. Fly-through videos stay
  gsplat renders (labelled on the page). Photo panels unchanged. Spark near/far = 0.03 / 80 (viewer), gsplat 0.02 / 20.
  Live blind question (both backends): site/walk2/pick_ga_sh3.spz / pick_na_sh3.spz = copies of gv_base_s0_sh3.spz / gv_c05b_sh3.spz in an
  order drawn with seed SEED + 1 (made by cmd_morning_pick2.sh); which is which ONLY in key.json "live". After the reveal the page shows
  the rule notes and the GV numbers read from R/c22/summary.json (r_gv.py summary) at plan/render time.
"""
import json, os, shutil, subprocess, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "appear")); sys.path.insert(0, str(HERE.parent / "gsmap"))
from common import REC_IMG, cams, partner_frames  # noqa: E402

S = HERE.parent; R = S / "runs/realism_20261129"; N = S / "runs/gsmap_20261125_121801_v2"
MAPS = dict(base_s0=N / "ffsonly_ba2/b/gs/gaussians.pt", c05b=R / "c05b/gs/gaussians.pt")
FB = R / "inputs/fused_moge_b"; RV = R / "ruler_v2"
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site"); OUT = SITE / "realism/morning"; MD = R / "morning"
SIDE = [199, 104, 112, 102, 186, 189, 190]; SEED = 20261130; NFLY, FPS, WIN = 120, 30, 20
W, H = 960, 540
ALLMAPS = dict(MAPS, base_s1=S / "runs/noise_floor_20261128/seed1/gs/gaussians.pt")   # base_s1 only for the seed control pair
GVSPZ = {m: SITE / "walk2" / f"gv_{m}_sh3.spz" for m in ALLMAPS}                      # viewer-encoded maps (r_export, c22)
SPD = MD / "spark"; C22SUM = R / "c22/summary.json"
LIVE = dict(ga="walk2/pick_ga_sh3.spz", na="walk2/pick_na_sh3.spz")                   # neutral copies made by cmd_morning_pick2.sh


def opt(k, d=None):
    for a in sys.argv:
        if a.startswith(f"--{k}="):
            return a.split("=", 1)[1]
    return d


def live_key():
    """blind live-viewer question: which map is 'ga' / 'na'. Drawn with SEED + 1 (independent of the pair draws). Private (key.json only)."""
    sw = bool(np.random.default_rng(SEED + 1).integers(2))
    ga, na = ("c05b", "base_s0") if sw else ("base_s0", "c05b")
    return dict(ga=ga, na=na, files=dict(LIVE), src=dict(ga=str(GVSPZ[ga]), na=str(GVSPZ[na])), seed=SEED + 1,
                rule="np.random.default_rng(SEED + 1).integers(2): 1 -> ga = c05b, 0 -> ga = base_s0; files are byte copies (cp)")


def same(a, b):
    """plan equality (floats to 1e-9)."""
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(same(a[k], b[k]) for k in a)
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    if isinstance(a, float) or isinstance(b, float):
        return isinstance(a, (int, float)) and isinstance(b, (int, float)) and abs(a - b) <= 1e-9 * max(1.0, abs(a), abs(b))
    return a == b


def gv_line():
    """GV numbers (real-viewer ruler) from R/c22/summary.json (r_gv.py summary), plain numbers; '아직 없음' if missing."""
    if not C22SUM.exists():
        return "아직 없음"
    try:
        d = json.loads(C22SUM.read_text()); out = []
        for p in ("c05b-base_s0", "c05s1-base_s1"):
            x = d.get("diffs", {}).get(p)
            if not x:
                out.append(f"{p}: 없음"); continue
            lab = {"c05s1-base_s1": "c05b 를 씨앗만 바꿔 다시 만든 것 (씨앗 1 기준 지도 대비)"}.get(p, p)   # 12-01 plain words
            out.append(f"{lab}: LPIPS {x['spark_vs_photo_lpips']['diff']:+.5f}, PSNR {x['spark_vs_photo_psnr']['diff']:+.4f} dB")
        sd = d.get("sd_gv", {})
        f = lambda v: "없음" if v is None else f"{v:.6f}"  # noqa: E731
        out.append(f"씨앗 흔들림: LPIPS {f(sd.get('spark_vs_photo_lpips'))}, PSNR {f(sd.get('spark_vs_photo_psnr'))} dB")
        return "; ".join(out) + f" (summary.json {d.get('made', '?')})"
    except Exception as e:   # noqa: BLE001
        return f"아직 없음 (summary.json 읽기 실패: {type(e).__name__})"


def reveal_text(it):
    """caption shown only after every choice is made (audit fix 2). Says what kind of scene it was, never which side is which."""
    if it.get("control") == "identical":
        return "대조 1: 양쪽이 완전히 같은 그림 (정답 '같음')"
    if it.get("control") == "seed":
        return "대조 2: 기준 지도 두 개 (학습 씨앗만 다름) — 보통 '같음' 이어야 함"
    k = it["kind"]
    if k in ("best", "worst", "random"):
        t = dict(best="점수로 후보가 가장 많이 좋아진 사진 위치", worst="<b class=bad>점수로 후보가 가장 많이 나빠진 사진 위치</b>",
                 random="무작위로 고른 사진 위치")[k]
        return f"{t} (LPIPS 차 후보-기준 {it['d_lpips']:+.3f}, 낮을수록 좋음)"
    if k == "chunk6":
        return ("<b class=bad>구간 6 위치</b>: 길을 빼고 다시 학습한 시험에서 후보가 4 번 모두 조금 나빠졌던 곳"
                + (" (이 사진은 두 지도 모두 학습에 쓴 키프레임)" if it.get("kf_in_base_training") else ""))
    if k == "side":
        return "옆 시점 (지난 c05b 검사에서 따로 눈으로 확인한 나쁜 자리 중 하나)" if it["pose"] in (186, 189, 190) else "옆 시점"
    return f"AI 메움 {it['fill'] * 100:.0f} % 인 키프레임에서 {'오른쪽' if it['side'] == 'R' else '왼쪽'}으로 30 cm, 15° 돌림"


def unit(v):
    return v / max(np.linalg.norm(v), 1e-12)


def roty_world(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def right_h(T):
    r = T[:3, 0].copy(); r[1] = 0; return unit(r)   # ba2 world: y = vertical (down)


def side_move(T, dist, yaw_deg, side):
    """step `side` (+1 right / -1 left) along horizontal camera-right, yaw about world y back toward the original target."""
    rh = right_h(T) * side; Tn = T.copy(); Tn[:3, 3] = T[:3, 3] + dist * rh
    if yaw_deg:
        for a in (np.radians(yaw_deg), -np.radians(yaw_deg)):
            Rn = roty_world(a) @ T[:3, :3]
            if Rn[:, 2] @ rh < 0:   # forward now leans against the step direction = back toward the target
                Tn[:3, :3] = Rn; break
    return Tn


def quat(Rm):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(Rm).as_quat()


def fill_share(kf):
    sh = {}
    for k in kf:
        p = FB / f"{int(k):05d}.npz"
        sh[int(k)] = float((np.load(p)["F"] == 2).mean()) if p.exists() else 0.0
    return sh


def fly_path(kf, T, sh):
    from scipy.ndimage import gaussian_filter1d
    from scipy.spatial.transform import Rotation, Slerp
    s = np.array([sh[int(k)] for k in kf]); m = np.convolve(s, np.ones(2 * WIN + 1) / (2 * WIN + 1), mode="valid")
    c = int(np.argmax(m)) + WIN; lo, hi = c - WIN, c + WIN + 1
    P = gaussian_filter1d(T[:, :3, 3], 2, axis=0, mode="nearest")
    q = np.array([quat(t[:3, :3]) for t in T])
    for i in range(1, len(q)):                       # sign continuity before smoothing
        if q[i] @ q[i - 1] < 0: q[i] = -q[i]
    q = gaussian_filter1d(q, 2, axis=0, mode="nearest"); q /= np.linalg.norm(q, axis=1, keepdims=True)
    idx = np.arange(lo, hi); u = np.linspace(lo, hi - 1, NFLY)
    sl = Slerp(idx, Rotation.from_quat(q[lo:hi])); Rs = sl(u).as_matrix()
    Ps = np.stack([np.interp(u, idx, P[lo:hi, j]) for j in range(3)], 1)
    out = []
    for Rm, p in zip(Rs, Ps):
        t = np.eye(4); t[:3, :3] = Rm; t[:3, 3] = p; out.append(side_move(t, 0.25, 0, +1))
    return out, dict(kf_window=[int(kf[lo]), int(kf[hi - 1])], kf_index=[lo, hi - 1], mean_fill=float(m[c - WIN]),
                     path_m=float(np.linalg.norm(np.diff(Ps, axis=0), axis=1).sum()))


def plan(backend="gsplat"):
    kf, T, K, (w, h), _ = cams(); assert (w, h) == (W, H)
    items = []
    z = np.load(R / "c05b/heldout.npz"); fr = z["frames"]; d = z["c05b__lpips"] - z["base_s0__lpips"]; o = np.argsort(d)
    _, TF = partner_frames()
    def spread(order, k, gap=30):   # skip near-duplicate frames (neighbouring partner frames show the same spot)
        out = []
        for i in order:
            if all(abs(int(fr[i]) - int(fr[j])) >= gap for j in out): out.append(int(i))
            if len(out) == k: break
        return out
    rng = np.random.default_rng(SEED)
    # photo frames (audit fix 3): 2 best + 2 worst (spread), 3 random G1 frames (one per third of the path, >= 30 frames from the others),
    # the G2 chunk-6 location (where c05b was slightly worse in every twin run): first chunk-6 test frame that is not a training keyframe.
    ch6 = json.loads((RV / "chunks.json").read_text())["chunks"][6]; kfs = set(int(k) for k in kf)
    f6 = next((int(f) for f in ch6["test_frames"] if int(f) not in kfs and int(f) in TF), int(ch6["test_frames"][0]))
    best, worst = spread(o, 2), spread(o[::-1], 2); used = best + worst; rnd = []
    thirds = np.array_split(np.argsort(fr), 3)
    for th in thirds:
        cand = [int(i) for i in th if all(abs(int(fr[i]) - int(fr[j])) >= 30 for j in used + rnd) and abs(int(fr[i]) - f6) >= 30]
        rnd.append(int(rng.choice(cand)))
    ph = [("best", i) for i in best] + [("worst", i) for i in worst] + [("random", i) for i in rnd]
    pa = []
    for kind, i in ph:
        f = int(fr[i])
        pa.append(dict(sec="a", kind=kind, frame=f, d_lpips=round(float(d[i]), 4), lpips_base_s0=round(float(z["base_s0__lpips"][i]), 4),
                       lpips_c05b=round(float(z["c05b__lpips"][i]), 4), T=TF[f], K=K, photo=str(REC_IMG / f"{f:05d}.jpg")))
    pa.append(dict(sec="a", kind="chunk6", frame=f6, kf_in_base_training=f6 in kfs, T=TF[f6], K=K, photo=str(REC_IMG / f"{f6:05d}.jpg")))
    items += [pa[i] for i in rng.permutation(len(pa))]          # neutral order: best/worst not in fixed slots
    sp = np.load(RV / "side_poses.npz"); P = sp["T"][sp["open"]]; Ks = sp["K"].astype(np.float64)
    pb = [dict(sec="b", kind="side", pose=i, T=P[i], K=Ks) for i in SIDE]
    # controls (RULER_v2 rule U, audit fix 1): identical pair (base_s0 both sides) + seed pair (base_s0 vs base_s1), at unused open side poses
    free = [i for i in range(len(P)) if i not in SIDE]; ci_ = rng.choice(free, 2, replace=False)
    pb.append(dict(sec="b", kind="side", control="identical", pose=int(ci_[0]), T=P[int(ci_[0])], K=Ks, maps=("base_s0", "base_s0")))
    pb.append(dict(sec="b", kind="side", control="seed", pose=int(ci_[1]), T=P[int(ci_[1])], K=Ks, maps=("base_s0", "base_s1")))
    items += [pb[i] for i in rng.permutation(len(pb))]
    sh = fill_share(kf); order = np.argsort([-sh[int(k)] for k in kf]); pick = []
    for ci in order:
        if all(abs(int(ci) - p) >= 25 for p in pick): pick.append(int(ci))
        if len(pick) == 4: break
    for j, ci in enumerate(pick):
        side = 1 if j % 2 == 0 else -1
        items.append(dict(sec="c", kind="closeup", kf=int(kf[ci]), fill=round(sh[int(kf[ci])], 3), side="R" if side > 0 else "L",
                          T=side_move(T[ci], 0.30, 15, side), K=K))
    fly, finfo = fly_path(kf, T, sh)
    m_ = len(items) + 1   # balanced: half the pairs (+video) swapped, random order
    sw = rng.permutation(np.arange(m_) < m_ // 2)
    for n, (it, s) in enumerate(zip(items, sw[:-1]), 1):
        a, b = it.get("maps", ("base_s0", "c05b"))
        it["n"] = n; it["A"], it["B"] = (b, a) if s else (a, b)
    flykey = dict(zip("AB", ("c05b", "base_s0") if sw[-1] else ("base_s0", "c05b")))
    MD.mkdir(parents=True, exist_ok=True); OUT.mkdir(parents=True, exist_ok=True)
    priv = lambda it: {k: v for k, v in it.items() if k not in ("T", "K", "photo", "maps")}  # noqa: E731
    key = dict(made=time.strftime("%F %T"), script=__file__, seed=SEED, maps={k: str(v) for k, v in ALLMAPS.items()},
               pairs=[priv(it) for it in items], controls=[dict(n=it["n"], control=it["control"], A=it["A"], B=it["B"]) for it in items if it.get("control")],
               fly=dict(flykey, **finfo), rule=__doc__)
    key = json.loads(json.dumps(key))   # plain JSON types (same as written)
    live = live_key()
    if backend == "spark":
        # v2: do NOT re-plan. The recomputed plan must equal the existing key.json (pairs, left/right, controls, fly); key keeps its 'made'.
        kp = MD / "key.json"
        if not kp.exists():
            sys.exit("STOP: --backend=spark needs the existing plan R/morning/key.json (run without it would be a new plan)")
        old = json.loads(kp.read_text())
        bad = [k for k in ("seed", "pairs", "controls", "fly") if not same(old.get(k), key[k])]
        if bad:
            sys.exit(f"STOP: recomputed plan differs from R/morning/key.json in {bad}; not re-planning / re-randomising")
        if "live" in old and not same(old["live"], live):
            sys.exit("STOP: key.json 'live' differs from the SEED + 1 draw")
        key = dict(old, live=live, stills_backend="spark", v2_script=__file__,
                   spark=dict(spz={m: str(p) for m, p in GVSPZ.items()}, poses=str(MD / "poses_spark.json"), captures=str(SPD)))
    else:
        key["live"] = live
    (MD / "key.json").write_text(json.dumps(key, indent=1))
    # public manifest: neutral only (no kind / control / lpips / side; live files only, not which map is which)
    pubs = [dict(n=it["n"], sec=it["sec"], **{k: it[k] for k in ("frame", "pose", "kf") if k in it}) for it in items]
    man = dict(made=key["made"], pairs=pubs, fly=finfo, note="left/right key, scene kinds and controls are in R/morning/key.json (not here)",
               stills=backend, live=dict(LIVE))
    (OUT / "pairs.json").write_text(json.dumps(man, indent=1))
    man = dict(man, reveal={it["n"]: reveal_text(it) for it in items}, heldout=dict(n_frames=int(len(d)), n_better=int((d < 0).sum())))
    write_html(man, backend)
    return items, fly, flykey


def to_bgr(rgb):
    a = rgb.cpu().numpy() if hasattr(rgb, "cpu") else rgb
    return (np.clip(a, 0, 1)[..., ::-1] * 255 + 0.5).astype(np.uint8)


def label(im, t):
    im = im.copy(); cv2.putText(im, t, (16, 52), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (0, 0, 0), 8, cv2.LINE_AA)
    cv2.putText(im, t, (16, 52), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (255, 255, 255), 3, cv2.LINE_AA); return im


class Vid:
    def __init__(self, path):
        self.path = path; self.p = None; self.cv = None
        try:
            import imageio_ffmpeg
            exe = imageio_ffmpeg.get_ffmpeg_exe()
            self.p = subprocess.Popen([exe, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", str(FPS),
                                       "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18", "-preset", "medium",
                                       "-movflags", "+faststart", str(path)], stdin=subprocess.PIPE)
            self.codec = "h264 (libx264)"
        except Exception as e:   # noqa: BLE001
            print("ffmpeg unavailable, cv2 mp4v fallback:", e); self.cv = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
            self.codec = "mp4v (cv2)"

    def write(self, im):
        if self.p: self.p.stdin.write(np.ascontiguousarray(im).tobytes())
        else: self.cv.write(im)

    def close(self):
        if self.p:
            self.p.stdin.close(); rc = self.p.wait(); assert rc == 0, f"ffmpeg rc {rc}"
        else: self.cv.release()


def spark_capture(items, Kref):
    """v2: headless Spark captures of gv_<map>_sh3.spz at exactly the planned still poses (r_gv.capture, one Edge session per map).
    Returns raw[map][n] = BGR uint8 960x540. Identical control: base_s0 is captured once at that pose and shown on both sides."""
    import hashlib
    import r_gv as G
    bad = [it["n"] for it in items if np.asarray(it["K"], float).shape != (3, 3) or np.abs(np.asarray(it["K"], float) - Kref).max() > 1e-6]
    if bad or (W, H) != (960, 540):
        sys.exit(f"STOP: planned stills {bad} use intrinsics / size the Spark capture job (one K, 960x540) cannot reproduce exactly")
    for it in items:
        Tm = np.asarray(it["T"], float)
        assert Tm.shape == (4, 4) and np.allclose(Tm[3], [0, 0, 0, 1]) and abs(np.linalg.det(Tm[:3, :3]) - 1) < 1e-6, f"pose {it['n']} not rigid c2w"
    for m in ALLMAPS:
        assert GVSPZ[m].exists(), f"STOP: missing {GVSPZ[m]}"
    K3 = [[float(v) for v in r] for r in np.asarray(Kref, float)]
    allp = dict(made=time.strftime("%F %T"), script=__file__, W=W, H=H, K=K3,
                rules="planned still views of R/morning/key.json; T = camera-to-world (ba2 world, same T the gsplat path inverts); "
                      "K = cams Kr for every view (asserted); Spark capture = realism/r_gv.py capture (walk2.html?cmp=1&q=full&fade=0)",
                poses=[dict(id=f"p{it['n']:02d}", kind="still", n=it["n"], sec=it["sec"], T=[[float(v) for v in r] for r in np.asarray(it["T"], float)],
                            maps=sorted({it["A"], it["B"]})) for it in items])
    SPD.mkdir(parents=True, exist_ok=True); G.wjson(MD / "poses_spark.json", allp)
    raw, info = {}, {}
    for nm in ALLMAPS:
        sub = [p for p in allp["poses"] if nm in p["maps"]]
        if not sub: continue
        pf = SPD / f"poses_{nm}.json"
        G.wjson(pf, dict(allp, poses=[dict(id=p["id"], kind=p["kind"], n=p["n"], T=p["T"]) for p in sub]))
        od = SPD / nm
        if (od / "capture.json").exists():   # r_gv skips an existing capture: only accept it if it used these exact poses and this file
            c = json.loads((od / "capture.json").read_text())
            if c.get("poses_sha256") != G.sha(pf) or c.get("spz_bytes") != GVSPZ[nm].stat().st_size or c.get("set") != "all":
                sys.exit(f"STOP: {od}/capture.json is from other poses / another file; move it away by hand (no deletes here)")
        G.POSES = pf   # r_gv.capture reads its pose list from the module global POSES
        t0 = time.time(); G.capture(f"morning_{nm}", str(GVSPZ[nm]), str(od), "all")
        c = json.loads((od / "capture.json").read_text())
        assert c["pose_ids"] == [p["id"] for p in sub], (nm, c["pose_ids"])
        raw[nm] = {}
        for p in sub:
            im = cv2.imread(str(od / f"{p['id']}.png")); assert im is not None and im.shape == (H, W, 3), (nm, p["id"])
            raw[nm][p["n"]] = im
        uns = [r["id"] for r in c["win"]["rows"] if not r["settled"]]
        info[nm] = dict(n=len(sub), runtime_s=c["runtime_s"], wall_s=round(time.time() - t0, 1), unsettled=uns, spz_sha256=c["spz_sha256"],
                        errors_js=c["win"].get("errors_js"), page_errors=c["win"].get("page_errors", [])[:3])
        print("spark", nm, len(sub), "captures", c["runtime_s"], "s; unsettled", len(uns), flush=True)
    G.wjson(SPD / "spark_info.json", dict(made=time.strftime("%F %T"), poses=str(MD / "poses_spark.json"),
                                          poses_sha256=hashlib.sha256((MD / "poses_spark.json").read_bytes()).hexdigest(), maps=info))
    return raw


def render(items, fly, flykey, Kfly, backend="gsplat"):
    import torch
    import r_v2 as V
    raw = spark_capture(items, np.asarray(Kfly, float)) if backend == "spark" else {}
    for nm, path in ALLMAPS.items():   # each map renders only the pairs it appears in (identical control: one render shown twice)
        todo = [] if backend == "spark" else [it for it in items if nm in (it["A"], it["B"])]
        if not todo and nm not in flykey.values(): continue
        mp = V.Map(str(path)); assert (mp.W, mp.H) == (W, H); rd = MD / "raw" / nm; rd.mkdir(parents=True, exist_ok=True)
        if backend != "spark": raw[nm] = {}
        for it in todo:
            rgb, _, _ = mp.render(np.linalg.inv(it["T"]), it["K"], ed=False); im = to_bgr(rgb); raw[nm][it["n"]] = im
            cv2.imwrite(str(rd / f"pair_{it['n']:02d}.png"), im)
        if nm in flykey.values():
            v = Vid(MD / f"fly_{nm}.mp4")
            for t in fly:
                rgb, _, _ = mp.render(np.linalg.inv(t), Kfly, ed=False); v.write(to_bgr(rgb))
            v.close(); print("video", nm, v.codec, flush=True)
        print("rendered", nm, len(todo), "pairs", mp.info, flush=True)
        del mp; torch.cuda.empty_cache()
    for it in items:
        pan = [label(raw[it["A"]][it["n"]], "A"), label(raw[it["B"]][it["n"]], "B")]
        if it.get("photo"):
            pan.append(label(cv2.imread(it["photo"]), "photo"))
        sep = np.full((H, 6, 3), 40, np.uint8); row = pan[0]
        for p in pan[1:]: row = np.hstack([row, sep, p])
        cv2.imwrite(str(OUT / f"pair_{it['n']:02d}.jpg"), row, [cv2.IMWRITE_JPEG_QUALITY, 90])
    for ab, nm in flykey.items():
        shutil.copyfile(MD / f"fly_{nm}.mp4", OUT / f"fly_{ab}.mp4")
    print("wrote", OUT, len(items), "pairs + fly_A/fly_B")


SEC = dict(
    a=("사진 위치 8 곳 (오른쪽 'photo' = 진짜 사진)",
       "실제 사진을 찍은 자리에서 두 지도를 그렸습니다. 진짜 사진과 더 닮고 더 진짜 같은 쪽을 고르세요."),
    b=("옆 시점 9 곳 (사진 없음)",
       "걸어간 길에서 벗어난 자리에서 본 모습입니다. 진짜 사진이 없으니 '방이 진짜처럼 보이는지' 만 보세요."),
    c=("벽·천장 가까이 4 곳",
       "벽·천장 가까이에서 옆으로 30 cm 옮기고 15° 돌려 봤습니다. 벽이 평평하고 뚫림·번짐·뒤가 비쳐 보임이 없는지 보세요."),
)
AFTER = ('사진 위치는 점수로 후보가 가장 좋아진 2 곳, 가장 나빠진 2 곳, 무작위 3 곳(길 전체에서 고르게), '
         '그리고 다른 시험(구간 6)에서 후보가 조금 나빴던 곳 1 곳. 전체 @@NF@@ 장 중 후보가 점수로 나은 장면은 @@NB@@ 장. '
         '옆 시점 9 곳 중 2 곳은 대조(같은 그림 / 씨앗만 다른 기준 지도) 입니다. 벽·천장 4 곳은 후보가 AI 깊이로 가장 많이 메운 키프레임에서 골랐습니다.')


RULES = ("규칙으로 본 결과 (참고): ① 미리 적어 둔 옛 규칙(뺀 구간 6 개 중 4 개 이상 좋아짐)으로는 c05b 가 씨앗 0 에서 3/6 이라 승격하지 않았습니다. "
         "② 그 뒤에 만든 새 규칙(구간 평균 + 잡음 3 배)이었다면 통과했을 것입니다 (평균 LPIPS −0.015, 문턱 −0.0044). "
         "③ 반대로 '벽 뒤가 비쳐 보임' 을 지킴 조건에 넣으면 1 단계에서 떨어졌을 것입니다 (+8 SD). "
         "그래서 규칙이 아니라 직접 고르신 결과로 정합니다. 뷰어(Spark)로 잰 숫자: {GV_LINE}")
TOPNOTE = dict(spark="아래 정지 그림은 실제 뷰어(Spark)로 찍은 화면입니다.", gsplat="gsplat 렌더, 뷰어 화면 아님")
FLYNOTE = "이 영상 2 개만 gsplat 렌더 (뷰어 화면 아님)"


def write_html(man, backend="gsplat"):
    import html as _h
    cards = []
    for sec in "abc":
        t, expl = SEC[sec]; cards.append(f'<h2>{t}</h2><p class="dim">{expl}</p>'); j = 0
        for it in man["pairs"]:
            if it["sec"] != sec: continue
            n = it["n"]; j += 1
            cap = dict(a=f"사진 위치 {j}", b=f"옆 시점 {j}", c=f"벽·천장 {j}")[sec]   # neutral until every choice is made
            lab = "A | B | photo" if sec == "a" else "A | B"
            rv = man["reveal"][n]
            # 12-01: pair 06 is a very dark spot in the photo too (same note for both sides, blind-safe)
            note = ' <span class="dim">(이 자리는 진짜 사진도 아주 어둡습니다 — 두 그림이 어두운 것은 그 때문)</span>' if n == 6 else ""
            cards.append(f'''<div class="pair" id="p{n:02d}"><div class="cap"><b>#{n:02d}</b> {cap} <span class="dim">({lab})</span>{note} <span class="after rv">— {rv}</span></div>
<a href="realism/morning/pair_{n:02d}.jpg" target="_blank"><img loading="lazy" src="realism/morning/pair_{n:02d}.jpg" alt="pair {n:02d}" onerror="this.parentNode.outerHTML='<div class=ph>그림 아직 없음 — 밤 큐({'cmd_morning_pick2' if backend == 'spark' else 'cmd_morning_pick'})가 돌면 생깁니다</div>'"></a>
<div class="pick" data-n="{n:02d}"><label><input type="radio" name="q{n:02d}" value="A"> A</label><label><input type="radio" name="q{n:02d}" value="B"> B</label><label><input type="radio" name="q{n:02d}" value="같음"> 같음</label></div></div>''')
    f = man["fly"]
    flynote = f'<br><b class="bad">{FLYNOTE}</b>' if backend == "spark" else ""
    cards.append(f'''<h2>벗어난 길로 날아 보기 (4 초 영상 2 개)</h2><p class="dim">걸은 길(약 {f['path_m']:.1f} m)에서 옆으로 25 cm 비켜서 지나갑니다. '같이 재생' 으로 두 영상을 동시에 보세요.
<span class="after">(구간: 후보가 AI 깊이로 가장 많이 메운 키프레임 {f['kf_window'][0]:05d}–{f['kf_window'][1]:05d})</span>{flynote}</p>
<div class="pair" id="pfly"><div class="vids"><figure><figcaption>A</figcaption><video id="vA" src="realism/morning/fly_A.mp4" muted loop playsinline controls preload="metadata"></video></figure>
<figure><figcaption>B</figcaption><video id="vB" src="realism/morning/fly_B.mp4" muted loop playsinline controls preload="metadata"></video></figure></div>
<button id="sync" type="button">같이 재생 / 멈춤</button>
<div class="pick" data-n="fly"><label><input type="radio" name="qfly" value="A"> A</label><label><input type="radio" name="qfly" value="B"> B</label><label><input type="radio" name="qfly" value="같음"> 같음</label></div></div>''')
    lv = man["live"]   # neutral file names only; which map is which is in key.json only
    cards.append(f'''<h2>실제 뷰어에서 직접 걸어 보기 (마지막 1 개)</h2><p class="dim">아래 두 링크는 실제 뷰어(walk2)를 두 지도로 각각 엽니다 (새 탭, 지도 하나 약 70 MB).
둘 다 걸어 보고 더 진짜 방 같은 쪽을 고르세요. 어느 지도가 '가' 이고 '나' 인지는 숨겨 두었습니다.</p>
<div class="pair" id="plive"><p style="font-size:1.1em"><a href="walk2.html?file={lv['ga']}" target="_blank" rel="noopener">지도 가</a> &nbsp;·&nbsp;
<a href="walk2.html?file={lv['na']}" target="_blank" rel="noopener">지도 나</a></p>
<div class="pick" data-n="live"><label><input type="radio" name="qlive" value="가"> 가</label><label><input type="radio" name="qlive" value="나"> 나</label><label><input type="radio" name="qlive" value="같음"> 같음</label></div>
<textarea id="livewhere" rows="2" placeholder="어디가 달랐나"></textarea></div>''')
    total = len(man["pairs"]) + 2
    after = AFTER.replace("@@NF@@", str(man["heldout"]["n_frames"])).replace("@@NB@@", str(man["heldout"]["n_better"]))
    rules = _h.escape(RULES.replace("{GV_LINE}", gv_line()))
    rules += ("<br>구간 6 짝은 쌍둥이(구간 6 을 빼고 다시 학습한) 지도가 아니라 전체 지도 두 개(기준 지도 / c05b)로 그렸습니다."
              "<br>실제 뷰어 질문(지도 가 / 나)이 어느 지도였는지는 이 페이지에 없습니다 (서버의 key.json 에만 있음).")
    html = (HTML.replace("@@CARDS@@", "\n".join(cards)).replace("@@TOTAL@@", str(total)).replace("@@MADE@@", man["made"])
            .replace("@@AFTER@@", after).replace("@@TOPNOTE@@", TOPNOTE[backend]).replace("@@RULES@@", rules)
            .replace("@@FOOT@@", FOOT[backend]))
    (SITE / "morning_pick.html").write_text(html, encoding="utf-8")


FOOT = dict(gsplat="그림: realism/r_morning_pick.py (같은 자세에서 두 지도를 그대로 렌더, 보정 없음; 'photo' 는 실제 사진).",
            spark="정지 그림: 실제 뷰어(Spark, walk2.html) 화면을 같은 자세·같은 렌즈값으로 찍은 것 (보정 없음; 'photo' 는 실제 사진)"
                  "<span class=\"after\"> — 파일: site/walk2/gv_*_sh3.spz, realism/r_gv.py 의 캡처 방식</span>. 날아 보기 영상 2 개만 gsplat 렌더.")


HTML = r'''<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>아침 눈가림 고르기</title>
<style>
:root{--bg:#fff;--fg:#1a1a1a;--dim:#666;--line:#ddd;--good:#0a7a33;--bad:#b3261e;--card:#f6f6f4;--acc:#1b5fd1}
@media (prefers-color-scheme:dark){:root:not([data-theme=light]){--bg:#151515;--fg:#eee;--dim:#999;--line:#333;--good:#5cd38a;--bad:#ff8a80;--card:#1f1f1f;--acc:#7fb0ff}}
:root[data-theme=dark]{--bg:#151515;--fg:#eee;--dim:#999;--line:#333;--good:#5cd38a;--bad:#ff8a80;--card:#1f1f1f;--acc:#7fb0ff}
*{box-sizing:border-box} body{background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,sans-serif;margin:0 auto;max-width:1200px;padding:16px}
h1{font-size:1.4em;margin:.2em 0} h2{font-size:1.15em;margin-top:1.6em;border-top:1px solid var(--line);padding-top:.8em}
.concl{background:var(--card);border-left:4px solid var(--acc);padding:12px 14px;font-size:1.08em}
.dim{color:var(--dim)} .bad{color:var(--bad)} .box{background:var(--card);padding:10px 12px;margin:10px 0}
.pair{background:var(--card);padding:8px;margin:12px 0;border-radius:6px} .cap{margin-bottom:6px}
.pair img{width:100%;height:auto;display:block;border-radius:3px} .ph{padding:40px 10px;text-align:center;border:1px dashed var(--line);color:var(--dim)}
.pick{display:flex;gap:18px;margin-top:8px;font-size:1.05em} .pick label{cursor:pointer;padding:4px 10px;border:1px solid var(--line);border-radius:4px}
.pick label:has(input:checked){border-color:var(--acc);outline:2px solid var(--acc)}
.vids{display:flex;gap:8px;flex-wrap:wrap} .vids figure{flex:1 1 300px;margin:0} .vids video{width:100%;background:#000;border-radius:3px} figcaption{font-weight:700}
button{font:inherit;padding:6px 14px;margin-top:6px;cursor:pointer;background:var(--bg);color:var(--fg);border:1px solid var(--line);border-radius:4px}
#sum{position:sticky;top:0;z-index:2;border:1px solid var(--line)} textarea{width:100%;font:13px/1.4 ui-monospace,monospace;background:var(--bg);color:var(--fg);border:1px solid var(--line)}
table{border-collapse:collapse} td,th{border:1px solid var(--line);padding:3px 10px}
.after{display:none} body.rv span.after{display:inline} body.rv div.after{display:block} button:disabled{opacity:.5;cursor:default}
</style></head><body>
<p><a href="realism_progress.html">← 전체 진행</a></p>
<h1>아침 눈가림 고르기: 기준 지도 vs 후보 c05b</h1>
<div class="concl"><b>어느 쪽이 더 진짜 방 같나요? 고른 것이 다음 기준이 됩니다.</b><br>
장면마다 A 와 B 중 더 진짜 같은 쪽을 고르세요 (차이를 모르겠으면 '같음'). 두 지도 중 어느 쪽이 어느 것인지는 숨겨 두었고 장면마다 좌우를 무작위로 바꿨습니다.
장면 설명과 점수는 모두 고른 뒤 '결과 보기' 를 눌러야 나옵니다 (먼저 보면 눈이 쏠리니까). 다 고른 뒤 위 상자의 글을 복사해서 보내 주시면 됩니다.</div>
<div class="box"><b>@@TOPNOTE@@</b></div>
<div class="box"><b>두 지도:</b> 지금 기준 지도, 그리고 카메라 깊이(FFS)가 비어 있는 곳을 AI 깊이(MoGe-2)로 메워 학습한 후보 지도 c05b.<br>
<b>라이선스 주의:</b> FFS 깊이 코드는 NVIDIA 비상업(연구용) 라이선스라서 두 지도 모두 연구용입니다. c05b 를 골라도 지도가 상업용으로 쓸 수 있게 되지는 않습니다. MoGe-2 는 코드·가중치 모두 MIT.</div>
<div class="box" id="sum"><b>지금까지:</b> <span id="cnt">A 0 · B 0 · 같음 0 · 안 고름 @@TOTAL@@</span>
<button id="reveal" type="button" disabled>결과 보기 (모두 고른 뒤)</button>
<details><summary>보낼 글 (복사)</summary><textarea id="out" rows="4" readonly></textarea>
<textarea id="note" rows="2" placeholder="하고 싶은 말 (선택)"></textarea><button id="copy" type="button">복사</button> <button id="reset" type="button">모두 지우기</button> <span id="msg" class="dim"></span></details></div>
<div class="box after"><b>장면 고른 방법:</b> @@AFTER@@<br>
<b>후보 c05b 점수:</b> 점수로는 지금까지 가장 좋았지만 (가려 둔 사진 161 장 평균 LPIPS -0.013), 미리 적은 자동 승격 규칙(6 구간 중 4 이상 좋아짐)을 3/6 으로 하나 모자라게 놓쳤습니다.
<b class="bad">솔직한 약점:</b> 무작위 구간 하나(구간 6)는 반복 4 번 모두 조금 나빠졌고, '벽 뒤가 비쳐 보임' 이 1.74 % → 1.96 % 로 조금 늘었습니다. 그래서 사람 눈으로 정합니다.<br>
<span class="dim">어느 쪽이 A/B 였는지는 이 페이지에 없습니다 (보낸 글로 진행 담당이 key.json 과 맞춰 봅니다).</span></div>
<div class="box after" id="rules">@@RULES@@</div>
@@CARDS@@
<p class="dim">자료 만든 때: @@MADE@@ · @@FOOT@@ 좌우 답은 서버의 runs/realism_20261129/morning/key.json 에만 있습니다.</p>
<script>
(function(){
  var KEY='morning_pick_v2', st={};
  try{st=JSON.parse(localStorage.getItem(KEY)||'{}')||{};}catch(e){st={};}
  function save(){try{localStorage.setItem(KEY,JSON.stringify(st));}catch(e){}}
  var picks=document.querySelectorAll('.pick');
  function upd(){
    var c={A:0,B:0,'같음':0},parts=[],miss=0,LV={'가':'GA','나':'NA','같음':'S'};
    picks.forEach(function(p){var n=p.getAttribute('data-n'),v=st[n];
      if(n==='live'){parts.push('live='+(v?LV[v]:'-'));if(!v)miss++;return;}
      if(v){c[v]++;parts.push(n+'='+(v==='같음'?'S':v));}else{miss++;parts.push(n+'=-');}});
    var lv=st.live?st.live:'안 고름';
    document.getElementById('cnt').textContent='A '+c.A+' · B '+c.B+' · 같음 '+c['같음']+' · 실제 뷰어 '+lv+' · 안 고름 '+miss;
    var note=st._note||'',lw=st._livewhere||'';
    document.getElementById('out').value='morning_pick v2 base_s0 vs c05b: '+parts.join(' ')+' | A '+c.A+' B '+c.B+' S '+c['같음']+' none '+miss+(st._rv?' | revealed after pick':'')+(lw?' | live_where: '+lw:'')+(note?' | note: '+note:'');
    var rb=document.getElementById('reveal');rb.disabled=(miss>0);rb.textContent=miss>0?'결과 보기 (모두 고른 뒤, '+miss+' 개 남음)':(st._rv?'결과 보는 중':'결과 보기');
    document.getElementById('livewhere').disabled=!!st._rv;
    if(st._rv){document.body.classList.add('rv');document.querySelectorAll('.pick input').forEach(function(i){i.disabled=true;});}
    else{document.body.classList.remove('rv');document.querySelectorAll('.pick input').forEach(function(i){i.disabled=false;});}
  }
  document.getElementById('reveal').addEventListener('click',function(){if(!confirm('결과를 보면 고른 것을 더 바꿀 수 없습니다. 볼까요?'))return;st._rv=1;save();upd();});
  picks.forEach(function(p){var n=p.getAttribute('data-n');
    p.querySelectorAll('input').forEach(function(i){if(st[n]===i.value)i.checked=true;i.addEventListener('change',function(){st[n]=i.value;save();upd();});});});
  var nt=document.getElementById('note');nt.value=st._note||'';nt.addEventListener('input',function(){st._note=nt.value;save();upd();});
  var lwb=document.getElementById('livewhere');lwb.value=st._livewhere||'';lwb.addEventListener('input',function(){st._livewhere=lwb.value;save();upd();});
  document.getElementById('copy').addEventListener('click',function(){var o=document.getElementById('out'),m=document.getElementById('msg');
    try{navigator.clipboard.writeText(o.value).then(function(){m.textContent='복사됨';},function(){o.select();try{document.execCommand('copy');m.textContent='복사됨';}catch(e){m.textContent='직접 선택해서 복사하세요';}});}
    catch(e){o.select();try{document.execCommand('copy');m.textContent='복사됨';}catch(e2){m.textContent='직접 선택해서 복사하세요';}}});
  document.getElementById('reset').addEventListener('click',function(){if(st._rv){alert('결과를 본 뒤에는 지울 수 없습니다.');return;}if(!confirm('고른 것을 모두 지울까요?'))return;st={};save();
    document.querySelectorAll('.pick input').forEach(function(i){i.checked=false;});nt.value='';lwb.value='';upd();});
  var a=document.getElementById('vA'),b=document.getElementById('vB');
  document.getElementById('sync').addEventListener('click',function(){try{if(a.paused||b.paused){a.currentTime=0;b.currentTime=0;a.play();b.play();}else{a.pause();b.pause();}}catch(e){}});
  upd();
})();
</script>
</body></html>
'''


def main():
    pos = [a for a in sys.argv[1:] if not a.startswith("--")]
    mode = pos[0] if pos else "plan"
    backend = opt("backend", "gsplat"); assert backend in ("gsplat", "spark"), backend
    items, fly, flykey = plan(backend)
    print(json.dumps([{k: v for k, v in it.items() if k not in ("T", "K", "A", "B", "photo", "maps")} for it in items]))
    if mode == "render":
        render(items, fly, flykey, cams()[2], backend)


if __name__ == "__main__":
    main()
