#!/usr/bin/env python3
"""realism c35: localise the viewer's renderer loss with a Spark x gsplat matrix. Spec (fixed before this script):
runs/realism_20261129/c35/GATE.md.  No training. base_s0 viewer file (walk2/gv_base_s0_sh3.spz, the file c22 captured), the 24 GV photo
poses (kind == "photo", h00..h23 of c22/poses.json), mask / metrics exactly as r_gv.score / r_c31_gap:
  vs photo: LPIPS alex on the full 960x540 image with the invalid border (appear/common.vmask) replaced by the photo, PSNR on valid px.
  image to image: PSNR full frame (all pixels), both sides 8-bit (gsplat renders rounded x * 255 + 0.5, as r_gv / r_c31_gap).

Spark arms (headless captures = the c22 machinery: r_gv capture rules, walk2.html?cmp=1&q=full&fade=0&file=walk2/<spz> (+ the arm's
query), Windows python + Playwright + Edge headless, device scale factor 1, gsm_walk2_shots INIT (__setCV / __cvLock: renderer pixel
ratio 1, canvas 960 x 540, camera-to-world T, off-axis projection from K), same settle rule). Each arm = ONE change vs S0:
  S0  defaults (2DGS mode, near 0.03 / far 80, maxStdDev = page default 3)              -> must reproduce the stored c22 capture (K)
  S1  ?gs=3d (Spark flat 3DGS mode; page: GS2D = P.get('gs') !== '3d')
  S2  near 0.02 / far 20 (= gsplat). walk2.html has no near / far parameter: the near / far of the capture camera live in the capture
      INIT script (gsm_walk2_shots.INIT "const n = 0.03, f = 80" -> projection matrix). For S2 the Windows side of THIS script patches
      that one literal (n = 0.02, f = 20) and also sets cam.near / cam.far to the same values; walk2.html and gsm_walk2_shots.py are not
      modified. For every other arm the INIT string is gsm_walk2_shots.INIT unchanged (asserted on the Windows side).
  S3  ?std=4 (page: CFG.maxStdDev default 3, `std` URL knob; "one step up" = the next integer; Spark's own default sqrt(8) = 2.83 is
      below the page value, so it would be a step down). Page default and parse line are read from walk2.html at run time and recorded.
  The arm's effective Spark settings are checked from the page's own report (window.__walk.splatInfo: gs2d, cfg.maxStdDev).
gsplat renders of the decoded viewer file (r_c31_gap decoder + bound check + build_variant = c31 B parameters):
  B   2DGS (r_v2.Map surfel path: rasterization_2dgs, SH 3, near 0.02, far 20, black) = c31 B; asserted == c31 gap.json B within 0.01 dB
  Bf  the same rasterization_2dgs call with near 0.03 / far 80 (direct call; the direct call at 0.02 / 20 must equal Map B >= 80 dB)
  D1  gsplat 3DGS `rasterization` classic of the same parameters, 3rd scale axis = 1e-6 m (= r_c33_flat D1)
Control K: S0 re-captured now vs the stored c22 capture (c22/cap/base_s0) on the 24 poses: full-frame PSNR min >= 45 dB, else void, exit 1.
Readings: every arm vs photo (24-pose mean PSNR / LPIPS); Spark (S0..S3) x gsplat (B, Bf, D1) image-to-image PSNR (mean, min over poses);
  best-matching Spark/gsplat pair (highest mean): share of the squared error carried by the top 1 % pixels (per pose; mean / min / max,
  and pooled over all poses); the 3 worst poses by S0-vs-B squared error -> PNG triptychs (Spark S0 | gsplat B | |difference| x 8) in
  site/realism/c35/. gsplat 8-bit renders are kept in c35/gsplat/<arm>/ (before / after data).
DECISION RULE (GATE.md, fixed before this script); S0 = the re-captured S0 (same session as S1..S3; K ties it to the stored C):
  (1) viewer_candidate: some S* in S1..S3 with PSNR >= S0 + 0.28 dB AND LPIPS <= S0 - 0.0017 (vs photo, 24-pose means); S* = the one
      with the highest PSNR among those.
  (2) open_c34: not (1), and some gsplat arm reproduces some Spark arm at >= 42 dB image to image (24-pose mean); pair = highest mean.
  (3) look_needed: neither -> the 3 worst difference images go to an independent look.  Exactly one of the three is true.
Usage (all from scan3d/):
  python r_c35_matrix.py capture ARM [timeout=S]   WSL; Spark capture of one arm (S0..S3) -> c35/cap/ARM/ (skipped when complete)
  python r_c35_matrix.py kcheck                    WSL, CPU; control K -> c35/k.json (fail -> void matrix.json, exit 1)
  python r_c35_matrix.py score                     WSL, GPU (R_NO_ISP=1); gsplat B / Bf / D1, scoring, matrix -> c35/matrix.json,
                                                   c35/summary.txt, triptychs
  python r_c35_matrix.py _wincap JOB               Windows side (called by capture)
"""
import json, os, re, subprocess, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
SITE_WSL = Path("/mnt/c/Users/a3162/scan3d_handoff/site")

# ---------------------------------------------------------------- constants (gate c35)
REC_DB = 0.28                # (1) PSNR gain vs S0
REC_LPIPS = 0.0017           # (1) LPIPS drop vs S0
REPRO_DB = 42.0              # (2) image to image
K_MIN_DB = 45.0              # control K, min over the 24 poses
B_TOL_DB = 0.01              # B == c31 B
DIRECT_MIN_DB = 80.0         # direct rasterization_2dgs call at 0.02 / 20 == Map B
TOP_FRAC = 0.01
DIFF_GAIN = 8
CAP_TIMEOUT_S = 1800         # per arm (c22: 226 s for 36 poses)
INIT_NF_DEFAULT = "const n = 0.03, f = 80, "
INIT_PROJ = "cam.projectionMatrix.copy(P);"
STD_DEFAULT_EXPECTED = 3.0
STD_UP = 4
ARMS = {"S0": dict(query=None, near=0.03, far=80.0, gs2d=True, std=None, change="none (defaults)"),
        "S1": dict(query="gs=3d", near=0.03, far=80.0, gs2d=False, std=None, change="Spark flat 3DGS mode (?gs=3d)"),
        "S2": dict(query=None, near=0.02, far=20.0, gs2d=True, std=None, change="near 0.02 / far 20 (capture INIT projection + cam.near/far)"),
        "S3": dict(query=f"std={STD_UP}", near=0.03, far=80.0, gs2d=True, std=float(STD_UP), change=f"maxStdDev 3 -> {STD_UP} (?std={STD_UP})")}
GS_ARMS = ("B", "Bf", "D1")
GS_NF = {"B": (0.02, 20.0), "Bf": (0.03, 80.0), "D1": (0.02, 20.0)}

R = ROOT / "runs/realism_20261129"
C22 = R / "c22"
C35 = R / "c35"
CAP = C35 / "cap"
STORED = C22 / "cap/base_s0"
POSES = C22 / "poses.json"
C31 = R / "c31/gap.json"
PAGE = "walk2.html"
TRIP_DIR = SITE_WSL / "realism/c35"


def now():
    return time.strftime("%F %T")


def log(*a):
    print(now(), *a, flush=True)


def wjson_atomic(p, d):
    p = Path(p); tmp = p.with_name(p.name + ".tmp")
    tmp.write_text(json.dumps(d, indent=1)); os.replace(tmp, p)


def wtext_atomic(p, s):
    p = Path(p); tmp = p.with_name(p.name + ".tmp")
    tmp.write_text(s); os.replace(tmp, p)


def void(msg, extra=None):
    """write the void result first, then exit 1."""
    print(f"{now()} FATAL: {msg}", file=sys.stderr, flush=True)
    if C35.is_dir():
        d = dict(made=now(), script=str(Path(__file__).resolve()), gate=str(C35 / "GATE.md"), void=True, void_reason=msg,
                 decision=dict(viewer_candidate=None, open_c34=None, look_needed=None))
        if extra:
            d.update(extra)
        wjson_atomic(C35 / "matrix.json", d)
        wtext_atomic(C35 / "summary.txt", f"c35 Spark x gsplat matrix  made {d['made']}  VOID / FAILED: {msg}\n")
    sys.exit(1)


def patch_init(init, near, far):
    """gsm_walk2_shots.INIT with the capture camera's near / far replaced (default -> unchanged string)."""
    if (float(near), float(far)) == (0.03, 80.0):
        return init
    if init.count(INIT_NF_DEFAULT) != 1 or init.count(INIT_PROJ) != 1:
        raise ValueError("gsm_walk2_shots.INIT layout changed (near / far literal or projection copy not found exactly once)")
    s = init.replace(INIT_NF_DEFAULT, f"const n = {float(near)!r}, f = {float(far)!r}, ")
    return s.replace(INIT_PROJ, "cam.near = n; cam.far = f; " + INIT_PROJ)


def page_info():
    """walk2.html facts the arms rely on (read from the page source)."""
    src = (SITE_WSL / PAGE).read_text(encoding="utf-8")
    m = re.search(r"const CFG = \{[^}]*maxStdDev: ([0-9.]+)", src)
    std_line = "CFG.maxStdDev = num('std', CFG.maxStdDev);" in src
    gs_line = "const GS2D = P.get('gs') !== '3d';" in src
    spark_line = "enable2DGS: GS2D" in src and "maxStdDev: CFG.maxStdDev" in src
    cam_line = re.search(r"new THREE\.PerspectiveCamera\(60, 1, ([0-9.]+), ([0-9.]+)\)", src)
    lock_line = "if (window.__cvLock) { window.__cvLock(cam, renderer, scene, THREE); return; }" in src
    import hashlib
    return dict(page=PAGE, sha256=hashlib.sha256(src.encode("utf-8")).hexdigest(), std_default=float(m.group(1)) if m else None,
                std_query_parsed=std_line, gs_query_parsed=gs_line, spark_uses_cfg=spark_line,
                camera_near_far=[float(cam_line.group(1)), float(cam_line.group(2))] if cam_line else None, cvlock_hook=lock_line)


def photo_ids():
    P = json.loads(POSES.read_text())
    return P, [p["id"] for p in P["poses"] if p["kind"] == "photo"]


def complete(d, ids):
    return (d / "capture.json").is_file() and all((d / f"{i}.png").is_file() for i in ids)


# ---------------------------------------------------------------- capture (WSL side)
def capture(arm, timeout):
    import r_gv as GV
    if arm not in ARMS:
        sys.exit(f"unknown arm {arm} (known {list(ARMS)})")
    a = ARMS[arm]
    for p in (C35 / "GATE.md", POSES, STORED / "capture.json", SITE_WSL / PAGE, ROOT / "gsmap/gsm_walk2_shots.py"):
        if not p.is_file():
            void(f"missing input {p}")
    P, ids = photo_ids()
    if len(ids) != 24:
        void(f"{len(ids)} photo poses, expected 24")
    out = CAP / arm
    if complete(out, ids):
        log(f"skip {arm}: capture set complete in {out}"); return
    st = json.loads((STORED / "capture.json").read_text())
    f = Path(st["spz"]); rel = "walk2/" + f.name
    if not f.is_file():
        void(f"viewer file missing {f}")
    sha = GV.sha(f)
    if sha != st["spz_sha256"]:
        void(f"{f} sha256 changed since the c22 capture")
    if GV.sha(POSES) != st["poses_sha256"]:
        void("poses.json changed since the c22 capture")
    pi = page_info()
    if pi["std_default"] != STD_DEFAULT_EXPECTED or not (pi["std_query_parsed"] and pi["gs_query_parsed"] and pi["spark_uses_cfg"] and pi["cvlock_hook"]):
        void(f"walk2.html no longer has the expected knobs: {pi}")
    shots_src = (ROOT / "gsmap/gsm_walk2_shots.py").read_text()
    if shots_src.count(INIT_NF_DEFAULT) != 1:
        void("gsm_walk2_shots.INIT near / far literal not found exactly once")
    out.mkdir(parents=True, exist_ok=True)
    url = f"{PAGE}?{GV.URLQ}&file={rel}" + (f"&{a['query']}" if a["query"] else "")
    if arm == "S0" and url != st["url"]:
        void(f"S0 url {url} != stored c22 url {st['url']}")
    pz = {p["id"]: p for p in P["poses"]}
    job = dict(name=f"c35_{arm}", url=url, rel=rel, out=GV.winpath(out), W=P["W"], H=P["H"], K=P["K"],
               poses=[dict(id=i, T=pz[i]["T"]) for i in ids], settle_thr=GV.SETTLE_THR, settle_max=GV.SETTLE_MAX,
               near=a["near"], far=a["far"])
    wjson_atomic(out / "job.json", job)
    t0 = time.time(); log(f"capture {arm}: {url} near {a['near']} far {a['far']} timeout {timeout} s")
    cmd = [GV.WINPY, "-X", "utf8", GV.winpath(Path(__file__).resolve()), "_wincap", GV.winpath(out / "job.json")]
    try:
        rc = subprocess.run(cmd, timeout=timeout).returncode
    except subprocess.TimeoutExpired:
        pidf = out / "winpid.txt"
        if pidf.is_file():               # the Windows python (and its Edge children) we started
            subprocess.run(["/mnt/c/Windows/System32/taskkill.exe", "/PID", pidf.read_text().strip(), "/T", "/F"], capture_output=True)
        void(f"capture {arm} timed out after {timeout} s")
    if rc != 0:
        void(f"capture {arm}: windows side failed rc {rc}")
    win = json.loads((out / "win.json").read_text(encoding="utf-8"))
    ini = json.loads((out / "init.json").read_text(encoding="utf-8"))
    import cv2
    for i in ids:
        im = cv2.imread(str(out / f"{i}.png"))
        if im is None or im.shape[:2] != (P["H"], P["W"]):
            void(f"capture {arm} {i}: bad image")
    si = win.get("splat_info") or {}
    want_std = a["std"] if a["std"] is not None else pi["std_default"]
    eff = dict(gs2d=si.get("gs2d"), maxStdDev=(si.get("cfg") or {}).get("maxStdDev"), pr=si.get("pr"), device_pixel_ratio=win.get("device_pixel_ratio"),
               canvas=sorted({tuple(r["canvas"]) for r in win["rows"]}), init_near_far=[ini["near"], ini["far"]], init_patched=ini["patched"])
    try:
        std_ok = float(eff["maxStdDev"]) == float(want_std)
    except (TypeError, ValueError):
        std_ok = False
    if si.get("gs2d") != a["gs2d"] or not std_ok or eff["canvas"] != [(P["W"], P["H"])] or eff["device_pixel_ratio"] != 1:
        void(f"capture {arm}: effective settings differ from the arm: {eff}")
    cap = dict(made=now(), arm=arm, change=a["change"], name=job["name"], set="photo", pose_ids=ids, spz=str(f), spz_sha256=sha, spz_meta=st.get("spz_meta"),
               gaussians=st.get("gaussians"), url=url, query=a["query"], near=a["near"], far=a["far"], std=want_std, page=pi,
               poses_file=str(POSES), poses_sha256=st["poses_sha256"], runtime_s=round(time.time() - t0, 1), effective=eff, init=ini,
               settings="r_gv capture rules (viewport 960x540, device scale factor 1, renderer pixel ratio 1, off-axis K projection, settle rule); "
                        "Windows python + Playwright + Edge headless", win=win)
    wjson_atomic(out / "capture.json", cap)
    log(f"captured {arm}: {len(ids)} poses {cap['runtime_s']} s; unsettled {[r['id'] for r in win['rows'] if not r['settled']]}; "
        f"js errors {win.get('errors_js')} {win.get('page_errors', [])[:3]}")


# ---------------------------------------------------------------- capture (Windows side)
def wincap(jobp):
    job = json.load(open(jobp, encoding="utf-8")); out = Path(job["out"])
    (out / "winpid.txt").write_text(str(os.getpid()))
    sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "gsmap"))
    import gsm_walk2_shots as SH
    import r_gv as GV
    import hashlib
    init0 = SH.INIT
    init = patch_init(init0, job["near"], job["far"])
    if (float(job["near"]), float(job["far"])) == (0.03, 80.0):
        assert init is init0
    SH.INIT = init                          # r_gv.wincap imports the same (cached) module and uses SH.INIT
    (out / "init.json").write_text(json.dumps(dict(near=job["near"], far=job["far"], patched=init != init0,
                                                   init_sha256=hashlib.sha256(init.encode()).hexdigest(),
                                                   default_init_sha256=hashlib.sha256(init0.encode()).hexdigest(), init=init), indent=1), encoding="utf-8")
    GV.wincap(jobp)


# ---------------------------------------------------------------- control K (WSL, CPU)
def psnr_np(a, b):
    import numpy as np
    mse = float(((a - b) ** 2).mean())
    return 100.0 if mse <= 0 else min(100.0, -10 * float(np.log10(mse)))


def kcheck():
    import cv2, numpy as np
    _, ids = photo_ids()
    s0 = CAP / "S0"
    if not complete(s0, ids):
        void(f"S0 capture incomplete in {s0}")
    for i in ids:
        if not (STORED / f"{i}.png").is_file():
            void(f"stored capture missing {STORED / (i + '.png')}")
    ld = lambda f: cv2.imread(str(f)).astype(np.float64) / 255  # noqa: E731
    per = {i: round(psnr_np(ld(s0 / f"{i}.png"), ld(STORED / f"{i}.png")), 4) for i in ids}
    k = dict(made=now(), a=str(s0), b=str(STORED), n=len(ids), per_pose=per, min=min(per.values()), mean=round(float(np.mean(list(per.values()))), 4),
             threshold_min_db=K_MIN_DB, rule="full-frame PSNR of the 8-bit captures (100 = identical), min over the 24 poses", **{"pass": min(per.values()) >= K_MIN_DB})
    wjson_atomic(C35 / "k.json", k)
    log(f"K: S0 re-capture vs stored c22 capture min {k['min']} dB mean {k['mean']} dB -> {'PASS' if k['pass'] else 'FAIL'}")
    if not k["pass"]:
        void(f"control K failed: S0 vs stored C min {k['min']} dB < {K_MIN_DB}", dict(control_K=k))
    return k


# ---------------------------------------------------------------- score (WSL, GPU)
def score():
    t_start = time.time()
    import numpy as np
    sys.path.insert(0, str(HERE)); sys.path.insert(0, str(ROOT / "appear")); sys.path.insert(0, str(ROOT / "gsmap"))
    import r_c31_gap as G
    import r_c33_flat as F
    import r_gv as GV
    for p in (C35 / "GATE.md", POSES, STORED / "capture.json", C31):
        if not p.is_file():
            void(f"missing input {p}")
    P, ids = photo_ids(); pz = {p["id"]: p for p in P["poses"]}
    for arm in ARMS:
        if not complete(CAP / arm, ids):
            void(f"capture set {arm} incomplete in {CAP / arm}")
    k = kcheck()
    c31 = json.loads(C31.read_text())
    if c31.get("void") is not False or "B" not in c31:
        void(f"{C31} is void or has no B")
    st = json.loads((STORED / "capture.json").read_text())
    gs = Path(st["gaussians"]); spz = Path(st["spz"])
    if not gs.is_file() or not spz.is_file():
        void(f"missing map {gs} or viewer file {spz}")
    spz_sha = G.sha(spz)
    if spz_sha != st["spz_sha256"] or spz_sha != c31["inputs"]["spz_sha256"]:
        void("viewer file sha differs from the c22 capture / c31")
    caps_meta = {a: json.loads((CAP / a / "capture.json").read_text()) for a in ARMS}
    for a, cm in caps_meta.items():
        if cm["spz_sha256"] != spz_sha or cm["pose_ids"] != ids:
            void(f"capture {a} is of another file / pose list")
    if ids != c31["inputs"]["pose_ids"]:
        void("pose list differs from c31")
    for i in ids:
        if not Path(pz[i]["photo"]).is_file():
            void(f"photo missing for {i}")
    res = dict(made=None, script=str(Path(__file__).resolve()), gate=str(C35 / "GATE.md"), rules=__doc__, void=None, void_reason=None,
               constants=dict(REC_DB=REC_DB, REC_LPIPS=REC_LPIPS, REPRO_DB=REPRO_DB, K_MIN_DB=K_MIN_DB, B_TOL_DB=B_TOL_DB, DIRECT_MIN_DB=DIRECT_MIN_DB,
                              TOP_FRAC=TOP_FRAC, DIFF_GAIN=DIFF_GAIN, FLAT_S3=F.FLAT_S3),
               arms={a: dict(change=v["change"], query=v["query"], near=v["near"], far=v["far"], gs2d=v["gs2d"], std=caps_meta[a]["std"],
                             url=caps_meta[a]["url"], capture_made=caps_meta[a]["made"], effective=caps_meta[a]["effective"]) for a, v in ARMS.items()},
               gsplat_arms=dict(B="2DGS r_v2.Map (rasterization_2dgs) near 0.02 far 20 = c31 B", Bf="rasterization_2dgs direct, near 0.03 far 80",
                                D1=f"3DGS rasterization classic, 3rd scale {F.FLAT_S3} m, near 0.02 far 20 = c33 D1"),
               page=caps_meta["S0"]["page"], control_K=k,
               inputs=dict(gaussians=str(gs), spz=str(spz), spz_sha256=spz_sha, stored_capture=str(STORED), stored_capture_made=st["made"],
                           poses=str(POSES), poses_sha256=st["poses_sha256"], pose_ids=ids, c31_gap=str(C31), c31_made=c31["made"]))

    def fail(msg):
        res["made"] = now(); res["runtime_s"] = round(time.time() - t_start, 1)
        void(msg, {k_: v for k_, v in res.items() if k_ not in ("void", "void_reason", "made", "script", "gate")})

    os.environ["R_NO_ISP"] = "1"
    import torch
    if not torch.cuda.is_available():
        fail("CUDA not available")
    from gsplat import rasterization, rasterization_2dgs
    ck = torch.load(gs, map_location="cpu", weights_only=False)
    pr = {k_: v.double().numpy() for k_, v in ck["params"].items()}
    op = pr["opacities"].reshape(-1)
    orig = dict(means=pr["means"], log_s=pr["scales"].copy(), alpha=1 / (1 + np.exp(-op)), sh0=pr["sh0"][:, 0, :], shN=pr["shN"],
                quat=pr["quats"] / np.linalg.norm(pr["quats"], axis=1, keepdims=True))
    N = len(orig["means"])
    al32 = 1 / (1 + np.exp(-ck["params"]["opacities"].float().numpy().reshape(-1)))
    idx = np.nonzero(al32 * 255 + 0.5 >= 1)[0]
    dec = G.decode_spz(spz)
    if dec["n"] != len(idx) or dec["deg"] != int(ck["sh_degree"]) or dec["deg"] != 3:
        fail(f"decoded n {dec['n']} / deg {dec['deg']} != alpha-cut set {len(idx)} / map deg {ck['sh_degree']}")
    if not bool((dec["raw_u8"]["sc"][:, 2] == 0).all()):
        fail("viewer file 3rd scale axis is not all u8 0")
    f32 = {k_: v.float().numpy() for k_, v in ck["params"].items()}
    bok, btab = G.bound_check(dec, f32["means"][idx], f32["sh0"][idx, 0, :], f32["shN"][idx], f32["opacities"].reshape(-1)[idx],
                              f32["scales"][idx], f32["quats"][idx])
    res["decoder_check"] = dict(ok=bok, groups=btab, n_decoded=dec["n"], n_trained=N)
    if not bok:
        fail("decoder bound check failed")
    pB = G.build_variant(orig, dec, idx, set())
    log(f"decoded {spz.name}: n {dec['n']} of {N}; bound check PASS")

    import cv2, lpips
    import r_v2 as V
    from common import cams, vmask
    kf, _, K, (W, H), c0 = cams()
    if (W, H) != (P["W"], P["H"]) or np.abs(np.array(P["K"]) - K).max() >= 1e-5:
        fail("camera size / K differs from poses.json")
    vm = vmask(c0, W, H); dev = "cuda"
    mt = torch.from_numpy(vm).float().to(dev)[..., None]
    lp = lpips.LPIPS(net="alex", verbose=False).to(dev)
    ld = lambda f: torch.from_numpy(cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2RGB)).float().div(255).to(dev)  # noqa: E731

    def psnr(x, y, mk=None):                                     # = r_gv.score / r_c31_gap psnr
        se = ((x - y) ** 2).mean(-1); mse = float(se.mean() if mk is None else (se * mk[..., 0]).sum() / mk.sum())
        return 100.0 if mse <= 0 else min(100.0, -10 * float(np.log10(mse)))

    def vs_photo(x, g):                                          # = r_c31_gap vs_photo
        xm = x * mt + g * (1 - mt)
        with torch.no_grad():
            l = float(lp(xm.permute(2, 0, 1)[None] * 2 - 1, g.permute(2, 0, 1)[None] * 2 - 1))
        return dict(lpips=l, psnr=psnr(x, g, mt))

    q8 = lambda x: (x.clamp(0, 1) * 255 + 0.5).to(torch.uint8).float() / 255  # noqa: E731
    photos = {i: ld(pz[i]["photo"]) for i in ids}
    vmats = {i: np.linalg.inv(np.array(pz[i]["T"], float)) for i in ids}

    def mean_scores(ims):
        per = {i: vs_photo(ims[i], photos[i]) for i in ids}
        return dict(lpips=float(np.mean([per[i]["lpips"] for i in ids])), psnr=float(np.mean([per[i]["psnr"] for i in ids]))), per

    def img2img(xa, xb):
        v = [psnr(xa[i], xb[i]) for i in ids]
        return dict(mean=float(np.mean(v)), min=float(np.min(v)), per_pose=dict(zip(ids, [round(x, 4) for x in v])))

    # ---- gsplat arms
    mp = V.Map(str(gs)); res["map_info"] = mp.info
    if (mp.W, mp.H) != (W, H) or mp.n != N or not mp.surfel:
        fail("map size / count / surfel mismatch")
    T = lambda a: torch.from_numpy(a).float().to(dev).contiguous()  # noqa: E731
    mp.m, mp.q, mp.s, mp.o, mp.sh = T(pB["means"]), T(pB["quats"]), T(pB["scales"]), T(pB["opacities"]), T(pB["sh"])
    Kt = torch.from_numpy(K).float().to(dev)[None]
    gsr = {}
    gsr["B"] = {i: mp.render(vmats[i], K, ed=False)[0].clamp(0, 1) for i in ids}

    def render_2d(near, far):
        ims = {}
        with torch.no_grad():
            for i in ids:
                vmt = torch.from_numpy(vmats[i]).float().to(dev)[None]
                r = rasterization_2dgs(mp.m, mp.q, mp.s, mp.o, mp.sh, vmt, Kt, W, H, sh_degree=mp.deg, render_mode="RGB", near_plane=near, far_plane=far)
                ims[i] = r[0][0][..., :3].clamp(0, 1)
        return ims

    direct = img2img(render_2d(0.02, 20.0), gsr["B"])
    res["control_direct_call"] = dict(min_db=direct["min"], mean_db=direct["mean"], **{"pass": bool(direct["min"] >= DIRECT_MIN_DB)},
                                      rule=f"direct rasterization_2dgs at 0.02 / 20 vs Map B, min >= {DIRECT_MIN_DB} dB (float renders)")
    log(f"direct 2DGS call vs Map B: min {direct['min']:.2f} dB")
    if direct["min"] < DIRECT_MIN_DB:
        fail(f"direct rasterization_2dgs call differs from Map B (min {direct['min']:.2f} dB)")
    gsr["Bf"] = render_2d(*GS_NF["Bf"])
    sc = pB["scales"].copy(); sc[:, 2] = F.FLAT_S3
    Ds = T(sc)
    with torch.no_grad():
        d1 = {}
        for i in ids:
            vmt = torch.from_numpy(vmats[i]).float().to(dev)[None]
            r = rasterization(mp.m, mp.q, Ds, mp.o, mp.sh, vmt, Kt, W, H, sh_degree=3, render_mode="RGB", near_plane=F.NEAR, far_plane=F.FAR,
                              packed=False, rasterize_mode="classic", backgrounds=None)
            d1[i] = r[0][0][..., :3].clamp(0, 1)
    gsr["D1"] = d1
    gs8 = {a: {i: q8(gsr[a][i]) for i in ids} for a in GS_ARMS}
    for a in GS_ARMS:                                            # before / after data: the 8-bit gsplat renders
        d = C35 / "gsplat" / a; d.mkdir(parents=True, exist_ok=True)
        for i in ids:
            cv2.imwrite(str(d / f"{i}.png"), cv2.cvtColor((gs8[a][i] * 255).round().to(torch.uint8).cpu().numpy(), cv2.COLOR_RGB2BGR))

    # ---- scores vs photo
    sp = {a: {i: ld(CAP / a / f"{i}.png") for i in ids} for a in ARMS}
    stored = {i: ld(STORED / f"{i}.png") for i in ids}
    scores = {}
    for a in ARMS:
        s, per = mean_scores(sp[a]); scores[a] = dict(mean=s, per_pose=per, kind="spark 8-bit capture")
    s, per = mean_scores(stored); scores["C_stored"] = dict(mean=s, per_pose=per, kind="stored c22 capture (reference)")
    for a in GS_ARMS:
        s, per = mean_scores(gsr[a]); scores[a] = dict(mean=s, per_pose=per, kind="gsplat float render")
    res["vs_photo"] = scores
    for a in list(ARMS) + ["C_stored"] + list(GS_ARMS):
        log(f"vs photo {a:8s}: PSNR {scores[a]['mean']['psnr']:.4f} LPIPS {scores[a]['mean']['lpips']:.5f}")
    bdiff = scores["B"]["mean"]["psnr"] - c31["B"]["mean"]["psnr"]
    res["control_B_c31"] = dict(B_psnr=scores["B"]["mean"]["psnr"], c31_B_psnr=c31["B"]["mean"]["psnr"], diff_db=bdiff, **{"pass": bool(abs(bdiff) <= B_TOL_DB)})
    if abs(bdiff) > B_TOL_DB:
        fail(f"B does not reproduce c31 B ({bdiff:+.4f} dB)")

    # ---- Spark x gsplat matrix (8-bit both)
    mat = {a: {g: img2img(sp[a], gs8[g]) for g in GS_ARMS} for a in ARMS}
    res["matrix"] = mat
    best = max(((a, g) for a in ARMS for g in GS_ARMS), key=lambda ag: mat[ag[0]][ag[1]]["mean"])
    res["best_pair"] = dict(spark=best[0], gsplat=best[1], mean_db=mat[best[0]][best[1]]["mean"], min_db=mat[best[0]][best[1]]["min"])

    # ---- top 1 % share of the squared error (best pair)
    shares, se_all = {}, []
    for i in ids:
        se = ((sp[best[0]][i] - gs8[best[1]][i]) ** 2).mean(-1).flatten()
        se_all.append(se)
        tot = float(se.sum()); kk = max(1, int(np.ceil(TOP_FRAC * se.numel())))
        shares[i] = None if tot <= 0 else round(float(torch.topk(se, kk).values.sum()) / tot, 5)
    pool = torch.cat(se_all); kk = max(1, int(np.ceil(TOP_FRAC * pool.numel()))); tot = float(pool.sum())
    sv = [v for v in shares.values() if v is not None]
    res["top1pct_share"] = dict(pair=list(best), per_pose=shares, mean=float(np.mean(sv)) if sv else None, min=float(np.min(sv)) if sv else None,
                                max=float(np.max(sv)) if sv else None, pooled=None if tot <= 0 else float(torch.topk(pool, kk).values.sum()) / tot,
                                rule="per pose: squared error (mean over RGB, 8-bit) of the top 1 % pixels / total; pooled = over all 24 poses' pixels")
    del se_all, pool

    # ---- 3 worst poses by S0-vs-B squared error -> triptychs
    mse_s0b = {i: float(((sp["S0"][i] - gs8["B"][i]) ** 2).mean()) for i in ids}
    worst = sorted(ids, key=lambda i: -mse_s0b[i])[:3]
    TRIP_DIR.mkdir(parents=True, exist_ok=True)
    trip = []
    for r_, i in enumerate(worst, 1):
        a8 = (sp["S0"][i] * 255).round().to(torch.uint8).cpu().numpy(); b8 = (gs8["B"][i] * 255).round().to(torch.uint8).cpu().numpy()
        dif = np.clip(np.abs(a8.astype(np.int32) - b8.astype(np.int32)) * DIFF_GAIN, 0, 255).astype(np.uint8)
        im = cv2.cvtColor(np.concatenate([a8, b8, dif], 1), cv2.COLOR_RGB2BGR)
        for j, t in enumerate(("Spark S0", "gsplat B", f"|diff| x{DIFF_GAIN}")):
            cv2.putText(im, f"{i} {t}", (j * W + 12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        fn = TRIP_DIR / f"c35_worst{r_}_{i}.png"; tmp = fn.with_name(fn.stem + ".tmp.png")
        cv2.imwrite(str(tmp), im); os.replace(tmp, fn)
        trip.append(dict(rank=r_, pose=i, mse=mse_s0b[i], psnr=round(-10 * float(np.log10(mse_s0b[i])), 4) if mse_s0b[i] > 0 else 100.0, png=str(fn)))
    res["worst_poses_S0_vs_B"] = trip

    # ---- decision (GATE.md DECISION RULE)
    s0 = scores["S0"]["mean"]
    rec = {}
    for a in ("S1", "S2", "S3"):
        m = scores[a]["mean"]
        rec[a] = dict(d_psnr=m["psnr"] - s0["psnr"], d_lpips=m["lpips"] - s0["lpips"],
                      recovers=bool(m["psnr"] >= s0["psnr"] + REC_DB and m["lpips"] <= s0["lpips"] - REC_LPIPS))
    cands = [a for a in rec if rec[a]["recovers"]]
    d1_ = bool(cands)
    s_star = max(cands, key=lambda a: scores[a]["mean"]["psnr"]) if cands else None
    repro = [(a, g) for a in ARMS for g in GS_ARMS if mat[a][g]["mean"] >= REPRO_DB]
    d2_ = bool((not d1_) and repro)
    pair = max(repro, key=lambda ag: mat[ag[0]][ag[1]]["mean"]) if d2_ else None
    d3_ = bool(not d1_ and not d2_)
    res["decision"] = dict(viewer_candidate=d1_, open_c34=d2_, look_needed=d3_, s_star=s_star, recovery=rec,
                           c34_pair=dict(spark=pair[0], gsplat=pair[1], mean_db=mat[pair[0]][pair[1]]["mean"]) if pair else None,
                           pairs_at_or_above_42=[list(x) for x in repro], worst_pngs=[t["png"] for t in trip] if d3_ else None,
                           rule=f"(1) S* in S1..S3 with PSNR >= S0 + {REC_DB} dB and LPIPS <= S0 - {REC_LPIPS} -> viewer candidate V4 (highest PSNR); "
                                f"(2) else a gsplat arm reproduces a Spark arm at >= {REPRO_DB} dB (24-pose mean image to image) -> open c34 with that pair; "
                                "(3) else independent look at the 3 worst difference images. S0 = re-captured S0.")
    res["void"] = False; res["made"] = now(); res["runtime_s"] = round(time.time() - t_start, 1)
    res["peak_gpu_mem_gb"] = round(torch.cuda.max_memory_allocated() / 2 ** 30, 2)
    res["env"] = dict(torch=torch.__version__, gsplat=__import__("gsplat").__version__, gpu=torch.cuda.get_device_name(0), R_NO_ISP="1")
    wjson_atomic(C35 / "matrix.json", res)

    L = [f"c35 Spark x gsplat matrix (base_s0, 24 GV photo poses)  made {res['made']}  scoring runtime {res['runtime_s']} s  ({Path(__file__).name})",
         f"inputs: {spz.name} (sha {spz_sha[:12]}), page {PAGE} (sha {res['page']['sha256'][:12]}, maxStdDev default {res['page']['std_default']})",
         f"control K: S0 re-capture vs stored c22 capture min {k['min']} dB mean {k['mean']} dB (>= {K_MIN_DB}) PASS; "
         f"B vs c31 B {bdiff:+.4f} dB; direct 2DGS call vs Map B min {direct['min']:.2f} dB",
         "arm       change                                                 PSNR      LPIPS    dPSNR vs S0  dLPIPS vs S0"]
    for a in list(ARMS) + ["C_stored"] + list(GS_ARMS):
        m = scores[a]["mean"]; ch = ARMS[a]["change"] if a in ARMS else res["gsplat_arms"].get(a, "stored c22 capture")
        L.append(f"  {a:8s}{ch[:54]:54s} {m['psnr']:.4f}  {m['lpips']:.5f}  {m['psnr'] - s0['psnr']:+.4f}      {m['lpips'] - s0['lpips']:+.5f}")
    L.append("image to image PSNR (8-bit, mean / min over 24 poses)   " + "   ".join(f"{g:>13s}" for g in GS_ARMS))
    for a in ARMS:
        L.append(f"  {a:6s}" + " " * 48 + "   ".join(f"{mat[a][g]['mean']:6.2f}/{mat[a][g]['min']:6.2f}" for g in GS_ARMS))
    t1 = res["top1pct_share"]
    fm = lambda v: "n/a" if v is None else f"{v:.3f}"  # noqa: E731
    L.append(f"best pair {best[0]} x {best[1]} {res['best_pair']['mean_db']:.2f} dB: top 1 % pixels carry {fm(t1['mean'])} of the squared error "
             f"(per pose mean; min {fm(t1['min'])} max {fm(t1['max'])}; pooled {fm(t1['pooled'])})")
    L.append("worst poses (S0 vs B): " + ", ".join(f"{t['pose']} {t['psnr']:.2f} dB" for t in trip) + f"  -> {TRIP_DIR}")
    d = res["decision"]
    L.append(f"DECISION: viewer_candidate={d['viewer_candidate']} (S*={d['s_star']}) open_c34={d['open_c34']} (pair {d['c34_pair']}) look_needed={d['look_needed']}")
    L.append("  recovery vs S0: " + "; ".join(f"{a} {v['d_psnr']:+.4f} dB {v['d_lpips']:+.5f} lpips{' RECOVERS' if v['recovers'] else ''}" for a, v in rec.items()))
    wtext_atomic(C35 / "summary.txt", "\n".join(L) + "\n")
    print("\n".join(L), flush=True)


if __name__ == "__main__":
    a = sys.argv[1:]
    kv = dict(x.split("=", 1) for x in a[1:] if "=" in x)
    if not a:
        sys.exit(__doc__)
    if a[0] == "_wincap":
        wincap(a[1])
    else:
        sys.path.insert(0, str(HERE))
        if a[0] == "capture" and len(a) >= 2:
            capture(a[1], float(kv.get("timeout", CAP_TIMEOUT_S)))
        elif a[0] == "kcheck":
            kcheck()
        elif a[0] == "score":
            score()
        else:
            sys.exit(__doc__)
