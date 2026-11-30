#!/usr/bin/env python3
"""realism c37: is it SAFE to offer the Spark option accumExtSplats (c36 S4) to the user as a link?  Spec (fixed before this script):
runs/realism_20261129/c37/GATE.md.  No training, nothing becomes a default.  Built on r_c36_colour.py (same capture machinery: Windows
python + Playwright + Edge headless, gsm_walk2_shots INIT + the c36 scene-stash wrapper, r_gv settle rule; the c36 SparkRenderer probe
is read back after each capture -> cap/<arm>/probe.json) and on r_gv.py / c22 (fixed pose list c22/poses.json).

Arms: S0 = walk2.html?cmp=1&q=full&fade=0&file=walk2/<spz> (= the c22 / c36 S0 URL); S4 = S0 + &opt={"accumExtSplats":true} (c36 route b,
the page Object.assign()s opt into the SparkRenderer options; the probe must read accumExtSplats === true for S4 and false for S0).
  C1 side views (base_s0 viewer file walk2/gv_base_s0_sh3.spz): the 12 view_compare poses of c22/poses.json (kind view_on: v01..v06 on
     the walked path, view_off: v07..v12 side) captured with S0 and S4 -> c37/cap/S0v, c37/cap/S4v.  Control K1: S0v vs the stored c22
     capture c22/cap/base_s0 (same 12 view poses), full-frame PSNR min >= 45 dB, else void, exit 1.  Readings per pose: image-to-image
     full-frame PSNR S4 vs S0 (8-bit), mean luminance S4 - S0 (Y = 0.2126 R + 0.7152 G + 0.0722 B on 8-bit values, /255 units), share
     of pixels whose max-channel |S4 - S0| > 8.  Side-by-side PNGs (S0 | S4 | |S4 - S0| x 8, labelled) for all 12 ->
     site/realism/c37/c37_<id>.png.  NO judgement here: the eye look at the 6 side pairs is done by an independent reader.
  C2 speed: gsmap/gsm_viewer_perf.py fps (the v12 C4 script and protocol: walk2.html non-compare mode, q=full, 1280 x 720 CSS px, device
     scale 2, window.__walk.fpsProbe fixed route, 1 warm pass, headless Edge on the iGPU) with file=walk2/gv_base_s0_sh3.spz, S4 adding
     the same opt.  4 separate browser sessions of 1 rep each, order S0, S4, S4, S0 (names S0_r1, S4_r1, S4_r2, S0_r2, cycle c37; rows
     appended to runs/realism_20261129/viewer/fps.jsonl by the perf script and read back from there).  Per run mean_fps and low1_fps
     (1 % low); per arm the mean of its 2 runs.  Gate booleans (GATE.md): mean_ok = S4 mean >= 0.90 x S0 mean (not lower by > 10 %),
     low1_ok = S4 1 % low >= 0.85 x S0 1 % low (not lower by > 15 %); c2_ok = both.  A missing / timed-out run -> c2_ok None.
  C3 replication reading (no line): S0 and S4 of the c05b viewer file (the gv_ export c22 captured: c22/cap/c05b) at the 24 GV photo poses
     -> c37/cap/S0c05b, c37/cap/S4c05b.  Control K3: S0c05b vs the stored c22/cap/c05b capture, min >= 45 dB, else void, exit 1.  vs photo
     exactly as r_gv.score / r_c36 (LPIPS alex on the full 960x540 image with the invalid border appear/common.vmask replaced by the photo,
     PSNR on valid pixels; Spark side = the 8-bit capture); S4 - S0 for c05b next to the c36 base_s0 S4 - S0 (read from c36/colour.json).
  C4 phone path: read from walk2.html at run time (facts asserted from the source) + a fixed text (see C4_TEXT).
Decision inputs (offer.json "decision_inputs"): c2_ok (computed), c1 = "needs independent look" (never computed here), c3 reading, c4
label.  The DECISION itself (GATE.md: C1 and C2 hold -> one link on the morning page) is taken by the lead after the independent look.
Usage (all from scan3d/):
  python r_c37_offer.py capture ARM [timeout=S]   ARM in S0v S4v S0c05b S4c05b; WSL; skipped when complete (+ probe)
  python r_c37_offer.py kcheck                    K1 (S0v) and K3 (S0c05b) -> c37/k.json (fail -> void, exit 1)
  python r_c37_offer.py sides                     C1 readings + side-by-side PNGs -> c37/c1_sides.json (CPU)
  python r_c37_offer.py fps [timeout=S]           C2 -> c37/fps.json (runs already in fps.jsonl for cycle c37 are reused)
  python r_c37_offer.py offer                     C3 scoring (GPU if available, else CPU, recorded) + C4 + assemble -> c37/offer.json,
                                                  c37/summary.txt; exit 1 if C2 is incomplete (after writing)
  python r_c37_offer.py selftest                  CPU, no captures: page facts, URLs, pose ids, fps gate arithmetic, PNG layout
  python r_c37_offer.py _wincap JOB               Windows side (called by capture; = r_c36_colour.wincap)
"""
import json, os, re, subprocess, sys, time, urllib.parse
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import r_c35_matrix as M  # noqa: E402  (stdlib-only at import time)

ROOT = M.ROOT
SITE_WSL = M.SITE_WSL
R = M.R
C22 = R / "c22"
C36 = R / "c36"
C37 = R / "c37"
CAP = C37 / "cap"
POSES = C22 / "poses.json"
PAGE = "walk2.html"
PNG_DIR = SITE_WSL / "realism/c37"
FPS_JSONL = R / "viewer/fps.jsonl"
PERF = ROOT / "gsmap/gsm_viewer_perf.py"

OPTION = "accumExtSplats"
K_MIN_DB = 45.0
FPS_MEAN_MAX_DROP = 0.10      # C2: S4 mean not lower than S0 by > 10 %
FPS_LOW1_MAX_DROP = 0.15      # C2: S4 1 % low not lower by > 15 %
FPS_ORDER = [("S0_r1", "S0"), ("S4_r1", "S4"), ("S4_r2", "S4"), ("S0_r2", "S0")]
FPS_CYCLE = "c37"
FPS_ARGS = ["--reps=1"]       # perf defaults otherwise (w 1280, h 720, dsf 2, warm 1, sync 0) = v12 C4
CAP_TIMEOUT_S = 1800
FPS_TIMEOUT_S = 1800
DIFF_GAIN = 8
CHANGE_THR = 8                # C1 reading: share of pixels with max-channel |S4 - S0| > 8 (8-bit)
LUMA = (0.2126, 0.7152, 0.0722)
OPT_LINE = "P.get('opt') ? JSON.parse(P.get('opt')) : {}"

MAPS = {"base_s0": dict(stored=C22 / "cap/base_s0"), "c05b": dict(stored=C22 / "cap/c05b")}
ARMS = {"S0v": dict(map="base_s0", arm="S0", set="views", want=False),
        "S4v": dict(map="base_s0", arm="S4", set="views", want=True),
        "S0c05b": dict(map="c05b", arm="S0", set="photo", want=False),
        "S4c05b": dict(map="c05b", arm="S4", set="photo", want=True)}

C4_TEXT = ("walk2.html chooses the phone / non-desktop path with `lite` (q=lite, or no q and a touch device (pointer: coarse / "
           "ontouchstart) or a screen whose short side is < 700 px). Then EXT = false (unless ?ext=1): the SplatMesh is built with "
           "extSplats: false (16-bit packed splats instead of float32 centres) and, without file=, the lite file walk2/gs2d_lite_sh1.spz "
           "(400k splats, SH 1) is loaded instead of gs2d_sh3.spz. accumExtSplats is NOT a SplatMesh setting: it is a SparkRenderer "
           "option (Spark 2.4 constructor: this.accumExtSplats = options.accumExtSplats ?? false; passed as extSplats to its "
           "SplatAccumulator = the per-frame buffer of generated splats that is then sorted and drawn). walk2.html builds the "
           "SparkRenderer with Object.assign({...}, opt JSON) on EVERY branch (no lite / EXT condition on that line), so a link with "
           "opt={\"accumExtSplats\":true} also switches the phone renderer to the extended accumulator. From the code alone it cannot be "
           "said (a) how much it changes the picture there: the phone source splats are packed (colour already stored as 8-bit) and SH "
           "is only degree 1, so less of the c36 effect is expected (estimate), nor (b) what it costs on a phone GPU (a larger "
           "accumulator per frame). Nothing was measured on a phone. -> the link is labelled 'PC only, phone untested'.")
C4_LABEL = "PC only, phone untested"

now, log, wjson_atomic, wtext_atomic, psnr_np, complete = M.now, M.log, M.wjson_atomic, M.wtext_atomic, M.psnr_np, M.complete


def void(msg, extra=None):
    """write the void result first, then exit 1."""
    print(f"{now()} FATAL: {msg}", file=sys.stderr, flush=True)
    if C37.is_dir():
        d = dict(made=now(), script=str(Path(__file__).resolve()), gate=str(C37 / "GATE.md"), void=True, void_reason=msg,
                 decision_inputs=dict(c1="needs independent look", c2_ok=None, c3=None, c4_label=None))
        if extra:
            d.update(extra)
        wjson_atomic(C37 / "offer.json", d)
        wtext_atomic(C37 / "summary.txt", f"c37 offer checks (accumExtSplats)  made {d['made']}  VOID / FAILED: {msg}\n")
    sys.exit(1)


def poses_of(which):
    P = json.loads(POSES.read_text())
    if which == "photo":
        ids = [p["id"] for p in P["poses"] if p["kind"] == "photo"]
        if len(ids) != 24:
            void(f"{len(ids)} photo poses, expected 24")
    else:
        ids = [p["id"] for p in P["poses"] if p["kind"].startswith("view")]
        if len(ids) != 12:
            void(f"{len(ids)} view poses, expected 12")
    return P, ids


def kind_of(P, i):
    k = {p["id"]: p["kind"] for p in P["poses"]}[i]
    return {"view_on": "on-path", "view_off": "side", "photo": "photo"}.get(k, k)


def opt_query():
    return "opt=" + urllib.parse.quote(json.dumps({OPTION: True}, separators=(",", ":")), safe="")


def stored_meta(mapname):
    p = MAPS[mapname]["stored"] / "capture.json"
    if not p.is_file():
        void(f"missing stored c22 capture {p}")
    return json.loads(p.read_text())


def arm_url(arm):
    a = ARMS[arm]; st = stored_meta(a["map"])
    import r_gv as GV
    rel = "walk2/" + Path(st["spz"]).name
    u = f"{PAGE}?{GV.URLQ}&file={rel}"
    return u + ("&" + opt_query() if a["arm"] == "S4" else ""), rel


def fps_url(arm):
    """v12 C4 page mode (non-compare, q=full) with the base_s0 file; S4 adds the same opt."""
    st = stored_meta("base_s0")
    u = f"{PAGE}?q=full&file=walk2/{Path(st['spz']).name}"
    return u + ("&" + opt_query() if arm == "S4" else "")


def read_probe(arm):
    p = CAP / arm / "probe.json"
    return json.loads(p.read_text(encoding="utf-8")) if p.is_file() else None


def page_facts():
    """walk2.html facts the arms and C4 rely on (asserted from the source)."""
    src = (SITE_WSL / PAGE).read_text(encoding="utf-8")
    pi = M.page_info()
    lines = [l.strip() for l in src.splitlines()]
    spark_line = next((l for l in lines if "new SparkRenderer(" in l), None)
    f = dict(page_info=pi,
             opt_merged_into_spark=bool(spark_line and OPT_LINE in spark_line and "Object.assign(" in spark_line),
             spark_line=spark_line,
             lite_line=next((l for l in lines if l.startswith("const lite =")), None),
             ext_line=next((l for l in lines if l.startswith("const EXT =")), None),
             splatmesh_line=next((l for l in lines if "new SplatMesh(" in l), None),
             lite_file_line=next((l for l in lines if l.startswith("const SF = lite")), None))
    f["spark_line_conditional_on_lite_or_ext"] = bool(spark_line and re.search(r"\b(lite|EXT)\b", spark_line))
    f["ok"] = bool(pi["spark_uses_cfg"] and pi["cvlock_hook"] and f["opt_merged_into_spark"] and f["lite_line"] and f["ext_line"]
                   and f["splatmesh_line"] and "extSplats: EXT" in f["splatmesh_line"] and "!lite" in f["ext_line"]
                   and not f["spark_line_conditional_on_lite_or_ext"])
    return f


# ---------------------------------------------------------------- capture (WSL side; = r_c36_colour.capture_one generalised)
def capture(arm, timeout):
    import r_gv as GV
    a = ARMS[arm]; st = stored_meta(a["map"])
    for p in (C37 / "GATE.md", POSES, SITE_WSL / PAGE, ROOT / "gsmap/gsm_walk2_shots.py", HERE / "r_c36_colour.py"):
        if not p.is_file():
            void(f"missing input {p}")
    P, ids = poses_of(a["set"])
    out = CAP / arm
    if complete(out, ids) and (out / "probe.json").is_file():
        if (read_probe(arm) or {}).get("value") is not a["want"]:
            void(f"existing capture {out} has probe {OPTION}={(read_probe(arm) or {}).get('value')} (want {a['want']})")
        log(f"skip {arm}: capture set complete in {out}"); return
    f = Path(st["spz"])
    if not f.is_file():
        void(f"viewer file missing {f}")
    sha = GV.sha(f)
    if sha != st["spz_sha256"]:
        void(f"{f} sha256 changed since the c22 capture")
    if GV.sha(POSES) != st["poses_sha256"]:
        void("poses.json changed since the c22 capture")
    if not all(i in st["pose_ids"] for i in ids):
        void(f"stored c22 capture {MAPS[a['map']]['stored']} lacks some of the poses {ids}")
    pf = page_facts()
    if not pf["ok"]:
        void(f"walk2.html no longer has the expected lines (opt JSON / cvLock / lite / EXT): {pf}")
    url, rel = arm_url(arm)
    if a["arm"] == "S0" and url != st["url"]:
        void(f"{arm} url {url} != stored c22 url {st['url']}")
    out.mkdir(parents=True, exist_ok=True)
    pz = {p["id"]: p for p in P["poses"]}
    job = dict(name=f"c37_{arm}", url=url, rel=rel, out=GV.winpath(out), W=P["W"], H=P["H"], K=P["K"],
               poses=[dict(id=i, T=pz[i]["T"]) for i in ids], settle_thr=GV.SETTLE_THR, settle_max=GV.SETTLE_MAX, option=OPTION)
    wjson_atomic(out / "job.json", job)
    t0 = time.time(); log(f"capture {arm}: {url} ({len(ids)} poses) timeout {timeout} s")
    cmd = [GV.WINPY, "-X", "utf8", GV.winpath(Path(__file__).resolve()), "_wincap", GV.winpath(out / "job.json")]
    try:
        rc = subprocess.run(cmd, timeout=timeout).returncode
    except subprocess.TimeoutExpired:
        pidf = out / "winpid.txt"
        if pidf.is_file():
            subprocess.run(["/mnt/c/Windows/System32/taskkill.exe", "/PID", pidf.read_text().strip(), "/T", "/F"], capture_output=True)
        void(f"capture {arm} timed out after {timeout} s")
    if rc != 0:
        void(f"capture {arm}: windows side failed rc {rc}")
    win = json.loads((out / "win.json").read_text(encoding="utf-8"))
    probe = read_probe(arm)
    import cv2
    for i in ids:
        im = cv2.imread(str(out / f"{i}.png"))
        if im is None or im.shape[:2] != (P["H"], P["W"]):
            void(f"capture {arm} {i}: bad image")
    si = win.get("splat_info") or {}
    pi = pf["page_info"]
    eff = dict(gs2d=si.get("gs2d"), ext=si.get("ext"), maxStdDev=(si.get("cfg") or {}).get("maxStdDev"), pr=si.get("pr"),
               device_pixel_ratio=win.get("device_pixel_ratio"), canvas=sorted({tuple(r["canvas"]) for r in win["rows"]}),
               probe_found=(probe or {}).get("found"), option=OPTION, option_value=(probe or {}).get("value"))
    try:
        std_ok = float(eff["maxStdDev"]) == float(pi["std_default"])
    except (TypeError, ValueError):
        std_ok = False
    if si.get("gs2d") is not True or si.get("ext") is not True or not std_ok or eff["canvas"] != [(P["W"], P["H"])] \
            or eff["device_pixel_ratio"] != 1:
        void(f"capture {arm}: effective settings differ from the defaults: {eff}")
    if eff["option_value"] is not a["want"]:
        void(f"capture {arm}: probe reads {OPTION}={eff['option_value']} (want {a['want']}; probe found {eff['probe_found']})")
    import hashlib
    cap = dict(made=now(), arm=arm, map=a["map"], change=("S0 + opt={%s: true}" % OPTION) if a["arm"] == "S4" else "none (defaults) = c22 / c36 S0",
               name=job["name"], set=a["set"], pose_ids=ids, spz=str(f), spz_sha256=sha, gaussians=st.get("gaussians"), url=url,
               page_file=PAGE, page_file_sha256=hashlib.sha256((SITE_WSL / PAGE).read_bytes()).hexdigest(), page=pi, option=OPTION,
               want=a["want"], poses_file=str(POSES), poses_sha256=st["poses_sha256"], stored=str(MAPS[a["map"]]["stored"]),
               runtime_s=round(time.time() - t0, 1), effective=eff, probe=probe,
               settings="r_gv capture rules (viewport 960x540, device scale factor 1, renderer pixel ratio 1, off-axis K projection, settle "
                        "rule); Windows python + Playwright + Edge headless; INIT = gsm_walk2_shots.INIT + c36 scene-stash wrapper", win=win)
    wjson_atomic(out / "capture.json", cap)
    log(f"captured {arm}: {len(ids)} poses {cap['runtime_s']} s; probe {OPTION}={eff['option_value']}; "
        f"unsettled {[r['id'] for r in win['rows'] if not r['settled']]}; js errors {win.get('errors_js')} {win.get('page_errors', [])[:3]}")


def wincap(jobp):
    import r_c36_colour as C36M
    C36M.wincap(jobp)


# ---------------------------------------------------------------- controls (CPU)
def img_psnr_set(da, db, ids):
    import cv2, numpy as np
    ld = lambda f: cv2.imread(str(f)).astype(np.float64) / 255  # noqa: E731
    per = {i: round(psnr_np(ld(da / f"{i}.png"), ld(db / f"{i}.png")), 4) for i in ids}
    return per, min(per.values()), round(float(np.mean(list(per.values()))), 4)


def kcheck():
    res = dict(made=now(), threshold_min_db=K_MIN_DB, rule="full-frame PSNR of the 8-bit captures (100 = identical), min over the poses")
    for name, arm in (("K1", "S0v"), ("K3", "S0c05b")):
        a = ARMS[arm]; _, ids = poses_of(a["set"]); st_dir = MAPS[a["map"]]["stored"]
        if not complete(CAP / arm, ids):
            void(f"{arm} capture incomplete in {CAP / arm}")
        for i in ids:
            if not (st_dir / f"{i}.png").is_file():
                void(f"stored capture missing {st_dir / (i + '.png')}")
        per, mn, mean = img_psnr_set(CAP / arm, st_dir, ids)
        res[name] = dict(a=str(CAP / arm), b=str(st_dir), n=len(ids), per_pose=per, min=mn, mean=mean, **{"pass": mn >= K_MIN_DB})
        log(f"{name}: {arm} vs stored c22 {st_dir.name} min {mn} dB mean {mean} dB -> {'PASS' if mn >= K_MIN_DB else 'FAIL'}")
    wjson_atomic(C37 / "k.json", res)
    for name in ("K1", "K3"):
        if not res[name]["pass"]:
            void(f"control {name} failed: min {res[name]['min']} dB < {K_MIN_DB}", dict(controls=res))
    return res


# ---------------------------------------------------------------- C1 side views
def side_by_side(a8, b8, pid, kind, W):
    """a8, b8: RGB uint8 HxWx3 -> BGR uint8 H x 3W x 3 (S0 | S4 | |S4 - S0| x DIFF_GAIN), labelled."""
    import cv2, numpy as np
    dif = np.clip(np.abs(b8.astype(np.int32) - a8.astype(np.int32)) * DIFF_GAIN, 0, 255).astype(np.uint8)
    im = cv2.cvtColor(np.concatenate([a8, b8, dif], 1), cv2.COLOR_RGB2BGR)
    for j, t in enumerate(("Spark S0 (default)", f"Spark S4 ({OPTION})", f"|S4 - S0| x{DIFF_GAIN}")):
        txt = f"{pid} {kind}: {t}"
        for col, th in (((0, 0, 0), 4), ((255, 255, 255), 2)):
            cv2.putText(im, txt, (j * W + 12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, th, cv2.LINE_AA)
    return im


def sides():
    import cv2, numpy as np
    P, ids = poses_of("views")
    for arm in ("S0v", "S4v"):
        if not complete(CAP / arm, ids):
            void(f"{arm} capture incomplete in {CAP / arm}")
    W = P["W"]
    PNG_DIR.mkdir(parents=True, exist_ok=True)
    lw = np.array(LUMA)
    rows = {}
    for i in ids:
        a8 = cv2.cvtColor(cv2.imread(str(CAP / "S0v" / f"{i}.png")), cv2.COLOR_BGR2RGB)
        b8 = cv2.cvtColor(cv2.imread(str(CAP / "S4v" / f"{i}.png")), cv2.COLOR_BGR2RGB)
        af, bf = a8.astype(np.float64), b8.astype(np.float64)
        ya, yb = (af * lw).sum(-1), (bf * lw).sum(-1)
        mx = np.abs(bf - af).max(-1)
        kind = kind_of(P, i)
        im = side_by_side(a8, b8, i, kind, W)
        fn = PNG_DIR / f"c37_{i}.png"; tmp = fn.with_name(fn.stem + ".tmp.png")
        cv2.imwrite(str(tmp), im); os.replace(tmp, fn)
        rows[i] = dict(kind=kind, psnr_s4_vs_s0=round(psnr_np(af / 255, bf / 255), 4), luma_s0=round(float(ya.mean()), 4),
                       luma_s4=round(float(yb.mean()), 4), luma_diff_s4_minus_s0=round(float((yb - ya).mean()), 4),
                       frac_px_changed_gt8=round(float((mx > CHANGE_THR).mean()), 5), max_abs_diff=int(mx.max()), png=str(fn))
    agg = {}
    for k in ("on-path", "side"):
        sel = [r for r in rows.values() if r["kind"] == k]
        if sel:
            agg[k] = dict(n=len(sel), psnr_mean=round(float(np.mean([r["psnr_s4_vs_s0"] for r in sel])), 4),
                          psnr_min=round(float(np.min([r["psnr_s4_vs_s0"] for r in sel])), 4),
                          luma_diff_mean=round(float(np.mean([r["luma_diff_s4_minus_s0"] for r in sel])), 4),
                          frac_changed_mean=round(float(np.mean([r["frac_px_changed_gt8"] for r in sel])), 5))
    res = dict(made=now(), per_pose=rows, by_kind=agg, png_dir=str(PNG_DIR),
               rule=f"image to image full-frame PSNR of the 8-bit captures S4 vs S0 (100 = identical); luminance Y = {LUMA} on 8-bit values "
                    f"(0..255 units), mean S4 - S0; frac_px_changed_gt8 = share of pixels with max-channel |S4 - S0| > {CHANGE_THR}; "
                    f"PNG = S0 | S4 | |S4 - S0| x {DIFF_GAIN}",
               judgement="none here: the 6 side pairs (v07..v12) go to an independent eye look")
    wjson_atomic(C37 / "c1_sides.json", res)
    for i, r in rows.items():
        log(f"C1 {i} {r['kind']:7s} PSNR S4 vs S0 {r['psnr_s4_vs_s0']:.2f} dB  luma S4-S0 {r['luma_diff_s4_minus_s0']:+.3f}/255  "
            f"changed>8 {100 * r['frac_px_changed_gt8']:.2f} %")
    return res


# ---------------------------------------------------------------- C2 fps
def fps_rows():
    """last valid row per name for cycle c37 from fps.jsonl."""
    got = {}
    if FPS_JSONL.is_file():
        for line in FPS_JSONL.read_text(encoding="utf-8", errors="replace").splitlines():
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get("cycle") == FPS_CYCLE and d.get("name") in dict(FPS_ORDER) and d.get("mean_fps") is not None and d.get("low1_fps") is not None:
                got[d["name"]] = d
    return got


def fps_gate(runs):
    """runs: {name: (arm, mean_fps, low1_fps)} -> per-arm means, ratios, booleans (None when an arm has < 2 runs)."""
    arm = {}
    for a in ("S0", "S4"):
        v = [(m, l) for (aa, m, l) in runs.values() if aa == a]
        arm[a] = dict(n=len(v), mean_fps=(sum(x[0] for x in v) / len(v)) if v else None, low1_fps=(sum(x[1] for x in v) / len(v)) if v else None)
    ok_n = arm["S0"]["n"] == 2 and arm["S4"]["n"] == 2
    r_mean = arm["S4"]["mean_fps"] / arm["S0"]["mean_fps"] if ok_n and arm["S0"]["mean_fps"] else None
    r_low = arm["S4"]["low1_fps"] / arm["S0"]["low1_fps"] if ok_n and arm["S0"]["low1_fps"] else None
    mean_ok = None if r_mean is None else bool(r_mean >= 1 - FPS_MEAN_MAX_DROP)
    low_ok = None if r_low is None else bool(r_low >= 1 - FPS_LOW1_MAX_DROP)
    c2 = None if (mean_ok is None or low_ok is None) else bool(mean_ok and low_ok)
    return dict(arms=arm, ratio_mean_S4_over_S0=r_mean, ratio_low1_S4_over_S0=r_low, mean_ok=mean_ok, low1_ok=low_ok, c2_ok=c2,
                complete=ok_n)


def fps(timeout):
    import r_gv as GV
    C37.mkdir(parents=True, exist_ok=True)
    if not PERF.is_file():
        void(f"missing {PERF}")
    pf = page_facts()
    if not pf["ok"]:
        void(f"walk2.html no longer has the expected lines: {pf}")
    errs = {}
    for name, arm in FPS_ORDER:
        if name in fps_rows():
            log(f"fps {name}: already in {FPS_JSONL.name}, reused"); continue
        url = fps_url(arm)
        cmd = [GV.WINPY, "-X", "utf8", GV.winpath(PERF), "fps", FPS_CYCLE, name, url] + FPS_ARGS
        logf = C37 / f"fps_{name}.log"
        log(f"fps {name}: {url} timeout {timeout} s -> {logf.name}")
        try:
            with open(logf, "w") as fh:
                rc = subprocess.run(cmd, stdout=fh, stderr=subprocess.STDOUT, timeout=timeout).returncode
        except subprocess.TimeoutExpired:
            errs[name] = f"timed out after {timeout} s (the Windows Edge may need a manual check)"; log(f"fps {name}: {errs[name]}"); continue
        if rc != 0:
            errs[name] = f"perf script rc {rc} (see {logf.name})"; log(f"fps {name}: {errs[name]}"); continue
        if name not in fps_rows():
            errs[name] = "no valid row (mean_fps / low1_fps) in fps.jsonl after the run (probe timeout?)"; log(f"fps {name}: {errs[name]}")
    got = fps_rows()
    runs = {n: (a, float(got[n]["mean_fps"]), float(got[n]["low1_fps"])) for n, a in FPS_ORDER if n in got}
    g = fps_gate(runs)
    keep = ("made", "url", "rep", "viewport", "splat_ready_s", "frames", "passes", "dur_s", "mean_fps", "low1_fps", "median_ms", "p99_ms",
            "max_ms", "n_over_50ms", "work_fps", "work_low1_fps", "warm_max_ms", "canvas", "gl", "igpu", "gpu_before", "errors_js",
            "page_errors", "http_errors", "splat")
    res = dict(made=now(), protocol="gsm_viewer_perf.py fps (v12 C4 script; defaults w 1280 h 720 dsf 2 warm 1, --reps=1 per browser "
                                    "session), order " + ", ".join(n for n, _ in FPS_ORDER) + "; headless Edge on the iGPU",
               urls={a: fps_url(a) for a in ("S0", "S4")}, order=[n for n, _ in FPS_ORDER],
               runs={n: dict(arm=a, **{k: got[n].get(k) for k in keep}) for n, a in FPS_ORDER if n in got}, errors=errs,
               gate=dict(rule=f"mean_ok: S4 mean fps >= {1 - FPS_MEAN_MAX_DROP:.2f} x S0 (2-run means); low1_ok: S4 1 % low >= "
                              f"{1 - FPS_LOW1_MAX_DROP:.2f} x S0; c2_ok = both (None if a run is missing)", **g))
    wjson_atomic(C37 / "fps.json", res)
    log(f"C2: S0 {g['arms']['S0']} S4 {g['arms']['S4']} ratio mean {g['ratio_mean_S4_over_S0']} low1 {g['ratio_low1_S4_over_S0']} "
        f"-> mean_ok {g['mean_ok']} low1_ok {g['low1_ok']} c2_ok {g['c2_ok']}  errors {errs}")
    return res


# ---------------------------------------------------------------- C3 + assemble
def score_c3():
    import numpy as np, cv2, torch, lpips
    os.environ["R_NO_ISP"] = "1"
    sys.path.insert(0, str(ROOT / "appear")); sys.path.insert(0, str(ROOT / "gsmap"))
    from common import cams, vmask
    P, ids = poses_of("photo"); pz = {p["id"]: p for p in P["poses"]}
    for arm in ("S0c05b", "S4c05b"):
        if not complete(CAP / arm, ids):
            void(f"{arm} capture incomplete in {CAP / arm}")
    kf, _, K, (W, H), c0 = cams()
    if (W, H) != (P["W"], P["H"]) or np.abs(np.array(P["K"]) - K).max() >= 1e-5:
        void("camera size / K differs from poses.json")
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    vm = vmask(c0, W, H); mt = torch.from_numpy(vm).float().to(dev)[..., None]
    lp = lpips.LPIPS(net="alex", verbose=False).to(dev)
    ld = lambda f: torch.from_numpy(cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2RGB)).float().div(255).to(dev)  # noqa: E731

    def psnr(x, y, mk=None):                                     # = r_gv.score / r_c36
        se = ((x - y) ** 2).mean(-1); mse = float(se.mean() if mk is None else (se * mk[..., 0]).sum() / mk.sum())
        return 100.0 if mse <= 0 else min(100.0, -10 * float(np.log10(mse)))

    def vs_photo(x, g):
        xm = x * mt + g * (1 - mt)
        with torch.no_grad():
            l = float(lp(xm.permute(2, 0, 1)[None] * 2 - 1, g.permute(2, 0, 1)[None] * 2 - 1))
        return dict(lpips=l, psnr=psnr(x, g, mt))

    out = {}
    for arm in ("S0c05b", "S4c05b"):
        per = {}
        for i in ids:
            ph = Path(pz[i]["photo"])
            if not ph.is_file():
                void(f"photo missing for {i}: {ph}")
            per[i] = vs_photo(ld(CAP / arm / f"{i}.png"), ld(ph))
        out[arm] = dict(mean=dict(psnr=float(np.mean([v["psnr"] for v in per.values()])), lpips=float(np.mean([v["lpips"] for v in per.values()]))),
                        per_pose={i: dict(psnr=round(v["psnr"], 4), lpips=round(v["lpips"], 5)) for i, v in per.items()})
    s0, s4 = out["S0c05b"]["mean"], out["S4c05b"]["mean"]
    out["diff_S4_minus_S0"] = dict(psnr=s4["psnr"] - s0["psnr"], lpips=s4["lpips"] - s0["lpips"])
    out["device"] = dev
    st = json.loads((MAPS["c05b"]["stored"] / "gv_c05b.json").read_text()) if (MAPS["c05b"]["stored"] / "gv_c05b.json").is_file() else None
    out["c22_stored_c05b_spark_vs_photo"] = None if st is None else dict(psnr=st["mean"]["spark_vs_photo_psnr"], lpips=st["mean"]["spark_vs_photo_lpips"])
    c36 = json.loads((C36 / "colour.json").read_text()) if (C36 / "colour.json").is_file() else {}
    if c36.get("void") is False:
        b0, b4 = c36["vs_photo"]["S0"]["mean"], c36["vs_photo"]["S4"]["mean"]
        out["c36_base_s0"] = dict(S0=b0, S4=b4, diff_S4_minus_S0=dict(psnr=b4["psnr"] - b0["psnr"], lpips=b4["lpips"] - b0["lpips"]),
                                  source=str(C36 / "colour.json"), made=c36.get("made"))
    else:
        out["c36_base_s0"] = None
    out["rule"] = ("vs photo = r_gv.score / r_c36 rules: LPIPS alex on the full 960x540 image with the invalid border (appear/common.vmask) "
                   "replaced by the photo, PSNR on valid pixels; Spark side = 8-bit capture; 24-pose means. Reading only, no line.")
    return out


def offer():
    t0 = time.time()
    for p in (C37 / "GATE.md", C37 / "k.json"):
        if not p.is_file():
            void(f"missing {p} (run capture + kcheck first)")
    k = kcheck()                                      # re-checked on the files as they are now
    c1 = sides()
    fj = C37 / "fps.json"
    c2 = json.loads(fj.read_text()) if fj.is_file() else dict(gate=dict(c2_ok=None, complete=False), errors={"all": "fps step not run"})
    c3 = score_c3()
    pf = page_facts()
    if not pf["ok"]:
        void(f"walk2.html no longer has the expected lines for C4: {pf}")
    c4 = dict(text=C4_TEXT, label=C4_LABEL, page_facts={k_: v for k_, v in pf.items() if k_ != "page_info"},
              page_sha256=pf["page_info"]["sha256"],
              spark_probe_snippet=((read_probe("S0v") or {}).get("ctor_src_snippets") or [None])[0])
    g = c2["gate"]
    res = dict(made=now(), script=str(Path(__file__).resolve()), gate=str(C37 / "GATE.md"), rules=__doc__, void=False, void_reason=None,
               option=OPTION, controls=k, C1=c1, C2=c2, C3=c3, C4=c4,
               captures={a: dict(url=json.loads((CAP / a / "capture.json").read_text())["url"],
                                 made=json.loads((CAP / a / "capture.json").read_text())["made"],
                                 probe_value=(read_probe(a) or {}).get("value")) for a in ARMS},
               decision_inputs=dict(c1="needs independent look (6 side pairs v07..v12 in site/realism/c37/; not judged here)",
                                    c2_ok=g.get("c2_ok"), c2_mean_ok=g.get("mean_ok"), c2_low1_ok=g.get("low1_ok"),
                                    c2_complete=g.get("complete"),
                                    c3_reading=dict(c05b_d_psnr=c3["diff_S4_minus_S0"]["psnr"], c05b_d_lpips=c3["diff_S4_minus_S0"]["lpips"],
                                                    base_s0_d_psnr=(c3["c36_base_s0"] or {}).get("diff_S4_minus_S0", {}).get("psnr"),
                                                    base_s0_d_lpips=(c3["c36_base_s0"] or {}).get("diff_S4_minus_S0", {}).get("lpips")),
                                    c4_label=C4_LABEL,
                                    rule="GATE.md: C1 and C2 hold -> ONE link on the morning page (walk2 defaults unchanged); C1 or C2 fails -> "
                                         "not offered, backlog. Decided by the lead after the independent look."),
               runtime_s=round(time.time() - t0, 1))
    wjson_atomic(C37 / "offer.json", res)
    L = [f"c37 offer checks ({OPTION})  made {res['made']}  ({Path(__file__).name})",
         f"controls: K1 S0 views vs stored c22 base_s0 min {k['K1']['min']} dB; K3 S0 c05b vs stored c22 c05b min {k['K3']['min']} dB "
         f"(>= {K_MIN_DB}) PASS; probes S0 false / S4 true",
         "C1 side views (base_s0, 12 view_compare poses): image to image S4 vs S0 (full frame, 8-bit), luminance S4 - S0 (/255), "
         f"pixels changed > {CHANGE_THR}"]
    for i, r in c1["per_pose"].items():
        L.append(f"  {i} {r['kind']:7s} {r['psnr_s4_vs_s0']:7.2f} dB  {r['luma_diff_s4_minus_s0']:+.3f}  {100 * r['frac_px_changed_gt8']:6.2f} %")
    for kk, a in c1["by_kind"].items():
        L.append(f"  {kk}: mean {a['psnr_mean']:.2f} dB (min {a['psnr_min']:.2f}), luma {a['luma_diff_mean']:+.3f}, changed {100 * a['frac_changed_mean']:.2f} %")
    L.append(f"  side-by-side PNGs: {PNG_DIR}/c37_vNN.png  -> NEEDS INDEPENDENT LOOK (not judged here)")
    L.append("C2 fps (gsm_viewer_perf fps, iGPU headless, order " + ", ".join(n for n, _ in FPS_ORDER) + ")")
    for n, r in (c2.get("runs") or {}).items():
        L.append(f"  {n}: mean {r.get('mean_fps')} fps, 1 % low {r.get('low1_fps')} fps, frames {r.get('frames')}")
    if c2.get("errors"):
        L.append(f"  errors: {c2['errors']}")
    ar = g.get("arms") or {}
    fm = lambda v, f=".3f": "n/a" if v is None else format(v, f)  # noqa: E731
    L.append(f"  S0 mean {fm((ar.get('S0') or {}).get('mean_fps'), '.2f')} / 1% low {fm((ar.get('S0') or {}).get('low1_fps'), '.2f')}; "
             f"S4 mean {fm((ar.get('S4') or {}).get('mean_fps'), '.2f')} / 1% low {fm((ar.get('S4') or {}).get('low1_fps'), '.2f')}; "
             f"ratio mean {fm(g.get('ratio_mean_S4_over_S0'))} (ok >= 0.90: {g.get('mean_ok')}), "
             f"1% low {fm(g.get('ratio_low1_S4_over_S0'))} (ok >= 0.85: {g.get('low1_ok')}) -> c2_ok {g.get('c2_ok')}")
    s0, s4 = c3["S0c05b"]["mean"], c3["S4c05b"]["mean"]
    L.append(f"C3 c05b at 24 GV photo poses (LPIPS on {c3['device']}): S0 PSNR {s0['psnr']:.4f} LPIPS {s0['lpips']:.5f}; S4 PSNR {s4['psnr']:.4f} "
             f"LPIPS {s4['lpips']:.5f}; S4 - S0 {c3['diff_S4_minus_S0']['psnr']:+.4f} dB {c3['diff_S4_minus_S0']['lpips']:+.5f}"
             + (f" (c22 stored c05b Spark: {c3['c22_stored_c05b_spark_vs_photo']})" if c3["c22_stored_c05b_spark_vs_photo"] else ""))
    if c3["c36_base_s0"]:
        d = c3["c36_base_s0"]["diff_S4_minus_S0"]
        L.append(f"  for comparison c36 base_s0: S4 - S0 {d['psnr']:+.4f} dB {d['lpips']:+.5f}")
    L.append(f"C4 phone path: {C4_LABEL}. " + C4_TEXT[:600])
    L.append(f"DECISION INPUTS: c1 = needs independent look; c2_ok = {g.get('c2_ok')}; c4 label = '{C4_LABEL}'")
    wtext_atomic(C37 / "summary.txt", "\n".join(L) + "\n")
    print("\n".join(L), flush=True)
    if not g.get("complete"):
        print(f"{now()} C2 incomplete: {c2.get('errors')}", file=sys.stderr, flush=True)
        sys.exit(1)


# ---------------------------------------------------------------- selftest (CPU, no captures)
def selftest():
    import numpy as np
    ok = True
    pf = page_facts(); print("page facts ok:", pf["ok"]); ok &= pf["ok"]
    for a in ARMS:
        u, rel = arm_url(a); st = stored_meta(ARMS[a]["map"])
        same = (u == st["url"]) if ARMS[a]["arm"] == "S0" else u.startswith(st["url"] + "&opt=")
        print(a, u, "matches stored c22 url rule:", same); ok &= same
    s4u = arm_url("S4v")[0]
    q = urllib.parse.parse_qs(urllib.parse.urlparse(s4u).query)
    ok &= json.loads(q["opt"][0]) == {OPTION: True}
    c36s4 = json.loads((C36 / "cap/S4/capture.json").read_text())["url"]
    print("S4v url == c36 S4 url:", s4u == c36s4); ok &= s4u == c36s4
    for a in ("S0", "S4"):
        print("fps url", a, fps_url(a))
    import r_gv as GV
    ok &= bool(re.match(r"^[\w=&.%/?-]+$", fps_url("S4")))
    P, v = poses_of("views"); _, ph = poses_of("photo")
    print("views", v, [kind_of(P, i) for i in v]); print("photo", ph[0], "..", ph[-1], len(ph))
    ok &= [kind_of(P, i) for i in v] == ["on-path"] * 6 + ["side"] * 6
    for m in MAPS.values():
        st = json.loads((m["stored"] / "capture.json").read_text())
        have = all((m["stored"] / f"{i}.png").is_file() for i in st["pose_ids"])
        print("stored", m["stored"].name, st["set"], len(st["pose_ids"]), "pngs present:", have, "spz sha ok:",
              GV.sha(Path(st["spz"])) == st["spz_sha256"]); ok &= have
    g = fps_gate({"S0_r1": ("S0", 10.0, 4.0), "S0_r2": ("S0", 10.0, 4.0), "S4_r1": ("S4", 9.0, 3.4), "S4_r2": ("S4", 9.0, 3.4)})
    print("gate 0.90 / 0.85 exactly:", g); ok &= g["mean_ok"] is True and g["low1_ok"] is True and g["c2_ok"] is True
    g = fps_gate({"S0_r1": ("S0", 10.0, 4.0), "S0_r2": ("S0", 10.0, 4.0), "S4_r1": ("S4", 8.9, 3.4), "S4_r2": ("S4", 8.9, 3.4)})
    ok &= g["mean_ok"] is False and g["c2_ok"] is False
    g = fps_gate({"S0_r1": ("S0", 10.0, 4.0), "S4_r1": ("S4", 9.0, 3.4)})
    ok &= g["c2_ok"] is None and g["complete"] is False
    a8 = np.zeros((540, 960, 3), np.uint8); b8 = a8.copy(); b8[10, 10] = 5
    im = side_by_side(a8, b8, "v07", "side", 960)
    print("side-by-side shape", im.shape, "diff px", im[10, 1920 + 10].tolist()); ok &= im.shape == (540, 2880, 3) and im[10, 1930, 0] == 40
    print("existing fps rows for cycle c37:", list(fps_rows()))
    print("SELFTEST", "PASS" if ok else "FAIL")
    return bool(ok)


if __name__ == "__main__":
    a = sys.argv[1:]
    kv = dict(x.split("=", 1) for x in a[1:] if "=" in x)
    if not a:
        sys.exit(__doc__)
    if a[0] == "_wincap":
        wincap(a[1])
    elif a[0] == "capture" and len(a) >= 2 and a[1] in ARMS:
        CAP.mkdir(parents=True, exist_ok=True)
        capture(a[1], float(kv.get("timeout", CAP_TIMEOUT_S)))
    elif a[0] == "kcheck":
        kcheck()
    elif a[0] == "sides":
        sides()
    elif a[0] == "fps":
        fps(float(kv.get("timeout", FPS_TIMEOUT_S)))
    elif a[0] == "offer":
        offer()
    elif a[0] == "selftest":
        sys.exit(0 if selftest() else 1)
    else:
        sys.exit(__doc__)
