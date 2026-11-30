#!/usr/bin/env python3
"""realism c36: does Spark's per-splat colour path (clamp / 8-bit before blending) cause the viewer loss?  Spec (fixed before this
script): runs/realism_20261129/c36/GATE.md.  No training.  Built on r_c35_matrix.py (same file, poses, mask, metrics, capture machinery).

Inputs: base_s0 viewer file (walk2/gv_base_s0_sh3.spz = the c22 / c35 file), the 24 GV photo poses (c22/poses.json kind == "photo").
Metrics exactly as r_c35 / r_c31_gap: vs photo = LPIPS alex on the full 960x540 image with the invalid border replaced by the photo,
PSNR on valid px; image to image = full-frame PSNR, both sides 8-bit (gsplat renders rounded x * 255 + 0.5).

Spark arms (headless captures, r_c35 / c22 machinery: Windows python + Playwright + Edge headless, gsm_walk2_shots INIT, settle rule):
  S0   walk2.html defaults (= c35 S0 URL)                                    -> control K: vs stored c22 capture, min >= 45 dB
  S4   S0 + ONE Spark option that keeps extended / unclamped per-splat colour in the accumulation (OPTION, default "accumExtSplats").
       The Spark build is NOT on disk (walk2.html imports @sparkjsdev/spark@2.4.0 from cdn.jsdelivr.net; no local / cached copy was
       found), so the option is checked at run time from the page the capture loads: the capture INIT gets one extra wrapper that only
       remembers the `scene` handed to __cvLock (rendering unchanged; K proves it), and just before the context closes the SparkRenderer
       in the scene is probed: does it have OPTION, its value, the constructor source snippets that mention it (= the default as built),
       every accum* / *ext*splat* identifier in the class source. -> cap/<arm>/probe.json
       Route (decided by `capture S4`, recorded in cap/S4_status.json):
         a) S0's probe has no OPTION property -> S4 "not available" (only Bc runs).
         b) else S4 = S0 URL + &opt={"OPTION":true}: walk2.html already Object.assign()s the `opt` JSON into the SparkRenderer options.
            The probe after the capture must read OPTION === true.
         c) if b) does not read back true: copy site/walk2_c36.html whose ONLY difference is one line after the SparkRenderer is built,
            `if (P.has('c36acc')) spark.OPTION = P.get('c36acc') === '1';` (no parameter -> line does nothing). S4 = the copy + c36acc=1
            (probe must read true) and the control S0c = the copy without the parameter (must equal S0 at >= 45 dB, min over poses).
            If that does not read back true either -> S4 "not available" (reason recorded).
gsplat arms (decoded viewer file, r_c31_gap decoder + bound check + build_variant = c31 / c35 B parameters, rasterization_2dgs,
near 0.02 / far 20, black):
  B    r_v2.Map path, SH 3 in the rasterizer (= c31 B, = c35 B); asserted == c31 gap.json B within 0.01 dB.
  Bk   control: colours precomputed per splat per pose = gsplat spherical_harmonics(3, mean - camera centre, sh) + 0.5, clamp_min 0
       (exactly what rasterization_2dgs does with sh_degree=3; camera centre = torch.inverse(viewmat)[:3, 3] as in gsplat), passed as
       plain colours [C, N, 3], sh_degree=None. Must equal B at >= 55 dB (min over the 24 poses, float renders) else void.
  Bc   the arm: same precomputed colours + 0.5, clamped to [0, 1], rounded to 8 bit (round(x * 255) / 255), then blended.
Readings: per-arm PSNR / LPIPS vs photo; image-to-image matrix {S0, S4 (, S0c)} x {B, Bc} (8-bit, mean / min); darkening: per pose the
top 1 % pixels by |S0 - B| (mean abs over RGB, 8-bit), mean of (arm - B) luminance there (Y = 0.2126 R + 0.7152 G + 0.0722 B on the 8-bit
gamma-encoded values, x 255) for S0, S4, Bc (24-pose mean and pooled); full-image mean luminance per arm and photo for h16 and h19 (the
table-sheen crops of the c35 check are not defined in code, so full images).
DECISION RULE (GATE.md, fixed before this script); S0 = the re-captured S0:
  (1) viewer_candidate: S4 available and S4 PSNR >= S0 + 0.28 dB AND LPIPS <= S0 - 0.0017 (24-pose means vs photo).
  (2) mechanism_confirmed: not (1) and Bc vs S0 image to image >= 40 dB (24-pose mean; B vs S0 was 36.85 in c35).
  (3) branch_closed: neither. Exactly one is true.
Usage (all from scan3d/):
  python r_c36_colour.py capture S0 [timeout=S]          WSL; Spark capture -> c36/cap/S0/ (skipped when complete)
  python r_c36_colour.py kcheck                          WSL, CPU; control K -> c36/k.json (fail -> void, exit 1)
  python r_c36_colour.py capture S4 [timeout=S] [option=NAME]   route a / b / c above -> c36/cap/S4_status.json (+ S4, S4p, S0c dirs)
  python r_c36_colour.py score                           WSL, GPU (R_NO_ISP=1) -> c36/colour.json, c36/summary.txt
  python r_c36_colour.py selftest                        CPU only: SH convention check with gsplat's pure-torch reference
  python r_c36_colour.py _wincap JOB                     Windows side (called by capture)
"""
import json, os, subprocess, sys, time, urllib.parse
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import r_c35_matrix as M  # noqa: E402  (stdlib-only at import time; constants, atomic writers, page facts, K helpers)

ROOT = M.ROOT
SITE_WSL = M.SITE_WSL
R = M.R
C36 = R / "c36"
CAP = C36 / "cap"
STORED = M.STORED            # c22/cap/base_s0
POSES = M.POSES
C31 = M.C31
PAGE = M.PAGE                # walk2.html (never modified)
COPY = "walk2_c36.html"      # only made in route c

# ---------------------------------------------------------------- constants (gate c36)
REC_DB = 0.28                # (1)
REC_LPIPS = 0.0017           # (1)
MECH_DB = 40.0               # (2) Bc vs S0 image to image, 24-pose mean
K_MIN_DB = 45.0              # K and S0c
BK_MIN_DB = 55.0             # Bk (precomputed unclamped colours) == B
B_TOL_DB = 0.01              # B == c31 B
TOP_FRAC = 0.01
LUMA = (0.2126, 0.7152, 0.0722)
SHEEN_POSES = ("h16", "h19")
OPTION = "accumExtSplats"
CAP_TIMEOUT_S = 1800
OPT_LINE = "P.get('opt') ? JSON.parse(P.get('opt')) : {}"
SPARK_ANCHOR = "\nscene.add(spark);\n"
NEAR, FAR = 0.02, 20.0

# INIT addition: remember the scene passed to __cvLock (no effect on rendering)
STASH_JS = r"""
;(() => { const set0 = window.__setCV; window.__setCV = (T, K, W, H) => { set0(T, K, W, H); const L = window.__cvLock;
  window.__cvLock = (cam, renderer, scene, THREE) => { window.__c36scene = scene; return L(cam, renderer, scene, THREE); }; }; })();
"""
PROBE_JS = r"""(opt) => { const sc = window.__c36scene; if (!sc) return {found: false, why: 'no scene stashed (no __cvLock call)'};
  let sr = null; sc.traverse(o => { if (!sr && o && ((o.constructor && o.constructor.name === 'SparkRenderer') || ('enable2DGS' in o && 'maxStdDev' in o))) sr = o; });
  if (!sr) return {found: false, why: 'no SparkRenderer in the scene'};
  const own = Object.getOwnPropertyNames(sr), scal = {};
  for (const k of own) { let v; try { v = sr[k]; } catch (e) { continue; } if (v === null || ['boolean', 'number', 'string'].includes(typeof v)) scal[k] = v; }
  let src = ''; try { src = Function.prototype.toString.call(sr.constructor); } catch (e) { src = ''; }
  const snips = []; let i = src.indexOf(opt); while (i >= 0 && snips.length < 12) { snips.push(src.slice(Math.max(0, i - 120), i + 160)); i = src.indexOf(opt, i + 1); }
  const ids = [...new Set((src.match(/\b\w*(?:accum|Accum)\w*\b|\b\w*[eE]xt\w*Splat\w*\b/g) || []))].slice(0, 80);
  const v = sr[opt];
  return {found: true, ctor: sr.constructor ? sr.constructor.name : null, option: opt, has_option: opt in sr, own_property: own.includes(opt),
          value: (v === undefined) ? '__undefined__' : (v === null || ['boolean', 'number', 'string'].includes(typeof v)) ? v : String(v),
          enable2DGS: sr.enable2DGS ?? null, maxStdDev: sr.maxStdDev ?? null, ext_keys: own.filter(k => /ext|accum/i.test(k)),
          scalars: scal, ctor_src_len: src.length, ctor_src_snippets: snips, ctor_identifiers: ids}; }"""

SP_ARMS = {"S0": dict(page=PAGE, query=None, want=None, change="none (defaults) = c35 S0"),
           "S4": dict(page=PAGE, query="opt", want=True, change="S0 + opt={OPTION: true} (walk2.html opt JSON -> SparkRenderer options)"),
           "S4p": dict(page=COPY, query="c36acc=1", want=True, change="walk2_c36.html copy + c36acc=1 (spark.OPTION = true after construction)"),
           "S0c": dict(page=COPY, query=None, want=None, change="walk2_c36.html copy, no parameter (control: == S0)")}

now, log, wjson_atomic, wtext_atomic, psnr_np, complete, photo_ids = M.now, M.log, M.wjson_atomic, M.wtext_atomic, M.psnr_np, M.complete, M.photo_ids


def void(msg, extra=None):
    """write the void result first, then exit 1."""
    print(f"{now()} FATAL: {msg}", file=sys.stderr, flush=True)
    if C36.is_dir():
        d = dict(made=now(), script=str(Path(__file__).resolve()), gate=str(C36 / "GATE.md"), void=True, void_reason=msg,
                 decision=dict(viewer_candidate=None, mechanism_confirmed=None, branch_closed=None))
        if extra:
            d.update(extra)
        wjson_atomic(C36 / "colour.json", d)
        wtext_atomic(C36 / "summary.txt", f"c36 Spark colour path  made {d['made']}  VOID / FAILED: {msg}\n")
    sys.exit(1)


def make_copy(option):
    """site/walk2_c36.html = walk2.html + one line honouring ?c36acc= (route c only). Returns facts."""
    import hashlib
    src = (SITE_WSL / PAGE).read_text(encoding="utf-8")
    if src.count(SPARK_ANCHOR) != 1 or src.count("new SparkRenderer(") != 1:
        raise ValueError("walk2.html: SparkRenderer construction / scene.add(spark) not found exactly once")
    line = f"\nif (P.has('c36acc')) spark.{option} = P.get('c36acc') === '1';   // c36 copy: the only change vs walk2.html (no parameter -> no-op)"
    out = src.replace(SPARK_ANCHOR, line + SPARK_ANCHOR)
    p = SITE_WSL / COPY
    if not p.is_file() or p.read_text(encoding="utf-8") != out:
        wtext_atomic(p, out)
    return dict(copy=str(p), copy_sha256=hashlib.sha256(out.encode("utf-8")).hexdigest(), page_sha256=hashlib.sha256(src.encode("utf-8")).hexdigest(),
                added_line=line.strip(), diff_lines=1)


def arm_url(arm, rel, option):
    a = SP_ARMS[arm]
    q = None
    if a["query"] == "opt":
        q = "opt=" + urllib.parse.quote(json.dumps({option: True}, separators=(",", ":")), safe="")
    elif a["query"]:
        q = a["query"]
    import r_gv as GV
    return f"{a['page']}?{GV.URLQ}&file={rel}" + (f"&{q}" if q else "")


def read_probe(arm):
    p = CAP / arm / "probe.json"
    return json.loads(p.read_text(encoding="utf-8")) if p.is_file() else None


# ---------------------------------------------------------------- capture (WSL side)
def capture_one(arm, timeout, option, soft=False):
    """capture one Spark arm into c36/cap/ARM. soft=True: failures return an error string instead of voiding (S4 routes)."""
    import r_gv as GV

    def bad(msg):
        if soft:
            log(f"capture {arm}: {msg}"); return msg
        void(msg)

    for p in (C36 / "GATE.md", POSES, STORED / "capture.json", SITE_WSL / SP_ARMS[arm]["page"], ROOT / "gsmap/gsm_walk2_shots.py"):
        if not p.is_file():
            void(f"missing input {p}")
    P, ids = photo_ids()
    if len(ids) != 24:
        void(f"{len(ids)} photo poses, expected 24")
    out = CAP / arm
    if complete(out, ids) and (out / "probe.json").is_file():
        log(f"skip {arm}: capture set complete in {out}"); return None
    st = json.loads((STORED / "capture.json").read_text())
    f = Path(st["spz"]); rel = "walk2/" + f.name
    if not f.is_file():
        void(f"viewer file missing {f}")
    sha = GV.sha(f)
    if sha != st["spz_sha256"]:
        void(f"{f} sha256 changed since the c22 capture")
    if GV.sha(POSES) != st["poses_sha256"]:
        void("poses.json changed since the c22 capture")
    pi = M.page_info()
    src = (SITE_WSL / PAGE).read_text(encoding="utf-8")
    if not (pi["spark_uses_cfg"] and pi["cvlock_hook"] and pi["gs_query_parsed"]) or OPT_LINE not in src:
        void(f"walk2.html no longer has the expected knobs (opt JSON / cvLock): {pi}")
    out.mkdir(parents=True, exist_ok=True)
    url = arm_url(arm, rel, option)
    if arm == "S0" and url != st["url"]:
        void(f"S0 url {url} != stored c22 url {st['url']}")
    pz = {p["id"]: p for p in P["poses"]}
    job = dict(name=f"c36_{arm}", url=url, rel=rel, out=GV.winpath(out), W=P["W"], H=P["H"], K=P["K"],
               poses=[dict(id=i, T=pz[i]["T"]) for i in ids], settle_thr=GV.SETTLE_THR, settle_max=GV.SETTLE_MAX, option=option)
    wjson_atomic(out / "job.json", job)
    t0 = time.time(); log(f"capture {arm}: {url} timeout {timeout} s")
    cmd = [GV.WINPY, "-X", "utf8", GV.winpath(Path(__file__).resolve()), "_wincap", GV.winpath(out / "job.json")]
    try:
        rc = subprocess.run(cmd, timeout=timeout).returncode
    except subprocess.TimeoutExpired:
        pidf = out / "winpid.txt"
        if pidf.is_file():
            subprocess.run(["/mnt/c/Windows/System32/taskkill.exe", "/PID", pidf.read_text().strip(), "/T", "/F"], capture_output=True)
        return bad(f"capture {arm} timed out after {timeout} s")
    if rc != 0:
        return bad(f"capture {arm}: windows side failed rc {rc}")
    win = json.loads((out / "win.json").read_text(encoding="utf-8"))
    probe = read_probe(arm)
    import cv2
    for i in ids:
        im = cv2.imread(str(out / f"{i}.png"))
        if im is None or im.shape[:2] != (P["H"], P["W"]):
            return bad(f"capture {arm} {i}: bad image")
    si = win.get("splat_info") or {}
    eff = dict(gs2d=si.get("gs2d"), ext=si.get("ext"), maxStdDev=(si.get("cfg") or {}).get("maxStdDev"), pr=si.get("pr"),
               device_pixel_ratio=win.get("device_pixel_ratio"), canvas=sorted({tuple(r["canvas"]) for r in win["rows"]}),
               probe_found=(probe or {}).get("found"), option=option, option_value=(probe or {}).get("value"),
               probe_enable2DGS=(probe or {}).get("enable2DGS"), probe_maxStdDev=(probe or {}).get("maxStdDev"))
    try:
        std_ok = float(eff["maxStdDev"]) == float(pi["std_default"])
    except (TypeError, ValueError):
        std_ok = False
    if si.get("gs2d") is not True or not std_ok or eff["canvas"] != [(P["W"], P["H"])] or eff["device_pixel_ratio"] != 1:
        return bad(f"capture {arm}: effective settings differ from the defaults: {eff}")
    import hashlib
    pg_sha = hashlib.sha256((SITE_WSL / SP_ARMS[arm]["page"]).read_bytes()).hexdigest()
    cap = dict(made=now(), arm=arm, change=SP_ARMS[arm]["change"].replace("OPTION", option), name=job["name"], set="photo", pose_ids=ids,
               spz=str(f), spz_sha256=sha, gaussians=st.get("gaussians"), url=url, page_file=SP_ARMS[arm]["page"], page_file_sha256=pg_sha,
               page=pi, option=option, want=SP_ARMS[arm]["want"], poses_file=str(POSES), poses_sha256=st["poses_sha256"],
               runtime_s=round(time.time() - t0, 1), effective=eff, probe=probe,
               settings="r_gv capture rules (viewport 960x540, device scale factor 1, renderer pixel ratio 1, off-axis K projection, settle rule); "
                        "Windows python + Playwright + Edge headless; INIT = gsm_walk2_shots.INIT + scene-stash wrapper (rendering unchanged)", win=win)
    wjson_atomic(out / "capture.json", cap)
    log(f"captured {arm}: {len(ids)} poses {cap['runtime_s']} s; probe {option}={eff['option_value']} (found {eff['probe_found']}); "
        f"unsettled {[r['id'] for r in win['rows'] if not r['settled']]}; js errors {win.get('errors_js')} {win.get('page_errors', [])[:3]}")
    return None


def readback_ok(arm):
    pr = read_probe(arm)
    return bool(pr and pr.get("found") and pr.get("value") is True), pr


def capture_s4(timeout, option):
    """route a / b / c (module doc) -> c36/cap/S4_status.json"""
    _, ids = photo_ids()
    s0p = read_probe("S0")
    if not (complete(CAP / "S0", ids) and s0p):
        void("capture S4 needs the S0 capture with its probe first (capture S0)")
    st = dict(made=None, option=option, spark_build="@sparkjsdev/spark@2.4.0 dist/spark.module.js (cdn.jsdelivr.net, walk2.html importmap)",
              searched=dict(local_disk="no Spark source on disk: /mnt/c/Users/a3162 (depth 7), WSL home, site/, Edge / Chrome / chrome_npu caches "
                                       "searched for spark.module* / sparkjsdev: none (worker, 2026-12-01); so the option is probed at run time",
                            s0_probe=dict(found=s0p.get("found"), why=s0p.get("why"), has_option=s0p.get("has_option"), value=s0p.get("value"),
                                          ext_keys=s0p.get("ext_keys"), ctor_identifiers=s0p.get("ctor_identifiers"),
                                          ctor_src_snippets=s0p.get("ctor_src_snippets"))),
              default_value=s0p.get("value") if s0p.get("has_option") else None)

    def done(available, route, arm=None, reason=None, **kw):
        st.update(made=now(), available=available, route=route, s4_arm=arm, reason=reason, **kw)
        wjson_atomic(CAP / "S4_status.json", st)
        log(f"S4: available={available} route={route} arm={arm} reason={reason}")

    if not s0p.get("found"):
        return done(False, "a", reason=f"probe could not read the SparkRenderer: {s0p.get('why')}")
    if not s0p.get("has_option"):
        return done(False, "a", reason=f"the SparkRenderer of this build has no '{option}' property (S0 probe); other accum / ext identifiers in "
                                       f"its class source: {s0p.get('ctor_identifiers')}")
    err = capture_one("S4", timeout, option, soft=True)
    ok, pr = readback_ok("S4")
    if err is None and ok:
        return done(True, "b", "S4", how=f"walk2.html&opt={{\"{option}\":true}} (page Object.assign()s opt into the SparkRenderer options)")
    why_b = err or f"opt route read back {option}={(pr or {}).get('value')} (not true)"
    log(f"route b failed ({why_b}); route c: copy page")
    try:
        cp = make_copy(option)
    except ValueError as e:
        return done(False, "c", reason=f"{why_b}; copy page could not be made: {e}")
    err = capture_one("S4p", timeout, option, soft=True)
    ok, pr = readback_ok("S4p")
    if err is not None or not ok:
        return done(False, "c", reason=f"{why_b}; copy page route: {err or 'read back ' + str((pr or {}).get('value'))}", copy=cp)
    err0 = capture_one("S0c", timeout, option, soft=True)
    if err0 is not None:
        return done(False, "c", reason=f"{why_b}; control S0c capture failed: {err0}", copy=cp)
    return done(True, "c", "S4p", how=f"{COPY}?...&c36acc=1 (spark.{option} = true after construction); control S0c = copy without parameter",
                copy=cp, route_b_failure=why_b)


# ---------------------------------------------------------------- capture (Windows side)
_PROBE = {}


def wincap(jobp):
    job = json.load(open(jobp, encoding="utf-8")); out = Path(job["out"])
    (out / "winpid.txt").write_text(str(os.getpid()))
    sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "gsmap"))
    import gsm_walk2_shots as SH
    import r_gv as GV
    import hashlib
    init0 = SH.INIT
    if init0.count(M.INIT_NF_DEFAULT) != 1:
        raise SystemExit("gsm_walk2_shots.INIT near / far literal changed")
    SH.INIT = init0 + STASH_JS                      # r_gv.wincap uses SH.INIT of the same (cached) module
    watch0 = SH.watch

    def watch(pg, log_):                            # probe the SparkRenderer right before r_gv.wincap reads the errors and closes
        watch0(pg, log_)
        ev = pg.evaluate

        def ev2(expr, *a, **k):
            if expr == "window.__walk.errors" and "r" not in _PROBE:
                try:
                    _PROBE["r"] = ev(PROBE_JS, job["option"])
                except Exception as e:  # noqa: BLE001
                    _PROBE["r"] = dict(found=False, why=f"probe error {e}"[:300])
            return ev(expr, *a, **k)
        pg.evaluate = ev2
    SH.watch = watch
    (out / "init.json").write_text(json.dumps(dict(init_sha256=hashlib.sha256(SH.INIT.encode()).hexdigest(),
                                                   default_init_sha256=hashlib.sha256(init0.encode()).hexdigest(), stash=STASH_JS), indent=1), encoding="utf-8")
    GV.wincap(jobp)
    pr = _PROBE.get("r") or dict(found=False, why="probe not run (r_gv.wincap did not read window.__walk.errors)")
    pr["made"] = time.strftime("%Y-%m-%d %H:%M:%S")
    (out / "probe.json").write_text(json.dumps(pr, indent=1, ensure_ascii=False), encoding="utf-8")


# ---------------------------------------------------------------- control K (WSL, CPU)
def img_psnr_set(da, db, ids):
    import cv2, numpy as np
    ld = lambda f: cv2.imread(str(f)).astype(np.float64) / 255  # noqa: E731
    per = {i: round(psnr_np(ld(da / f"{i}.png"), ld(db / f"{i}.png")), 4) for i in ids}
    return per, min(per.values()), round(float(np.mean(list(per.values()))), 4)


def kcheck():
    _, ids = photo_ids()
    s0 = CAP / "S0"
    if not complete(s0, ids):
        void(f"S0 capture incomplete in {s0}")
    for i in ids:
        if not (STORED / f"{i}.png").is_file():
            void(f"stored capture missing {STORED / (i + '.png')}")
    per, mn, mean = img_psnr_set(s0, STORED, ids)
    k = dict(made=now(), a=str(s0), b=str(STORED), n=len(ids), per_pose=per, min=mn, mean=mean, threshold_min_db=K_MIN_DB,
             rule="full-frame PSNR of the 8-bit captures (100 = identical), min over the 24 poses", **{"pass": mn >= K_MIN_DB})
    wjson_atomic(C36 / "k.json", k)
    log(f"K: S0 re-capture vs stored c22 capture min {k['min']} dB mean {k['mean']} dB -> {'PASS' if k['pass'] else 'FAIL'}")
    if not k["pass"]:
        void(f"control K failed: S0 vs stored C min {k['min']} dB < {K_MIN_DB}", dict(control_K=k))
    return k


# ---------------------------------------------------------------- precomputed per-splat colours
def splat_colours(means, sh, viewmat, deg, sh_fn, clamp8):
    """per-splat colour for one camera, the rasterizer's convention: dirs = means - inverse(viewmat)[:3, 3] (gsplat normalises inside
    spherical_harmonics), c = SH + 0.5; clamp8=False -> clamp_min(0) (= rasterization_2dgs with sh_degree); True -> clamp [0, 1], 8 bit."""
    import torch
    campos = torch.inverse(viewmat)[..., :3, 3]          # [1, 3] like gsplat (camtoworlds = torch.inverse(viewmats))
    c = sh_fn(deg, means - campos, sh) + 0.5
    if clamp8:
        return torch.round(c.clamp(0, 1) * 255) / 255
    return torch.clamp_min(c, 0.0)


def selftest():
    """CPU: (i) camera centre from torch.inverse(viewmat) == -R^T t; (ii) gsplat's pure-torch SH reference is invariant to the direction
    length (so 'normalised' vs raw mean - centre is the same convention); (iii) degree-0 colour == 0.28209479 * sh0 + 0.5 for constant
    higher bands 0; (iv) clamp8 output is on the 1/255 grid within [0, 1]. The CUDA spherical_harmonics / rasterizer equality itself is
    checked on the GPU at run time (control Bk >= 55 dB)."""
    import torch
    from gsplat.cuda._torch_impl import _spherical_harmonics as ref
    g = torch.Generator().manual_seed(0)
    N = 7
    means = torch.randn(N, 3, generator=g) * 2
    sh = torch.randn(N, 16, 3, generator=g) * 0.3
    q = torch.linalg.qr(torch.randn(3, 3, generator=g))[0]
    if torch.det(q) < 0:
        q[:, 0] = -q[:, 0]
    t = torch.randn(3, generator=g)
    vm = torch.eye(4); vm[:3, :3] = q; vm[:3, 3] = t; vm = vm[None]
    c_ref = -(q.T @ t)
    c_inv = torch.inverse(vm)[0, :3, 3]
    e1 = float((c_ref - c_inv).abs().max())
    d = means - c_inv
    e2 = float((ref(3, d, sh) - ref(3, d * 3.7, sh)).abs().max())
    sh0 = sh.clone(); sh0[:, 1:] = 0
    col0 = splat_colours(means, sh0, vm, 3, ref, False)
    e3 = float((col0 - torch.clamp_min(0.28209479177387814 * sh0[:, 0] + 0.5, 0)).abs().max())
    c8 = splat_colours(means, sh, vm, 3, ref, True)
    e4 = float((c8 * 255 - torch.round(c8 * 255)).abs().max()); rng = (float(c8.min()), float(c8.max()))
    cu = splat_colours(means, sh, vm, 3, ref, False)
    out = dict(camera_centre_err=e1, sh_dir_length_invariance_err=e2, deg0_err=e3, clamp8_grid_err=e4, clamp8_range=rng,
               unclamped_range=(float(cu.min()), float(cu.max())), sample_colours=cu[:3].tolist())
    ok = e1 < 1e-5 and e2 < 1e-5 and e3 < 1e-6 and e4 < 1e-4 and rng[0] >= 0 and rng[1] <= 1
    print(json.dumps(dict(selftest_pass=ok, **out), indent=1))
    return ok


# ---------------------------------------------------------------- score (WSL, GPU)
def score():
    t_start = time.time()
    import numpy as np
    sys.path.insert(0, str(ROOT / "appear")); sys.path.insert(0, str(ROOT / "gsmap"))
    import r_c31_gap as G
    for p in (C36 / "GATE.md", POSES, STORED / "capture.json", C31, CAP / "S4_status.json"):
        if not p.is_file():
            void(f"missing input {p}")
    P, ids = photo_ids(); pz = {p["id"]: p for p in P["poses"]}
    s4st = json.loads((CAP / "S4_status.json").read_text())
    arms = ["S0"]
    s4arm = s4st.get("s4_arm") if s4st.get("available") else None
    if s4arm:
        arms.append(s4arm)
        if s4st.get("route") == "c":
            arms.append("S0c")
    for a in arms:
        if not complete(CAP / a, ids):
            void(f"capture set {a} incomplete in {CAP / a}")
    k = kcheck()
    caps_meta = {a: json.loads((CAP / a / "capture.json").read_text()) for a in arms}
    if s4arm:
        ok, pr = readback_ok(s4arm)
        if not ok:
            void(f"S4 status says available but {s4arm} probe reads {(pr or {}).get('value')}")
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
    for a, cm in caps_meta.items():
        if cm["spz_sha256"] != spz_sha or cm["pose_ids"] != ids:
            void(f"capture {a} is of another file / pose list")
    if ids != c31["inputs"]["pose_ids"]:
        void("pose list differs from c31")
    for i in ids:
        if not Path(pz[i]["photo"]).is_file():
            void(f"photo missing for {i}")
    res = dict(made=None, script=str(Path(__file__).resolve()), gate=str(C36 / "GATE.md"), rules=__doc__, void=None, void_reason=None,
               constants=dict(REC_DB=REC_DB, REC_LPIPS=REC_LPIPS, MECH_DB=MECH_DB, K_MIN_DB=K_MIN_DB, BK_MIN_DB=BK_MIN_DB, B_TOL_DB=B_TOL_DB,
                              TOP_FRAC=TOP_FRAC, LUMA=LUMA, OPTION=s4st.get("option")),
               s4_status=s4st,
               spark_arms={a: dict(change=caps_meta[a]["change"], url=caps_meta[a]["url"], page_file=caps_meta[a]["page_file"],
                                   page_file_sha256=caps_meta[a]["page_file_sha256"], capture_made=caps_meta[a]["made"],
                                   effective=caps_meta[a]["effective"]) for a in arms},
               gsplat_arms=dict(B="2DGS r_v2.Map (rasterization_2dgs, SH 3 in the rasterizer) near 0.02 far 20 = c31 / c35 B",
                                Bk="control: precomputed per-splat SH colour + 0.5, clamp_min 0, plain colours (must == B >= 55 dB)",
                                Bc="precomputed per-splat SH colour + 0.5, clamp [0, 1], rounded to 8 bit, plain colours"),
               control_K=k,
               inputs=dict(gaussians=str(gs), spz=str(spz), spz_sha256=spz_sha, stored_capture=str(STORED), stored_capture_made=st["made"],
                           poses=str(POSES), poses_sha256=st["poses_sha256"], pose_ids=ids, c31_gap=str(C31), c31_made=c31["made"]))

    def fail(msg):
        res["made"] = now(); res["runtime_s"] = round(time.time() - t_start, 1)
        void(msg, {k_: v for k_, v in res.items() if k_ not in ("void", "void_reason", "made", "script", "gate")})

    if "S0c" in arms:                               # route c control: copy page without parameter == S0
        per, mn, mean = img_psnr_set(CAP / "S0c", CAP / "S0", ids)
        res["control_S0c"] = dict(min=mn, mean=mean, per_pose=per, threshold_min_db=K_MIN_DB, **{"pass": mn >= K_MIN_DB})
        if mn < K_MIN_DB:
            fail(f"control S0c (copy page, no parameter) differs from S0: min {mn} dB < {K_MIN_DB}")

    os.environ["R_NO_ISP"] = "1"
    import torch
    if not torch.cuda.is_available():
        fail("CUDA not available")
    from gsplat import rasterization_2dgs, spherical_harmonics
    ck = torch.load(gs, map_location="cpu", weights_only=False)
    pr_ = {k_: v.double().numpy() for k_, v in ck["params"].items()}
    op = pr_["opacities"].reshape(-1)
    orig = dict(means=pr_["means"], log_s=pr_["scales"].copy(), alpha=1 / (1 + np.exp(-op)), sh0=pr_["sh0"][:, 0, :], shN=pr_["shN"],
                quat=pr_["quats"] / np.linalg.norm(pr_["quats"], axis=1, keepdims=True))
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
    del ck, pr_, f32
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

    def psnr(x, y, mk=None):                                     # = r_c35 / r_gv.score psnr
        se = ((x - y) ** 2).mean(-1); mse = float(se.mean() if mk is None else (se * mk[..., 0]).sum() / mk.sum())
        return 100.0 if mse <= 0 else min(100.0, -10 * float(np.log10(mse)))

    def vs_photo(x, g):
        xm = x * mt + g * (1 - mt)
        with torch.no_grad():
            l = float(lp(xm.permute(2, 0, 1)[None] * 2 - 1, g.permute(2, 0, 1)[None] * 2 - 1))
        return dict(lpips=l, psnr=psnr(x, g, mt))

    q8 = lambda x: (x.clamp(0, 1) * 255 + 0.5).to(torch.uint8).float() / 255  # noqa: E731
    lum = lambda x: (x * torch.tensor(LUMA, device=x.device)).sum(-1)  # noqa: E731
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
    if (mp.W, mp.H) != (W, H) or mp.n != N or not mp.surfel or mp.deg != 3:
        fail("map size / count / surfel / degree mismatch")
    T_ = lambda a: torch.from_numpy(a).float().to(dev).contiguous()  # noqa: E731
    mp.m, mp.q, mp.s, mp.o, mp.sh = T_(pB["means"]), T_(pB["quats"]), T_(pB["scales"]), T_(pB["opacities"]), T_(pB["sh"])
    Kt = torch.from_numpy(K).float().to(dev)[None]
    gsr = {"B": {i: mp.render(vmats[i], K, ed=False)[0].clamp(0, 1) for i in ids}}

    def render_pre(clamp8):
        ims = {}
        with torch.no_grad():
            for i in ids:
                vmt = torch.from_numpy(vmats[i]).float().to(dev)[None]
                col = splat_colours(mp.m, mp.sh, vmt, mp.deg, spherical_harmonics, clamp8)      # [N, 3]
                r = rasterization_2dgs(mp.m, mp.q, mp.s, mp.o, col[None], vmt, Kt, W, H, sh_degree=None, render_mode="RGB",
                                       near_plane=NEAR, far_plane=FAR)          # plain colours need the camera dim [C, N, D] (r_v2.Map rule)
                ims[i] = r[0][0][..., :3].clamp(0, 1)
                del col, r
        return ims

    gsr["Bk"] = render_pre(False)
    bk = img2img(gsr["Bk"], gsr["B"])
    res["control_Bk"] = dict(min_db=bk["min"], mean_db=bk["mean"], per_pose=bk["per_pose"], **{"pass": bool(bk["min"] >= BK_MIN_DB)},
                             rule=f"precomputed unclamped per-splat colours vs SH in the rasterizer, float renders, min >= {BK_MIN_DB} dB")
    log(f"control Bk (precomputed colours, no clamp) vs B: min {bk['min']:.2f} dB mean {bk['mean']:.2f} dB")
    if bk["min"] < BK_MIN_DB:
        fail(f"control Bk: precomputed-colour path differs from the SH path (min {bk['min']:.2f} dB < {BK_MIN_DB})")
    gsr["Bc"] = render_pre(True)
    GS = ("B", "Bc", "Bk")
    gs8 = {a: {i: q8(gsr[a][i]) for i in ids} for a in GS}
    for a in GS:                                                 # before / after data: 8-bit gsplat renders
        d = C36 / "gsplat" / a; d.mkdir(parents=True, exist_ok=True)
        for i in ids:
            cv2.imwrite(str(d / f"{i}.png"), cv2.cvtColor((gs8[a][i] * 255).round().to(torch.uint8).cpu().numpy(), cv2.COLOR_RGB2BGR))

    # ---- scores vs photo
    sp = {a: {i: ld(CAP / a / f"{i}.png") for i in ids} for a in arms}
    scores = {}
    for a in arms:
        s, per = mean_scores(sp[a]); scores[a] = dict(mean=s, per_pose=per, kind="spark 8-bit capture")
    for a in GS:
        s, per = mean_scores(gsr[a]); scores[a] = dict(mean=s, per_pose=per, kind="gsplat float render")
    res["vs_photo"] = scores
    for a in arms + list(GS):
        log(f"vs photo {a:4s}: PSNR {scores[a]['mean']['psnr']:.4f} LPIPS {scores[a]['mean']['lpips']:.5f}")
    bdiff = scores["B"]["mean"]["psnr"] - c31["B"]["mean"]["psnr"]
    res["control_B_c31"] = dict(B_psnr=scores["B"]["mean"]["psnr"], c31_B_psnr=c31["B"]["mean"]["psnr"], diff_db=bdiff, **{"pass": bool(abs(bdiff) <= B_TOL_DB)})
    if abs(bdiff) > B_TOL_DB:
        fail(f"B does not reproduce c31 B ({bdiff:+.4f} dB)")

    # ---- image-to-image matrix (8-bit both)
    mat = {a: {g: img2img(sp[a], gs8[g]) for g in ("B", "Bc")} for a in arms}
    res["matrix"] = mat

    # ---- darkening on the top 1 % |S0 - B| pixels
    sel_arms = [a for a in arms if a != "S0c"] + ["Bc"]
    im8 = {a: (sp[a] if a in sp else gs8[a]) for a in sel_arms}
    dk = {a: {} for a in sel_arms}; pool = {a: [] for a in sel_arms}
    for i in ids:
        dif = (sp["S0"][i] - gs8["B"][i]).abs().mean(-1).flatten()
        kk = max(1, int(np.ceil(TOP_FRAC * dif.numel()))); top = torch.topk(dif, kk).indices
        yb = lum(gs8["B"][i]).flatten()[top]
        for a in sel_arms:
            dy = (lum(im8[a][i]).flatten()[top] - yb) * 255
            dk[a][i] = round(float(dy.mean()), 4); pool[a].append(dy)
    dark = {a: dict(mean_over_poses=float(np.mean(list(dk[a].values()))), pooled=float(torch.cat(pool[a]).mean()), per_pose=dk[a]) for a in sel_arms}
    for a in sel_arms:
        dark[a]["ratio_to_S0"] = dark[a]["mean_over_poses"] / dark["S0"]["mean_over_poses"] if dark["S0"]["mean_over_poses"] != 0 else None
    res["darkening_top1pct"] = dict(arms=dark, rule="per pose: top 1 % pixels by |S0 - B| (8-bit, mean abs over RGB); mean of luminance (arm - B) "
                                                    "there, Y = 0.2126 R + 0.7152 G + 0.0722 B on 8-bit values, x 255; ratio_to_S0: 1 = same darkening "
                                                    "as the viewer, 0 = none")
    del pool

    # ---- h16 / h19 full-image mean luminance (sheen crops are not defined in code)
    sheen = {}
    for i in SHEEN_POSES:
        if i in ids:
            row = {a: round(float(lum(sp[a][i]).mean()), 5) for a in arms}
            row.update({a: round(float(lum(gs8[a][i]).mean()), 5) for a in GS})
            row["photo"] = round(float(lum(photos[i]).mean()), 5)
            sheen[i] = row
    res["sheen_poses_full_image_luma"] = dict(per_pose=sheen, note="table-sheen crops of the c35 check are not defined in code: full-image mean "
                                                                   "luminance (0..1) per arm and the photo (photo incl. its invalid border)")

    # ---- decision (GATE.md DECISION RULE)
    s0 = scores["S0"]["mean"]
    rec = None; d1_ = False
    if s4arm:
        m = scores[s4arm]["mean"]
        rec = dict(arm=s4arm, d_psnr=m["psnr"] - s0["psnr"], d_lpips=m["lpips"] - s0["lpips"])
        d1_ = bool(m["psnr"] >= s0["psnr"] + REC_DB and m["lpips"] <= s0["lpips"] - REC_LPIPS)
    bc_s0 = mat["S0"]["Bc"]["mean"]
    d2_ = bool(not d1_ and bc_s0 >= MECH_DB)
    d3_ = bool(not d1_ and not d2_)
    res["decision"] = dict(viewer_candidate=d1_, mechanism_confirmed=d2_, branch_closed=d3_, s4_available=bool(s4arm), s4_recovery=rec,
                           bc_vs_s0_mean_db=bc_s0, b_vs_s0_mean_db=mat["S0"]["B"]["mean"],
                           rule=f"(1) S4 available and S4 PSNR >= S0 + {REC_DB} dB and LPIPS <= S0 - {REC_LPIPS} -> viewer candidate V4; "
                                f"(2) else Bc vs S0 image to image >= {MECH_DB} dB (24-pose mean) -> mechanism confirmed (backlog, no refit tonight); "
                                "(3) else viewer-loss branch closed for now. S0 = re-captured S0.")
    res["void"] = False; res["made"] = now(); res["runtime_s"] = round(time.time() - t_start, 1)
    res["peak_gpu_mem_gb"] = round(torch.cuda.max_memory_allocated() / 2 ** 30, 2)
    res["env"] = dict(torch=torch.__version__, gsplat=__import__("gsplat").__version__, gpu=torch.cuda.get_device_name(0), R_NO_ISP="1")
    wjson_atomic(C36 / "colour.json", res)

    L = [f"c36 Spark colour path (base_s0, 24 GV photo poses)  made {res['made']}  scoring runtime {res['runtime_s']} s  ({Path(__file__).name})",
         f"inputs: {spz.name} (sha {spz_sha[:12]})",
         f"S4: option {s4st.get('option')} default {s4st.get('default_value')} available={s4st.get('available')} route {s4st.get('route')} "
         f"arm {s4arm} {s4st.get('how') or s4st.get('reason') or ''}"[:400],
         f"control K: S0 re-capture vs stored c22 capture min {k['min']} dB mean {k['mean']} dB (>= {K_MIN_DB}) PASS; B vs c31 B {bdiff:+.4f} dB; "
         f"Bk (precomputed, no clamp) vs B min {bk['min']:.2f} dB (>= {BK_MIN_DB})"
         + (f"; S0c vs S0 min {res['control_S0c']['min']} dB" if "control_S0c" in res else ""),
         "arm   change                                                     PSNR      LPIPS    dPSNR vs S0  dLPIPS vs S0"]
    for a in arms + list(GS):
        m = scores[a]["mean"]; ch = caps_meta[a]["change"] if a in caps_meta else res["gsplat_arms"][a]
        L.append(f"  {a:4s}{ch[:58]:58s} {m['psnr']:.4f}  {m['lpips']:.5f}  {m['psnr'] - s0['psnr']:+.4f}      {m['lpips'] - s0['lpips']:+.5f}")
    L.append("image to image PSNR (8-bit, mean / min over 24 poses)              B             Bc")
    for a in arms:
        L.append(f"  {a:4s}" + " " * 58 + "   ".join(f"{mat[a][g]['mean']:6.2f}/{mat[a][g]['min']:6.2f}" for g in ("B", "Bc")))
    L.append("luminance (arm - B) on the top 1 % |S0 - B| pixels, /255 (24-pose mean; pooled; ratio to S0): "
             + "; ".join(f"{a} {dark[a]['mean_over_poses']:+.2f} ({dark[a]['pooled']:+.2f}; "
                         f"{'n/a' if dark[a]['ratio_to_S0'] is None else format(dark[a]['ratio_to_S0'], '.2f')})" for a in sel_arms))
    for i, row in sheen.items():
        L.append(f"full-image mean luminance {i}: " + ", ".join(f"{a} {v:.4f}" for a, v in row.items()))
    d = res["decision"]
    L.append(f"DECISION: viewer_candidate={d['viewer_candidate']} mechanism_confirmed={d['mechanism_confirmed']} branch_closed={d['branch_closed']}  "
             f"(S4 available {d['s4_available']}; Bc vs S0 {bc_s0:.2f} dB, B vs S0 {mat['S0']['B']['mean']:.2f} dB)")
    if rec:
        L.append(f"  S4 recovery vs S0: {rec['d_psnr']:+.4f} dB {rec['d_lpips']:+.5f} lpips (needs >= +{REC_DB} dB and <= -{REC_LPIPS})")
    wtext_atomic(C36 / "summary.txt", "\n".join(L) + "\n")
    print("\n".join(L), flush=True)


if __name__ == "__main__":
    a = sys.argv[1:]
    kv = dict(x.split("=", 1) for x in a[1:] if "=" in x)
    if not a:
        sys.exit(__doc__)
    if a[0] == "_wincap":
        wincap(a[1])
    elif a[0] == "capture" and len(a) >= 2 and a[1] in ("S0", "S4"):
        CAP.mkdir(parents=True, exist_ok=True)
        to = float(kv.get("timeout", CAP_TIMEOUT_S)); opt = kv.get("option", OPTION)
        if a[1] == "S0":
            capture_one("S0", to, opt)
            if not (read_probe("S0") or {}).get("found"):
                log(f"WARNING: S0 probe did not find the SparkRenderer: {(read_probe('S0') or {}).get('why')}")
        else:
            capture_s4(to, opt)
    elif a[0] == "kcheck":
        kcheck()
    elif a[0] == "score":
        score()
    elif a[0] == "selftest":
        sys.exit(0 if selftest() else 1)
    else:
        sys.exit(__doc__)
