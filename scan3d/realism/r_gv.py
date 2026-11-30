#!/usr/bin/env python3
"""realism 11-30 c22: GV = the real-viewer ruler (runs/realism_20261129/c22/GATE.md). Spark (walk2.html) captures of one exported .spz at
the FIXED pose list c22/poses.json (r_gv_poses.py: 24 G1 held-out photo poses h00..h23 + 12 view_compare poses v01..v12).

  python r_gv.py capture NAME SPZ OUTDIR [--set=all|photo|views] [--page=walk2_dev.html] [--query=k=v&k2=v2]
        (v12, optional) --page = another viewer page directly under site/ (default walk2.html), --query = extra URL params appended
        after the fixed ones; both recorded in capture.json (keys page / query) only when given. Without them nothing changes.
        SPZ = a file directly under site/walk2/ (WSL path) or 'walk2/<file>.spz'. Runs in WSL; starts Windows python (Playwright,
        installed Edge, HEADLESS, never a window; same machinery as gsmap/gsm_walk2_shots.py: its INIT script with window.__setCV /
        __cvLock, launch() flags, watch()). Page = walk2.html?cmp=1&q=full&fade=0&file=walk2/<file> (= the 'spark' variant of
        view_compare: SH 3, float32 centres, 2DGS surfels, path fade off, black background, UI / dots hidden, Spark settings = walk2 defaults).
        Camera per pose: __cvLock sets renderer pixel ratio 1, canvas W x H = 960 x 540 (= r_heldout render size), camera-to-world T and an
        off-axis projection from K (fx, fy, cx, cy of dump_ba Kr = the K r_heldout renders with). Settle rule (gsm_walk2_shots, extended):
        wait 6 s (first pose) / 3.5 s, shot; then up to 5 more shots 1.5 s apart until mean |diff| <= 0.5 (8-bit), last shot kept.
        -> OUTDIR/<pose id>.png (8-bit RGB PNG), OUTDIR/capture.json (settings, page info, per-pose settle diffs, spz sha256, gaussians path
        from the export meta FILE.json). Skips if OUTDIR/capture.json exists. Needs the site at http://127.0.0.1:8821/. No CUDA use (headless
        Edge draws on whatever GPU Windows gives it; gsm_viewer_perf logged the AMD iGPU), CPU: one Edge, below-normal priority.
  python r_gv.py score NAME OUTDIR [--gs=path/gaussians.pt]
        GPU. R_NO_ISP=1 (viewer look, as r_morning_pick / r_pose_render). gsplat render of the same map (r_v2.Map = r_heldout render call: 2DGS
        when surfel, SH 3, near 0.02, far 20, black) at every captured pose, saved as OUTDIR/gsplat/<id>.png (8-bit).
          spark_vs_photo  / gsplat_vs_photo (photo poses): LPIPS alex on the full 960x540 image with the invalid border (appear/common.vmask,
                          eroded 3 px) replaced by the photo, and PSNR on valid pixels = r_heldout rules exactly (gsplat side uses the float
                          render like r_heldout; Spark side is the 8-bit capture).
          spark_vs_gsplat (all captured poses): PSNR full frame (all pixels), both 8-bit.
        -> OUTDIR/gv_NAME.json (per pose, means, min, made, inputs).
  python r_gv.py pairpsnr DIR_A DIR_B      per-pose full-frame PSNR of two capture sets on their common pose ids (100 = identical images),
                                           min -> DIR_A/../pair_A__B.json (controls K1, K2)
        [--bgmask=T]  (v12, optional) PSNR only over pixels where DIR_A's image has max channel > T (8-bit), i.e. DIR_A's black
                      background (cmp=1 pages) left out; adds the kept fraction per pose; -> pair_A__B_bgmaskT.json
  python r_gv.py rawsame SPZ_A SPZ_B       1 if the gunzipped bytes are identical (gzip headers carry a time stamp), else 0 -> stdout
  python r_gv.py summary                   all c22/**/gv_*.json + pair_*.json: table, SD_GV over base_s0..s4 (ddof 1) of the 24-pose means,
                                           diffs c05b-base_s0 and c05s1-base_s1 in units of SD_GV. Numbers only. Also c22/summary.json.
"""
import hashlib, json, os, re, subprocess, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
S = HERE.parent
C22 = S / "runs/realism_20261129/c22"
POSES = C22 / "poses.json"
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site")
WINPY = os.environ.get("GV_WINPY", "/mnt/c/Users/a3162/AppData/Local/Microsoft/WindowsApps/python.exe")   # Python 3.13 with playwright
URLQ = "cmp=1&q=full&fade=0"
SETTLE_THR, SETTLE_MAX = 0.5, 5
BASES = ["base_s0", "base_s1", "base_s2", "base_s3", "base_s4"]
PAIRS = [("c05b", "base_s0"), ("c05s1", "base_s1")]


def opt(k, d=None):
    for a in sys.argv:
        if a.startswith(f"--{k}="):
            return a.split("=", 1)[1]
    return d


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 22), b""):
            h.update(b)
    return h.hexdigest()


def wjson(p, d):
    p = Path(p); t = p.with_name(p.name + ".part"); t.write_text(json.dumps(d, indent=1)); os.replace(t, p)


def winpath(p):
    return subprocess.run(["wslpath", "-w", str(p)], capture_output=True, text=True, check=True).stdout.strip()


# ---------------------------------------------------------------- capture (WSL side)
def capture(name, spz, outdir, which, page=None, query=None):
    assert page is None or re.match(r"^[\w.-]+\.html$", page), page
    assert query is None or re.match(r"^[\w=&.%-]+$", query), query
    out = Path(outdir).resolve(); out.mkdir(parents=True, exist_ok=True)
    if (out / "capture.json").exists():
        print("skip, exists:", out / "capture.json", flush=True); return
    if spz.startswith("walk2/"):
        rel = spz; f = SITE / spz
    else:
        f = Path(spz).resolve(); assert f.parent == (SITE / "walk2").resolve(), f"{f} is not directly under site/walk2 (walk2.html ?file= rule)"
        rel = "walk2/" + f.name
    assert re.match(r"^walk2/[\w.-]+\.(spz|ply)$", rel), rel
    assert f.exists(), f
    P = json.load(open(POSES))
    sel = {"all": lambda k: True, "photo": lambda k: k == "photo", "views": lambda k: k.startswith("view")}[which]
    poses = [p for p in P["poses"] if sel(p["kind"])]
    meta_f = f.with_suffix(".json"); meta = json.load(open(meta_f)) if meta_f.exists() else None
    if page: assert (SITE / page).exists(), SITE / page
    job = dict(name=name, url=f"{page or 'walk2.html'}?{URLQ}&file={rel}" + (f"&{query}" if query else ""), rel=rel, out=winpath(out), W=P["W"], H=P["H"], K=P["K"],
               poses=[dict(id=p["id"], T=p["T"]) for p in poses], settle_thr=SETTLE_THR, settle_max=SETTLE_MAX)
    wjson(out / "job.json", job)
    t0 = time.time()
    rc = subprocess.run([WINPY, "-X", "utf8", winpath(Path(__file__).resolve()), "_wincap", winpath(out / "job.json")]).returncode
    assert rc == 0, f"windows capture failed rc {rc}"
    win = json.load(open(out / "win.json"))
    import cv2
    for p in poses:
        im = cv2.imread(str(out / f"{p['id']}.png")); assert im is not None and im.shape[:2] == (P["H"], P["W"]), p["id"]
    cap = dict(made=time.strftime("%F %T"), name=name, set=which, pose_ids=[p["id"] for p in poses], spz=str(f), spz_sha256=sha(f),
               spz_bytes=f.stat().st_size, spz_meta=meta, gaussians=(meta or {}).get("gaussians"), url=job["url"],
               poses_file=str(POSES), poses_sha256=sha(POSES), runtime_s=round(time.time() - t0, 1),
               settings=dict(viewport=[P["W"], P["H"]], device_scale_factor=1, renderer_pixel_ratio=1, K=P["K"],
                             projection="off-axis from K (gsm_walk2_shots __cvLock), near 0.03, far 80 (gsplat ruler: near 0.02, far 20)",
                             page=URLQ + " (walk2 defaults: Spark 2.4, enable2DGS, sortRadial false, maxStdDev 3, SH 3, ext float32 centres)",
                             browser="Windows python + Playwright + installed Edge (channel msedge), headless, args " + " ".join(win.get("args", [])),
                             settle=f"first wait 6 s, then 3.5 s; re-shot every 1.5 s until mean|diff| <= {SETTLE_THR} (max {SETTLE_MAX} re-shots), last kept"),
               win=win)
    if page: cap["page"] = page
    if query: cap["query"] = query
    wjson(out / "capture.json", cap)
    print("captured", name, len(poses), "poses", round(time.time() - t0, 1), "s; unsettled:",
          [r["id"] for r in win["rows"] if not r["settled"]], "errors:", win["errors_js"], win["page_errors"][:3], flush=True)


# ---------------------------------------------------------------- capture (Windows side, called by capture())
def wincap(jobp):
    import numpy as np, cv2, psutil, urllib.request
    psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    sys.path.insert(0, str(HERE.parent / "gsmap"))
    import gsm_walk2_shots as SH
    from playwright.sync_api import sync_playwright
    job = json.load(open(jobp, encoding="utf-8")); out = Path(job["out"]); W, H, K = job["W"], job["H"], job["K"]
    with urllib.request.urlopen(SH.BASE + job["rel"], timeout=30) as r:      # site up and the file is served
        assert r.status == 200, r.status
    log = {"console_errors": [], "page_errors": [], "failed_requests": [], "responses": []}
    dec = lambda b: cv2.imdecode(np.frombuffer(b, np.uint8), cv2.IMREAD_COLOR).astype(np.float32)  # noqa: E731
    rows = []
    with sync_playwright() as p:
        b = SH.launch(p)
        ctx = b.new_context(viewport={"width": W, "height": H}, device_scale_factor=1)
        ctx.add_init_script(SH.INIT)
        pg = ctx.new_page(); SH.watch(pg, log)
        t0 = time.time(); pg.goto(SH.BASE + job["url"]); gl = SH.gl_info(pg)
        pg.wait_for_function("window.__walk && window.__walk.splatReady", timeout=600_000)
        info = {"splat_ready_s": round(time.time() - t0, 1), "gl": gl, "splat_info": pg.evaluate("window.__walk.splatInfo || null"),
                "fade_frac": pg.evaluate("window.__walk.fadeFrac ?? null")}
        assert info["splat_info"] and info["splat_info"]["file"] == job["rel"], info["splat_info"]
        shot = lambda: pg.screenshot(clip={"x": 0, "y": 0, "width": W, "height": H})  # noqa: E731
        for k, v in enumerate(job["poses"]):
            n0 = pg.evaluate("window.__cvN || 0")
            pg.evaluate("([T, K, W, H]) => window.__setCV(T, K, W, H)", [v["T"], K, W, H])
            pg.wait_for_timeout(6000 if k == 0 else 3500)
            a = shot(); diffs = []
            for _ in range(job["settle_max"]):
                pg.wait_for_timeout(1500); c = shot()
                diffs.append(round(float(np.abs(dec(a) - dec(c)).mean()), 3)); a = c
                if diffs[-1] <= job["settle_thr"]:
                    break
            (out / f"{v['id']}.png").write_bytes(a)
            cv = pg.evaluate("(() => { const c = document.querySelector('#c canvas'); return [c.width, c.height, window.__cvN]; })()")
            rows.append({"id": v["id"], "settle_diffs": diffs, "settled": diffs[-1] <= job["settle_thr"], "canvas": cv[:2], "lock_calls": cv[2] - n0})
            print(job["name"], v["id"], "settle", diffs, "canvas", cv[:2], flush=True)
        info["errors_js"] = pg.evaluate("window.__walk.errors")
        info["device_pixel_ratio"] = pg.evaluate("window.devicePixelRatio")
        ctx.close(); b.close()
    info.update(rows=rows, args=SH.ARGS, base=SH.BASE, console_errors=log["console_errors"][:20], page_errors=log["page_errors"][:20],
                failed_requests=log["failed_requests"][:20], http_errors=sorted({tuple(x) for x in log["responses"] if x[0] >= 400}),
                made=time.strftime("%Y-%m-%d %H:%M:%S"))
    (out / "win.json").write_text(json.dumps(info, indent=1, ensure_ascii=False), encoding="utf-8")


# ---------------------------------------------------------------- score (WSL, GPU)
def score(name, outdir):
    os.environ["R_NO_ISP"] = "1"
    import cv2, numpy as np, torch, lpips
    sys.path.insert(0, str(HERE)); sys.path.insert(0, str(S / "appear")); sys.path.insert(0, str(S / "gsmap"))
    from common import REC_IMG, cams, vmask
    import r_v2 as V
    out = Path(outdir); cap = json.load(open(out / "capture.json"))
    gs = opt("gs") or cap["gaussians"]; assert gs and Path(gs).exists(), f"gaussians path unknown ({gs}); pass --gs="
    assert sha(POSES) == cap["poses_sha256"], "poses.json changed since the capture"
    P = json.load(open(POSES)); pz = {p["id"]: p for p in P["poses"]}
    kf, _, K, (W, H), c0 = cams(); assert (W, H) == (P["W"], P["H"]) and np.abs(np.array(P["K"]) - K).max() < 1e-5
    vm = vmask(c0, W, H); dev = "cuda"
    mt = torch.from_numpy(vm).float().to(dev)[..., None]
    lp = lpips.LPIPS(net="alex", verbose=False).to(dev)
    ld = lambda f: torch.from_numpy(cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2RGB)).float().div(255).to(dev)  # noqa: E731

    def psnr(x, y, mk=None):
        se = ((x - y) ** 2).mean(-1); mse = float(se.mean() if mk is None else (se * mk[..., 0]).sum() / mk.sum())
        return 100.0 if mse <= 0 else min(100.0, -10 * float(np.log10(mse)))

    def vs_photo(x, g):                                    # r_heldout rules
        xm = x * mt + g * (1 - mt)
        with torch.no_grad():
            l = float(lp(xm.permute(2, 0, 1)[None] * 2 - 1, g.permute(2, 0, 1)[None] * 2 - 1))
        return dict(lpips=round(l, 5), psnr=round(psnr(x, g, mt), 4))

    t0 = time.time(); mp = V.Map(gs); assert (mp.W, mp.H) == (W, H); gd = out / "gsplat"; gd.mkdir(exist_ok=True)
    rows = []
    for pid in cap["pose_ids"]:
        p = pz[pid]; x = ld(out / f"{pid}.png")
        rgb, _, _ = mp.render(np.linalg.inv(np.array(p["T"], float)), K, ed=False)
        g8 = (rgb.clamp(0, 1) * 255 + 0.5).to(torch.uint8)
        cv2.imwrite(str(gd / f"{pid}.png"), cv2.cvtColor(g8.cpu().numpy(), cv2.COLOR_RGB2BGR))
        row = dict(id=pid, kind=p["kind"], spark_vs_gsplat_psnr=round(psnr(x, g8.float() / 255), 4))
        if p["kind"] == "photo":
            g = ld(p["photo"]); row["frame"] = p["frame"]
            row["spark_vs_photo"] = vs_photo(x, g); row["gsplat_vs_photo"] = vs_photo(rgb.clamp(0, 1), g)
        rows.append(row); print(name, json.dumps(row), flush=True)
    ph = [r for r in rows if r["kind"] == "photo"]
    mean = lambda v: round(float(np.mean(v)), 5) if len(v) else None  # noqa: E731
    summ = dict(n_photo=len(ph), n_all=len(rows))
    for src in ("spark_vs_photo", "gsplat_vs_photo"):
        for k in ("lpips", "psnr"):
            summ[f"{src}_{k}"] = mean([r[src][k] for r in ph])
    for kind, sel in (("all", rows), ("photo", ph), ("views", [r for r in rows if r["kind"] != "photo"])):
        v = [r["spark_vs_gsplat_psnr"] for r in sel]
        summ[f"spark_vs_gsplat_psnr_{kind}"] = mean(v); summ[f"spark_vs_gsplat_psnr_{kind}_min"] = round(float(min(v)), 4) if v else None
    res = dict(made=time.strftime("%F %T"), name=name, script=__file__,
               inputs=dict(capture=str(out / "capture.json"), capture_made=cap["made"], spz=cap["spz"], spz_sha256=cap["spz_sha256"], gaussians=str(gs),
                           poses=str(POSES), poses_sha256=cap["poses_sha256"], photos=str(REC_IMG)),
               settings=dict(R_NO_ISP="1", lpips="alex (lpips package), cuda", mask="appear/common.vmask (undistort valid area, eroded 3 px)",
                             gsplat="r_v2.Map render (= r_heldout call), near 0.02 far 20, black bg; saved 8-bit in gsplat/",
                             spark_vs_gsplat="PSNR full frame, both 8-bit", map_info=mp.info),
               mean=summ, per_pose=rows, runtime_s=round(time.time() - t0, 1))
    wjson(out / f"gv_{name}.json", res); print(json.dumps(summ, indent=1), flush=True)


# ---------------------------------------------------------------- controls
def pairpsnr(da, db, bgmask=None):
    import cv2, numpy as np
    da, db = Path(da).resolve(), Path(db).resolve()
    ia, ib = json.load(open(da / "capture.json"))["pose_ids"], json.load(open(db / "capture.json"))["pose_ids"]
    ids = [i for i in ia if i in ib]; assert ids, "no common poses"
    rows, kept = {}, {}
    for i in ids:
        a = cv2.imread(str(da / f"{i}.png")).astype(np.float64) / 255; b = cv2.imread(str(db / f"{i}.png")).astype(np.float64) / 255
        if bgmask is None:
            mse = float(((a - b) ** 2).mean())
        else:
            m = a.max(-1) > int(bgmask) / 255 + 1e-9; kept[i] = round(float(m.mean()), 5)
            mse = float(((a - b) ** 2).mean(-1)[m].mean()) if m.any() else 0.0
        rows[i] = 100.0 if mse <= 0 else round(min(100.0, -10 * float(np.log10(mse))), 4)
    res = dict(made=time.strftime("%F %T"), a=str(da), b=str(db), n=len(ids), per_pose=rows, min=min(rows.values()),
               mean=round(float(np.mean(list(rows.values()))), 4), rule="full-frame PSNR of the 8-bit captures, 100 = identical")
    if bgmask is not None:
        res.update(bgmask=int(bgmask), kept_frac=kept, rule=f"PSNR of the 8-bit captures over pixels where A max channel > {int(bgmask)} (A background left out), 100 = identical")
    wjson(da.parent / (f"pair_{da.name}__{db.name}.json" if bgmask is None else f"pair_{da.name}__{db.name}_bgmask{int(bgmask)}.json"), res)
    print(json.dumps(res), flush=True)


def rawsame(a, b):
    import gzip
    ra, rb = gzip.decompress(Path(a).read_bytes()), gzip.decompress(Path(b).read_bytes())
    print(int(ra == rb), "raw bytes", len(ra), len(rb), "head", ra[:16].hex(), rb[:16].hex(), flush=True)


def summary():
    import numpy as np
    G = {}
    for f in sorted(C22.rglob("gv_*.json")):
        d = json.load(open(f)); G[d["name"]] = d
    print("GV summary", time.strftime("%F %T"), "| files:", len(G))
    cols = ["spark_vs_photo_lpips", "spark_vs_photo_psnr", "gsplat_vs_photo_lpips", "gsplat_vs_photo_psnr", "spark_vs_gsplat_psnr_all",
            "spark_vs_gsplat_psnr_all_min"]
    print(f"{'name':10s} {'n':>3s} " + " ".join(f"{c:>28s}" for c in cols))
    for n, d in G.items():
        m = d["mean"]; print(f"{n:10s} {m['n_photo']:3d} " + " ".join(f"{m[c] if m[c] is not None else float('nan'):28.5f}" for c in cols))
    out = dict(made=time.strftime("%F %T"), table={n: d["mean"] for n, d in G.items()}, sd_gv={}, diffs={}, pairs={})
    have = [b for b in BASES if b in G]
    print("SD_GV over", have, "(ddof 1)")
    for k in ("spark_vs_photo_lpips", "spark_vs_photo_psnr"):
        v = [G[b]["mean"][k] for b in have]
        out["sd_gv"][k] = round(float(np.std(v, ddof=1)), 6) if len(v) >= 2 else None
        print(f"  {k}: SD_GV {out['sd_gv'][k]}  values {v}")
    for a, b in PAIRS:
        if a in G and b in G:
            for k in ("spark_vs_photo_lpips", "spark_vs_photo_psnr", "gsplat_vs_photo_lpips", "gsplat_vs_photo_psnr"):
                d = G[a]["mean"][k] - G[b]["mean"][k]; sd = out["sd_gv"].get(k.replace("gsplat", "spark"))
                out["diffs"].setdefault(f"{a}-{b}", {})[k] = dict(diff=round(d, 6), in_sd_gv=round(d / sd, 3) if sd else None)
            print(f"  {a}-{b}: " + json.dumps(out["diffs"][f"{a}-{b}"]))
        else:
            print(f"  {a}-{b}: missing")
    for f in sorted(C22.rglob("pair_*.json")):
        d = json.load(open(f)); out["pairs"][f.stem] = dict(n=d["n"], min=d["min"], mean=d["mean"])
        print(f"  {f.stem}: n {d['n']} min {d['min']} mean {d['mean']}")
    print("note: gsplat_* diffs are expressed in units of the Spark SD_GV of the same metric")
    wjson(C22 / "summary.json", out)


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    if a[0] == "capture": capture(a[1], a[2], a[3], opt("set", "all"), opt("page"), opt("query"))
    elif a[0] == "_wincap": wincap(a[1])
    elif a[0] == "score": score(a[1], a[2])
    elif a[0] == "pairpsnr": pairpsnr(a[1], a[2], opt("bgmask"))
    elif a[0] == "rawsame": rawsame(a[1], a[2])
    elif a[0] == "summary": summary()
    else: sys.exit(__doc__)
