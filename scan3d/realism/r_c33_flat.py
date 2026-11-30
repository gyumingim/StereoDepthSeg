#!/usr/bin/env python3
"""realism c33: is the viewer's renderer loss the "2DGS surfel vs flat 3DGS disc" mismatch? Spec (fixed before this script):
runs/realism_20261129/c33/GATE.md.  No training, no new captures; base_s0, the same 24 photo poses / mask / metrics as c31.

Reused from r_c31_gap.py by import: SPZ decoder (decode_spz), decoder bound check, build_variant (B = decoded viewer-file parameters),
constants and the input / sha checks. The scoring closures of r_c31_gap.main are mirrored here line for line (they are local functions
there): vs photo = LPIPS alex on the full frame with the invalid border (appear/common.vmask) replaced by the photo, PSNR on valid px;
image to image = full-frame PSNR; anything vs C (Spark capture, 8-bit) on 8-bit renders (x * 255 + 0.5).
  B  = gsplat 2DGS (r_v2.Map surfel path: rasterization_2dgs, SH 3, near 0.02, far 20, black background) of the decoded parameters (c31 B).
  C  = stored Spark captures c22/cap/base_s0/<id>.png.
  D  = gsplat 3DGS `rasterization` of the SAME decoded parameters: quats (wxyz, normalised), opacities (u8 / 255), SH degree 3
       (sh0 + decoded shN), near 0.02, far 20, backgrounds None (black), packed False, render_mode RGB - exactly the B call's values -
       scales = exp(decoded log-scales) with the 3rd axis (index 2) set to 1e-6 m. Axis convention: the surfel normal is the 3rd
       rotation axis and the 2DGS rasterizer reads scales[:, :2] only (gsm_train.py "3DGS-compatible export"); write_spz stores
       sc[:, 2] = 0 (u8) for every Gaussian = the axis Spark draws as 0. Checked at run time (all decoded 3rd-axis u8 == 0).
    D1 rasterize_mode "classic" (eps2d default 0.3); D2 "antialiased"; D3 classic with eps2d = 0.0 if the installed
       gsplat.rasterization signature has eps2d (inspect), else recorded "not available".
  Readings per variant: 24-pose mean PSNR / LPIPS vs photo; image-to-image PSNR D-vs-C (8-bit, like c31's B-C) mean and min;
       D-vs-B (float renders, like c31's A-B) mean and min.
  Control K: D1 rendered twice -> image to image min >= 80 dB; recomputed B 24-pose mean PSNR vs photo == c31 gap.json B within 0.01 dB.
       Fail -> void (written) + exit 1.
DECISION RULE (GATE.md, fixed before this script), D* = the variant with the highest D-vs-C mean:
  (a) D*-vs-C >= 42 dB AND |PSNR(D*) - PSNR(C)| vs photo <= 0.15 dB  -> case a (open c34 viewer-matched refit; c02t tie rule same reading)
  (b) 38.9 <= D*-vs-C < 42 dB                                          -> case b (c34 opened + c35 Spark-settings sweep queued)
  (c) D*-vs-C < 38.9 dB                                                -> case c (no refit; c35 only)
  D*-vs-C >= 42 dB but the photo condition of (a) fails: not covered by the gate -> case None, uncovered=True (reported, no choice here).
  python r_c33_flat.py [out=DIR] [gs=PT] [cap=DIR] [c31=GAP_JSON]
"""
import inspect, json, os, sys, time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(ROOT / "appear")); sys.path.insert(0, str(ROOT / "gsmap"))
import r_c31_gap as G  # noqa: E402

# ---------------------------------------------------------------- constants (gate c33)
CASE_A_DB = 42.0             # D*-vs-C image to image
CASE_A_PHOTO_DB = 0.15       # |D* vs photo - C vs photo|
CASE_C_DB = 38.9             # below -> not the mismatch (= c31 B-C 36.9 + 2 dB)
K_REPEAT_DB = 80.0
K_B_TOL_DB = 0.01
FLAT_S3 = 1e-6               # m, Spark's 0 for the 3rd axis
NEAR, FAR = 0.02, 20.0       # r_v2.Map

R = G.R
C22 = G.C22
DEFAULTS = dict(out=str(R / "c33"), gs=G.DEFAULTS["gs"], cap=G.DEFAULTS["cap"], c31=str(R / "c31/gap.json"))
now, log = G.now, G.log


def main():
    t_start = time.time()
    args = dict(DEFAULTS)
    for s in sys.argv[1:]:
        if "=" not in s:
            sys.exit(f"bad argument {s!r} (expected key=value)")
        k, v = s.split("=", 1)
        if k not in args:
            sys.exit(f"unknown key {k!r} (known: {list(args)})")
        args[k] = v
    out = Path(args["out"]); capd = Path(args["cap"]); gs = Path(args["gs"]); c31f = Path(args["c31"])
    res = dict(made=None, script=str(Path(__file__).resolve()), gate=str(R / "c33/GATE.md"), rules=__doc__, void=None, void_reason=None,
               constants=dict(CASE_A_DB=CASE_A_DB, CASE_A_PHOTO_DB=CASE_A_PHOTO_DB, CASE_C_DB=CASE_C_DB, K_REPEAT_DB=K_REPEAT_DB,
                              K_B_TOL_DB=K_B_TOL_DB, FLAT_S3=FLAT_S3, NEAR=NEAR, FAR=FAR))

    def fail(msg, void=True):
        print(f"{now()} FATAL: {msg}", file=sys.stderr, flush=True)
        if void and out.is_dir():
            res.update(void=True, void_reason=msg, made=now(), runtime_s=round(time.time() - t_start, 1))
            res.setdefault("decision", dict(case=None, d_star=None))
            G.wjson_atomic(out / "flat.json", res)
            G.wtext_atomic(out / "summary.txt", f"c33 flat-3DGS check  made {res['made']}  VOID / FAILED: {msg}\n")
        sys.exit(1)

    if not out.is_dir():
        print(f"{now()} FATAL: output dir missing: {out}", file=sys.stderr, flush=True); sys.exit(1)
    poses_f = C22 / "poses.json"; gv_f = capd / f"gv_{capd.name}.json"; cap_f = capd / "capture.json"
    for p in (gs, poses_f, gv_f, cap_f, c31f):
        if not p.is_file():
            fail(f"missing input {p}", void=False)
    c31 = json.loads(c31f.read_text())
    if c31.get("void") is not False or "B" not in c31:
        fail(f"{c31f} is void or has no B", void=False)
    cap = json.loads(cap_f.read_text())
    spz = Path(cap["spz"])
    if not spz.is_file():
        fail(f"exported viewer file missing: {spz}", void=False)
    if Path(cap.get("gaussians") or "").resolve() != gs.resolve():
        fail(f"capture.json gaussians {cap.get('gaussians')} != {gs}", void=False)
    if G.sha(poses_f) != cap["poses_sha256"]:
        fail("poses.json changed since the c22 capture", void=False)
    spz_sha = G.sha(spz)
    if spz_sha != cap["spz_sha256"] or spz_sha != c31["inputs"]["spz_sha256"]:
        fail(f"{spz} sha256 {spz_sha} != the captured / c31 file", void=False)
    P = json.loads(poses_f.read_text()); pz = {p["id"]: p for p in P["poses"]}
    pids = [i for i in cap["pose_ids"] if pz[i]["kind"] == "photo"]
    if len(pids) != 24 or pids != c31["inputs"]["pose_ids"]:
        fail(f"{len(pids)} photo poses / not c31's pose list", void=False)
    for i in pids:
        if not (capd / f"{i}.png").is_file() or not Path(pz[i]["photo"]).is_file():
            fail(f"missing capture or photo for {i}", void=False)
    res["inputs"] = dict(gaussians=str(gs), spz=str(spz), spz_sha256=spz_sha, captures=str(capd), capture_made=cap["made"], poses=str(poses_f),
                         pose_ids=pids, c31_gap=str(c31f), c31_made=c31["made"])

    # ---- CPU: original params, decode, bound check (r_c31_gap)
    os.environ["R_NO_ISP"] = "1"
    import torch
    if not torch.cuda.is_available():
        fail("CUDA not available", void=False)
    from gsplat import rasterization
    has_eps2d = "eps2d" in inspect.signature(rasterization).parameters
    ck = torch.load(gs, map_location="cpu", weights_only=False)
    pr = {k: v.double().numpy() for k, v in ck["params"].items()}
    op = pr["opacities"].reshape(-1)
    orig = dict(means=pr["means"], log_s=pr["scales"].copy(), alpha=1 / (1 + np.exp(-op)), sh0=pr["sh0"][:, 0, :], shN=pr["shN"],
                quat=pr["quats"] / np.linalg.norm(pr["quats"], axis=1, keepdims=True))
    N = len(orig["means"])
    al32 = 1 / (1 + np.exp(-ck["params"]["opacities"].float().numpy().reshape(-1)))
    idx = np.nonzero(al32 * 255 + 0.5 >= 1)[0]
    t0 = time.time(); dec = G.decode_spz(spz); log(f"decoded {spz.name}: n {dec['n']} deg {dec['deg']} in {time.time() - t0:.1f} s")
    if dec["n"] != len(idx):
        fail(f"decoded n {dec['n']} != alpha-cut set {len(idx)}")
    if dec["deg"] != int(ck["sh_degree"]) or dec["deg"] != 3:
        fail(f"spz SH degree {dec['deg']} != map {ck['sh_degree']} / 3")
    if not bool(ck.get("args", {}).get("surfel", 0)):
        fail("map is not a 2DGS (surfel) map", void=False)
    flat_axis_zero = bool((dec["raw_u8"]["sc"][:, 2] == 0).all())
    flat_axis_other = [int((dec["raw_u8"]["sc"][:, j] == 0).sum()) for j in (0, 1)]
    res["flat_axis"] = dict(axis=2, all_u8_zero_in_file=flat_axis_zero, u8_zero_count_axes_0_1=flat_axis_other, set_to_m=FLAT_S3,
                            note="surfel normal = 3rd rotation axis; write_spz sc[:, 2] = 0; 2DGS reads scales[:, :2]")
    if not flat_axis_zero:
        fail("viewer file 3rd scale axis is not all u8 0 - axis convention differs from write_spz")
    f32 = {k: v.float().numpy() for k, v in ck["params"].items()}
    bok, btab = G.bound_check(dec, f32["means"][idx], f32["sh0"][idx, 0, :], f32["shN"][idx], f32["opacities"].reshape(-1)[idx],
                              f32["scales"][idx], f32["quats"][idx])
    res["decoder_check"] = dict(ok=bok, groups=btab)
    log("decoder bound check", "PASS" if bok else "FAIL")
    if not bok:
        fail("decoder bound check failed")
    pB = G.build_variant(orig, dec, idx, set())                       # = c31 B parameters

    # ---- GPU
    import cv2, lpips
    import r_v2 as V
    from common import cams, vmask
    kf, _, K, (W, H), c0 = cams()
    if (W, H) != (P["W"], P["H"]) or np.abs(np.array(P["K"]) - K).max() >= 1e-5:
        fail("camera size / K differs from poses.json", void=False)
    vm = vmask(c0, W, H); dev = "cuda"
    mt = torch.from_numpy(vm).float().to(dev)[..., None]
    lp = lpips.LPIPS(net="alex", verbose=False).to(dev)
    ld = lambda f: torch.from_numpy(cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2RGB)).float().div(255).to(dev)  # noqa: E731

    def psnr(x, y, mk=None):                                     # = r_c31_gap / r_gv.score psnr
        se = ((x - y) ** 2).mean(-1); mse = float(se.mean() if mk is None else (se * mk[..., 0]).sum() / mk.sum())
        return 100.0 if mse <= 0 else min(100.0, -10 * float(np.log10(mse)))

    def vs_photo(x, g):
        xm = x * mt + g * (1 - mt)
        with torch.no_grad():
            l = float(lp(xm.permute(2, 0, 1)[None] * 2 - 1, g.permute(2, 0, 1)[None] * 2 - 1))
        return dict(lpips=l, psnr=psnr(x, g, mt))

    q8 = lambda x: (x.clamp(0, 1) * 255 + 0.5).to(torch.uint8).float() / 255  # noqa: E731
    photos = {i: ld(pz[i]["photo"]) for i in pids}
    caps = {i: ld(capd / f"{i}.png") for i in pids}
    vmats = {i: np.linalg.inv(np.array(pz[i]["T"], float)) for i in pids}

    def mean_scores(ims):
        per = {i: vs_photo(ims[i], photos[i]) for i in pids}
        return dict(lpips=float(np.mean([per[i]["lpips"] for i in pids])), psnr=float(np.mean([per[i]["psnr"] for i in pids]))), per

    def img2img(xa, xb):
        v = [psnr(xa[i], xb[i]) for i in pids]
        return dict(mean=float(np.mean(v)), min=float(np.min(v)), per_pose=dict(zip(pids, [round(x, 4) for x in v])))

    # B (2DGS, r_v2.Map surfel path)
    mp = V.Map(str(gs)); res["map_info"] = mp.info
    if (mp.W, mp.H) != (W, H) or mp.n != N or not mp.surfel:
        fail("map size / count / surfel mismatch", void=False)
    T = lambda a: torch.from_numpy(a).float().to(dev).contiguous()  # noqa: E731
    mp.m, mp.q, mp.s, mp.o, mp.sh = T(pB["means"]), T(pB["quats"]), T(pB["scales"]), T(pB["opacities"]), T(pB["sh"])
    imB = {i: mp.render(vmats[i], K, ed=False)[0].clamp(0, 1) for i in pids}
    sB, perB = mean_scores(imB)
    sC, perC = mean_scores(caps)
    log(f"B 2DGS decoded: LPIPS {sB['lpips']:.5f} PSNR {sB['psnr']:.4f} (c31 {c31['B']['mean']['psnr']:.4f}) | "
        f"C Spark: LPIPS {sC['lpips']:.5f} PSNR {sC['psnr']:.4f} (c31 {c31['C']['mean']['psnr']:.4f})")
    res["B"] = dict(mean=sB, per_pose=perB, c31_mean=c31["B"]["mean"]); res["C"] = dict(mean=sC, per_pose=perC, c31_mean=c31["C"]["mean"])
    imB8 = {i: q8(imB[i]) for i in pids}
    bc = img2img(imB8, caps); res["B_vs_C"] = dict(mean=bc["mean"], min=bc["min"], c31_mean=c31["image_to_image"]["B_C"]["mean"])

    # D variants (3DGS rasterization of the same decoded parameters, flat 3rd axis)
    sc = pB["scales"].copy(); sc[:, 2] = FLAT_S3
    Dm, Dq, Ds, Do, Dsh = T(pB["means"]), T(pB["quats"]), T(sc), T(pB["opacities"]), T(pB["sh"])
    Kt = torch.from_numpy(K).float().to(dev)[None]

    def render_D(mode, eps2d=None):
        kw = dict(sh_degree=3, render_mode="RGB", near_plane=NEAR, far_plane=FAR, packed=False, rasterize_mode=mode, backgrounds=None)
        if eps2d is not None:
            kw["eps2d"] = eps2d
        ims = {}
        with torch.no_grad():
            for i in pids:
                vmt = torch.from_numpy(vmats[i]).float().to(dev)[None]
                r = rasterization(Dm, Dq, Ds, Do, Dsh, vmt, Kt, W, H, **kw)
                ims[i] = r[0][0][..., :3].clamp(0, 1)
        return ims

    variants = dict(D1=dict(mode="classic", eps2d=None), D2=dict(mode="antialiased", eps2d=None))
    if has_eps2d:
        variants["D3"] = dict(mode="classic", eps2d=0.0)
    res["D3_available"] = bool(has_eps2d)
    D = {}
    for name, cfg in variants.items():
        t0 = time.time(); im = render_D(cfg["mode"], cfg["eps2d"]); s, per = mean_scores(im)
        im8 = {i: q8(im[i]) for i in pids}
        dc = img2img(im8, caps); db = img2img(im, imB)
        D[name] = dict(rasterize_mode=cfg["mode"], eps2d=("default 0.3" if cfg["eps2d"] is None else cfg["eps2d"]), vs_photo=s, per_pose=per,
                       D_vs_C=dc, D_vs_B=db, d_psnr_vs_C_photo=s["psnr"] - sC["psnr"], d_lpips_vs_C_photo=s["lpips"] - sC["lpips"])
        log(f"{name} ({cfg['mode']}, eps2d {D[name]['eps2d']}): photo PSNR {s['psnr']:.4f} LPIPS {s['lpips']:.5f} | D-C {dc['mean']:.2f} "
            f"(min {dc['min']:.2f}) | D-B {db['mean']:.2f} (min {db['min']:.2f}) dB | {time.time() - t0:.1f} s")
        if name == "D1":
            im_rep = render_D(cfg["mode"], cfg["eps2d"]); rep = img2img(im, im_rep); del im_rep
            res["control_K"] = dict(D1_repeat_min_db=rep["min"], D1_repeat_mean_db=rep["mean"], D1_repeat_pass=bool(rep["min"] >= K_REPEAT_DB),
                                    B_psnr=sB["psnr"], B_c31_psnr=c31["B"]["mean"]["psnr"], B_diff_db=sB["psnr"] - c31["B"]["mean"]["psnr"],
                                    B_pass=bool(abs(sB["psnr"] - c31["B"]["mean"]["psnr"]) <= K_B_TOL_DB),
                                    rule=f"D1 twice min >= {K_REPEAT_DB} dB; |B - c31 B| <= {K_B_TOL_DB} dB (24-pose mean PSNR vs photo)")
            kc = res["control_K"]
            log(f"K: D1 repeat min {rep['min']:.2f} dB, B diff vs c31 {kc['B_diff_db']:+.4f} dB -> "
                f"{'PASS' if kc['D1_repeat_pass'] and kc['B_pass'] else 'FAIL'}")
            if not (kc["D1_repeat_pass"] and kc["B_pass"]):
                res["D"] = D
                fail(f"control K failed: D1 repeat min {rep['min']:.2f} dB (>= {K_REPEAT_DB}), B diff {kc['B_diff_db']:+.4f} dB (<= {K_B_TOL_DB})")
        del im, im8
    if not has_eps2d:
        D["D3"] = "not available"
    res["D"] = D

    # ---- decision (GATE.md)
    real = [k for k in D if isinstance(D[k], dict)]
    ds = max(real, key=lambda k: D[k]["D_vs_C"]["mean"])
    dc = D[ds]["D_vs_C"]["mean"]; dphoto = D[ds]["vs_photo"]["psnr"] - sC["psnr"]
    photo_ok = bool(abs(dphoto) <= CASE_A_PHOTO_DB)
    if dc >= CASE_A_DB and photo_ok:
        case = "a"
    elif CASE_C_DB <= dc < CASE_A_DB:
        case = "b"
    elif dc < CASE_C_DB:
        case = "c"
    else:
        case = None
    res["decision"] = dict(case=case, uncovered=case is None, d_star=ds, d_star_vs_C_db=dc, d_star_vs_C_min_db=D[ds]["D_vs_C"]["min"],
                           d_star_photo_psnr_minus_C=dphoto, photo_within=photo_ok,
                           open_c34=case in ("a", "b"), queue_c35=case in ("b", "c"),
                           rule=f"D* = highest D-vs-C mean; a: D*-C >= {CASE_A_DB} and |D* - C| vs photo <= {CASE_A_PHOTO_DB} dB; "
                                f"b: {CASE_C_DB} <= D*-C < {CASE_A_DB}; c: D*-C < {CASE_C_DB}; D*-C >= {CASE_A_DB} with the photo "
                                "condition failing is not covered by the gate (case None)")
    res["void"] = False
    res["runtime_s"] = round(time.time() - t_start, 1); res["made"] = now()
    res["peak_gpu_mem_gb"] = round(torch.cuda.max_memory_allocated() / 2 ** 30, 2)
    res["env"] = dict(torch=torch.__version__, gsplat=__import__("gsplat").__version__, gpu=torch.cuda.get_device_name(0), R_NO_ISP="1",
                      rasterization_has_eps2d=has_eps2d)
    G.wjson_atomic(out / "flat.json", res)
    kc = res["control_K"]
    lines = [f"c33 flat-3DGS check (base_s0, 24 GV photo poses)  made {res['made']}  runtime {res['runtime_s']} s  ({Path(__file__).name})",
             f"inputs: {spz.name} (sha {spz_sha[:12]}), captures {capd}, c31 {c31f}",
             f"flat axis = 2 (all u8 0 in file), set to {FLAT_S3} m; control K: D1 repeat min {kc['D1_repeat_min_db']:.2f} dB (>= {K_REPEAT_DB}), "
             f"B {sB['psnr']:.4f} vs c31 {kc['B_c31_psnr']:.4f} ({kc['B_diff_db']:+.4f} dB, <= {K_B_TOL_DB}) PASS",
             f"vs photo  B 2DGS decoded : LPIPS {sB['lpips']:.5f} PSNR {sB['psnr']:.4f}",
             f"          C Spark capture: LPIPS {sC['lpips']:.5f} PSNR {sC['psnr']:.4f}   B-C image {bc['mean']:.2f} dB (min {bc['min']:.2f})",
             "variant  mode          eps2d        PSNR      LPIPS    dPSNR vs C  D-C mean/min     D-B mean/min"]
    for k in ("D1", "D2", "D3"):
        v = D[k]
        if not isinstance(v, dict):
            lines.append(f"  {k}     {v}"); continue
        lines.append(f"  {k}     {v['rasterize_mode']:12s}  {str(v['eps2d']):11s}  {v['vs_photo']['psnr']:.4f}  {v['vs_photo']['lpips']:.5f}  "
                     f"{v['d_psnr_vs_C_photo']:+.4f}     {v['D_vs_C']['mean']:.2f} / {v['D_vs_C']['min']:.2f}    {v['D_vs_B']['mean']:.2f} / {v['D_vs_B']['min']:.2f}")
    d = res["decision"]
    lines.append(f"DECISION: case={d['case']} d_star={ds} D*-C {dc:.2f} dB, D* - C vs photo {dphoto:+.4f} dB (within {CASE_A_PHOTO_DB}: {photo_ok}) "
                 f"open_c34={d['open_c34']} queue_c35={d['queue_c35']}" + (" UNCOVERED by gate" if d["uncovered"] else ""))
    G.wtext_atomic(out / "summary.txt", "\n".join(lines) + "\n")
    print("\n".join(lines), flush=True)


if __name__ == "__main__":
    main()
