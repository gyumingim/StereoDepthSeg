#!/usr/bin/env python3
"""realism c31: where does the viewer lose quality? Spec (fixed before this script): runs/realism_20261129/c31/GATE.md.

base_s0, the 24 photo poses (kind == "photo", h00..h23) of c22/poses.json, mask / metrics exactly as r_gv.py score:
  vs photo: LPIPS alex on the full 960x540 image with the invalid border (appear/common.vmask) replaced by the photo, PSNR on valid px.
  image to image: PSNR full frame (all pixels).  R_NO_ISP=1 (viewer look; base_s0 has no ISP anyway).
  A = gsplat render (r_v2.Map, the r_gv / r_heldout call: 2DGS, SH 3, near 0.02, far 20, black) of the trained parameters.
      Asserted: 24-pose mean vs photo == stored c22 gsplat_vs_photo (gv_base_s0.json) within 0.02 dB / 0.0005 LPIPS, else exit 1.
  B = the same rasterizer call on the parameters DECODED from the exported viewer file that c22 captured (capture.json spz,
      sha256 checked). Decoder = exact mirror of gsmap/gsm_walk2_export.write_spz (version 3):
        gzip -> 16 B header <IIIBBBB (magic 0x5053474E, version 3, n, sh degree, frac bits, flags, reserved)
        positions n x 3 x 24-bit little-endian two's complement / 2^frac_bits
        alpha u8 -> opacity = u8 / 255                     (encoder: u8 = clip(sigmoid(op) * 255 + 0.5) truncated)
        colour u8 -> sh0 = (u8 - 127.5) / (0.15 * 255)
        scales u8 -> log s = u8 / 16 - 10 (3rd scale u8 0 -> exp(-10); the 2DGS rasterizer reads scales[:, :2] only)
        rotation uint32 LE: bits 30-31 = index (x,y,z,w order) of the largest |component| (stored positive), then the other three in
          index order, first one in the highest 10-bit slot: bit 9 sign, bits 0-8 magnitude m -> m / 511 * sqrt(0.5); largest =
          sqrt(1 - sum of squares); quaternion wxyz, normalised (as r_v2.Map does)
        SH rest n x k x 3 u8 (coefficient-major, channel-minor) -> (u8 - 128) / 128
      The exported set = trained Gaussians with u8 alpha >= 1 (alpha cut), in the original order.
  C = the stored Spark captures c22/cap/base_s0/<id>.png (8-bit). Asserted: their 24-pose mean vs photo == stored c22 spark_vs_photo
      within the same tolerances, else exit 1.
  Decoder bound check (part of control K): on the real file every decoded group is within its quantisation half-step of the original
      (positions 2^-frac/2; alpha, colour, scale, SH: half-step unless clipped by the encoder - clipped counts recorded; rotation:
      component error <= ROT_TOL after sign alignment), and the decoded count == export meta n. Fail -> void.
  K = the decoded set with EVERY group restored to the original values (and the alpha-cut points put back) must equal A at >= 60 dB
      (image to image, float renders, min over the 24 poses), else void, exit 1.
  One-at-a-time variants = B with ONE group restored to the original float values: positions, scales (axes 1, 2), scale3 (3rd axis,
      the "3rd scale 0" rule), alpha, sh0, shN, rotation, alphacut (the cut Gaussians added back, original values, original order).
  Image-to-image PSNR: A-B and variants vs A on float renders; anything vs C on 8-bit (both rounded as r_gv: x * 255 + 0.5).
DECISION RULE (GATE.md, fixed before this script):
  quant_db = PSNR(A) - PSNR(B), quant_lpips = LPIPS(B) - LPIPS(A); renderer_db = PSNR(B) - PSNR(C), renderer_lpips = LPIPS(C) - LPIPS(B)
  (all vs photo, 24-pose means; positive = loss).
  open_export_cycle iff quant_db >= 0.28 OR quant_lpips >= 0.002 (target groups = variants ranked by recovered dB, no cut-off chosen here);
  otherwise: closed_mixed iff quant_db < 0.15 AND renderer_db < 0.15; else open_renderer_cycle.
  python r_c31_gap.py [out=DIR] [gs=PT] [cap=DIR]
"""
import gzip, hashlib, json, math, os, struct, sys, time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(ROOT / "appear")); sys.path.insert(0, str(ROOT / "gsmap"))

# ---------------------------------------------------------------- constants (gate c31)
STORED_TOL_DB = 0.02
STORED_TOL_LPIPS = 0.0005
K_MIN_DB = 60.0
DEC_QUANT_DB = 0.28          # half the c22 gap
DEC_QUANT_LPIPS = 0.002
MIXED_DB = 0.15
ROT_TOL = 0.004              # quaternion component error after sign alignment (half-step 0.00069 x amplification of the sqrt)
EPS = 1e-6
SPZ_MAGIC = 0x5053474E
GROUPS = ("positions", "scales", "scale3", "alpha", "sh0", "shN", "rotation", "alphacut")

R = ROOT / "runs/realism_20261129"
C22 = R / "c22"
DEFAULTS = dict(out=str(R / "c31"), gs=str(ROOT / "runs/gsmap_20261125_121801_v2/ffsonly_ba2/b/gs/gaussians.pt"),
                cap=str(C22 / "cap/base_s0"))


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


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 22), b""):
            h.update(b)
    return h.hexdigest()


# ---------------------------------------------------------------- SPZ decoder (mirror of gsm_walk2_export.write_spz, version 3)
def decode_spz(path):
    """-> dict(n, deg, frac_bits, means (n,3) f64, alpha (n,) f64 = opacity, sh0 (n,3), log_s (n,3), quat_wxyz (n,4) normalised,
    shN (n,k,3) or None, raw_u8 dict of the stored bytes for clip / bound checks)."""
    raw = gzip.decompress(Path(path).read_bytes())
    magic, version, n, deg, frac, flags, _res = struct.unpack("<IIIBBBB", raw[:16])
    if magic != SPZ_MAGIC:
        raise ValueError(f"bad spz magic {magic:#x}")
    if version != 3:
        raise ValueError(f"decoder mirrors write_spz version 3 only, file has version {version}")
    k = (deg + 1) ** 2 - 1 if deg > 0 else 0
    sizes = [n * 9, n, n * 3, n * 3, n * 4, n * k * 3]
    if 16 + sum(sizes) != len(raw):
        raise ValueError(f"spz size mismatch: raw {len(raw)} vs expected {16 + sum(sizes)} (n {n}, deg {deg})")
    o = 16; seg = []
    for s in sizes:
        seg.append(np.frombuffer(raw, np.uint8, s, o)); o += s
    pos_b, al_b, col_b, sc_b, rot_b, sh_b = seg
    pb = pos_b.reshape(n, 3, 3).astype(np.int64)
    fx = pb[..., 0] | (pb[..., 1] << 8) | (pb[..., 2] << 16)
    fx = np.where(fx >= (1 << 23), fx - (1 << 24), fx)
    means = fx.astype(np.float64) / (1 << frac)
    alpha = al_b.astype(np.float64) / 255.0
    col = col_b.reshape(n, 3)
    sh0 = (col.astype(np.float64) - 127.5) / (0.15 * 255)
    sc = sc_b.reshape(n, 3)
    log_s = sc.astype(np.float64) / 16.0 - 10.0
    comp = rot_b.reshape(n, 4).copy().view(np.uint32)[:, 0].astype(np.uint64)
    il = (comp >> np.uint64(30)).astype(np.int64)
    xyzw = np.zeros((n, 4), np.float64); cm = np.uint64((1 << 9) - 1)
    for i in (3, 2, 1, 0):                         # encoder shifted left in order 0..3 -> last written component is in bits 0..9
        m = il != i
        mag = (comp & cm).astype(np.float64); neg = ((comp >> np.uint64(9)) & np.uint64(1)).astype(bool)
        v = mag / float(cm) * math.sqrt(0.5) * np.where(neg, -1.0, 1.0)
        xyzw[:, i] = np.where(m, v, xyzw[:, i])
        comp = np.where(m, comp >> np.uint64(10), comp)
    ss = (xyzw ** 2).sum(1)
    xyzw[np.arange(n), il] = np.sqrt(np.clip(1.0 - ss, 0.0, None))
    q = np.concatenate([xyzw[:, 3:4], xyzw[:, :3]], 1)
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    shN, sh_u8 = None, None
    if k:
        sh_u8 = sh_b.reshape(n, k, 3)
        shN = (sh_u8.astype(np.float64) - 128.0) / 128.0
    return dict(n=int(n), deg=int(deg), frac_bits=int(frac), flags=int(flags), version=int(version), raw_bytes=len(raw),
                means=means, alpha=alpha, sh0=sh0, log_s=log_s, quat_wxyz=q, shN=shN,
                raw_u8=dict(alpha=al_b, col=col, sc=sc, sh=sh_u8))


def bound_check(dec, mean, sh0, shN, op_logit, log_s, quat_wxyz):
    """decoded vs original (already restricted to the exported set): max error per group vs its quantisation half-step.
    Encoder-clipped values (u8 at 0 / 255) are excluded from the bound and counted. Returns (ok, table)."""
    t = {}
    half_pos = 0.5 / (1 << dec["frac_bits"])
    e = np.abs(dec["means"] - mean.astype(np.float64)).max()
    t["positions"] = dict(max_err=float(e), bound=half_pos, ok=bool(e <= half_pos + EPS * half_pos + 1e-12))
    a0 = 1 / (1 + np.exp(-op_logit.astype(np.float64)))
    e = np.abs(dec["alpha"] - a0).max()
    t["alpha"] = dict(max_err=float(e), bound=0.5 / 255, ok=bool(e <= 0.5 / 255 + EPS))
    col = dec["raw_u8"]["col"]; nclip = (col == 0) | (col == 255)
    e = np.abs(dec["sh0"] - sh0.astype(np.float64))[~nclip]; e = float(e.max()) if e.size else 0.0
    b = 0.5 / (0.15 * 255)
    t["sh0"] = dict(max_err=e, bound=b, n_clipped=int(nclip.sum()), ok=bool(e <= b + EPS))
    sc = dec["raw_u8"]["sc"][:, :2]; sclip = (sc == 0) | (sc == 255)
    e = np.abs(dec["log_s"][:, :2] - log_s[:, :2].astype(np.float64))[~sclip]; e = float(e.max()) if e.size else 0.0
    t["scales"] = dict(max_err_log=e, bound_log=1 / 32, n_clipped=int(sclip.sum()), ok=bool(e <= 1 / 32 + EPS))
    t["scale3"] = dict(all_u8_zero=bool((dec["raw_u8"]["sc"][:, 2] == 0).all()), ok=bool((dec["raw_u8"]["sc"][:, 2] == 0).all()))
    q0 = quat_wxyz.astype(np.float64); q0 = q0 / np.linalg.norm(q0, axis=1, keepdims=True)
    d1 = np.abs(dec["quat_wxyz"] - q0).max(1); d2 = np.abs(dec["quat_wxyz"] + q0).max(1); e = float(np.minimum(d1, d2).max())
    t["rotation"] = dict(max_err=e, bound=ROT_TOL, ok=bool(e <= ROT_TOL))
    if dec["shN"] is not None:
        k = dec["shN"].shape[1]; u = dec["raw_u8"]["sh"]; hclip = (u == 0) | (u == 255)
        e = np.abs(dec["shN"] - shN[:, :k, :].astype(np.float64))[~hclip]; e = float(e.max()) if e.size else 0.0
        t["shN"] = dict(max_err=e, bound=0.5 / 128, n_clipped=int(hclip.sum()), ok=bool(e <= 0.5 / 128 + EPS))
    ok = all(v["ok"] for v in t.values())
    return ok, t


def build_variant(orig, dec, idx, restore):
    """parameter arrays (gsplat convention: means, quats wxyz normalised, scales (linear), opacities (0..1), sh (N, 1+k, 3)) for the
    decoded set with the groups in `restore` put back to the original values; 'alphacut' -> all N Gaussians in the original order
    (the cut ones with their original values), else only the exported idx. orig = dict of float64 arrays over all N Gaussians."""
    N = len(orig["means"])
    means = orig["means"].copy(); log_s = orig["log_s"].copy(); alpha = orig["alpha"].copy(); sh0 = orig["sh0"].copy()
    shN = orig["shN"].copy(); quat = orig["quat"].copy()
    if "positions" not in restore:
        means[idx] = dec["means"]
    if "scales" not in restore:
        log_s[idx, :2] = dec["log_s"][:, :2]
    if "scale3" not in restore:
        log_s[idx, 2] = dec["log_s"][:, 2]
    if "alpha" not in restore:
        alpha[idx] = dec["alpha"]
    if "sh0" not in restore:
        sh0[idx] = dec["sh0"]
    if "shN" not in restore and dec["shN"] is not None:
        k = dec["shN"].shape[1]; shN[idx, :k] = dec["shN"]
    if "rotation" not in restore:
        quat[idx] = dec["quat_wxyz"]
    sel = np.arange(N) if "alphacut" in restore else idx
    return dict(means=means[sel], quats=quat[sel], scales=np.exp(log_s[sel]), opacities=alpha[sel],
                sh=np.concatenate([sh0[sel, None, :], shN[sel]], 1))


# ---------------------------------------------------------------- main (GPU)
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
    out = Path(args["out"]); capd = Path(args["cap"]); gs = Path(args["gs"])
    res = dict(made=None, script=str(Path(__file__).resolve()), gate=str(R / "c31/GATE.md"), rules=__doc__, void=None, void_reason=None,
               constants=dict(STORED_TOL_DB=STORED_TOL_DB, STORED_TOL_LPIPS=STORED_TOL_LPIPS, K_MIN_DB=K_MIN_DB, DEC_QUANT_DB=DEC_QUANT_DB,
                              DEC_QUANT_LPIPS=DEC_QUANT_LPIPS, MIXED_DB=MIXED_DB, ROT_TOL=ROT_TOL, GROUPS=list(GROUPS)))

    def fail(msg, void=True):
        print(f"{now()} FATAL: {msg}", file=sys.stderr, flush=True)
        if void and out.is_dir():          # void = a control failed -> recorded; other failures (inputs, stored asserts) write nothing
            res.update(void=void, void_reason=msg, made=now(), runtime_s=round(time.time() - t_start, 1))
            res.setdefault("decision", dict(open_export_cycle=None, open_renderer_cycle=None, closed_mixed=None))
            wjson_atomic(out / "gap.json", res)
            wtext_atomic(out / "summary.txt", f"c31 viewer loss split  made {res['made']}  VOID / FAILED: {msg}\n")
        sys.exit(1)

    if not out.is_dir():
        print(f"{now()} FATAL: output dir missing: {out}", file=sys.stderr, flush=True); sys.exit(1)
    poses_f = C22 / "poses.json"; gv_f = capd / f"gv_{capd.name}.json"; cap_f = capd / "capture.json"
    for p in (gs, poses_f, gv_f, cap_f):
        if not p.is_file():
            fail(f"missing input {p}", void=False)
    cap = json.loads(cap_f.read_text()); gv = json.loads(gv_f.read_text())
    spz = Path(cap["spz"])
    if not spz.is_file():
        fail(f"exported viewer file missing: {spz}", void=False)
    if Path(cap.get("gaussians") or "").resolve() != gs.resolve():
        fail(f"capture.json gaussians {cap.get('gaussians')} != {gs}", void=False)
    if sha(poses_f) != cap["poses_sha256"]:
        fail("poses.json changed since the c22 capture", void=False)
    spz_sha = sha(spz)
    if spz_sha != cap["spz_sha256"]:
        fail(f"{spz} sha256 {spz_sha} != the captured file {cap['spz_sha256']}", void=False)
    P = json.loads(poses_f.read_text()); pz = {p["id"]: p for p in P["poses"]}
    pids = [i for i in cap["pose_ids"] if pz[i]["kind"] == "photo"]
    if len(pids) != 24:
        fail(f"{len(pids)} photo poses, expected 24", void=False)
    for i in pids:
        if not (capd / f"{i}.png").is_file() or not Path(pz[i]["photo"]).is_file():
            fail(f"missing capture or photo for {i}", void=False)
    st = gv["mean"]
    res["inputs"] = dict(gaussians=str(gs), spz=str(spz), spz_sha256=spz_sha, spz_bytes=spz.stat().st_size, spz_meta=cap.get("spz_meta"),
                         captures=str(capd), capture_made=cap["made"], stored_gv=str(gv_f), stored_gv_made=gv["made"], poses=str(poses_f),
                         poses_sha256=cap["poses_sha256"], pose_ids=pids)
    res["stored"] = {k: st[k] for k in ("gsplat_vs_photo_lpips", "gsplat_vs_photo_psnr", "spark_vs_photo_lpips", "spark_vs_photo_psnr",
                                         "spark_vs_gsplat_psnr_photo")}

    # ---- CPU: original params, decode, bound check
    os.environ["R_NO_ISP"] = "1"
    import torch
    if not torch.cuda.is_available():
        fail("CUDA not available", void=False)
    ck = torch.load(gs, map_location="cpu", weights_only=False)
    pr = {k: v.double().numpy() for k, v in ck["params"].items()}
    op = pr["opacities"].reshape(-1)
    orig = dict(means=pr["means"], log_s=pr["scales"].copy(), alpha=1 / (1 + np.exp(-op)), sh0=pr["sh0"][:, 0, :], shN=pr["shN"],
                quat=pr["quats"] / np.linalg.norm(pr["quats"], axis=1, keepdims=True))
    N = len(orig["means"])
    al32 = 1 / (1 + np.exp(-ck["params"]["opacities"].float().numpy().reshape(-1)))
    idx = np.nonzero(al32 * 255 + 0.5 >= 1)[0]                          # r_export / gsm_walk2_export alpha cut (float32 as there)
    t0 = time.time(); dec = decode_spz(spz); log(f"decoded {spz.name}: n {dec['n']} deg {dec['deg']} frac {dec['frac_bits']} in {time.time() - t0:.1f} s")
    meta_n = (cap.get("spz_meta") or {}).get("full", {}).get("n")
    if dec["n"] != len(idx) or (meta_n is not None and dec["n"] != meta_n):
        fail(f"decoded n {dec['n']} != alpha-cut set {len(idx)} / export meta n {meta_n}")
    if dec["deg"] != int(ck["sh_degree"]):
        fail(f"spz SH degree {dec['deg']} != map {ck['sh_degree']}")
    f32 = {k: v.float().numpy() for k, v in ck["params"].items()}                  # encoder input was float32
    bok, btab = bound_check(dec, f32["means"][idx], f32["sh0"][idx, 0, :], f32["shN"][idx], f32["opacities"].reshape(-1)[idx],
                            f32["scales"][idx], f32["quats"][idx])
    res["decoder_check"] = dict(ok=bok, n_decoded=dec["n"], n_trained=N, n_alpha_cut=int(N - len(idx)), groups=btab, raw_bytes=dec["raw_bytes"])
    log("decoder bound check", "PASS" if bok else "FAIL", json.dumps(btab))
    if not bok:
        fail("decoder bound check failed (decoded values outside the quantisation half-step)")

    # ---- GPU renders
    import cv2, lpips
    import r_v2 as V
    from common import REC_IMG, cams, vmask
    kf, _, K, (W, H), c0 = cams()
    if (W, H) != (P["W"], P["H"]) or np.abs(np.array(P["K"]) - K).max() >= 1e-5:
        fail("camera size / K differs from poses.json", void=False)
    vm = vmask(c0, W, H); dev = "cuda"
    mt = torch.from_numpy(vm).float().to(dev)[..., None]
    lp = lpips.LPIPS(net="alex", verbose=False).to(dev)
    ld = lambda f: torch.from_numpy(cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2RGB)).float().div(255).to(dev)  # noqa: E731

    def psnr(x, y, mk=None):                                     # = r_gv.score psnr
        se = ((x - y) ** 2).mean(-1); mse = float(se.mean() if mk is None else (se * mk[..., 0]).sum() / mk.sum())
        return 100.0 if mse <= 0 else min(100.0, -10 * float(np.log10(mse)))

    def vs_photo(x, g):                                          # = r_gv.score vs_photo (unrounded)
        xm = x * mt + g * (1 - mt)
        with torch.no_grad():
            l = float(lp(xm.permute(2, 0, 1)[None] * 2 - 1, g.permute(2, 0, 1)[None] * 2 - 1))
        return dict(lpips=l, psnr=psnr(x, g, mt))

    q8 = lambda x: (x.clamp(0, 1) * 255 + 0.5).to(torch.uint8).float() / 255  # noqa: E731
    photos = {i: ld(pz[i]["photo"]) for i in pids}
    caps = {i: ld(capd / f"{i}.png") for i in pids}
    vmats = {i: np.linalg.inv(np.array(pz[i]["T"], float)) for i in pids}
    mp = V.Map(str(gs)); res["map_info"] = mp.info
    if (mp.W, mp.H) != (W, H) or mp.n != N:
        fail("map size / count mismatch", void=False)
    A_t = dict(m=mp.m, q=mp.q, s=mp.s, o=mp.o, sh=mp.sh)

    def set_params(p):
        mp.m = torch.from_numpy(p["means"]).float().to(dev).contiguous(); mp.q = torch.from_numpy(p["quats"]).float().to(dev).contiguous()
        mp.s = torch.from_numpy(p["scales"]).float().to(dev).contiguous(); mp.o = torch.from_numpy(p["opacities"]).float().to(dev).contiguous()
        mp.sh = torch.from_numpy(p["sh"]).float().to(dev).contiguous()

    def render_all():
        return {i: mp.render(vmats[i], K, ed=False)[0].clamp(0, 1) for i in pids}

    def mean_scores(ims):
        per = {i: vs_photo(ims[i], photos[i]) for i in pids}
        return dict(lpips=float(np.mean([per[i]["lpips"] for i in pids])), psnr=float(np.mean([per[i]["psnr"] for i in pids]))), per

    def img2img(xa, xb):
        v = [psnr(xa[i], xb[i]) for i in pids]
        return dict(mean=float(np.mean(v)), min=float(np.min(v)), per_pose=dict(zip(pids, [round(x, 4) for x in v])))

    # A
    imA = render_all(); sA, perA = mean_scores(imA)
    log(f"A gsplat trained: LPIPS {sA['lpips']:.5f} (stored {st['gsplat_vs_photo_lpips']}) PSNR {sA['psnr']:.4f} (stored {st['gsplat_vs_photo_psnr']})")
    res["A"] = dict(mean=sA, per_pose=perA)
    if abs(sA["psnr"] - st["gsplat_vs_photo_psnr"]) > STORED_TOL_DB or abs(sA["lpips"] - st["gsplat_vs_photo_lpips"]) > STORED_TOL_LPIPS:
        fail("A does not reproduce the stored c22 gsplat numbers", void=False)
    # C
    sC, perC = mean_scores(caps)
    log(f"C Spark captures: LPIPS {sC['lpips']:.5f} (stored {st['spark_vs_photo_lpips']}) PSNR {sC['psnr']:.4f} (stored {st['spark_vs_photo_psnr']})")
    res["C"] = dict(mean=sC, per_pose=perC)
    if abs(sC["psnr"] - st["spark_vs_photo_psnr"]) > STORED_TOL_DB or abs(sC["lpips"] - st["spark_vs_photo_lpips"]) > STORED_TOL_LPIPS:
        fail("C does not reproduce the stored c22 spark numbers", void=False)
    imA8 = {i: q8(imA[i]) for i in pids}

    # K (all groups restored) - the gate's control
    set_params(build_variant(orig, dec, idx, set(GROUPS))); imK = render_all()
    kk = img2img(imA, imK)
    res["control_K"] = {"min_psnr_db": kk["min"], "mean_psnr_db": kk["mean"], "pass": bool(kk["min"] >= K_MIN_DB),
                        "rule": f"min over the 24 poses >= {K_MIN_DB} dB (float renders, full frame)"}
    log(f"K all restored vs A: min {kk['min']:.2f} dB mean {kk['mean']:.2f} dB -> {'PASS' if res['control_K']['pass'] else 'FAIL'}")
    del imK
    if not res["control_K"]["pass"]:
        fail(f"control K failed: all-restored vs A min {kk['min']:.2f} dB < {K_MIN_DB}")

    # B
    set_params(build_variant(orig, dec, idx, set())); imB = render_all(); sB, perB = mean_scores(imB)
    imB8 = {i: q8(imB[i]) for i in pids}
    log(f"B decoded viewer file: LPIPS {sB['lpips']:.5f} PSNR {sB['psnr']:.4f}")
    res["B"] = dict(mean=sB, per_pose=perB)
    res["image_to_image"] = dict(A_B=img2img(imA, imB), B_C=img2img(imB8, caps), A_C=img2img(imA8, caps),
                                 rule="full-frame PSNR; A-B float renders; anything vs C both 8-bit (r_gv rounding)",
                                 A_C_stored_spark_vs_gsplat_photo=st.get("spark_vs_gsplat_psnr_photo"))
    log(f"image to image: A-B {res['image_to_image']['A_B']['mean']:.2f} dB, B-C {res['image_to_image']['B_C']['mean']:.2f} dB, "
        f"A-C {res['image_to_image']['A_C']['mean']:.2f} dB (stored A-C {st.get('spark_vs_gsplat_psnr_photo')})")

    # one-at-a-time variants
    var = {}
    for g in GROUPS:
        t0 = time.time(); set_params(build_variant(orig, dec, idx, {g})); im = render_all(); s, _ = mean_scores(im)
        var[g] = dict(psnr=s["psnr"], lpips=s["lpips"], d_psnr_vs_B=s["psnr"] - sB["psnr"], d_lpips_vs_B=s["lpips"] - sB["lpips"],
                      img_psnr_vs_A=img2img(imA, im)["mean"], img_psnr_vs_B=img2img(imB, im)["mean"])
        log(f"variant {g:9s} restored: PSNR {s['psnr']:.4f} (d vs B {var[g]['d_psnr_vs_B']:+.4f}) LPIPS {s['lpips']:.5f} "
            f"(d {var[g]['d_lpips_vs_B']:+.5f}) | vs A {var[g]['img_psnr_vs_A']:.2f} dB | {time.time() - t0:.1f} s")
        del im
    res["variants"] = var
    mp.m, mp.q, mp.s, mp.o, mp.sh = A_t["m"], A_t["q"], A_t["s"], A_t["o"], A_t["sh"]

    # ---- decision (GATE.md DECISION RULE)
    q_db = sA["psnr"] - sB["psnr"]; q_lp = sB["lpips"] - sA["lpips"]
    r_db = sB["psnr"] - sC["psnr"]; r_lp = sC["lpips"] - sB["lpips"]
    exp_ = bool(q_db >= DEC_QUANT_DB or q_lp >= DEC_QUANT_LPIPS)
    mixed = bool((not exp_) and q_db < MIXED_DB and r_db < MIXED_DB)
    rend = bool((not exp_) and not mixed)
    ranked = sorted(GROUPS, key=lambda g: -var[g]["d_psnr_vs_B"])
    res["losses"] = dict(quant_db=q_db, quant_lpips=q_lp, renderer_db=r_db, renderer_lpips=r_lp, total_db=sA["psnr"] - sC["psnr"],
                         total_lpips=sC["lpips"] - sA["lpips"], sign="positive = loss (A better than B, B better than C)")
    res["decision"] = dict(open_export_cycle=exp_, open_renderer_cycle=rend, closed_mixed=mixed,
                           export_target_groups_ranked=ranked if exp_ else None,
                           groups_ranked_by_recovered_db=[(g, round(var[g]["d_psnr_vs_B"], 4), round(var[g]["d_lpips_vs_B"], 5)) for g in ranked],
                           rule=f"open_export_cycle iff quant_db >= {DEC_QUANT_DB} or quant_lpips >= {DEC_QUANT_LPIPS}; otherwise closed_mixed iff "
                                f"quant_db < {MIXED_DB} and renderer_db < {MIXED_DB}, else open_renderer_cycle (exactly one is true)")
    res["void"] = False
    res["runtime_s"] = round(time.time() - t_start, 1); res["made"] = now()
    res["peak_gpu_mem_gb"] = round(torch.cuda.max_memory_allocated() / 2 ** 30, 2)
    res["env"] = dict(torch=torch.__version__, gsplat=__import__("gsplat").__version__, gpu=torch.cuda.get_device_name(0), R_NO_ISP="1")
    wjson_atomic(out / "gap.json", res)
    L = res["losses"]; ii = res["image_to_image"]
    lines = [f"c31 viewer loss split (base_s0, 24 GV photo poses)  made {res['made']}  runtime {res['runtime_s']} s  ({Path(__file__).name})",
             f"inputs: {spz.name} (sha {spz_sha[:12]}, {dec['n']} of {N} Gaussians), captures {capd}",
             f"decoder bound check PASS; control K all-restored vs A min {kk['min']:.2f} dB (>= {K_MIN_DB}) PASS",
             f"vs photo  A gsplat trained : LPIPS {sA['lpips']:.5f} PSNR {sA['psnr']:.4f}  (stored {st['gsplat_vs_photo_lpips']} / {st['gsplat_vs_photo_psnr']})",
             f"          B gsplat decoded : LPIPS {sB['lpips']:.5f} PSNR {sB['psnr']:.4f}",
             f"          C Spark capture  : LPIPS {sC['lpips']:.5f} PSNR {sC['psnr']:.4f}  (stored {st['spark_vs_photo_lpips']} / {st['spark_vs_photo_psnr']})",
             f"quantisation loss (A->B): {q_db:+.4f} dB, {q_lp:+.5f} lpips | renderer loss (B->C): {r_db:+.4f} dB, {r_lp:+.5f} lpips",
             f"image to image PSNR: A-B {ii['A_B']['mean']:.2f} (min {ii['A_B']['min']:.2f}), B-C {ii['B_C']['mean']:.2f}, A-C {ii['A_C']['mean']:.2f} dB",
             "variant (one group restored)  PSNR      dPSNR vs B  LPIPS     dLPIPS vs B  img vs A"]
    for g in ranked:
        v = var[g]
        lines.append(f"  {g:10s}                  {v['psnr']:.4f}  {v['d_psnr_vs_B']:+.4f}     {v['lpips']:.5f}  {v['d_lpips_vs_B']:+.5f}     {v['img_psnr_vs_A']:.2f}")
    d = res["decision"]
    lines.append(f"DECISION: open_export_cycle={d['open_export_cycle']} open_renderer_cycle={d['open_renderer_cycle']} closed_mixed={d['closed_mixed']}"
                 f" (quant >= {DEC_QUANT_DB} dB or >= {DEC_QUANT_LPIPS} lpips -> export; both < {MIXED_DB} dB -> mixed)")
    wtext_atomic(out / "summary.txt", "\n".join(lines) + "\n")
    print("\n".join(lines), flush=True)


if __name__ == "__main__":
    main()
