"""walk2 viewer compare (121801): GPU slot holder, true gsplat renders of the 12 fixed views, and metrics. No training.

  python gsm_walk2_compare.py hold [MAX_MIN]   wait for a gap between other GPU / heavy jobs (same test as appear/run_e1.sh wait_free:
                                               no nvidia compute app, no gsm_*.py / train / ffs python), take ~/scanner/gpu.lock, write
                                               <site>/view_compare/_slot_open, keep the slot (this process also makes other queues wait)
                                               until _slot_release appears or MAX_MIN (default 30) minutes pass
  python gsm_walk2_compare.py true             (inside the slot) render the 12 views with gsplat rasterization_2dgs, same call as
                                               gsm_train eval (SH 3, near .02, far 20, black bg) -> true_vXX.png; and the old web
                                               approximation (3DGS, 3rd scale 1e-4, SH 0, = stills.py r3dflat) -> gflat_vXX.png
  python gsm_walk2_compare.py page             view_compare.html (gsm_walk2_page.py: blind A/B per view, Spark splats vs mesh)
  python gsm_walk2_compare.py metrics          PSNR / SSIM / LPIPS(alex, CPU) of every <variant>_vXX.png vs true_vXX.png (full frame)
                                               and vs photo_vXX.png (on-path views, eroded valid-pixel mask as gsm_train eval)
Inputs (views.json, photos) from gsm_walk2_export.py. Outputs in <site>/view_compare/.
"""
import json, os, re, socket, subprocess, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "gsplat"))
V2 = Path.home() / "scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2"
GS = V2 / "ffsonly_ba2/b/gs/gaussians.pt"
DUMP = V2 / "ba_partners2/run/dump_ba"
VC = Path("/mnt/c/Users/a3162/scan3d_handoff/site/view_compare")
PAT = re.compile(r"gsm_[a-z0-9_]+\.py|train|ffs[a-z0-9_]*\.py|kf_ba|plane_diag|appear/a[0-9]")


def busy():
    g = subprocess.run(["nvidia-smi", "--query-compute-apps=pid", "--format=csv,noheader"], capture_output=True, text=True).stdout.split()
    me = {os.getpid(), os.getppid()}
    out = subprocess.run(["pgrep", "-af", "python"], capture_output=True, text=True).stdout.splitlines()
    heavy = [l for l in out if PAT.search(l) and int(l.split()[0]) not in me and "gsm_walk2_compare.py" not in l]
    return len(g), heavy


def hold(max_min=30.0):
    import gpu_guard
    t0 = time.time()
    while True:
        g, h = busy()
        if g == 0 and not h:
            break
        print(time.strftime("%T"), "waiting: gpu apps", g, "heavy", [x[:90] for x in h], flush=True); time.sleep(20)
    print(time.strftime("%F %T"), "gap found after", round(time.time() - t0), "s", flush=True)
    (VC / "_slot_release").unlink(missing_ok=True)
    with gpu_guard.job("walk2 compare slot (true renders + headless browser shots)", torch_cap=False):
        (VC / "_slot_open").write_text(json.dumps(dict(pid=os.getpid(), host=socket.gethostname(), time=time.strftime("%F %T"))))
        t1 = time.time()
        while not (VC / "_slot_release").exists() and time.time() - t1 < max_min * 60:
            time.sleep(3)
        (VC / "_slot_open").unlink(missing_ok=True)
    print(time.strftime("%F %T"), "slot released after", round(time.time() - t1), "s", flush=True)


def true():
    assert (VC / "_slot_open").exists(), "run inside the slot (hold)"
    import cv2, torch
    import gpu_guard
    gpu_guard.cap_torch()
    from gsplat import rasterization, rasterization_2dgs
    vj = json.load(open(VC / "views.json")); W, H = vj["W"], vj["H"]
    ck = torch.load(GS, weights_only=False)
    p = {k: v.cuda() for k, v in ck["params"].items()}
    K = torch.tensor(vj["K"]).float().cuda()[None]
    qn = torch.nn.functional.normalize(p["quats"], dim=-1); sc = torch.exp(p["scales"]); op = torch.sigmoid(p["opacities"])
    shs = torch.cat([p["sh0"], p["shN"]], 1); scf = sc.clone(); scf[:, 2] = 1e-4
    t0 = time.time(); rows = []
    with torch.no_grad():
        for v in vj["views"]:
            vm = torch.from_numpy(np.linalg.inv(np.array(v["T"]))).float().cuda()[None]
            r = rasterization_2dgs(p["means"], qn, sc, op, shs, vm, K, W, H, sh_degree=ck["sh_degree"], render_mode="RGB+ED", near_plane=0.02, far_plane=20.0)
            a = r[0][0, ..., :3].clamp(0, 1).cpu().numpy()
            rc, _, _ = rasterization(p["means"], qn, scf, op, p["sh0"], vm, K, W, H, sh_degree=0, near_plane=0.02, far_plane=20.0, packed=False)
            b = rc[0].clamp(0, 1).cpu().numpy()
            for tag, im in (("true", a), ("gflat", b)):
                cv2.imwrite(str(VC / f"{tag}_{v['id']}.png"), cv2.cvtColor((im * 255 + 0.5).astype(np.uint8), cv2.COLOR_RGB2BGR))
            rows.append(v["id"])
    json.dump(dict(made=time.strftime("%F %T"), gaussians=str(GS), sh_degree=ck["sh_degree"], n=len(p["means"]),
                   call="rasterization_2dgs(sh 3, RGB+ED, near .02, far 20, bg black) = gsm_train eval; gflat = rasterization 3DGS scale_z 1e-4 SH0",
                   views=rows, runtime_s=round(time.time() - t0, 1)), open(VC / "true.json", "w"), indent=1)
    print("true renders", rows, round(time.time() - t0, 1), "s", flush=True)


def metrics():
    import cv2, torch, lpips
    torch.set_num_threads(4)
    from gsm_train import ssim
    import gsm_rjudge as rj
    vj = json.load(open(VC / "views.json"))
    cams = np.load(DUMP / "cams.npz"); W, H = vj["W"], vj["H"]
    vmask = torch.from_numpy(rj.vmask(cams, W, H)).float()[..., None]
    lp = lpips.LPIPS(net="alex", verbose=False)
    ld = lambda f: torch.from_numpy(cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2RGB)).float() / 255   # noqa: E731
    def m(x, y, mk=None):
        if mk is None: mk = torch.ones_like(x[..., :1])
        mse = (mk * (x - y) ** 2).sum() / (mk.sum() * 3)
        xm = (x * mk + y * (1 - mk)).permute(2, 0, 1)[None]; yy = y.permute(2, 0, 1)[None]
        with torch.no_grad():
            l = float(lp(xm * 2 - 1, yy * 2 - 1))
        return dict(psnr=round(float(-10 * torch.log10(mse)), 2), ssim=round(float(ssim(xm, yy)), 4), lpips=round(l, 4))
    variants = sorted({f.name.split("_v")[0] for f in VC.glob("*_v[0-9][0-9].png")} - {"true", "photo"})
    res = dict(made=time.strftime("%F %T"), views=[], variants=variants,
               method="vs true: full frame (all 960x540 px), true = gsplat 2DGS (gsm_train eval call). vs photo: on-path views only, eroded "
                      "valid-pixel mask (gsm_train eval), photo = training target png (these views were in training). LPIPS alex on CPU, "
                      "masked composite like gsm_train eval.")
    for v in vj["views"]:
        t = ld(VC / f"true_{v['id']}.png"); ph = VC / f"photo_{v['id']}.png"; g = ld(ph) if ph.exists() else None
        row = dict(id=v["id"], kind=v["kind"], kf=v["kf"], vs_true={}, vs_photo={})
        if g is not None: row["vs_photo"]["true"] = m(t, g, vmask)
        for va in variants:
            f = VC / f"{va}_{v['id']}.png"
            if not f.exists(): continue
            x = ld(f); row["vs_true"][va] = m(x, t)
            if g is not None: row["vs_photo"][va] = m(x, g, vmask)
        res["views"].append(row); print(v["id"], json.dumps(row["vs_true"]), flush=True)
    summ = {}
    for va in variants + ["true"]:
        for kind in ("on", "off", "all"):
            for ref in ("vs_true", "vs_photo"):
                vals = [r[ref][va] for r in res["views"] if va in r[ref] and (kind == "all" or r["kind"] == kind)]
                if vals:
                    summ.setdefault(va, {})[f"{ref}_{kind}"] = {k: round(float(np.mean([x[k] for x in vals])), 4 if k != "psnr" else 2) for k in ("psnr", "ssim", "lpips")} | {"n": len(vals)}
    res["summary"] = summ
    json.dump(res, open(VC / "metrics.json", "w"), indent=1)
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    c = sys.argv[1]
    if c == "hold": hold(float(sys.argv[2]) if len(sys.argv) > 2 else 30.0)
    elif c == "true": true()
    elif c == "metrics": metrics()
    elif c == "page":
        sys.path.insert(0, str(HERE)); import gsm_walk2_page; gsm_walk2_page.page(VC)
