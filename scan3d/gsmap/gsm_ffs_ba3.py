#!/usr/bin/env python3
"""gsmap 2026-12-02: rebuild ALL FFS depth behind ffsonly_ba2/fused with the FINAL BA2 poses (ba_partners2), every other setting identical.

Why: ffsonly_ba2/fused = 332 non-target keyframes from ffsonly_ba/s4m (pairs2 + pairs3 + wide built on the older ba_partners poses,
wide partners not in that BA placed by VIO relative motion anchored on it) + target keyframes from ffs_relax (r15/r0 fused with
pairs2/pairs3 of ba_partners + relax pairs on BA2). Here every stage is re-run by calling the SAME functions with only the pose
source swapped to ba_partners2/poses_all.npz (VIO anchor re-anchored on BA2) and the judge run = ba_partners2/run.
Output only under OUT = gsmap_20261125_121801_v2/ffsonly_ba3 (new folder; nothing old is touched).

  ctrl   (GPU)  control: wide pairs of 3 keyframes with the OLD (ba_partners) poses via this wrapper -> OUT/ctrl_bap, compared to ffsonly_ba/wide
  p2     (GPU)  gsm_ba_partners.cmd_ffs2 (pairs2 plan, same partners) with BA2 poses -> OUT/ffs_pairs2/{pairs,s1}
  p3     (GPU)  gsm_ba_partners.cmd_ffs3 (pairs3 low tier, same partners) with BA2 poses -> OUT/ffs_pairs3/extra
  pfuse  (CPU)  gsm_ba_partners.cmd_fuse body (P2 fuse -> s12, P3 fuse -> s12_L) with run = BA2/run
  wprep  (CPU)  gsm_ffsonly_ba.cmd_prep (same wide partner frames as ffs_4m/plan_4m.json) with BA2 poses -> OUT/plan_4m.json, wide_poses.npz
  wffs   (GPU)  gsm_ffsonly_ba.cmd_ffs -> OUT/wide
  s4m    (CPU)  gsm_ffsonly_ba.cmd_fuse --name s4m (gsm_ffs_fix3 fuse, judge BA2/run) -> OUT/s4m
  rfuse  (CPU)  gsm_ffs_relax.cmd_fuse with OLD = OUT, OUT = OUT/rx (rx/relax = links to ffs_relax/relax: those pairs were already
                computed with BA2 poses for keyframe and partner, identical computation) -> OUT/rx/r15, OUT/rx/r0
  combine(CPU)  gsm_ffs_relax.cmd_combine -> OUT/rx/s4m_r (non-target = OUT/s4m, target = r15 else r0)
  fused  (CPU)  gsm_ffs_relax.cmd_fused --name s4m_r --revert-idx 238,251,260,296 (same 4 reverted keyframes as ffsonly_ba2/fused) -> OUT/fused
"""
import argparse, json, os, sys, time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE.parent / "gsplat"))
if os.environ.get("FFS_ROOT"):
    sys.path.insert(0, os.environ["FFS_ROOT"])
import gsm_ba_partners as BP

V2 = BP.V2; BAP = V2 / "ba_partners"; BA2 = V2 / "ba_partners2"; OUT = V2 / "ffsonly_ba3"
REVERT = "238,251,260,296"      # = ffsonly_ba2/fused/info.json reverted_kf_frames 1849,1940,2006,2347 (kf idx)


def poses(src):
    P = np.load(src / "poses_all.npz")
    return {int(f): T for f, T in zip(P["frames"], P["T"])}


def use(src):
    """swap the pose source of every stage (BP.new_poses is what ffs2 / ffs3 / ffsonly_ba prep+ffs read)."""
    BP.new_poses = lambda: poses(src)


def setup_fo(out):
    import gsm_ffsonly_ba as FO
    FO.OUT = out; FO.P2N = OUT / "ffs_pairs2"; FO.P3N = OUT / "ffs_pairs3"; FO.RUNN = BA2 / "run"
    return FO


def setup_rx():
    import gsm_ffs_relax as RX
    RX.OLD = OUT; RX.OUT = OUT / "rx"; RX.TRAIN = OUT; setup_fo(OUT)
    return RX


def note(step, **kw):
    f = OUT / "ba3_steps.json"; d = json.loads(f.read_text()) if f.exists() else {}
    d[step] = dict(made=time.strftime("%F %T"), **kw); f.write_text(json.dumps(d, indent=1))


def cmd_ctrl(a):
    import gsm_ffsonly_ba as FO
    use(BAP); FO.OUT = OUT / "ctrl_bap"; FO.P2N = BAP / "ffs_pairs2"; FO.P3N = BAP / "ffs_pairs3"; FO.RUNN = BAP / "run"
    (OUT / "ctrl_bap").mkdir(parents=True, exist_ok=True)
    FO.cmd_prep(None)
    pj = OUT / "ctrl_bap" / "plan_4m.json"; d = json.loads(pj.read_text()); keep = sorted(d["plan"], key=int)[100:103]
    d["plan"] = {k: d["plan"][k] for k in keep}; pj.write_text(json.dumps(d))
    FO.cmd_ffs(None)
    res = {}
    for k in keep:
        n = np.load(OUT / "ctrl_bap" / "wide" / f"{int(k):05d}.npz"); o = np.load(V2 / "ffsonly_ba" / "wide" / f"{int(k):05d}.npz")
        zn, zo = n["Z"].astype(np.float32), o["Z"].astype(np.float32); m = np.isfinite(zn) & np.isfinite(zo)
        res[k] = dict(B_new=n["B"].tolist(), B_old=o["B"].tolist(), valid_new=float(np.isfinite(zn).mean()), valid_old=float(np.isfinite(zo).mean()),
                      valid_mask_agree=float((np.isfinite(zn) == np.isfinite(zo)).mean()), rel_med=float(np.median(np.abs(zn[m] / zo[m] - 1))) if m.any() else None)
    (OUT / "ctrl_bap" / "ctrl.json").write_text(json.dumps(res, indent=1)); print(json.dumps(res, indent=1))


def cmd_p2(a):
    use(BA2); BP.OUT = OUT; OUT.mkdir(parents=True, exist_ok=True); BP.cmd_ffs2(a); note("p2", poses=str(BA2 / "poses_all.npz"))


def cmd_p3(a):
    use(BA2); BP.OUT = OUT; BP.cmd_ffs3(a); note("p3", poses=str(BA2 / "poses_all.npz"))


def cmd_pfuse(a):
    import gsm_ffs_pairs2 as P2, gsm_ffs_pairs3 as P3
    P2.cmd_fuse(BP.ffs_args(run=BA2 / "run", out=OUT / "ffs_pairs2"))
    P3.cmd_fuse(BP.ffs_args(run=BA2 / "run", out=OUT / "ffs_pairs3", p2=OUT / "ffs_pairs2"))
    note("pfuse", run=str(BA2 / "run"))


def cmd_wprep(a):
    use(BA2); FO = setup_fo(OUT); FO.cmd_prep(a); note("wprep", poses=str(BA2 / "poses_all.npz"))


def cmd_wffs(a):
    use(BA2); FO = setup_fo(OUT); FO.cmd_ffs(a); note("wffs", poses=str(BA2 / "poses_all.npz"))


def cmd_s4m(a):
    FO = setup_fo(OUT); a.name = "s4m"; a.kscale = ""; FO.cmd_fuse(a); note("s4m", run=str(BA2 / "run"))


def cmd_rfuse(a):
    RX = setup_rx(); rd = RX.OUT / "relax"; rd.mkdir(parents=True, exist_ok=True)
    old_t = [int(f) for f in np.load(BA2 / "run/dump_ba/cams.npz")["kf"] if not (V2 / "ffsonly_ba" / "wide" / f"{int(f):05d}.npz").exists()]
    new_t = [int(f) for f in np.load(BA2 / "run/dump_ba/cams.npz")["kf"] if not (OUT / "wide" / f"{int(f):05d}.npz").exists()]
    assert old_t == new_t, "target keyframe set changed"
    for f in (V2 / "ffs_relax" / "relax").glob("*.npz"):
        if not (rd / f.name).exists():
            os.symlink(f, rd / f.name)
    RX.cmd_fuse(a); note("rfuse", relax_links=str(V2 / "ffs_relax" / "relax"), n_target=len(new_t))


def cmd_combine(a):
    RX = setup_rx(); RX.cmd_combine(a); note("combine")


def cmd_fused(a):
    RX = setup_rx(); a.name = "s4m_r"; a.drop = ""; a.revert_idx = REVERT; RX.cmd_fused(a); note("fused", revert_idx=REVERT)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["ctrl", "p2", "p3", "pfuse", "wprep", "wffs", "s4m", "rfuse", "combine", "fused"])
    a = ap.parse_args()
    if a.cmd in ("ctrl", "p2", "p3", "wffs"):
        import gpu_guard
        with gpu_guard.job("gsmap ffs_ba3 " + a.cmd, torch_cap=True):
            {"ctrl": cmd_ctrl, "p2": cmd_p2, "p3": cmd_p3, "wffs": cmd_wffs}[a.cmd](a)
    else:
        {"pfuse": cmd_pfuse, "wprep": cmd_wprep, "s4m": cmd_s4m, "rfuse": cmd_rfuse, "combine": cmd_combine, "fused": cmd_fused}[a.cmd](a)
