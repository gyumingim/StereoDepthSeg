#!/usr/bin/env python3
"""room1 phase C (2026-12-04 pm): fill never-seen shell texels. GPU (one job), objclear_env.
  input  : OUT/tex_closed_v2_bleedfix/sXX_rgba.png (alpha 0 = never seen), surface polygon mask from surfaces_closed_v2.npz.
  holes  : inside polygon & alpha 0, dilated 4 px (border texels of seen areas are often mixed); seen texels outside the dilation kept as is.
  method : per surface
           - 'fallback' if hole share > 0.85 or surface narrower than 256 texels (closure / user-hint walls, ceiling): dominant colour = median
             of seen texels of the same surface (or of all seen texels of that type if < 2 % seen) + mild noise (std and 6-px blur matched to the
             seen texture's high-pass), then blended in.
           - 'objectclear' otherwise: ObjectClear (jixin0101/ObjectClear fp16, SDXL-inpainting based, NTU S-Lab License 1.0 = non-commercial
             research only) on 512x512 tiles, stride 384, raised-cosine feathered blend; hole pixels pre-filled with the dominant colour (the
             model removes an 'object' = flat patch). Up to 3 passes: a tile is run only if its hole share is <= 0.6 (huge holes -> hallucination),
             filled texels count as known in the next pass. Hole texels still empty after 3 passes -> fallback fill (counted separately).
           steps 20, guidance 2.5 (repo default), seed 42, fp16, AGF on.
Out: OUT/tex_closed_v2_v3/sXX_rgba.png (+ _src.png = which method filled each texel: 0 seen, 1 objectclear, 2 fallback), texture_closed_v2_v3.json,
     site/room1/shell_v3.glb.  Usage: objclear_env/bin/python r1_inpaint.py   (ONLY=2,3 to test)
"""
import json, os, sys, time
from pathlib import Path
import numpy as np
import cv2
sys.path.insert(0, str(Path(__file__).resolve().parent))
from r1_common import OUT, SITE, jdump  # noqa
from r1_texture import write_glb_tex  # noqa

SRC = OUT / "tex_closed_v2_bleedfix"; DST = OUT / "tex_closed_v2_v3"; SURF = OUT / "surfaces_closed_v2"
TILE = 512; STRIDE = 384; HMAX_TILE = 0.6; HMAX_SURF = 0.85; MINW = 256; PASSES = 3; DIL = 4
MODEL = "/home/system/scanner/models_dc/objectclear/ObjectClear"
rng = np.random.default_rng(0)


def fallback_fill(rgb, hole, seen, ref_pix, ref_hp):
    """dominant colour + noise matched to the seen texture's high-pass."""
    base = np.median(ref_pix, 0) if len(ref_pix) else np.array([200, 200, 200], float)
    sd = ref_hp if ref_hp is not None else 3.0
    nz = rng.normal(0, 1, rgb.shape[:2]).astype(np.float32); nz = cv2.GaussianBlur(nz, (0, 0), 6); nz *= sd / max(1e-6, nz.std())
    lum = np.clip(base[None, None, :] + nz[..., None], 0, 255)
    out = rgb.copy().astype(np.float32); out[hole] = lum[hole]
    return out


def hp_std(rgb, seen):
    if seen.sum() < 500:
        return None
    g = cv2.cvtColor(rgb.astype(np.uint8), cv2.COLOR_RGB2GRAY).astype(np.float32)
    hp = g - cv2.GaussianBlur(g, (0, 0), 6); return float(np.std(hp[cv2.erode(seen.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)]))


def main():
    t0 = time.time(); Sf = np.load(str(SURF) + ".npz"); info = json.loads((Path(str(SURF) + ".json")).read_text())
    tex = json.loads((OUT / "texture_closed_v2_bleedfix.json").read_text()); tst = {s["id"]: s for s in tex["surfaces"]}
    DST.mkdir(exist_ok=True); only = {int(x) for x in os.environ.get("ONLY", "").split(",") if x}
    # load all
    S = {}
    for r in info["surfaces"]:
        k = r["id"]; rgba = cv2.cvtColor(cv2.imread(str(SRC / f"s{k:02d}_rgba.png"), cv2.IMREAD_UNCHANGED), cv2.COLOR_BGRA2RGBA)
        m = Sf[f"s{k}_mask"]; inside = cv2.resize(m.astype(np.uint8), (rgba.shape[1], rgba.shape[0]), interpolation=cv2.INTER_NEAREST).astype(bool)
        seen0 = inside & (rgba[..., 3] > 0)
        hole = inside & ~cv2.erode(seen0.astype(np.uint8), np.ones((2 * DIL + 1, 2 * DIL + 1), np.uint8)).astype(bool) if seen0.any() else inside.copy()
        S[k] = dict(r=r, rgba=rgba, inside=inside, seen0=seen0, hole=hole)
    # type-level reference colours (for nearly unseen surfaces)
    typ_ref = {}
    for t in ("floor", "wall", "ceiling"):
        px = [S[k]["rgba"][S[k]["seen0"], :3] for k in S if S[k]["r"]["type"] == t and S[k]["seen0"].sum()]
        typ_ref[t] = np.concatenate(px).astype(float) if px else np.zeros((0, 3))
    pipe = None; rows = []; prims = []
    for k, d in S.items():
        if only and k not in only:
            continue
        t1 = time.time(); r = d["r"]; rgba = d["rgba"]; inside, seen0, hole = d["inside"], d["seen0"], d["hole"]
        Ht, Wt = inside.shape; hs0 = float(1 - seen0.sum() / max(1, inside.sum()))
        own = rgba[seen0 & ~hole, :3].astype(float)
        ref = own if seen0.sum() >= 0.02 * inside.sum() and len(own) > 200 else typ_ref[r["type"]]
        hp = hp_std(rgba[..., :3], seen0 & ~hole) if len(own) > 500 else None
        src = np.zeros((Ht, Wt), np.uint8); rgb = rgba[..., :3].astype(np.float32)
        # pre-fill holes and outside-polygon with dominant colour (+noise) = context for the model / final fallback
        pre = fallback_fill(rgb, hole | ~inside, seen0, ref, hp)
        method = "fallback" if (hs0 > HMAX_SURF or min(Ht, Wt) < MINW) else "objectclear"
        n_tiles = 0; tile_log = []
        if method == "objectclear":
            if pipe is None:
                import torch
                from PIL import Image
                sys.path.insert(0, "/home/system/scanner/ext/ObjectClear")
                from objectclear.pipelines import ObjectClearPipeline
                pipe = ObjectClearPipeline.from_pretrained_with_custom_modules(MODEL, torch_dtype=torch.float16, apply_attention_guided_fusion=True,
                                                                               variant="fp16").to("cuda")
                pipe.set_progress_bar_config(disable=True)
            import torch
            from PIL import Image
            cur = pre.copy(); todo = hole.copy()
            win1 = 0.5 - 0.5 * np.cos(2 * np.pi * (np.arange(TILE) + 0.5) / TILE); win = np.outer(win1, win1).astype(np.float32) + 1e-3
            for ps in range(PASSES):
                acc = np.zeros((Ht, Wt, 3), np.float32); wacc = np.zeros((Ht, Wt), np.float32)
                ys = list(range(0, max(1, Ht - TILE) + 1, STRIDE)) + ([Ht - TILE] if Ht > TILE and (Ht - TILE) % STRIDE else [])
                xs = list(range(0, max(1, Wt - TILE) + 1, STRIDE)) + ([Wt - TILE] if Wt > TILE and (Wt - TILE) % STRIDE else [])
                ran = 0
                for y0 in ys:
                    for x0 in xs:
                        y1, x1 = min(Ht, y0 + TILE), min(Wt, x0 + TILE)
                        th = todo[y0:y1, x0:x1]; ti = inside[y0:y1, x0:x1]
                        if not th.any():
                            continue
                        frac = th.sum() / max(1, ti.sum())
                        if frac > HMAX_TILE:
                            tile_log.append(dict(p=ps, y=y0, x=x0, frac=round(float(frac), 2), run=False)); continue
                        img = cur[y0:y1, x0:x1]; msk = th.astype(np.uint8) * 255
                        ph, pw = TILE - img.shape[0], TILE - img.shape[1]
                        if ph or pw:
                            img = cv2.copyMakeBorder(img, 0, ph, 0, pw, cv2.BORDER_REFLECT); msk = cv2.copyMakeBorder(msk, 0, ph, 0, pw, cv2.BORDER_CONSTANT, value=0)
                        g = torch.Generator(device="cuda").manual_seed(42)
                        res = pipe(prompt="remove the instance of object", image=Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)),
                                   mask_image=Image.fromarray(msk), generator=g, num_inference_steps=20, guidance_scale=2.5, height=TILE, width=TILE,
                                   return_attn_map=False).images[0]
                        out = np.asarray(res.resize((TILE, TILE)), np.float32)[: y1 - y0, : x1 - x0]
                        w = win[: y1 - y0, : x1 - x0]
                        acc[y0:y1, x0:x1] += out * w[..., None]; wacc[y0:y1, x0:x1] += w * th
                        ran += 1; tile_log.append(dict(p=ps, y=y0, x=x0, frac=round(float(frac), 2), run=True))
                upd = todo & (wacc > 1e-6)
                cur[upd] = acc[upd] / np.maximum(wacc[upd], 1e-6)[:, None]
                src[upd] = 1; todo &= ~upd; n_tiles += ran
                print(f"  s{k:02d} pass {ps} tiles {ran} filled {int(upd.sum())} left {int(todo.sum())}", flush=True)
                if not todo.any() or ran == 0:
                    break
            src[todo] = 2; rgb_out = cur
        else:
            src[hole] = 2; rgb_out = pre
        out = rgba.copy(); out[..., :3] = np.where(inside[..., None], np.clip(rgb_out, 0, 255), 0).astype(np.uint8); out[..., 3] = np.where(inside, 255, 0)
        cv2.imwrite(str(DST / f"s{k:02d}_rgba.png"), cv2.cvtColor(out, cv2.COLOR_RGBA2BGRA)); cv2.imwrite(str(DST / f"s{k:02d}_src.png"), src * 100)
        vis = out[..., :3]; ok, jpg = cv2.imencode(".jpg", vis[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
        cv2.imwrite(str(DST / f"s{k:02d}_vis.jpg"), vis[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
        V2 = Sf[f"s{k}_V2"]; F = Sf[f"s{k}_F"]; nv, nu = Sf[f"s{k}_mask"].shape
        if len(F):
            prims.append((Sf[f"s{k}_V"], np.stack([V2[:, 0] / nu, V2[:, 1] / nv], 1), F, jpg.tobytes(), f"s{k:02d}_{r['type']}"))
        n_in = max(1, int(inside.sum()))
        row = dict(id=k, type=r["type"], source=r.get("source"), area_m2=r["area_m2"], method=method, tex_wh=[Wt, Ht],
                   hole_share_before=round(hs0, 4), hole_share_dilated=round(float(hole.sum() / n_in), 4),
                   filled_objectclear=round(float((src == 1).sum() / n_in), 4), filled_fallback=round(float((src == 2).sum() / n_in), 4),
                   hole_share_after=0.0, n_tiles_run=n_tiles, tiles=tile_log, ref="own" if ref is own else f"all seen {r['type']}",
                   noise_std=round(hp, 2) if hp else None, sec=round(time.time() - t1, 1))
        # texture.json-compatible keys for r1_metrics
        row.update(seen_share=1.0, hole_share=0.0)
        rows.append(row); print({kk: v for kk, v in row.items() if kk != "tiles"}, flush=True)
    if not only:
        GLB = SITE / "room1" / "shell_v3.glb"; write_glb_tex(GLB, prims)
        A = np.array([r["area_m2"] for r in rows])
        def aw(key):
            return round(float((A * np.array([r[key] for r in rows])).sum() / A.sum()), 4)
        res = dict(made=time.strftime("%F %T"), script=__file__, inputs=[str(SRC), str(SURF) + ".npz", MODEL],
                   license="ObjectClear: NTU S-Lab License 1.0 (non-commercial research only) -> research use only",
                   params=dict(tile=TILE, stride=STRIDE, hmax_tile=HMAX_TILE, hmax_surf=HMAX_SURF, min_w=MINW, passes=PASSES, dil=DIL, steps=20, guidance=2.5, fp16=True),
                   area_weighted=dict(hole_before=aw("hole_share_before"), hole_dilated=aw("hole_share_dilated"), objectclear=aw("filled_objectclear"),
                                      fallback=aw("filled_fallback"), hole_after=0.0),
                   area_weighted_hole_share=0.0, surfaces=rows, glb=str(GLB), glb_mb=round(GLB.stat().st_size / 1e6, 1), runtime_s=round(time.time() - t0, 1))
        jdump(res, OUT / "texture_closed_v2_v3.json"); print("DONE", res["area_weighted"], res["runtime_s"], flush=True)


if __name__ == "__main__":
    main()
