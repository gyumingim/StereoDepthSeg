"""Minimal multi-node GLB writer/reader for compo (unlit textured triangle meshes, one image per mesh, raw image bytes embedded)."""
import json, struct

import cv2
import numpy as np


def write(path, meshes):
    """meshes: list of dict(name, V (n,3) f32, F (m,3) u32, UV (n,2) f32, img_bytes, mime)."""
    blob = bytearray(); bvs, accs, gm, nodes, mats, texs, imgs = [], [], [], [], [], [], []

    def add(data, target=None):
        while len(blob) % 4:
            blob.append(0)
        off = len(blob); blob.extend(data); bv = dict(buffer=0, byteOffset=off, byteLength=len(data))
        if target:
            bv["target"] = target
        bvs.append(bv); return len(bvs) - 1
    for i, m in enumerate(meshes):
        V = np.ascontiguousarray(m["V"], np.float32); F = np.ascontiguousarray(m["F"], np.uint32); UV = np.ascontiguousarray(m["UV"], np.float32)
        a_v = len(accs); accs.append(dict(bufferView=add(V.tobytes(), 34962), componentType=5126, count=len(V), type="VEC3", min=V.min(0).tolist(), max=V.max(0).tolist()))
        a_t = len(accs); accs.append(dict(bufferView=add(UV.tobytes(), 34962), componentType=5126, count=len(UV), type="VEC2"))
        a_i = len(accs); accs.append(dict(bufferView=add(F.tobytes(), 34963), componentType=5125, count=F.size, type="SCALAR"))
        imgs.append(dict(bufferView=add(m["img_bytes"]), mimeType=m["mime"])); texs.append(dict(source=len(imgs) - 1, sampler=0))
        mats.append(dict(name=m["name"], pbrMetallicRoughness=dict(baseColorTexture=dict(index=len(texs) - 1), metallicFactor=0.0, roughnessFactor=1.0),
                         doubleSided=True, extensions={"KHR_materials_unlit": {}}))
        gm.append(dict(name=m["name"], primitives=[dict(attributes=dict(POSITION=a_v, TEXCOORD_0=a_t), indices=a_i, material=len(mats) - 1)]))
        nodes.append(dict(name=m["name"], mesh=len(gm) - 1, extras=m.get("extras", {})))
    j = dict(asset=dict(version="2.0", generator="compo_20261129 glb.py"), extensionsUsed=["KHR_materials_unlit"], scene=0,
             scenes=[dict(nodes=list(range(len(nodes))))], nodes=nodes, meshes=gm, materials=mats, textures=texs, images=imgs,
             samplers=[dict(magFilter=9729, minFilter=9987, wrapS=33071, wrapT=33071)], accessors=accs, bufferViews=bvs, buffers=[dict(byteLength=len(blob))])
    js = json.dumps(j).encode()
    js += b" " * ((4 - len(js) % 4) % 4)
    while len(blob) % 4:
        blob.append(0)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(blob)))
        f.write(struct.pack("<II", len(js), 0x4E4F534A)); f.write(js); f.write(struct.pack("<II", len(blob), 0x004E4942)); f.write(blob)


def read(path):
    """-> list of dict(name, V, F, UV, tex BGR uint8)."""
    b = open(path, "rb").read(); jl = struct.unpack("<I", b[12:16])[0]; j = json.loads(b[20:20 + jl]); bl = b[20 + jl + 8:]
    bv = j["bufferViews"]
    def g(i):
        v = bv[i]; return bl[v.get("byteOffset", 0):v.get("byteOffset", 0) + v["byteLength"]]
    def acc(i, dt, n):
        a = j["accessors"][i]; return np.frombuffer(g(a["bufferView"]), dt).reshape(-1, n)
    out = []
    for node in j["nodes"]:
        m = j["meshes"][node["mesh"]]["primitives"][0]; mat = j["materials"][m["material"]]
        ti = mat["pbrMetallicRoughness"]["baseColorTexture"]["index"]; im = j["images"][j["textures"][ti]["source"]]
        out.append(dict(name=node["name"], V=acc(m["attributes"]["POSITION"], np.float32, 3).astype(np.float64),
                        UV=acc(m["attributes"]["TEXCOORD_0"], np.float32, 2), F=acc(m["indices"], np.uint32, 3).astype(np.int64),
                        tex=cv2.imdecode(np.frombuffer(g(im["bufferView"]), np.uint8), 1)))
    return out


def raw_image_of_single(path):
    """raw image bytes + mime of a single-mesh GLB (the baseline w9 GLB): image = bufferView 3 (gsm_eval2.load_mesh layout)."""
    b = open(path, "rb").read(); jl = struct.unpack("<I", b[12:16])[0]; j = json.loads(b[20:20 + jl]); bl = b[20 + jl + 8:]
    im = j["images"][0]; v = j["bufferViews"][im["bufferView"]]
    return bl[v.get("byteOffset", 0):v.get("byteOffset", 0) + v["byteLength"]], im.get("mimeType", "image/jpeg")
