#!/usr/bin/env python3
"""mvsa_20261205: shrink a gsm_texture GLB to <= LIMIT bytes (default 80e6) by re-encoding ONLY its JPEG atlas (bufferView of images[0])
at the highest JPEG quality (95, 92, ..., 60) that fits. Geometry/UVs untouched.  python m_glb_shrink.py IN.glb OUT.glb [LIMIT]"""
import json, struct, sys

import cv2
import numpy as np


def main():
    inp, outp = sys.argv[1], sys.argv[2]; lim = float(sys.argv[3]) if len(sys.argv) > 3 else 80e6
    b = open(inp, "rb").read(); jl = struct.unpack("<I", b[12:16])[0]; J = json.loads(b[20:20 + jl]); bo = 20 + jl; bl = struct.unpack("<I", b[bo:bo + 4])[0]
    BIN = b[bo + 8:bo + 8 + bl]; iv = J["images"][0]["bufferView"]; bv = J["bufferViews"]
    img = cv2.imdecode(np.frombuffer(BIN[bv[iv].get("byteOffset", 0):bv[iv].get("byteOffset", 0) + bv[iv]["byteLength"]], np.uint8), cv2.IMREAD_COLOR)
    for q in (95, 92, 90, 88, 85, 82, 80, 75, 70, 65, 60):
        jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])[1].tobytes(); parts = []; blob = b""
        for k, v in enumerate(bv):
            data = jpg if k == iv else BIN[v.get("byteOffset", 0):v.get("byteOffset", 0) + v["byteLength"]]
            v2 = dict(v); v2["byteOffset"] = len(blob); v2["byteLength"] = len(data); parts.append(v2); blob += data + b"\0" * ((-len(data)) % 4)
        J2 = dict(J); J2["bufferViews"] = parts; J2["buffers"] = [{"byteLength": len(blob)}]
        js = json.dumps(J2).encode(); js += b" " * ((-len(js)) % 4)
        out = b"glTF" + struct.pack("<II", 2, 12 + 8 + len(js) + 8 + len(blob)) + struct.pack("<I", len(js)) + b"JSON" + js + struct.pack("<I", len(blob)) + b"BIN\0" + blob
        if len(out) <= lim:
            open(outp, "wb").write(out); print(json.dumps(dict(inp=inp, out=outp, jpeg_quality=q, bytes=len(out), atlas=list(img.shape[:2]))), flush=True); return
    sys.exit("does not fit")


if __name__ == "__main__":
    main()
