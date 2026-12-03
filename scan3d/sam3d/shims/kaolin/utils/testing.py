# Minimal stand-in for kaolin.utils.testing.check_tensor (only symbol SAM 3D's flexicubes uses).
# kaolin has no wheel for torch 2.11/cu128; building it just for this shape check is not worth it.
def check_tensor(tensor, shape=None, dtype=None, device=None, throw=True):
    ok = True
    if shape is not None:
        if tensor.dim() != len(shape):
            ok = False
        else:
            for a, b in zip(tensor.shape, shape):
                if b is not None and a != b:
                    ok = False
    if dtype is not None and tensor.dtype != dtype:
        ok = False
    if device is not None and tensor.device != device:
        ok = False
    if not ok and throw:
        raise ValueError(f"check_tensor failed: {tuple(tensor.shape)} vs {shape}")
    return ok
