#!/usr/bin/env python3
"""Export MoGe-3 ViT-L without the refiner to a darktable model folder.

usage: python export_moge3.py photo.jpg [--tokens N] [--out DIR]

Runs where MoGe is installed; darktable is not needed. Put DIR
in the folder that darktable's plugins/ai/models_path points to.
"""
import argparse
import json
import os
import sys
import types

os.environ["XFORMERS_DISABLED"] = "1"

# v3.py imports the sparse refiner (needs flex_gemm) at load time. We drop the
# refiner, so stand in an empty module for it.
stub = types.ModuleType("moge.model.modules.sparse_unet")
stub.Sparse3DUNet = None
sys.modules[stub.__name__] = stub

import numpy as np
import onnxruntime as ort
import torch
from PIL import Image, ImageOps
from moge.model.v3 import MoGeModel

ap = argparse.ArgumentParser()
ap.add_argument("photo")
ap.add_argument("--tokens", type=int, help="default: the model's maximum")
ap.add_argument("--out", default="moge3-vitl-normal", help="output folder")
a = ap.parse_args()

# warnings about disabled/ignored refiner weights are expected here
model = MoGeModel.from_pretrained("microsoft/moge-3-vitl",
                                  model_kwargs={"refiner": None}).eval()
model.onnx_compatible_mode = True
tokens = a.tokens or model.num_tokens_range[1]


# The tracing exporter writes a negative axis from movedim() into an invalid
# Transpose node. permute() with non-negative axes exports correctly.
def movedim(x, src, dst):
    order = list(range(x.dim()))
    order.insert(dst % x.dim(), order.pop(src % x.dim()))
    return x.permute(order)


torch.Tensor.movedim = movedim


class Export(torch.nn.Module):
    def __init__(self, m):
        super().__init__()
        self.m = m

    def forward(self, image):
        o = self.m.forward(image, tokens, refine_steps=0)
        return o["points"], o["normal"], o["mask"], o["metric_scale"]


def load(size):
    im = ImageOps.exif_transpose(Image.open(a.photo)).convert("RGB")
    im = im.resize(size, Image.LANCZOS)
    x = np.asarray(im, dtype=np.float32) / 255.0
    return torch.from_numpy(x.transpose(2, 0, 1)[None].copy())


out_dir = os.path.abspath(a.out)
os.makedirs(out_dir, exist_ok=True)
onnx_file = os.path.join(out_dir, "model.onnx")
names = ["points", "normal", "mask", "metric_scale"]

wrapper = Export(model).eval()
with torch.no_grad():
    torch.onnx.export(wrapper, (load((1024, 683)),), onnx_file,
                      input_names=["image"], output_names=names,
                      dynamic_axes={"image": {2: "height", 3: "width"},
                                    "points": {1: "height", 2: "width"},
                                    "normal": {1: "height", 2: "width"},
                                    "mask": {1: "height", 2: "width"}},
                      opset_version=17, dynamo=False)

with open(os.path.join(out_dir, "config.json"), "w") as f:
    json.dump({"id": "moge3-vitl-normal", "name": "MoGe-3 ViT-L (no refiner)",
               "description": "points, normals, mask", "task": "geometry",
               "backend": "onnx"}, f, indent=2)

# parity at two shapes the export did not see
sess = ort.InferenceSession(onnx_file, providers=["CPUExecutionProvider"])
for size in ((960, 720), (576, 1024)):
    x = load(size)
    with torch.no_grad():
        ref = wrapper(x)
    got = sess.run(names, {"image": x.numpy()})
    print(f"{size[0]}x{size[1]}")
    for name, r, g in zip(names, ref, got):
        r = r.numpy()
        if r.shape != g.shape:
            sys.exit(f"  FAIL {name}: shape {g.shape}, expected {r.shape}")
        diff = np.abs(r - g)
        print(f"  {name:13s} mean diff {diff.mean():.2e}  "
              f"99.9% {np.percentile(diff, 99.9):.2e}")

# The export has no antialiasing in the encoder resize, so the caller must
# downscale first. Compare against MoGe itself without the refiner
# (antialiased, photo at up to 3000 px), with its own focal/shift recovery on
# both sides.
im = ImageOps.exif_transpose(Image.open(a.photo)).convert("RGB")
if max(im.size) > 3000:
    im.thumbnail((3000, 3000), Image.LANCZOS)
aspect = im.width / im.height
grid = (round((tokens * aspect) ** 0.5), round((tokens / aspect) ** 0.5))


def common(o):
    """normal, depth / median depth and mask on one small grid"""
    m = o["mask"]
    z = torch.where(m, o["depth"] / o["depth"][m].median(), 0.0)
    f = lambda t: torch.nn.functional.interpolate(
        t[None].float(), size=(683, 1024), mode="nearest")[0]
    return f(o["normal"].permute(2, 0, 1)), f(z[None])[0], f(m[None])[0] > 0.5


model.onnx_compatible_mode = False
torch_forward = model.forward
ref = common(model.infer(load(im.size)[0], num_tokens=tokens, refine_steps=0))


def onnx_forward(image, *args, **kwargs):
    out = sess.run(names, {"image": image.float().numpy()})
    return {k: torch.from_numpy(v) for k, v in zip(names, out)}


print("export against MoGe on the full size photo (median / 95%)")
for size in (im.size, (grid[0] * 14, grid[1] * 14), (grid[0] * 16, grid[1] * 16)):
    model.forward = onnx_forward
    got = common(model.infer(load(size)[0], num_tokens=tokens, refine_steps=0))
    model.forward = torch_forward
    both = ref[2] & got[2]
    cos = torch.nn.functional.cosine_similarity(ref[0], got[0], dim=0)
    deg = torch.rad2deg(torch.acos(cos.clamp(-1, 1)))[both]
    rel = ((ref[1] - got[1]).abs() / ref[1].clamp(min=1e-3))[both]
    q = lambda t: "%.4g / %.4g" % (t.median(), t.quantile(0.95))
    print(f"  {size[0]}x{size[1]}: normals {q(deg)} deg, depth {q(rel)} relative, "
          f"mask agreement {(ref[2] == got[2]).float().mean():.4f}")
print("written to", out_dir)
