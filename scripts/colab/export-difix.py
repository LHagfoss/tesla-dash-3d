"""Difix as one ONNX file for `tdash enhance` on an NVIDIA GPU:
export-difix.py <model folder> <width> <height>, writes difix.onnx there.
In: `image` (and `photo`, for difix_ref), [1, 3, h, w] in -1..1. Out: `out`."""
import json
import sys
import time

import torch
from difix import Difix

folder, w, h = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
two = folder.rstrip("/").endswith("_ref")
model = Difix(folder, two).cuda().eval()
names = ["image", "photo"] if two else ["image"]
args = tuple(torch.rand(1, 3, h, w).cuda() * 2 - 1 for _ in names)
with torch.inference_mode():
    for _ in range(3):
        t = time.time()
        model(*args)
        torch.cuda.synchronize()
        print(f"torch: {time.time() - t:.3f} s")
out = folder + "/difix.onnx"
torch.onnx.export(
    model, args, out, input_names=names, output_names=["out"], opset_version=18, dynamo=True, external_data=True
)
json.dump({"width": w, "height": h}, open(folder + "/difix.json", "w"))
print("wrote", out)
