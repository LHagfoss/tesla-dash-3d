"""The second lesson (docs/decisions/0006): the quick model learns to do what
the slow one does, on the chase view.

  student.py <data> <difix folder> <teacher.pt> <out> <hours>

Writes `quick-look-*.jpg` (held-back chase views drawn, by the slow model,
by the quick one), `quick.pt` and `quick.onnx`."""
import json
import math
import os
import random
import sys
import time

import lpips
import torch
import torch.nn as nn
import torch.nn.functional as F
from common import Judge, Net, auto, blur, cut, film, half, put
from PIL import Image
from quick import Quick, export

DATA, DIFIX, PARTS, OUT, HOURS = *sys.argv[1:5], float(sys.argv[5])
LOT = 8
PIXEL, LOOKS, REAL, STEADY = 1.0, 1.0, 0.15, 2.0
torch.backends.cudnn.benchmark = True
torch.manual_seed(1), random.seed(1)



def toned(made, drawn):
    """The slow model's detail in the drawing's broad colours: it has
    a habit of tinting whole bands of the road brown or green."""
    off = blur(made.float(), 10) - blur(drawn.float(), 10)
    grey = off.mean(1, keepdim=True)
    return made - (off - grey) - 0.5 * blur(grey, 10)


chase = film(DATA, "chase")
# 30 s are held back, whatever the rate: chase.json says the moments.
when = json.load(open(f"{DATA}/chase.json"))
out = [i for i, t in enumerate(when) if 240 <= t < 270]
into = [i for i, t in enumerate(when) if not 239 <= t < 271]
if os.path.exists(f"{OUT}/taught.pt"):
    good = torch.load(f"{OUT}/taught.pt", weights_only=True)
else:
    net = Net(DIFIX, PARTS).cuda().eval()
    good = torch.empty_like(chase)
    begun = time.time()
    with torch.no_grad(), auto():
        for i in range(len(chase)):
            x = put([chase[i]])
            good[i] = toned(net(x), x).clamp(-1, 1).add(1).mul(127.5).round().byte()[0].cpu()
    del net
    torch.cuda.empty_cache()
    torch.save(good, f"{OUT}/taught.pt")
    print(f"the slow model's {len(chase)} pictures: {(time.time() - begun) / len(chase):.2f} s each", flush=True)

net = Quick().cuda().to(memory_format=torch.channels_last)
soft = Quick().cuda().eval().requires_grad_(False)
soft.load_state_dict(net.state_dict())
judge = Judge().cuda()
sees = lpips.LPIPS(net="vgg", verbose=False).cuda().requires_grad_(False)
tell = [p for p in judge.parameters() if p.requires_grad]
opt = torch.optim.AdamW(net.parameters(), lr=3e-4, betas=(0.9, 0.99), weight_decay=1e-4)
opt_j = torch.optim.AdamW(tell, lr=1e-4, betas=(0.5, 0.99), weight_decay=1e-2)


def look(step):
    rows = []
    with torch.no_grad(), auto():
        off = []
        for k, i in enumerate(out[:: max(1, len(out) // 30)]):
            x, g = put([chase[i]]), put([good[i]])
            y = soft(x).float().clamp(-1, 1)
            off.append([sees(v, g).item() for v in (x, y)])
            if k % 5 == 0:
                rows.append(torch.cat([x, g, y], 3))
    sheet = torch.cat(rows, 2)[0].add(1).mul(127.5).byte().permute(1, 2, 0).cpu().numpy()
    Image.fromarray(sheet).resize((sheet.shape[1] // 2, sheet.shape[0] // 2), 3).save(f"{OUT}/quick-look-{step:05d}.jpg", quality=88)
    a, b = torch.tensor(off).mean(0)
    print(f"LOOK {step}: off from the slow model {a:.4f} drawn, {b:.4f} quick", flush=True)


def keep():
    torch.save({k: v.half().cpu() for k, v in soft.state_dict().items()}, f"{OUT}/quick.pt")
    copy = Quick()
    copy.load_state_dict(soft.state_dict())
    export(copy, f"{OUT}/quick.part")
    os.replace(f"{OUT}/quick.part", f"{OUT}/quick.onnx")


step, begun, sums = 0, time.time(), {}
while time.time() - begun < HOURS * 3600:
    gone = (time.time() - begun) / (HOURS * 3600)
    rate = min(1, (step + 1) / 300) * (0.5 * (1 + math.cos(math.pi * gone)) * 0.97 + 0.03)
    opt.param_groups[0]["lr"], opt_j.param_groups[0]["lr"] = 3e-4 * rate, 1e-4 * rate
    lot = [cut((chase, good), random.choice(into)) for _ in range(LOT)]
    x, g = put([l[0] for l in lot]), put([l[1] for l in lot])
    if random.random() < 0.5:
        x, g = x.flip(3), g.flip(3)
    with auto():
        y = net(x.to(memory_format=torch.channels_last))
    y = y.float()
    few = slice(0, 4)
    with auto():
        # The same street a few pixels further on must look the same, or it
        # shimmers when we drive.
        by = (random.randrange(1, 24), random.randrange(-23, 24))
        moved = net(torch.roll(x[few], by, (2, 3)).to(memory_format=torch.channels_last))
        inside = (..., slice(64, -64), slice(64, -64))
        off = (moved.float() - torch.roll(y[few], by, (2, 3)))[inside].abs().mean()
        parts = {"steady": STEADY * off, "pixel": PIXEL * (y - g).abs().mean(), "looks": LOOKS * (sees(y, g).mean() + 0.5 * sees(half(y), half(g)).mean())}
        judge.requires_grad_(False)
        parts["real"] = REAL * sum(-s.mean() for s in judge(y[few])) / 5
        for p in tell:
            p.requires_grad_(True)
    opt.zero_grad(set_to_none=True)
    (parts["steady"] + parts["pixel"] + parts["looks"] + min(1, max(0, step - 1000) / 1000) * parts["real"]).float().backward()
    nn.utils.clip_grad_norm_(net.parameters(), 1.0)
    opt.step()
    if step > 800:
        with auto():
            yes, no = judge(g[few]), judge(y[few].detach())
            cost = sum(F.relu(1 - a).mean() + F.relu(1 + b).mean() for a, b in zip(yes, no)) / 5
        opt_j.zero_grad(set_to_none=True)
        cost.float().backward()
        opt_j.step()
        parts["judge"] = cost
    step += 1
    with torch.no_grad():
        for a, b in zip(soft.parameters(), net.parameters()):
            a.lerp_(b, 0.002 if step > 1000 else 0.02)
    for k, v in parts.items():
        sums[k] = sums.get(k, 0) + float(v.detach())
    if step % 200 == 0:
        print(f"STEP {step} {(time.time() - begun) / step:.2f} s " + " ".join(f"{k} {v / 200:.3f}" for k, v in sums.items()), flush=True)
        sums = {}
    if step % 2000 == 0:
        look(step), keep()
look(step), keep()
print("DONE", step, flush=True)
