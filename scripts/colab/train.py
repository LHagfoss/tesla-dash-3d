"""Our own picture model (docs/decisions/0006), the slow one: Difix taught by
the pairs of scripts/pairs.sh to turn the drawn street and cars into what the
cameras saw.

  train.py <data> <difix folder> <out> <hours>

Writes sheets to look at (`look-*.jpg`: held-back views drawn, made, real;
then chase views drawn, made) and the trained parts (`teacher.pt`)."""
import json
import math
import os
import random
import sys
import time

import lpips
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from common import Judge, Net, auto, blur, cut, film, fine, half, put, spoil
from PIL import Image

DATA, DIFIX, OUT, HOURS = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
PAIRS, CHASES = 3, 2
# How much each thing counts.
TONE, PIXEL, LOOKS, REAL, CHASE_REAL, CHASE_LOOKS = 2.0, 0.3, 1.0, 0.4, 0.3, 0.8
torch.backends.cudnn.benchmark = True
torch.manual_seed(1), random.seed(1)
os.makedirs(OUT, exist_ok=True)

names = json.load(open(f"{DATA}/names.json"))
ours, real, mask, chase = film(DATA, "ours"), film(DATA, "real"), film(DATA, "mask", True), film(DATA, "chase")
assert len(names) == len(ours) == len(real) == len(mask), (len(names), len(ours), len(real), len(mask))
held = [i for i, n in enumerate(names) if n.startswith("240/")]
# A photograph blurred by speed teaches blur: learn from those clearly sharper
# than our drawing, and take as a chase view's example only the sharpest.
crisp = [fine(real[i]) / fine(ours[i]) for i in range(len(names))]
kept = [i for i, n in enumerate(names) if not n.startswith("240/") and crisp[i] > 1.4]
best = [i for i in kept if crisp[i] > 1.7 and ("front" in names[i] or "pillar" in names[i])]
# The same moments held back of the chase view.
when = json.load(open(f"{DATA}/chase.json"))
chase_held = [i for i, t in enumerate(when) if 240 <= t < 270]
chase_kept = [i for i, t in enumerate(when) if not 239 <= t < 271]
print(f"{len(kept)} pairs, {len(best)} of them sharp, {len(held)} held back, {len(chase)} chase views", flush=True)


net = Net(DIFIX).cuda()
judge = Judge().cuda()
sees = lpips.LPIPS(net="vgg", verbose=False).cuda().requires_grad_(False)
learn = [p for p in net.parameters() if p.requires_grad]
tell = [p for p in judge.parameters() if p.requires_grad]
print(f"{sum(p.numel() for p in learn) / 1e6:.1f} M numbers learn", flush=True)
opt = torch.optim.AdamW(learn, lr=1e-4, betas=(0.5, 0.99), weight_decay=1e-2)
opt_j = torch.optim.AdamW(tell, lr=1e-4, betas=(0.5, 0.99), weight_decay=1e-2)


def look(step):
    net.eval()
    rows, score = [], []
    with torch.no_grad(), auto():
        picks = held[:: max(1, len(held) // 40)]
        for k, i in enumerate(picks):
            x, r, m = (put([f[i]]) for f in (ours, real, mask.expand(-1, 3, -1, -1)))
            y, m = net(x).clamp(-1, 1), (m + 1) / 2
            score.append([sees(v * m, r * m).item() for v in (x, y)])
            if k % (len(picks) // 5) == 0:
                rows.append(torch.cat([x, y, r], 3))
        score = np.mean(score, 0)
        for i in chase_held[:: len(chase_held) // 5]:
            x = put([chase[i]])
            y = net(x).clamp(-1, 1)
            rows.append(torch.cat([x, y, torch.zeros_like(x)], 3))
    sheet = torch.cat(rows, 2)[0].add(1).mul(127.5).byte().permute(1, 2, 0).cpu().numpy()
    Image.fromarray(sheet).resize((sheet.shape[1] // 2, sheet.shape[0] // 2), 3).save(f"{OUT}/look-{step:05d}.jpg", quality=88)
    print(f"LOOK {step}: off from the photograph {score[0]:.4f} drawn, {score[1]:.4f} made", flush=True)
    net.train()


def keep():
    parts = {n: p.detach().half().cpu() for n, p in net.named_parameters() if p.requires_grad}
    torch.save(parts, f"{OUT}/teacher.part")
    os.replace(f"{OUT}/teacher.part", f"{OUT}/teacher.pt")


net.train()
look(0)
step, begun, sums = 0, time.time(), {}
while time.time() - begun < HOURS * 3600:
    gone = (time.time() - begun) / (HOURS * 3600)
    rate = 1e-4 * min(1, (step + 1) / 200) * (1 if gone < 0.6 else 0.5 * (1 + math.cos(math.pi * (gone - 0.6) / 0.4)) * 0.95 + 0.05)
    for o in (opt, opt_j):
        o.param_groups[0]["lr"] = rate
    lot = [cut((ours, real, mask), random.choice(kept)) for _ in range(PAIRS)]
    x, r, m = (put([l[k] for l in lot]) for k in range(3))
    m = (m + 1) / 2
    far = put([cut((chase,), random.choice(chase_kept))[0] for _ in range(CHASES)])
    photo = put([cut((real,), random.choice(best))[0] for _ in range(CHASES)])
    if random.random() < 0.5:
        x, r, m, far = x.flip(3), r.flip(3), m.flip(3), far.flip(3)
    drawn = torch.cat([spoil(x), far])
    with auto():
        made = net(drawn)
    y, c = made[:PAIRS], made[PAIRS:]
    with auto():
        # What our own car hides counts for nothing.
        y = y * m + r * (1 - m)
        parts = {
            "tone": TONE * (blur(y, 8) - blur(r, 8)).abs().mean(),
            "pixel": PIXEL * (y - r).abs().mean(),
            "looks": LOOKS * (sees(y, r).mean() + sees(half(y), half(r)).mean()),
            "stay": CHASE_LOOKS * sees(half(c), half(far)).mean(),
        }
        judge.requires_grad_(False)
        says = judge(torch.cat([y, c]))
        parts["real"] = sum(-REAL * s[:PAIRS].mean() - CHASE_REAL * s[PAIRS:].mean() for s in says) / len(says)
        for p in tell:
            p.requires_grad_(True)
    opt.zero_grad(set_to_none=True)
    warm = min(1, step / 500)
    (sum(v for k, v in parts.items() if k != "real") + warm * parts["real"]).float().backward()
    nn.utils.clip_grad_norm_(learn, 1.0)
    opt.step()

    with auto():
        good = judge(torch.cat([r, photo]))
        bad = judge(torch.cat([y, c]).detach())
        cost = sum(F.relu(1 - g).mean() + F.relu(1 + b).mean() for g, b in zip(good, bad)) / len(good)
    opt_j.zero_grad(set_to_none=True)
    cost.float().backward()
    opt_j.step()
    step += 1
    for k, v in {**parts, "judge": cost}.items():
        sums[k] = sums.get(k, 0) + float(v.detach())
    if step % 100 == 0:
        print(f"STEP {step} {(time.time() - begun) / step:.2f} s " + " ".join(f"{k} {v / 100:.3f}" for k, v in sums.items()),
              f"{torch.cuda.max_memory_allocated() / 2**30:.1f} GB", flush=True)
        sums = {}
    if step in (300, 1000) or step % 2000 == 0:
        look(step), keep()
look(step), keep()
print("DONE", step, flush=True)
