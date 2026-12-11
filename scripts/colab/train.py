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
import subprocess
import sys
import time

import lpips
import numpy as np
import timm
import torch
import torch.nn as nn
import torch.nn.functional as F
from difix import Difix
from PIL import Image
from torch.nn.utils.parametrizations import spectral_norm
from torch.utils.checkpoint import checkpoint

DATA, DIFIX, OUT, HOURS = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
W, H, CROP = 1024, 576, 512
PAIRS, CHASES = 2, 1
# How much each thing counts.
TONE, PIXEL, LOOKS, REAL, CHASE_REAL, CHASE_LOOKS = 2.0, 0.3, 1.0, 0.4, 0.3, 0.8
torch.backends.cudnn.benchmark = True
torch.backends.cuda.matmul.allow_tf32 = True
torch.manual_seed(1), random.seed(1)
os.makedirs(OUT, exist_ok=True)


def film(name, grey=False):
    raw = subprocess.run(
        ["ffmpeg", "-v", "error", "-i", f"{DATA}/{name}.mp4", "-f", "rawvideo", "-pix_fmt", "gray" if grey else "rgb24", "-"],
        capture_output=True, check=True).stdout
    a = np.frombuffer(raw, np.uint8)
    return torch.from_numpy(a.copy()).reshape(-1, H, W, 1 if grey else 3).permute(0, 3, 1, 2)


names = json.load(open(f"{DATA}/names.json"))
ours, real, mask, chase = film("ours"), film("real"), film("mask", True), film("chase")
assert len(names) == len(ours) == len(real) == len(mask), (len(names), len(ours), len(real), len(mask))
held = [i for i, n in enumerate(names) if n.startswith("240/")]
kept = [i for i, n in enumerate(names) if not n.startswith("240/")]
# The same moments held back of the chase view, two a second.
chase_held = [i for i in range(len(chase)) if 480 <= i < 540]
chase_kept = [i for i in range(len(chase)) if not 478 <= i < 542]
print(f"{len(kept)} pairs, {len(held)} held back, {len(chase)} chase views", flush=True)


class Lora(nn.Module):
    def __init__(self, base, rank):
        super().__init__()
        self.base = base
        if isinstance(base, nn.Conv2d):
            self.a = nn.Conv2d(base.in_channels, rank, base.kernel_size, base.stride, base.padding, bias=False)
            self.b = nn.Conv2d(rank, base.out_channels, 1, bias=False)
        else:
            self.a = nn.Linear(base.in_features, rank, bias=False)
            self.b = nn.Linear(rank, base.out_features, bias=False)
        nn.init.normal_(self.a.weight, std=1 / rank)
        nn.init.zeros_(self.b.weight)

    def forward(self, x, *_, **__):
        return self.base(x) + self.b(self.a(x))


def lorify(module, rank, names):
    todo = [(n, m) for n, m in module.named_modules() if isinstance(m, (nn.Linear, nn.Conv2d)) and n.endswith(names)]
    for n, m in todo:
        parent = module.get_submodule(n.rpartition(".")[0]) if "." in n else module
        new, key = Lora(m, rank), n.rpartition(".")[2]
        if isinstance(parent, (nn.ModuleList, nn.Sequential)):
            parent[int(key)] = new
        else:
            setattr(parent, key, new)
    return len(todo)


class Net(Difix):
    """Difix with parts that learn, and training-sized memory."""

    def __init__(self, folder):
        super().__init__(folder, False)
        self.to(torch.bfloat16).requires_grad_(False)
        n = lorify(self.unet, 32, ("to_q", "to_k", "to_v", "to_out.0", "conv1", "conv2", "conv_shortcut", "conv_in",
                                   "conv_out", "proj_in", "proj_out", "ff.net.0.proj", "ff.net.2"))
        d = lorify(self.vae.decoder, 16, ("to_q", "to_k", "to_v", "to_out.0", "conv1", "conv2", "conv_shortcut",
                                          "conv_in", "conv_out", "upsamplers.0.conv"))
        self.skips = nn.ParameterList(nn.Parameter(s.detach().float()) for s in self.skips)
        print(f"{n} + {d} places that learn", flush=True)

    def forward(self, x):
        with torch.no_grad():
            z, skips = self.encode_(x)
        t = torch.full((len(x),), 199, dtype=torch.int64, device=x.device)
        eps = self.unet(z, t, self.prompt.expand(len(x), -1, -1), return_dict=False)[0]
        z = (z - (1 - self.a) ** 0.5 * eps) / self.a**0.5 / 0.18215
        d = self.vae.decoder
        y = d.mid_block(d.conv_in(self.vae.post_quant_conv(z)))
        for block, w, s in zip(d.up_blocks, self.skips, reversed(skips)):
            y = y + F.conv2d(s, w)
            y = checkpoint(block, y, use_reentrant=False) if self.training else block(y)
        return d.conv_out(d.conv_act(d.conv_norm_out(y))).float()

    def encode_(self, x):
        e = self.vae.encoder
        x = e.conv_in(x.to(torch.bfloat16))
        skips = []
        for block in e.down_blocks:
            skips.append(x)
            x = block(x)
        x = e.conv_out(e.conv_act(e.conv_norm_out(e.mid_block(x))))
        return self.vae.quant_conv(x)[:, :4] * 0.18215, skips


class Judge(nn.Module):
    """Tells photographs from made pictures: from what DINOv2 sees in them,
    and from the pixels."""

    AT = (2, 5, 8, 11)

    def __init__(self):
        super().__init__()
        self.eyes = timm.create_model("vit_small_patch14_dinov2.lvd142m", pretrained=True, img_size=448, num_classes=0)
        self.eyes.requires_grad_(False).eval()
        sn = spectral_norm
        self.heads = nn.ModuleList(
            nn.Sequential(sn(nn.Conv2d(384, 192, 1)), nn.LeakyReLU(0.2), sn(nn.Conv2d(192, 192, 3, padding=1)),
                          nn.LeakyReLU(0.2), sn(nn.Conv2d(192, 1, 1)))
            for _ in self.AT)
        c = [3, 48, 96, 192, 192]
        patch = []
        for i in range(4):
            patch += [sn(nn.Conv2d(c[i], c[i + 1], 4, 2, 1)), nn.LeakyReLU(0.2)]
        self.patch = nn.Sequential(*patch, sn(nn.Conv2d(192, 1, 3, padding=1)))
        self.register_buffer("mean", torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1) * 2 - 1)
        self.register_buffer("std", torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1) * 2)

    def forward(self, x):
        i, j = random.randrange(CROP - 448 + 1), random.randrange(CROP - 448 + 1)
        v = (x[:, :, i:i + 448, j:j + 448] - self.mean) / self.std
        seen = self.eyes.forward_intermediates(v, indices=self.AT, norm=True, intermediates_only=True)
        return [h(s).flatten(1) for h, s in zip(self.heads, seen)] + [self.patch(x).flatten(1)]


def blur(x, s):
    r = int(3 * s)
    k = torch.exp(-torch.arange(-r, r + 1, device=x.device).float() ** 2 / (2 * s * s))
    k = (k / k.sum()).view(1, 1, 1, -1).repeat(x.shape[1], 1, 1, 1)
    x = F.conv2d(F.pad(x, (r, r, 0, 0), "replicate"), k, groups=x.shape[1])
    return F.conv2d(F.pad(x, (0, 0, r, r), "replicate"), k.transpose(2, 3), groups=x.shape[1])


def patchy(x, cells=6, lean=0.0):
    """Soft random areas, 0 to 1."""
    n = torch.randn(len(x), 1, cells, cells, device=x.device)
    return torch.sigmoid(6 * (F.interpolate(n, x.shape[2:], mode="bicubic", align_corners=False) - lean))


def spoil(x):
    """Splats look worse from behind the car than from where the cameras
    were: smeared, blurred, with stray blobs."""
    b, _, h, w = x.shape
    if random.random() < 0.6:
        m = patchy(x, random.choice([4, 6, 9]), 0.3)
        y = F.interpolate(x, scale_factor=1 / random.choice([2, 3, 4]), mode="area")
        y = F.interpolate(y, (h, w), mode="bilinear", align_corners=False)
        x = x * (1 - m) + y * m
    if random.random() < 0.6:
        cells = random.choice([12, 24, 48])
        push = F.interpolate(torch.randn(b, 2, cells, cells, device=x.device), (h, w), mode="bicubic", align_corners=False)
        push = push * patchy(x, 5, 0.5) * random.uniform(2, 7) * 2 / h
        g = torch.stack(torch.meshgrid(torch.linspace(-1, 1, h, device=x.device), torch.linspace(-1, 1, w, device=x.device), indexing="ij")[::-1], -1)
        x = F.grid_sample(x, g + push.permute(0, 2, 3, 1), padding_mode="border", align_corners=True)
    if random.random() < 0.4:
        far = torch.roll(x, (random.randrange(-60, 60), random.randrange(-60, 60)), (2, 3))
        x = x * (1 - 0.8 * (m := patchy(x, 24, 1.6))) + blur(far, 6) * 0.8 * m
    return x


def cut(films, i, at=None):
    y, x = at or (random.randrange(H - CROP + 1), random.randrange(W - CROP + 1))
    return [f[i, :, y:y + CROP, x:x + CROP] for f in films]


def put(list_):
    return torch.stack(list_).cuda(non_blocking=True).float() / 127.5 - 1


net = Net(DIFIX).cuda()
judge = Judge().cuda()
sees = lpips.LPIPS(net="vgg", verbose=False).cuda().requires_grad_(False)
learn = [p for p in net.parameters() if p.requires_grad]
tell = [p for p in judge.parameters() if p.requires_grad]
print(f"{sum(p.numel() for p in learn) / 1e6:.1f} M numbers learn", flush=True)
opt = torch.optim.AdamW(learn, lr=1e-4, betas=(0.5, 0.99), weight_decay=1e-2)
opt_j = torch.optim.AdamW(tell, lr=1e-4, betas=(0.5, 0.99), weight_decay=1e-2)


def auto():
    return torch.autocast("cuda", torch.bfloat16)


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
    photo = put([cut((real,), random.choice(kept))[0] for _ in range(CHASES)])
    if random.random() < 0.5:
        x, r, m, far = x.flip(3), r.flip(3), m.flip(3), far.flip(3)
    drawn = torch.cat([spoil(x), far])
    with auto():
        made = net(drawn)
    y, c = made[:PAIRS], made[PAIRS:]
    half = lambda v: F.interpolate(v, scale_factor=0.5, mode="area")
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
        judge.requires_grad_(False)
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
