"""What the two lessons share: the slow model, the judge, and pictures
(train.py, student.py)."""
import random
import subprocess

import numpy as np
import timm
import torch
import torch.nn as nn
import torch.nn.functional as F
from difix import Difix
from torch.nn.utils.parametrizations import spectral_norm
from torch.utils.checkpoint import checkpoint

W, H, CROP = 1024, 576, 512


def film(folder, name, grey=False):
    raw = subprocess.run(
        ["ffmpeg", "-v", "error", "-i", f"{folder}/{name}.mp4", "-f", "rawvideo", "-pix_fmt", "gray" if grey else "rgb24", "-"],
        capture_output=True, check=True).stdout
    a = np.frombuffer(raw, np.uint8)
    return torch.from_numpy(a.copy()).reshape(-1, H, W, 1 if grey else 3).permute(0, 3, 1, 2)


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

    def __init__(self, folder, parts=None):
        super().__init__(folder, False)
        self.to(torch.bfloat16).requires_grad_(False)
        n = lorify(self.unet, 32, ("to_q", "to_k", "to_v", "to_out.0", "conv1", "conv2", "conv_shortcut", "conv_in",
                                   "conv_out", "proj_in", "proj_out", "ff.net.0.proj", "ff.net.2"))
        d = lorify(self.vae.decoder, 16, ("to_q", "to_k", "to_v", "to_out.0", "conv1", "conv2", "conv_shortcut",
                                          "conv_in", "conv_out", "upsamplers.0.conv"))
        self.skips = nn.ParameterList(nn.Parameter(s.detach().float()) for s in self.skips)
        print(f"{n} + {d} places that learn", flush=True)
        self.go_on(parts)

    def go_on(self, parts=None):
        """With what it learned before."""
        if parts:
            lost = self.load_state_dict(torch.load(parts, weights_only=True), strict=False).unexpected_keys
            assert not lost, lost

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


def lines(made, drawn):
    """How far off the clear edges of a drawing are in what was made of it."""
    edges = []
    for x in (made, drawn):
        x = blur(x.float().mean(1, keepdim=True), 1)
        edges.append(torch.cat([(x[..., 1:, 1:] - x[..., :-1, 1:]), (x[..., 1:, 1:] - x[..., 1:, :-1])], 1))
    much = (edges[1].abs().amax(1, keepdim=True) / 0.12).clamp(0, 1) ** 2
    return (much * (edges[0] - edges[1]).abs()).sum() / (much.sum() + 100) * 10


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


def fine(x):
    """How much fine detail a picture has."""
    x = F.avg_pool2d(x.cuda().float().mean(0)[None, None], 2)
    return F.conv2d(x, x.new_tensor([[0, 1, 0], [1, -4, 1], [0, 1, 0]])[None, None]).abs().mean().item()


def half(x):
    return F.interpolate(x, scale_factor=0.5, mode="area")


def auto():
    return torch.autocast("cuda", torch.bfloat16)
