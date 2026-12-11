"""The quick picture model, for the Mac: quick.py <out.onnx> writes it
untaught, to time it there."""
import sys

import torch
import torch.nn as nn


class Res(nn.Module):
    def __init__(self, n):
        super().__init__()
        self.a, self.b = nn.Conv2d(n, n, 3, padding=1), nn.Conv2d(n, n, 3, padding=1)
        nn.init.zeros_(self.b.weight), nn.init.zeros_(self.b.bias)

    def forward(self, x):
        return x + self.b(torch.relu(self.a(torch.relu(x))))


class Quick(nn.Module):
    def __init__(self, wide=(32, 64, 128, 224), deep=(1, 2, 3, 8)):
        super().__init__()
        self.into = nn.Sequential(nn.PixelUnshuffle(2), nn.Conv2d(12, wide[0], 3, padding=1))
        rows = range(3)
        res = lambda i: nn.Sequential(*[Res(wide[i]) for _ in range(deep[i])])
        self.left = nn.ModuleList(res(i) for i in rows)
        self.down = nn.ModuleList(nn.Conv2d(wide[i], wide[i + 1], 3, 2, 1) for i in rows)
        self.deep = res(3)
        self.up = nn.ModuleList(nn.Sequential(nn.Conv2d(wide[i + 1], wide[i] * 4, 1), nn.PixelShuffle(2)) for i in rows)
        self.right = nn.ModuleList(res(i) for i in rows)
        self.out = nn.Sequential(nn.Conv2d(wide[0], 12, 3, padding=1), nn.PixelShuffle(2))
        nn.init.zeros_(self.out[0].weight), nn.init.zeros_(self.out[0].bias)

    def forward(self, image):
        x, kept = self.into(image), []
        for left, down in zip(self.left, self.down):
            x = left(x)
            kept.append(x)
            x = down(x)
        x = self.deep(x)
        for i in (2, 1, 0):
            x = self.right[i](self.up[i](x) + kept[i])
        return image + self.out(x)


def export(net, path, w=1024, h=576):
    net = net.cpu().float().eval()
    torch.onnx.export(net, (torch.rand(1, 3, h, w),), path, input_names=["image"], output_names=["out"],
                      opset_version=17, dynamo=False)


if __name__ == "__main__":
    net = Quick()
    print(f"{sum(p.numel() for p in net.parameters()) / 1e6:.1f} M numbers")
    export(net, sys.argv[1])
