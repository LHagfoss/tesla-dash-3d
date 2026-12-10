"""Difix as one ONNX file for `tdash enhance` on an NVIDIA GPU:
export-difix.py <model folder> <width> <height>, writes difix.onnx there.
In: `image` (and `photo`, for difix_ref), [1, 3, h, w] in -1..1. Out: `out`.
The structure is the one in crates/enhance (one step at t = 199, the VAE
decoder reading the encoder's activations)."""
import json
import sys
import time

import torch
import torch.nn.functional as F
from diffusers import AutoencoderKL, UNet2DConditionModel
from safetensors.torch import load_file
from transformers import CLIPTextModel, CLIPTokenizer

T = 199
SCALING = 0.18215
BLOCKS = (128, 256, 512, 512)
A, B = ".lora_A.vae_skip.weight", ".lora_B.vae_skip.weight"


class Together:
    """Self-attention over the two pictures at once."""

    def __call__(self, attn, x, encoder_hidden_states=None, attention_mask=None, **_):
        b, n, d = x.shape
        x = x.reshape(b // 2, 2 * n, d)
        q, k, v = (
            f(x).reshape(b // 2, 2 * n, attn.heads, -1).transpose(1, 2)
            for f in (attn.to_q, attn.to_k, attn.to_v)
        )
        x = F.scaled_dot_product_attention(q, k, v)
        x = x.transpose(1, 2).reshape(b // 2, 2 * n, -1)
        return attn.to_out[0](x).reshape(b, n, d)


class Difix(torch.nn.Module):
    def __init__(self, folder, two):
        super().__init__()
        half = torch.float16
        self.two = two
        self.unet = UNet2DConditionModel.from_pretrained(folder + "/unet", torch_dtype=half)
        if two:
            for name, m in self.unet.named_modules():
                if name.endswith("attn1"):
                    m.set_processor(Together())
        self.vae = AutoencoderKL(
            down_block_types=("DownEncoderBlock2D",) * 4,
            up_block_types=("UpDecoderBlock2D",) * 4,
            block_out_channels=BLOCKS,
            layers_per_block=2,
        )
        raw = load_file(folder + "/vae/diffusion_pytorch_model.safetensors")
        for m in [k[: -len(A)] for k in raw if k.endswith(A)]:
            a, b = raw.pop(m + A), raw.pop(m + B)
            w = raw[m + ".base_layer.weight"]
            delta = (b.flatten(1) @ a.flatten(1)).reshape(w.shape)
            raw[m + ".base_layer.weight"] = w + 2.0 * delta
        raw = {k.replace(".base_layer.", "."): v for k, v in raw.items()}
        self.skips = torch.nn.ParameterList(
            raw.pop(f"decoder.skip_conv_{i}.weight") for i in range(1, 5)
        )
        self.vae.load_state_dict(raw)
        self.half()
        tok = CLIPTokenizer.from_pretrained(folder + "/tokenizer")
        ids = tok(
            "remove degradation", padding="max_length", max_length=77, truncation=True, return_tensors="pt"
        ).input_ids
        text = CLIPTextModel.from_pretrained(folder + "/text_encoder")
        with torch.no_grad():
            prompt = text(ids)[0].half()
        self.register_buffer("prompt", prompt.repeat(2 if two else 1, 1, 1))
        betas = torch.linspace(0.00085**0.5, 0.012**0.5, 1000, dtype=torch.float64) ** 2
        self.a = float(torch.cumprod(1 - betas, 0)[T])

    def encode(self, x):
        e = self.vae.encoder
        x = e.conv_in(x)
        skips = []
        for block in e.down_blocks:
            skips.append(x)
            x = block(x)
        x = e.conv_out(e.conv_act(e.conv_norm_out(e.mid_block(x))))
        return self.vae.quant_conv(x)[:, :4] * SCALING, skips

    def forward(self, image, photo=None):
        z, skips = self.encode(image.half())
        both = torch.cat([z, self.encode(photo.half())[0]]) if self.two else z
        t = torch.full((both.shape[0],), T, dtype=torch.int64, device=z.device)
        eps = self.unet(both, t, self.prompt, return_dict=False)[0][:1]
        z = (z - (1 - self.a) ** 0.5 * eps) / self.a**0.5 / SCALING
        d = self.vae.decoder
        x = d.mid_block(d.conv_in(self.vae.post_quant_conv(z)))
        for block, w, s in zip(d.up_blocks, self.skips, reversed(skips)):
            x = block(x + F.conv2d(s, w))
        x = d.conv_out(d.conv_act(d.conv_norm_out(x)))
        return x.float().clamp(-1, 1)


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
