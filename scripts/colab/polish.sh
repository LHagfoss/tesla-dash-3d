#!/bin/bash
# On the rented GPU: only the polish, of street frames rendered elsewhere.
#
#   polish.sh 0-30 30-30 ...
#
# In: /content/s.tgz (the source), /content/in/<piece>.mp4 with <piece>.ok
# beside it once it is whole. Out: /content/out/<piece>.mp4, the polished
# street, 1024x576. Nothing is trained or rendered here, so the machine is
# rented for little more than the model runs.
exec >> /content/run.log 2>&1
export LD_LIBRARY_PATH=/usr/lib64-nvidia:$LD_LIBRARY_PATH CUDA_HOME=/usr/local/cuda DEBIAN_FRONTEND=noninteractive
say() { echo "RUN $(date +%T) $*"; }
mkdir -p /content/{in,out,f,bin} /content/tdash && cd /content/tdash && tar xzf ../s.tgz 2>/dev/null
say setup
( n=difix r=2b0c6fb5797c26b01154dfdeb19d36e5e2eaf388 d=data/models/difix; mkdir -p $d/{unet,vae,text_encoder,tokenizer,scheduler}
  for f in model_index.json NOTICE LICENSE.txt scheduler/scheduler_config.json tokenizer/{merges.txt,vocab.json,tokenizer_config.json,special_tokens_map.json} text_encoder/{config.json,model.safetensors} unet/{config.json,diffusion_pytorch_model.safetensors} vae/{config.json,diffusion_pytorch_model.safetensors}; do
    curl -sfL --retry 5 -o $d/$f https://huggingface.co/nvidia/$n/resolve/$r/$f || say FAIL model $f; done
  pip install -q onnx onnxscript > ../pip.log 2>&1
  python3 scripts/colab/export-difix.py $d 1024 576 > ../export.log 2>&1 || say FAIL export
  say model ready ) &
(apt-get -qq update && apt-get -qq install -y pkg-config libssl-dev clang ffmpeg) > ../apt.log 2>&1
curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal > ../rust.log 2>&1; . ~/.cargo/env
cargo build --release -p tdash --features cuda > ../tdash.log 2>&1 && cp -L target/release/tdash target/release/*.so ../bin/ || say FAIL build
say built
wait
for p in "$@"; do
	[ -f ../out/$p.mp4 ] && continue
	until [ -f ../in/$p.ok ]; do sleep 2; done
	say polish $p
	mkdir -p ../f/$p/in
	ffmpeg -nostdin -y -loglevel error -i ../in/$p.mp4 -start_number 0 ../f/$p/in/f-%03d.png &&
		../bin/tdash enhance ../f/$p/in/f-*.png --out ../f/$p/out > ../f/$p.log 2>&1 &&
		ffmpeg -nostdin -y -loglevel error -framerate 24 -start_number 0 -i ../f/$p/out/f-%03d.png \
			-c:v libx264 -pix_fmt yuv420p -crf 12 -f mp4 ../out/$p.part &&
		mv ../out/$p.part ../out/$p.mp4 || { say FAIL $p; tail -3 ../f/$p.log; continue; }
	rm -r ../f/$p
	say DONE $p "$(grep -h flicker ../f/$p.log)"
done
say ALL DONE
