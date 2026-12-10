#!/bin/bash
# One-time setup of the rented GPU, from what `up` sent: builds everything,
# fetches the public drive and the models. Logs to /content/setup.log; the
# built programs go to /content/out/bin.tgz, and are used from there (sent
# back as /content/bin.tgz) instead of building when they can.
cd /content; export DEBIAN_FRONTEND=noninteractive
mkdir -p tdash out && tar xzf s.tgz -C tdash 2>/dev/null && cat meta.part.* | tar xz -C tdash 2>/dev/null
S=tdash/data/drives/.dev-calib/stages
mkdir -p $S tdash/data/models && cat cars.part.* > cars.tgz; cat st.part.* | tar xz -C $S 2>/dev/null; tar xzf cars.tgz -C tdash/data/models 2>/dev/null
# Vulkan: only the EGL library has the entry points in a headless box.
mkdir -p /etc/vulkan/icd.d
echo '{"file_format_version":"1.0.0","ICD":{"library_path":"/usr/lib64-nvidia/libEGL_nvidia.so.0","api_version":"1.4.312"}}' > /etc/vulkan/icd.d/nvidia_icd.json
( V=tdash/data/samples/public/cfahlgren1/videos
  for c in 0 1 2 3 4; do mkdir -p $V/clip_0$c; for k in front back left_pillar right_pillar left_repeater right_repeater; do
    echo "https://huggingface.co/datasets/cfahlgren1/tesla-fsd-drive-5min/resolve/main/videos/clip_0$c/$k.mp4 $V/clip_0$c/$k.mp4"
  done; done | xargs -P 6 -n 2 sh -c 'curl -sfL --retry 3 -o "$1" "$0" || echo "FAIL $1"'
  mkdir -p tdash/data/models/rfdetr; curl -sfL -o tdash/data/models/rfdetr/rfdetr_medium.onnx https://huggingface.co/onnx-community/rfdetr_medium-ONNX/resolve/main/onnx/model.onnx || echo "FAIL rfdetr"
  echo "SETUP data"
  for m in difix:2b0c6fb5797c26b01154dfdeb19d36e5e2eaf388; do n=${m%%:*}; d=tdash/data/models/$n; mkdir -p $d/{unet,vae,text_encoder,tokenizer,scheduler}
    for f in model_index.json NOTICE LICENSE.txt scheduler/scheduler_config.json tokenizer/{merges.txt,vocab.json,tokenizer_config.json,special_tokens_map.json} text_encoder/{config.json,model.safetensors} unet/{config.json,diffusion_pytorch_model.safetensors} vae/{config.json,diffusion_pytorch_model.safetensors}; do
      curl -sfL --retry 5 -o $d/$f https://huggingface.co/nvidia/$n/resolve/${m#*:}/$f || echo "FAIL $n $f"; done; done
  sha256sum tdash/data/models/*/*/*.safetensors; echo "SETUP models" ) > data.log 2>&1 &
(apt-get -qq update && apt-get -qq install -y libvulkan1 pkg-config libssl-dev clang libegl1 libgl1 libx11-6 libxext6 libasound2-dev libudev-dev libwayland-dev libxkbcommon-dev ffmpeg) > apt.log 2>&1
curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal > rust.log 2>&1; . ~/.cargo/env
mkdir -p bin; [ -f bin.tgz ] && tar xzf bin.tgz -C bin
cd tdash; export CUDA_HOME=/usr/local/cuda
if [ ! -x ../bin/tdash ]; then
  cargo build --release -p tdash --features cuda > ../tdash.log 2>&1 && cp -L target/release/tdash target/release/*.so ../bin/ || echo "FAIL tdash"
fi
echo "SETUP tdash $(date +%T)"
if [ ! -x ../bin/brush-cli ]; then
  (cd .. && git clone -q https://github.com/ArthurBrussee/brush.git && cd brush && git checkout -q d43bd1e6b232c4d85112bdf7ad1c317b3973915e && git apply ../brush.patch && cargo build --release -p brush-cli > ../brush.log 2>&1 && strip target/release/brush-cli && cp target/release/brush-cli ../bin/) || echo "FAIL brush"
fi
echo "SETUP brush $(date +%T)"
if [ ! -x ../bin/tdash-viewer ]; then
  cargo build --release -p tdash-viewer > ../viewer.log 2>&1 && cp target/release/tdash-viewer ../bin/ || echo "FAIL viewer"
fi
tar czf /content/out/bin.part -C /content/bin . && mv /content/out/bin.part /content/out/bin.tgz
wait; cat /content/data.log
pip install -q onnx onnxscript > /content/pip.log 2>&1
python3 scripts/colab/export-difix.py data/models/difix 1024 576 > /content/export.log 2>&1 || echo "FAIL difix.onnx"
echo "SETUP DONE $(date +%T)"
