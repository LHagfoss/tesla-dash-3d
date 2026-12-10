#!/bin/bash
# One-time setup of the rented GPU. Logs to /content/setup.log.
cd /content; export DEBIAN_FRONTEND=noninteractive
mkdir -p tdash && tar xzf src.tgz -C tdash && tar xzf meta.tgz -C tdash
# Vulkan: only the EGL library has the entry points in a headless box.
mkdir -p /etc/vulkan/icd.d
L=$(ls /usr/lib64-nvidia/libEGL_nvidia.so.0)
echo "{\"file_format_version\":\"1.0.0\",\"ICD\":{\"library_path\":\"$L\",\"api_version\":\"1.4.312\"}}" > /etc/vulkan/icd.d/nvidia_icd.json
( V=tdash/data/samples/public/cfahlgren1/videos
  for c in 0 1 2 3 4; do for k in front back left_pillar right_pillar left_repeater right_repeater; do
    mkdir -p $V/clip_0$c; echo "https://huggingface.co/datasets/cfahlgren1/tesla-fsd-drive-5min/resolve/main/videos/clip_0$c/$k.mp4 $V/clip_0$c/$k.mp4"
  done; done | xargs -P 6 -n 2 sh -c 'curl -sfL --retry 3 -o "$1" "$0" || echo "VIDEO FAIL $1"'
  mkdir -p tdash/data/models/rfdetr; curl -sfL -o tdash/data/models/rfdetr/rfdetr_medium.onnx https://huggingface.co/onnx-community/rfdetr_medium-ONNX/resolve/main/onnx/model.onnx || echo "MODEL FAIL"
  sha256sum tdash/data/models/rfdetr/rfdetr_medium.onnx; du -sh $V; echo "DATA DONE $(date +%T)" ) > data.log 2>&1 &
(apt-get -qq update && apt-get -qq install -y vulkan-tools libvulkan1 pkg-config libssl-dev clang libegl1 libgl1 libx11-6 libxext6) > apt.log 2>&1
vulkaninfo --summary 2>&1 | grep -E 'deviceName|driverInfo|ERROR' | head
curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal > rust.log 2>&1; . ~/.cargo/env; rustc --version
git clone -q https://github.com/ArthurBrussee/brush.git && cd brush && git checkout -q d43bd1e6b232c4d85112bdf7ad1c317b3973915e && git apply ../brush.patch && echo patched
(cargo build --release -p brush-cli > ../brush.log 2>&1; ls -la target/release/brush-cli; tail -2 ../brush.log; echo "BRUSH DONE $(date +%T)")
cd /content/tdash && (cargo build --release -p tdash > ../tdash.log 2>&1; ls -la target/release/tdash; tail -2 ../tdash.log; echo "TDASH DONE $(date +%T)")
wait; cat /content/data.log; echo "SETUP DONE $(date +%T)"
