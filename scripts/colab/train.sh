#!/bin/bash
# On the rented GPU: teach the slow picture model (train.py) from what
# pack-pairs.sh made, in /content/in, with `all.ok` beside it once it is all
# there. Pictures and the model go to /content/out, the log to run.log.
#
#   train.sh <hours>
cd /content && mkdir -p in out difix && exec >> run.log 2>&1
export LD_LIBRARY_PATH=/usr/lib64-nvidia:$LD_LIBRARY_PATH HF_HUB_DISABLE_TELEMETRY=1
nvidia-smi --query-gpu=name,memory.total --format=csv,noheader
( mkdir -p difix/{unet,vae,text_encoder,tokenizer}
  for f in tokenizer/{merges.txt,vocab.json,tokenizer_config.json,special_tokens_map.json} text_encoder/{config.json,model.safetensors} unet/{config.json,diffusion_pytorch_model.safetensors} vae/{config.json,diffusion_pytorch_model.safetensors}; do
    echo https://huggingface.co/nvidia/difix/resolve/2b0c6fb5797c26b01154dfdeb19d36e5e2eaf388/$f difix/$f; done |
    xargs -P 4 -n 2 sh -c 'curl -sfL --retry 5 -o "$1" "$0" || echo "FAIL $1"'
  echo "RUN difix here" ) &
pip install -q lpips timm onnx onnxscript > pip.log 2>&1 || echo "FAIL pip"
wait; echo "RUN $(date +%T) waiting for the pictures"
until [ -f in/all.ok ]; do sleep 2; done
echo "RUN $(date +%T) training"
python3 -u train.py in difix out "$1" 2>&1 | grep --line-buffered -v Warning
echo "RUN $(date +%T) ENDED"
