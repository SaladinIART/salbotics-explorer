#!/bin/bash
# CP-14 (design study): fetch the AI example's detector into the WSL workspace (owner's yes given 2026-12-11).
#   YOLOX-Nano, yolox_nano.onnx, 3,659,407 bytes, Megvii-BaseDetection/YOLOX release 0.1.1rc0, Apache-2.0 (COCO 80 classes)
# The model is not kept in git. onnxruntime: python3 -m venv --system-site-packages /root/e6_ai_venv &&
#   /root/e6_ai_venv/bin/pip install onnxruntime==1.31.1   (MIT)
set -e
DIR=${1:-/root/e6_ws/models}
URL=https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx
SHA=c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d
mkdir -p "$DIR"
[ -f "$DIR/yolox_nano.onnx" ] || curl -sSL -o "$DIR/yolox_nano.onnx" "$URL"
echo "$SHA  $DIR/yolox_nano.onnx" | sha256sum -c -
