#!/bin/bash
# S15P21A205-216: WSL ROS Python에 Camera-LiDAR 실시간 융합 의존성을 설치한다.
set -e

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"
REPO="$(cd "$WS/.." && pwd)"

source /opt/ros/humble/setup.bash
[ -f "$HOME/morai_ws/install/setup.bash" ] && source "$HOME/morai_ws/install/setup.bash"
python3 -m pip install --user --upgrade \
    'setuptools>=30.3,<80' \
    'packaging>=24,<26' \
    'numpy>=1.23,<2' \
    'opencv-python>=4.8,<4.12' \
    'lap>=0.5.12,<0.6' \
    'ultralytics>=8.3,<9'

export PYTHONPATH="$REPO/ai/src${PYTHONPATH:+:$PYTHONPATH}"
python3 - <<'PY'
import cv2
import torch
import ultralytics
import eagleeye_ai

print("opencv", cv2.__version__)
print("torch", torch.__version__)
print("ultralytics", ultralytics.__version__)
print("cuda_available", torch.cuda.is_available())
if not torch.cuda.is_available():
    raise SystemExit("CUDA PyTorch가 필요합니다. GPU용 PyTorch 설치를 확인하세요.")
print("device", torch.cuda.get_device_name(0))
PY
