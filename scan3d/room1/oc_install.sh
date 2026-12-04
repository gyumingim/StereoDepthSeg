#!/bin/bash
# ObjectClear inference env + fp16 weights only (2026-12-04). log: ~/scanner/ext/oc_install.log
set -e
cd /home/system/scanner
[ -x objclear_env/bin/python ] || python3.10 -m venv objclear_env
E=/home/system/scanner/objclear_env/bin
$E/pip install -q --upgrade pip
$E/pip install -q torch torchvision --index-url https://download.pytorch.org/whl/cu128
$E/pip install -q accelerate numpy opencv-python-headless pillow transformers scipy diffusers safetensors huggingface_hub pyyaml tqdm packaging
$E/python -c "import torch;print(torch.__version__, torch.cuda.is_available(), torch.cuda.get_device_capability())"
mkdir -p /home/system/scanner/models_dc/objectclear
$E/python - <<PY
from huggingface_hub import snapshot_download
p=snapshot_download("jixin0101/ObjectClear", local_dir="/home/system/scanner/models_dc/objectclear/ObjectClear",
  allow_patterns=["*.json","*.txt","README.md","*.fp16.safetensors"])
print("DL", p)
PY
du -sh /home/system/scanner/models_dc/objectclear
$E/pip freeze > /home/system/scanner/ext/objclear_env_freeze.txt
echo INSTALL_DONE
