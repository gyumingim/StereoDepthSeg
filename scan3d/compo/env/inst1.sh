#!/bin/bash
# compo env install step 1 (2026-11-29): SAM 2.1 env + TRELLIS v1 env (clone, venv, torch cu128, pip deps). network-bound, nice 10.
set -x
E=/home/system/scanner/compo_env; U=/home/system/.local/bin/uv
mkdir -p $E/logs; cd $E || exit 1
export MAX_JOBS=4 TORCH_CUDA_ARCH_LIST=12.0
date
# ---- SAM 2.1 (Apache-2.0)
[ -d sam2 ] || git clone -q https://github.com/facebookresearch/sam2.git
(cd sam2 && git log -1 --format='SAM2 %H %ci %s')
[ -d sam2_venv ] || $U venv -q -p 3.12 sam2_venv
nice -n 10 $U pip install --python sam2_venv/bin/python torch==2.11.0 torchvision==0.26.0 --index-url https://download.pytorch.org/whl/cu128 2>&1 | tail -3
(cd sam2 && SAM2_BUILD_CUDA=0 nice -n 10 $U pip install --python ../sam2_venv/bin/python --no-build-isolation -e . 2>&1 | tail -3)
nice -n 10 $U pip install --python sam2_venv/bin/python opencv-python-headless numpy pillow 2>&1 | tail -2
sam2_venv/bin/python -c "import sam2,torch;print('sam2 ok',torch.__version__,torch.cuda.get_arch_list())"
# ---- TRELLIS v1 (MIT)
[ -d TRELLIS ] || git clone -q --recurse-submodules https://github.com/microsoft/TRELLIS.git
(cd TRELLIS && git log -1 --format='TRELLIS %H %ci %s' && git submodule status)
[ -d trellis_venv ] || $U venv -q -p 3.12 trellis_venv
P=trellis_venv/bin/python
nice -n 10 $U pip install --python $P torch==2.11.0 torchvision==0.26.0 --index-url https://download.pytorch.org/whl/cu128 2>&1 | tail -3
nice -n 10 $U pip install --python $P pillow imageio imageio-ffmpeg tqdm easydict opencv-python-headless scipy ninja rembg onnxruntime trimesh open3d xatlas pyvista pymeshfix igraph transformers safetensors huggingface_hub plyfile utils3d@git+https://github.com/EasternJournalist/utils3d.git@9a4eb15e4021b67b12c460c7057d642626897ec8 2>&1 | tail -3
nice -n 10 $U pip install --python $P spconv-cu126 2>&1 | tail -3
nice -n 10 $U pip install --python $P xformers==0.0.36 --no-deps 2>&1 | tail -3
$P -c "import torch,spconv;print('spconv',spconv.__version__)"
$P -c "import xformers, xformers.ops as xo, torch;print('xformers',xformers.__version__)"
$U pip freeze --python $P > logs/trellis_freeze_step1.txt
$U pip freeze --python sam2_venv/bin/python > logs/sam2_freeze.txt
du -sh $E
date
echo STEP1_DONE
