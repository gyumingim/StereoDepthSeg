set -e
export PATH=/home/system/.local/bin:/usr/local/bin:/usr/bin:/bin
cd ~/scanner
export UV_LINK_MODE=copy
[ -e sam3d_env/bin/python ] || uv venv -p 3.11 sam3d_env
source sam3d_env/bin/activate
uv pip install torch==2.11.0 torchvision --index-url https://download.pytorch.org/whl/cu128
uv pip install hydra-core==1.3.2 omegaconf loguru easydict optree safetensors trimesh xatlas pymeshfix pyvista igraph plyfile plotly seaborn "timm==0.9.16" "lightning==2.3.3" scipy opencv-python-headless imageio imageio-ffmpeg open3d==0.18.0 roma einops tqdm pillow numpy==1.26.4 scikit-image fvcore iopath astor matplotlib point-cloud-utils
uv pip install spconv-cu126 || echo SPCONV_FAIL
python -c "import torch,torchvision;print(torch.__version__,torchvision.__version__,torch.cuda.is_available())"
