set -e
UV=~/.local/bin/uv
~/scanner/mapany_venv/bin/python -c "import torch,torchvision;print(torch.__version__,torchvision.__version__)"
[ -d ~/scanner/dc_venv ] || $UV venv --python 3.12 ~/scanner/dc_venv
$UV pip install --python ~/scanner/dc_venv/bin/python --index-url https://download.pytorch.org/whl/cu128 --extra-index-url https://pypi.org/simple \
  --index-strategy unsafe-best-match "torch==2.11.0" torchvision numpy opencv-python-headless einops huggingface_hub safetensors pillow scipy termcolor imageio matplotlib
$UV pip list --python ~/scanner/dc_venv/bin/python > ~/scanner/dc_venv/pip_list.txt
~/scanner/dc_venv/bin/python -c "import torch,torchvision;print(torch.__version__,torchvision.__version__,torch.cuda.is_available())"
du -sh ~/scanner/dc_venv
echo VENVDONE
tail -12 ~/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/c05p/_dl.log
