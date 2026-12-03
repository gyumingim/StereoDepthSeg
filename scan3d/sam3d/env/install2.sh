set -e
export PATH=/home/system/.local/bin:/usr/local/bin:/usr/bin:/bin
cd ~/scanner
source sam3d_env/bin/activate
export UV_LINK_MODE=copy
uv pip install pip click huggingface_hub "utils3d @ git+https://github.com/EasternJournalist/utils3d.git@3913c65d81e05e47b9f367250cf8c0f7462a0900"
python - <<'EOF'
import importlib.metadata as m
print(m.requires("moge"))
EOF
# pytorch3d build
export CUDA_HOME=/home/system/scanner/gsplat_env/cuda128
export PATH=$CUDA_HOME/bin:$PATH
NV=$(python -c "import nvidia,os;print(os.path.dirname(nvidia.__path__[0]))")/nvidia
export CPATH=$CUDA_HOME/targets/x86_64-linux/include:$NV/cublas/include:$NV/cusparse/include:$NV/cusolver/include:$NV/curand/include:$NV/cuda_runtime/include
export TORCH_CUDA_ARCH_LIST=12.0
export MAX_JOBS=8
export FORCE_CUDA=1
nvcc --version | tail -2
mkdir -p ~/scanner/sam3d_work/build
cd ~/scanner/sam3d_work/build
[ -d pytorch3d ] || git clone -q https://github.com/facebookresearch/pytorch3d.git
cd pytorch3d && git checkout -q 75ebeeaea0908c5527e7b1e305fbc7681382db47
uv pip install fvcore iopath setuptools wheel
time nice -n 10 python -m pip wheel --no-build-isolation --no-deps -w ~/scanner/sam3d_work/build/wheels . 2>&1 | tail -20
uv pip install ~/scanner/sam3d_work/build/wheels/pytorch3d-*.whl
python -c "import pytorch3d, pytorch3d._C; print('p3d ok', pytorch3d.__version__)"
