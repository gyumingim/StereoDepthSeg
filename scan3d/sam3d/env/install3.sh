set -e
export PATH=/home/system/scanner/sam3d_env/bin:/home/system/.local/bin:/usr/local/bin:/usr/bin:/bin
export CUDA_HOME=/home/system/scanner/gsplat_env/cuda128
export PATH=$CUDA_HOME/bin:$PATH
NV=/home/system/scanner/sam3d_env/lib/python3.11/site-packages/nvidia
export CPATH=$CUDA_HOME/targets/x86_64-linux/include:$NV/cublas/include:$NV/cusparse/include:$NV/cusolver/include:$NV/curand/include:$NV/cuda_runtime/include
export TORCH_CUDA_ARCH_LIST=12.0 MAX_JOBS=8
cd ~/scanner/sam3d_work/build
[ -d nvdiffrast ] || git clone -q https://github.com/NVlabs/nvdiffrast.git
cd nvdiffrast && git log -1 --format="%H %cd"
UV_LINK_MODE=copy uv pip install -p /home/system/scanner/sam3d_env/bin/python --no-build-isolation . 2>&1 | tail -5
cd ~
python -c "import nvdiffrast.torch as dr, torch; ctx=dr.RasterizeCudaContext(); print('nvdiffrast ok', ctx)"
