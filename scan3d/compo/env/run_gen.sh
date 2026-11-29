cd ~/scanner/compo_env/TRELLIS
export PYTHONPATH=/home/system/scanner/compo_env/TRELLIS:/home/system/scanner/compo_env/stubs ATTN_BACKEND=sdpa SPARSE_ATTN_BACKEND=xformers XFORMERS_DISABLED=1 SPCONV_ALGO=native OMP_NUM_THREADS=8
L=~/scanner/StereoDepthSeg-gsmap/scan3d/runs/compo_20261129/obj/gen.log
nice -n 10 taskset -c 0-7 ../trellis_venv/bin/python ~/scanner/StereoDepthSeg-gsmap/scan3d/compo/c3_trellis.py > $L 2>&1
grep -v 'it/s\|Warning\|warn' $L | tail -25
