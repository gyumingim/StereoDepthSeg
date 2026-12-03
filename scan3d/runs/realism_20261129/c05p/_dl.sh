set -e
mkdir -p ~/scanner/models_dc/promptda_vitl ~/scanner/models_dc/priorda_v1_1 ~/scanner/dc_src
cd ~/scanner/dc_src
[ -d PromptDA ] || git clone --depth 1 https://github.com/DepthAnything/PromptDA
[ -d Prior-Depth-Anything ] || git clone --depth 1 https://github.com/SpatialVision/Prior-Depth-Anything
(cd PromptDA && git log -1 --format='%H %cd') ; (cd Prior-Depth-Anything && git log -1 --format='%H %cd')
cd ~/scanner/models_dc/promptda_vitl
[ -s model.ckpt ] || curl -L --fail -o model.ckpt https://huggingface.co/depth-anything/prompt-depth-anything-vitl/resolve/main/model.ckpt
cd ~/scanner/models_dc/priorda_v1_1
for f in prior_depth_anything_vitb_1_1.pth depth_anything_v2_vitb.pth; do
  [ -s $f ] || curl -L --fail -o $f https://huggingface.co/Rain729/Prior-Depth-Anything/resolve/main/$f
done
cd ~/scanner/models_dc
ls -la */ ; sha256sum */* | tee SHA256SUMS.txt
echo DLDONE
