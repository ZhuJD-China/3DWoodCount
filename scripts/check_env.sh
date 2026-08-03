#!/usr/bin/env bash
set -u

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
failed=0

check_command() {
  if command -v "$1" >/dev/null 2>&1; then
    printf '[ok] %-18s %s\n' "$1" "$(command -v "$1")"
  else
    printf '[missing] %s\n' "$1"
    failed=1
  fi
}

for command_name in cmake ninja g++ nvcc nvidia-smi python3.10 git-lfs; do
  check_command "$command_name"
done

cuda_home="${CUDA_HOME:-/usr/local/cuda-11.8}"
trt_root="${TRT_DIR:-}"

[[ -f "$cuda_home/include/cuda_runtime.h" ]] \
  && echo "[ok] CUDA_HOME=$cuda_home" \
  || { echo "[missing] CUDA headers under $cuda_home"; failed=1; }

if [[ -n "$trt_root" && -f "$trt_root/include/NvInfer.h" ]]; then
  echo "[ok] TRT_DIR=$trt_root"
elif [[ -f /usr/include/x86_64-linux-gnu/NvInfer.h ]]; then
  echo "[ok] system TensorRT headers"
else
  echo "[missing] TensorRT 8.6 headers; set TRT_DIR"
  failed=1
fi

for file in \
  model/wood.engine \
  model/unet.engine \
  native/x86_64/libgm.so \
  python/CREStereo/models/crestereo_eth3d.pth \
  python/SelectiveIGEV/middlebury_finetune.pth \
  python/SelectiveIGEV/weights/mobilenetv2_100_ra-b33bc2c4.pth \
  python/EfficientLoFTR/weights/eloftr_outdoor.ckpt; do
  [[ -s "$repo_dir/$file" ]] \
    && echo "[ok] $file" \
    || { echo "[missing] $file"; failed=1; }
done

if [[ $failed -ne 0 ]]; then
  echo "Environment check failed." >&2
  exit 1
fi

echo "Environment check passed."
