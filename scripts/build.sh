#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build_dir="${WPP_BUILD_DIR:-$repo_dir/build}"
cuda_home="${CUDA_HOME:-/usr/local/cuda-11.8}"

cd "$repo_dir"
"$repo_dir/scripts/prepare_opencv.sh"

export PATH="$cuda_home/bin:$PATH"

cmake -S "$repo_dir" -B "$build_dir" -G Ninja \
  -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}" \
  -DCMAKE_CUDA_COMPILER="$cuda_home/bin/nvcc" \
  -DWPP_TENSORRT_ROOT="${TRT_DIR:-}"

cmake --build "$build_dir" --parallel "${WPP_BUILD_JOBS:-$(nproc)}"
echo "Build complete: $build_dir/bin/wpp"
