#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build_dir="${WPP_BUILD_DIR:-$repo_dir/build}"
cuda_home="${CUDA_HOME:-/usr/local/cuda-11.8}"
trt_root="${TRT_DIR:-}"

cd "$repo_dir"
"$repo_dir/scripts/prepare_opencv.sh"
mkdir -p data result tasks logs crash_record

if [[ ! -x "$build_dir/bin/wpp" ]]; then
  echo "Missing $build_dir/bin/wpp. Run ./scripts/build.sh first." >&2
  exit 1
fi

export WPP_PYTHON="${WPP_PYTHON:-$repo_dir/.venv/bin/python}"
export LD_LIBRARY_PATH="$build_dir/lib:$repo_dir/native/x86_64:$repo_dir/third_party/opencv/lib:$cuda_home/lib64:${trt_root:+$trt_root/lib:$trt_root/targets/x86_64-linux-gnu/lib:}${LD_LIBRARY_PATH:-}"

exec "$build_dir/bin/wpp"
