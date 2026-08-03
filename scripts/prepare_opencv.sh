#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
lib_dir="$repo_dir/third_party/opencv/lib"

shopt -s nullglob
libraries=("$lib_dir"/libopencv_*.so.4.10.0)
if [[ ${#libraries[@]} -eq 0 ]]; then
  echo "OpenCV 4.10 libraries were not found. Run: git lfs pull" >&2
  exit 1
fi

for library in "${libraries[@]}"; do
  stem="${library%.4.10.0}"
  ln -sfn "$(basename "$library")" "${stem}.410"
  ln -sfn "$(basename "${stem}.410")" "$stem"
done

echo "OpenCV 4.10 runtime links are ready in $lib_dir"
