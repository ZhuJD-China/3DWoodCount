#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
skip_apt=0
skip_python=0

for arg in "$@"; do
  case "$arg" in
    --skip-apt) skip_apt=1 ;;
    --skip-python) skip_python=1 ;;
    *) echo "Unknown option: $arg" >&2; exit 2 ;;
  esac
done

cd "$repo_dir"

if [[ $skip_apt -eq 0 ]]; then
  if ! command -v apt-get >/dev/null 2>&1; then
    echo "apt-get was not found; rerun with --skip-apt and install dependencies manually." >&2
    exit 1
  fi

  sudo apt-get update
  sudo apt-get install -y \
    build-essential cmake ninja-build pkg-config git-lfs \
    python3.10 python3.10-dev python3.10-venv \
    libeigen3-dev libjsoncpp-dev libcurl4-openssl-dev libzlog-dev \
    libpaho-mqtt-dev libpaho-mqttpp-dev \
    libopencv-dev libgtk2.0-0 libjpeg-turbo8 libpng16-16 libtiff5 \
    mosquitto mosquitto-clients
fi

if command -v git-lfs >/dev/null 2>&1; then
  git lfs pull
else
  echo "git-lfs is required. Install it before continuing." >&2
  exit 1
fi

"$repo_dir/scripts/prepare_opencv.sh"

if [[ $skip_python -eq 0 ]]; then
  python3.10 -m venv .venv
  .venv/bin/python -m pip install --upgrade pip setuptools wheel
  .venv/bin/python -m pip install -r requirements.txt
fi

python3 scripts/verify_repo.py
echo "Bootstrap complete. Set CUDA_HOME and TRT_DIR, then run ./scripts/build.sh"
