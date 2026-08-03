#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "Usage: $0 OUTPUT_DIR" >&2
  exit 2
fi

mkdir -p "$1"
cp input_points.json points.json points.yaml colorMerge.png colorGroup.png color.png "$1/"
