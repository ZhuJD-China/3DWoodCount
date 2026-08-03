<div align="center">
  <strong>English</strong> | <a href="README.zh-CN.md">简体中文</a>
</div>

# 3DWoodCount: 3D Wood Detection, Counting, and Diameter Measurement

3DWoodCount is a multi-camera vision system for detecting log end faces, reconstructing their 3D geometry, counting logs, and measuring their minor diameters. It combines YOLOv5 detection, UNet segmentation, CREStereo / Selective-IGEV disparity estimation, LightGlue / EfficientLoFTR feature matching, and multi-view point-cloud fusion.

![Reference result for wood detection and counting](docs/assets/reference-output.jpg)

> [!IMPORTANT]
> The current project targets **Ubuntu 22.04, an x86_64 NVIDIA GPU, CUDA 11.8, and TensorRT 8.6.1.6**. TensorRT engines are tied to the TensorRT version, CUDA version, and GPU architecture. They cannot be expected to run directly on Windows, CPU-only systems, or incompatible NVIDIA GPU environments.

## Features

- Stereo rectification and stitching for multiple groups of nine cameras per side
- YOLOv5-based log end-face detection
- UNet-based end-face contour segmentation
- CREStereo / Selective-IGEV stereo disparity estimation
- LightGlue / EfficientLoFTR feature matching within and across camera groups
- Multi-view point-cloud generation, registration, and fusion
- Log counting, minor-diameter measurement, and result visualization
- MQTT-based task submission, status queries, and result delivery
- Monocular and stereo calibration with calibration accuracy checks

## Processing Pipeline

```text
Multi-camera images
   |
   +-- Stereo rectification (rectify_)
   +-- YOLOv5 detection + UNet segmentation
   +-- Disparity estimation + feature matching
   +-- Per-group point-cloud generation (processGroup_)
   +-- Multi-group point-cloud fusion (merge_)
   +-- Count, minor diameters, JSON, and visualization output
```

## Repository Layout

| Path | Description |
| --- | --- |
| `wppmain.cpp` | MQTT service entry point and task scheduler |
| `wpp_api.cpp` | 3D reconstruction, Python integration, and result generation |
| `ai/` | TensorRT detection, segmentation, and CUDA preprocessing |
| `pointlab/` | Point-cloud processing, contours, and minor-diameter calculation |
| `python/` | Depth-estimation and feature-matching models |
| `model/` | YOLOv5 and UNet TensorRT engines |
| `native/x86_64/` | Native 3D reconstruction libraries required by the project |
| `third_party/opencv/` | OpenCV 4.10 build matching the native library ABI |
| `examples/` | Minimal left/right sample data and calibration XML files |
| `scripts/` | Environment setup, validation, build, run, and MQTT demo scripts |

## Quick Start

### 1. Clone the Repository and Pull LFS Assets

Models, TensorRT engines, OpenCV libraries, native libraries, and sample images are managed with Git LFS.

```bash
git lfs install
git clone https://github.com/ZhuJD-China/3DWoodCount.git
cd 3DWoodCount
git lfs pull
python3 scripts/verify_repo.py
```

If `verify_repo.py` reports that a required asset is still an LFS pointer, make sure Git LFS is installed and run `git lfs pull` again.

### 2. Prepare the Runtime Environment

Host requirements:

- Ubuntu 22.04 x86_64
- An NVIDIA driver installation for which `nvidia-smi` works
- CUDA Toolkit 11.8, normally installed at `/usr/local/cuda-11.8`
- TensorRT 8.6.1.6
- Python 3.10
- At least 12 GB of GPU memory recommended; 16 GB or more is recommended for complete multi-group processing

Configure the CUDA and TensorRT paths:

```bash
export CUDA_HOME=/usr/local/cuda-11.8
export TRT_DIR=/opt/TensorRT-8.6.1.6
export PATH="$CUDA_HOME/bin:$PATH"
export LD_LIBRARY_PATH="$TRT_DIR/lib:$TRT_DIR/targets/x86_64-linux-gnu/lib:$CUDA_HOME/lib64:${LD_LIBRARY_PATH:-}"
```

Install the system dependencies and create the Python environment:

```bash
./scripts/bootstrap.sh
./scripts/check_env.sh
```

`bootstrap.sh` does not download TensorRT. Install the NVIDIA TensorRT package separately for the driver and CUDA versions available on the target machine.

### 3. Build

```bash
./scripts/build.sh
```

Build outputs:

```text
build/bin/wpp          Main MQTT service
build/bin/yolov5       YOLOv5 TensorRT conversion utility
build/bin/calcdiam     Diameter calculation utility
build/lib/*.so         Project shared libraries
```

### 4. Start MQTT and the Processing Service

Use an existing Mosquitto installation or start the broker included in this repository:

```bash
docker compose up -d mqtt
./scripts/run.sh
```

The default broker is `tcp://127.0.0.1:1883`. Change it in `config/wpp_config.yaml` when required.

### 5. Run the Minimal Sample

Open another terminal and submit the left-side sample:

```bash
source .venv/bin/activate
python scripts/demo_mqtt.py --side left
```

Submit the right-side sample:

```bash
python scripts/demo_mqtt.py --side right
```

Submit both sides sequentially:

```bash
python scripts/demo_mqtt.py --side both
```

The sample contains one group of nine images for each side. It is intended to verify the complete invocation path and dependency layout. A production dataset normally contains 15 to 30 groups.

## Input Data Format

Organize the data for each side by group number. Every group contains the source images in camera order:

```text
dataset/
|-- left/
|   |-- 1/
|   |   |-- camera_1.jpg
|   |   |-- camera_2.jpg
|   |   `-- ... 9 images in total
|   |-- 2/
|   `-- ...
`-- right/
    `-- ...
```

The calibration directory must contain `calib1.xml` through `calib9.xml`, plus `calib12.xml` through `calib89.xml` for adjacent camera pairs.

Example message for the `wyzl/wpp/group_all` MQTT topic:

```json
{
  "uuid": "demo-left",
  "wagonId": "DEMO-WOOD",
  "datasetDir": "/absolute/path/to/dataset/left",
  "resultDir": "/absolute/path/to/dataset/left",
  "groups": 1,
  "width": 4024,
  "height": 3036,
  "dw": 1006,
  "dh": 759,
  "imgNames": [
    "DA3006004.jpg",
    "DA3006038.jpg",
    "DA0277398.jpg",
    "DA3005984.jpg",
    "DA1991297.jpg",
    "DA3006065.jpg",
    "DA1991232.jpg",
    "DA3006054.jpg",
    "DA1991313.jpg"
  ],
  "calibDir": "/absolute/path/to/calibration/left"
}
```

## Main Outputs

| File | Description |
| --- | --- |
| `output.jpg` | Visualization with detections, identifiers, and measured diameters |
| `output.json` | Log count, position, and diameter results |
| `points.json` | 3D point-cloud coordinates |
| `color.png` / `colorMerge.png` | Stitched and fused image results |
| `*.ply` | Intermediate and final point clouds |

Runtime logs are written to `logs/wpp.log` by default.

## Configuration

`config/wpp_config.yaml` controls:

- MQTT broker address and client ID
- Source-image and depth-processing dimensions
- Depth range
- Feature-matching thresholds
- Wood detection confidence
- Calibration checkerboard parameters
- Left/right processing branch selection

Adjust these values for the camera installation, calibration data, GPU capacity, and network environment before production deployment.

## Troubleshooting

### `libopencv_core.so.410: cannot open shared object file`

Prepare the bundled OpenCV runtime first:

```bash
./scripts/prepare_opencv.sh
```

Then start the service with `./scripts/run.sh`. The run script adds the bundled OpenCV 4.10 libraries to the dynamic loader path.

### TensorRT Engine Deserialization Fails

TensorRT engines are generally not portable across major TensorRT versions, CUDA versions, or GPU architectures. Use TensorRT 8.6.1.6 with CUDA 11.8, or regenerate `model/*.engine` on the target machine.

### Python Runs Out of CUDA Memory

- Start with the single-side, single-group sample
- Stop other GPU workloads
- Reduce `dw` and `dh`
- Confirm that `CUDA_VISIBLE_DEVICES` selects the intended GPU

### MQTT Connects but No Task Is Processed

Check the broker address in `config/wpp_config.yaml`, then monitor the service and MQTT traffic:

```bash
tail -f logs/wpp.log
mosquitto_sub -h 127.0.0.1 -t 'wyzl/wpp/#' -v
```

## Reproducibility Notes

This repository includes the source code, current production models, Python weights, OpenCV 4.10 runtime, native reconstruction libraries, configuration, calibration files, and a minimal two-side sample. Repository structure, Git LFS assets, Python syntax, sample completeness, model presence, and shell scripts have been checked.

The repository was prepared on Windows, so the complete Linux + NVIDIA GPU inference pipeline could not be executed in the preparation environment. Final end-to-end validation must be performed on a compatible Linux GPU machine using the versions listed above.

For architecture details and maintenance guidance, see [docs/PROJECT_GUIDE.md](docs/PROJECT_GUIDE.md).

## License and Third-Party Components

The main repository is licensed under [Apache-2.0](LICENSE). Model implementations, weights, and portions of the source code originate from several open-source projects and may use different licenses; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

The project owner should confirm redistribution rights for the bundled `libgm.so` and `libgl.so` native libraries.
