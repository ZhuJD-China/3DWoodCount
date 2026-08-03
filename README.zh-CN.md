<div align="center">
  <a href="README.md">English</a> | <strong>简体中文</strong>
</div>

# 3DWoodCount：木材 3D 识别、计数与径级测量

基于多相机立体视觉、深度学习和点云融合的木材端面识别系统。项目使用 YOLOv5 检测木材、UNet 提取端面轮廓、CREStereo / Selective-IGEV 估计视差、LightGlue / EfficientLoFTR 完成特征匹配，再通过多视角点云融合计算木材数量与短径。

![木材识别与计数参考结果](docs/assets/reference-output.jpg)

> 当前工程面向 **Ubuntu 22.04 + x86_64 NVIDIA GPU + CUDA 11.8 + TensorRT 8.6.1.6**。TensorRT Engine 与 CUDA/TensorRT/GPU 架构强相关，不支持直接在 Windows 或纯 CPU 环境运行。

## 功能

- 9 相机单侧、多组图像的立体校正与拼接
- YOLOv5 木材端面检测
- UNet 端面轮廓分割
- CREStereo / Selective-IGEV 双目视差估计
- LightGlue / EfficientLoFTR 组内与组间特征匹配
- 多视角点云生成、配准与融合
- 木材数量统计、短径计算和结果可视化
- MQTT 任务接收、状态查询和结果返回
- 单目、双目标定及标定精度检查

## 处理流程

```text
多相机原图
   │
   ├─ 立体校正 rectify_
   ├─ YOLOv5 检测 + UNet 分割
   ├─ 视差估计 + 特征匹配
   ├─ 单组点云 processGroup_
   ├─ 多组点云融合 merge_
   └─ 数量、短径、JSON、可视化图片
```

## 仓库内容

| 路径 | 说明 |
| --- | --- |
| `wppmain.cpp` | MQTT 服务入口和任务调度 |
| `wpp_api.cpp` | 3D 重建、Python 调用和结果生成 |
| `ai/` | TensorRT 检测、分割和 CUDA 预处理 |
| `pointlab/` | 点云、轮廓和短径计算 |
| `python/` | 深度估计与特征匹配模型 |
| `model/` | YOLOv5、UNet TensorRT Engine |
| `native/x86_64/` | 项目所需的本地 3D 重建动态库 |
| `third_party/opencv/` | 与本地库 ABI 匹配的 OpenCV 4.10 |
| `examples/` | 最小双侧样例和标定 XML |
| `scripts/` | 环境检查、安装、构建、运行和 MQTT 演示 |

## 快速开始

### 1. 克隆并获取 LFS 文件

模型、Engine、OpenCV 和本地动态库由 Git LFS 管理。

```bash
git lfs install
git clone https://github.com/ZhuJD-China/3DWoodCount.git
cd 3DWoodCount
git lfs pull
python3 scripts/verify_repo.py
```

如果 `verify_repo.py` 提示某文件仍是 LFS pointer，请确认已安装 Git LFS 后重新执行 `git lfs pull`。

### 2. 准备运行环境

主机要求：

- Ubuntu 22.04 x86_64
- NVIDIA 驱动可正常执行 `nvidia-smi`
- CUDA Toolkit 11.8，通常位于 `/usr/local/cuda-11.8`
- TensorRT 8.6.1.6
- Python 3.10
- 建议显存 12 GB 以上；完整多组处理建议 16 GB 以上

设置 TensorRT 和 CUDA 路径：

```bash
export CUDA_HOME=/usr/local/cuda-11.8
export TRT_DIR=/opt/TensorRT-8.6.1.6
export PATH="$CUDA_HOME/bin:$PATH"
export LD_LIBRARY_PATH="$TRT_DIR/lib:$TRT_DIR/targets/x86_64-linux-gnu/lib:$CUDA_HOME/lib64:${LD_LIBRARY_PATH:-}"
```

自动安装系统依赖和 Python 环境：

```bash
./scripts/bootstrap.sh
./scripts/check_env.sh
```

`bootstrap.sh` 不会自动下载 TensorRT；NVIDIA 的 TensorRT 需要根据本机驱动/CUDA 环境单独安装。

### 3. 构建

```bash
./scripts/build.sh
```

生成文件：

```text
build/bin/wpp          MQTT 主服务
build/bin/yolov5       YOLOv5 TensorRT 转换工具
build/bin/calcdiam     径级计算工具
build/lib/*.so         项目共享库
```

### 4. 启动 MQTT 和算法服务

可以使用系统 Mosquitto，也可以直接启动仓库自带的 Compose 服务：

```bash
docker compose up -d mqtt
./scripts/run.sh
```

默认连接 `tcp://127.0.0.1:1883`，可修改 `config/wpp_config.yaml`。

### 5. 使用最小样例触发任务

另开终端：

```bash
source .venv/bin/activate
python scripts/demo_mqtt.py --side left
```

处理右侧：

```bash
python scripts/demo_mqtt.py --side right
```

同时依次提交双侧任务：

```bash
python scripts/demo_mqtt.py --side both
```

样例只包含一组、每侧 9 张图片，目的是验证完整调用链和依赖是否正确。生产数据通常包含 15～30 组。

## 输入数据格式

每一侧的数据目录按组号组织，每组包含按相机顺序排列的原图：

```text
dataset/
├── left/
│   ├── 1/
│   │   ├── camera_1.jpg
│   │   ├── camera_2.jpg
│   │   └── ... 共 9 张
│   ├── 2/
│   └── ...
└── right/
    └── ...
```

标定目录需要包含 `calib1.xml`～`calib9.xml` 和相邻相机的 `calib12.xml`～`calib89.xml`。

MQTT `wyzl/wpp/group_all` 消息示例：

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

## 主要输出

| 文件 | 内容 |
| --- | --- |
| `output.jpg` | 检测、编号与径级可视化 |
| `output.json` | 木材数量、位置和径级结果 |
| `points.json` | 3D 点云坐标 |
| `color.png` / `colorMerge.png` | 拼接和融合结果 |
| `*.ply` | 中间及最终点云 |

运行日志默认写入 `logs/wpp.log`。

## 配置

`config/wpp_config.yaml` 包含：

- MQTT 地址和客户端 ID
- 原图与深度处理尺寸
- 深度范围
- 特征匹配阈值
- 木材检测置信度
- 标定棋盘参数
- 左/右分支选择

生产部署前请根据相机、标定数据和网络环境调整参数。

## 常见问题

### `libopencv_core.so.410: cannot open shared object file`

先执行：

```bash
./scripts/prepare_opencv.sh
```

再通过 `./scripts/run.sh` 启动；该脚本会自动设置仓库内 OpenCV 4.10 的动态库路径。

### TensorRT Engine 反序列化失败

Engine 通常不能跨 TensorRT 大版本、CUDA 版本或 GPU 架构直接复用。请使用 TensorRT 8.6.1.6 + CUDA 11.8，或在目标机器重新生成 `model/*.engine`。

### Python CUDA 内存不足

- 先只运行单侧、单组样例
- 关闭其他 GPU 进程
- 调小 `dw` / `dh`
- 确认 `CUDA_VISIBLE_DEVICES` 指向正确 GPU

### MQTT 已连接但没有任务

检查 `config/wpp_config.yaml` 中 broker 地址，并订阅日志：

```bash
tail -f logs/wpp.log
mosquitto_sub -h 127.0.0.1 -t 'wyzl/wpp/#' -v
```

## 可复现性说明

仓库已经包含源码、当前生产模型、Python 权重、OpenCV 4.10、本地重建库、配置和最小样例。由于当前整理环境是 Windows，无法在本机完成 Linux + NVIDIA GPU 的端到端运行验证；已完成仓库结构、LFS、Python 语法、模型/样例完整性和脚本静态检查。目标 Linux GPU 主机仍需按上面的环境版本进行最终验证。

更详细的架构与接手说明见 [docs/PROJECT_GUIDE.md](docs/PROJECT_GUIDE.md)。

## 许可证与第三方组件

项目主仓库使用 [Apache-2.0](LICENSE)。模型实现、权重和部分代码来自多个开源项目，其许可证可能不同，详见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。本地 `libgm.so` / `libgl.so` 的再分发权限应由项目所有者确认。
