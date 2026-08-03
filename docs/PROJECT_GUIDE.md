# 3DWoodCount 架构与接手指南

## 系统边界

项目算法服务负责接收已经采集的多相机图像和标定文件，完成木材端面的识别、分割、三维重建、点云融合、计数与径级计算。相机采集 Qt 程序、设备 API 和现场硬件控制不在本仓库源码范围内。

## 核心模块

### MQTT 与任务调度

`wppmain.cpp` 连接 MQTT broker，订阅任务、标定、状态和结果查询主题。任务会写入 `tasks/`，算法进程异常退出后可根据任务记录恢复。

### 检测与分割

`ai/wpp_ai.cpp` 负责加载 `model/wood.engine` 和 `model/unet.engine`。木材检测使用 640×640 输入，端面分割使用 256×256 输入。模型在进程启动时反序列化到 GPU。

### 深度与匹配

- `python/genDepth.py`：CREStereo + LightGlue
- `python/merge2.py`：Selective-IGEV + EfficientLoFTR

C++ 通过根目录的 `genDepth.sh` 和 `genDepth2.sh` 调用 Python。模型权重由 Git LFS 管理。

### 三维重建

`native/x86_64/libgm.so` 提供 `rectify_`、`processGroup_` 和 `merge_` 等核心接口，声明位于 `include/guangxi_reconstruct_lib.h`。该库依赖 CUDA 11 和 OpenCV 4.10。

### 点云后处理

`pointlab/` 中的头文件完成轮廓融合、平面拟合、旋转对齐、短轴搜索和可视化。最终结果由 `wpp_api.cpp` 输出为 JSON、图片和 PLY。

## 关键版本

| 组件 | 目标版本 |
| --- | --- |
| OS | Ubuntu 22.04 x86_64 |
| CUDA | 11.8 |
| TensorRT | 8.6.1.6 |
| OpenCV C++ | 4.10.0（仓库内置） |
| Python | 3.10 |
| CMake | 3.22+ |
| C++ | C++14 |

## 运行目录约束

当前代码使用相对路径读取模型、配置和脚本，因此必须从仓库根目录启动。统一使用：

```bash
./scripts/run.sh
```

不要直接从 `build/bin/` 目录执行 `./wpp`，否则会找不到 `model/`、`config/` 和 Python 脚本。

## 生产数据建议

- 原始采集数据、运行日志和大规模点云不应提交到 Git。
- 生产模型和共享库应使用 Git LFS 或发布制品管理。
- 标定文件应按设备/站点/日期版本化，避免覆盖。
- TensorRT Engine 更新时同时记录 CUDA、TensorRT、GPU 型号和 SHA-256。
- 修改相机顺序后必须同步修改 MQTT 请求中的 `imgNames`。

## 安全注意事项

MQTT 请求中的数据路径会进入现有 C++/Shell 调用链，只应连接可信 broker，并限制服务账号对文件系统的访问权限。公网部署时应启用 MQTT 认证和 TLS，不要使用示例中的匿名 broker 配置。
