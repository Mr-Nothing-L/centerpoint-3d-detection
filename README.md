# CenterPoint 3D Object Detection / CenterPoint 三维目标检测

[English](#english) | [中文](#chinese)

---

<span id="english"></span>
## English

A 3D object detection project based on [CenterPoint](https://arxiv.org/abs/2006.11275), supporting LiDAR-based perception for autonomous driving. Includes PyTorch training framework, CUDA/TensorRT C++ inference, and a full ROS-based multi-sensor perception system.

### Project Structure

```
.
├── CenterPoint/                    # PyTorch training framework
│   ├── det3d/                      # Core detection code (voxelization, backbone, head, loss)
│   ├── configs/                    # Config files (CenterPoint variants for nuScenes/Waymo)
│   ├── tools/                      # Training/evaluation scripts
│   ├── onnx_export/                # ONNX export utilities
│   ├── nuscenes-devkit/            # nuScenes dataset toolkit
│   ├── apex/                       # NVIDIA APEX mixed precision training
│   ├── demo/                       # Demo images
│   └── docs/                       # Documentation
│
├── CUDA-CenterPoint/               # CUDA/TensorRT C++ inference
│   ├── src/                        # CUDA kernels and C++ implementation
│   ├── include/                    # Header files
│   ├── 3rdparty/libspconv/         # Sparse convolution headers
│   ├── tool/                       # Build scripts
│   └── CMakeLists.txt
│
├── detector.cpp / detector.h       # Standalone C++ inference wrapper
│
├── catkin_ws_pointcloud_yukong_250214/  # Full ROS workspace (latest)
│   └── src/
│       ├── point_cloud/            # LiDAR 3D detection (CenterPoint + clustering + tracking)
│       ├── camera/                 # Camera detection (YOLO + recognition + traffic light)
│       ├── lane_det/               # Lane detection
│       └── trajectory/             # Trajectory prediction & visualization
│
├── bag2pcd.py                      # ROS bag to PCD converter
├── Dockerfile                      # Docker build config
└── README.md
```

### Modules

| Module | Description |
|--------|-------------|
| **CenterPoint** | PyTorch training framework for 3D object detection |
| **CUDA-CenterPoint** | High-performance inference with CUDA kernels + TensorRT |
| **detector.cpp** | Standalone C++ inference wrapper |
| **ROS Workspace** | Full perception stack: LiDAR + Camera + Lane + Trajectory |

### Model

CenterPoint uses voxelization + sparse 3D convolution + center-based detection head.

| Component | Description |
|-----------|-------------|
| Voxelization | Point cloud to voxel grid |
| Backbone | Sparse 3D CNN (spconv) |
| Neck | RPN + CenterHead |
| Output | 3D bounding boxes + velocity + attributes |
| Dataset | nuScenes / Waymo |

#### Model Download

ONNX and TensorRT model files are available from [Releases](../../releases).

You can also export from PyTorch checkpoint:

```bash
cd CenterPoint
python onnx_export/export-scn.py --config configs/nusc/voxelnet/... --checkpoint checkpoint/epoch_20.pth
```

### Dependencies

#### Python (Training)

```bash
pip install -r CenterPoint/requirements.txt
cd CenterPoint && bash setup.sh
```

Key deps: `torch`, `spconv`, `mmcv`, `nuscenes-devkit`

#### C++ (Inference)

- CUDA >= 11.4
- TensorRT >= 8.4
- libspconv (sm_80, sm_86, sm_87)
- OpenCV
- ROS Melodic/Noetic (for ROS nodes)

### Usage

#### 1. Train

```bash
cd CenterPoint
python tools/train.py configs/nusc/voxelnet/nusc_centerpoint_voxelnet_0075voxel_fix_bn_z.py
```

#### 2. Evaluate

```bash
python tools/centerpoint_eval.py configs/... --checkpoint checkpoint/epoch_20.pth
```

#### 3. Export ONNX

```bash
python onnx_export/export-scn.py --config configs/... --checkpoint checkpoint/epoch_20.pth
```

#### 4. C++ Inference (CUDA-CenterPoint)

```bash
cd CUDA-CenterPoint
mkdir build && cd build
cmake ..
make
./centerpoint
```

#### 5. ROS Node

```bash
cd catkin_ws_pointcloud_yukong_250214
catkin_make
source devel/setup.bash
roslaunch point_cloud point_cloud.launch
```

### ROS Perception Stack

The `catkin_ws_pointcloud_yukong_250214` workspace contains a complete autonomous driving perception system:

| Package | Function |
|---------|----------|
| `point_cloud` | LiDAR 3D detection (CenterPoint) + Euclidean clustering + grid ground filter + SORT tracking |
| `camera` | Camera object detection (YOLO) + traffic sign recognition + traffic light detection |
| `lane_det` | Lane detection (lane line detection) |
| `trajectory` | Trajectory prediction and visualization |

### Datasets

- [nuScenes](https://www.nuscenes.org/)
- [Waymo Open Dataset](https://waymo.com/open/)

### License

MIT License

---

<span id="chinese"></span>
## 中文

基于 [CenterPoint](https://arxiv.org/abs/2006.11275) 的三维目标检测项目，支持自动驾驶激光雷达感知。包含 PyTorch 训练框架、CUDA/TensorRT C++ 推理以及完整的 ROS 多传感器感知系统。

### 项目结构

```
.
├── CenterPoint/                    # PyTorch 训练框架
│   ├── det3d/                      # 核心检测代码（体素化、主干网络、检测头、损失函数）
│   ├── configs/                    # 配置文件（CenterPoint 多数据集变体）
│   ├── tools/                      # 训练/评估脚本
│   ├── onnx_export/                # ONNX 导出工具
│   ├── nuscenes-devkit/            # nuScenes 数据集工具包
│   ├── apex/                       # NVIDIA APEX 混合精度训练
│   ├── demo/                       # 演示图片
│   └── docs/                       # 文档
│
├── CUDA-CenterPoint/               # CUDA/TensorRT C++ 推理
│   ├── src/                        # CUDA 核函数与 C++ 实现
│   ├── include/                    # 头文件
│   ├── 3rdparty/libspconv/         # 稀疏卷积头文件
│   ├── tool/                       # 构建脚本
│   └── CMakeLists.txt
│
├── detector.cpp / detector.h       # 独立 C++ 推理封装
│
├── catkin_ws_pointcloud_yukong_250214/  # 完整 ROS 工作空间（最新版）
│   └── src/
│       ├── point_cloud/            # 激光雷达 3D 检测（CenterPoint + 聚类 + 跟踪）
│       ├── camera/                 # 相机检测（YOLO + 识别 + 红绿灯）
│       ├── lane_det/               # 车道线检测
│       └── trajectory/             # 轨迹预测与可视化
│
├── bag2pcd.py                      # ROS bag 转 PCD 工具
├── Dockerfile                      # Docker 构建配置
└── README.md
```

### 模块说明

| 模块 | 说明 |
|------|------|
| **CenterPoint** | 三维目标检测 PyTorch 训练框架 |
| **CUDA-CenterPoint** | CUDA 核函数 + TensorRT 高性能推理 |
| **detector.cpp** | 独立 C++ 推理封装 |
| **ROS 工作空间** | 完整感知栈：激光雷达 + 相机 + 车道线 + 轨迹 |

### 模型说明

CenterPoint 使用体素化 + 稀疏 3D 卷积 + 基于中心的检测头。

| 组件 | 说明 |
|------|------|
| 体素化 | 点云转为体素网格 |
| 主干网络 | 稀疏 3D CNN (spconv) |
| 检测头 | RPN + CenterHead |
| 输出 | 3D 边界框 + 速度 + 属性 |
| 数据集 | nuScenes / Waymo |

### 模型下载

ONNX 和 TensorRT 模型文件可从 [Releases](../../releases) 页面下载。

也可从 PyTorch 权重自行导出：

```bash
cd CenterPoint
python onnx_export/export-scn.py --config configs/nusc/voxelnet/... --checkpoint checkpoint/epoch_20.pth
```

### 环境依赖

#### Python（训练）

```bash
pip install -r CenterPoint/requirements.txt
cd CenterPoint && bash setup.sh
```

主要依赖：`torch`, `spconv`, `mmcv`, `nuscenes-devkit`

#### C++（推理）

- CUDA >= 11.4
- TensorRT >= 8.4
- libspconv (sm_80, sm_86, sm_87)
- OpenCV
- ROS Melodic/Noetic（ROS 节点需要）

### 使用说明

#### 1. 训练

```bash
cd CenterPoint
python tools/train.py configs/nusc/voxelnet/nusc_centerpoint_voxelnet_0075voxel_fix_bn_z.py
```

#### 2. 评估

```bash
python tools/centerpoint_eval.py configs/... --checkpoint checkpoint/epoch_20.pth
```

#### 3. 导出 ONNX

```bash
python onnx_export/export-scn.py --config configs/... --checkpoint checkpoint/epoch_20.pth
```

#### 4. C++ 推理（CUDA-CenterPoint）

```bash
cd CUDA-CenterPoint
mkdir build && cd build
cmake ..
make
./centerpoint
```

#### 5. ROS 节点

```bash
cd catkin_ws_pointcloud_yukong_250214
catkin_make
source devel/setup.bash
roslaunch point_cloud point_cloud.launch
```

### ROS 感知系统

`catkin_ws_pointcloud_yukong_250214` 工作空间包含完整的自动驾驶感知系统：

| 功能包 | 功能 |
|--------|------|
| `point_cloud` | 激光雷达 3D 检测（CenterPoint）+ 欧几里得聚类 + 网格地面滤波 + SORT 跟踪 |
| `camera` | 相机目标检测（YOLO）+ 交通标志识别 + 红绿灯检测 |
| `lane_det` | 车道线检测 |
| `trajectory` | 轨迹预测与可视化 |

### 数据集

- [nuScenes](https://www.nuscenes.org/)
- [Waymo Open Dataset](https://waymo.com/open/)

### 许可证

MIT License
