# OmniCarto-3D

[![CI](https://github.com/mouradkun5-maker/OmniCarto-3D/actions/workflows/ci.yml/badge.svg)](https://github.com/mouradkun5-maker/OmniCarto-3D/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)](omnicarto_core/CMakeLists.txt)
[![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E.svg)](omnicarto_ros2/package.xml)

多激光雷达紧耦合 3D LIO-SLAM，外加一套 Cartographer 风格的 C++ 工程底座和一个浏览器运维台。

算法这一层是点级时间切片 + 广义 IESKF + 6 轴退化处理 + ScanContext3D 回环；工程这一层是无 ROS 依赖的纯 C++17 核心、版本化 `.omap` 地图、确定性离线跑包、双速率纯定位。两者装在同一个 `MapBuilder` 门面后面，ROS 2 节点、离线 CLI 和 Web 控制台都只是它的调用方。

![NTU VIRAL tnp_01 双雷达重建](docs/meeting/images/tnp01_3d_map.png)

*NTU VIRAL `tnp_01`，双 Ouster OS1-16，580 s，3.8 亿输入点，86 次回环。左：俯视图与优化后轨迹；右：按高程着色的 3D 视图。*

---

## 目录

- [动态演示 / Demo](#动态演示--demo)
- [特性](#特性)
- [实测结果](#实测结果)
- [架构](#架构)
- [安装](#安装)
- [使用](#使用)
- [OmniCarto Studio](#omnicarto-studio)
- [配置](#配置)
- [测试与 CI](#测试与-ci)
- [已知限制](#已知限制)
- [目录结构](#目录结构)
- [License](#license)

---

## 动态演示 / Demo

以下三段均为真实 ROS 2 数据包在线回放与 `.omap` 资产操作的 `LIVE_ROS2` 实录（非合成 MOCK 数据）。

### 1. 实时建图（Mapping）

<img src="docs/assets/demo-mapping.gif" width="800" alt="NTU VIRAL tnp_01 双雷达实时建图">

看双雷达点云（L0 青色 / L1 琥珀色）随飞行实时生长、全局点云持续累积，以及后端回环约束维持中庭墙面与屋顶桁架对齐（全序列实测累计 86 次回环，见下方实测结果）。  
Watch dual-LiDAR scans (L0 cyan / L1 amber) grow in real time as the global map accumulates and backend loop closures keep the hall walls and roof trusses aligned (86 loops across the full run).

> 出处：数据集 `NTU VIRAL tnp_01`（`tnp_01_ros2_db3`，截取 `01:00–01:40` 片段，2× 速） | 配置：[`config/datasets/ntu_viral.yaml`](config/datasets/ntu_viral.yaml) | 提交：`66a3f75`

### 2. 纯定位（Pure Localization）

<img src="docs/assets/demo-purelocalization.gif" width="800" alt="NTU VIRAL tnp_01 冻结底图纯定位">

看载入冻结 `.omap` 先验底图后，实时双雷达扫描与底图结构紧贴重合，右侧 6-DoF 位姿数字与 `TRACKING` 状态在双速率 TF 纠偏下保持连续平滑、无阶跃跳变。  
Watch live dual-LiDAR scans lock onto the frozen `.omap` prior map while the 6-DoF pose readout and `TRACKING` state stay smooth and jump-free under dual-rate TF correction.

> 出处：数据集 `NTU VIRAL tnp_01`（`tnp_01_ros2_db3` + 先验地图 `tnp01.omap`，全程 1.5× 速） | 配置：[`config/datasets/ntu_viral.yaml`](config/datasets/ntu_viral.yaml) | 提交：`66a3f75`

### 3. 地图裁剪（Map Cropping）

<img src="docs/assets/demo-mapcrop.gif" width="800" alt="Map Studio 3D 包围盒交互裁剪">

看在 Map Studio 中拖动右侧 6 轴包围盒滑块时，视口实时区分保留点云与待裁除区域，确认后直接调用 `omap_cli crop` 另存为干净的 `.omap` 地图资产。  
Watch dragging the 6-axis bounding-box sliders in Map Studio preview retained vs. clipped points in real time before saving a clean `.omap` asset via `omap_cli crop`.

> 出处：数据集 `NTU VIRAL tnp_01` 建图产物（`tnp_01_dual_lidar.omap` / `tnp01.omap`，全程 1.0× 原速） | 配置：[`config/datasets/ntu_viral.yaml`](config/datasets/ntu_viral.yaml) | 提交：`66a3f75`

---

## 特性

**算法**

- **N 路雷达点级切片**：`MultiLidarTimeSlicer` 按全局时间水位线切片合并任意数量的异步雷达，某一路超时断连后自动降级到剩余雷达，恢复后重新并入。
- **逐点去畸变**：`ContinuousDeskewer` 对每个点做基于 IMU 的 SLERP 去畸变，并传播径向/切向协方差。
- **广义 IESKF**：在 SO(3)/SE(3) 流形上融合点面残差、轮速（3 自由度 χ² 打滑门控）和非完整约束。
- **6 轴退化处理**：每次迭代对 Hessian 做特征值分解，识别弱约束方向后做解空间重映射，抑制走廊和空旷场地里的轴向漂移。
- **回环**：ScanContext3D 粗检索，ICP 精配准，PCM 一致性校验。
- **RTK 与重定位**：杆臂补偿的 ENU 锚定；先验、GNSS、全局描述子、手动拖拽四级重定位。
- **无逐点时间戳雷达**：参考时刻自动对齐到包内最晚点，避免滤波更新与观测错位造成的静止振荡。

**工程**

- **核心零中间件依赖**：`omnicarto_core` 不引入任何 `rclcpp` / `sensor_msgs` 头文件，可脱离 ROS 单独编译和测试。
- **启动前强校验**：`ConfigValidator` 检查四元数模长、协方差正定性与条件数、重复雷达 ID、外参平移量范围，出错时给出精确字段路径，直接拒绝启动。
- **`.omap` 地图资产**：Protobuf + Zstd/LZ4 + CRC32 的单文件容器，包含子图、位姿图、回环描述子索引、地标和 WGS84 锚点。
- **确定性离线跑包**：`offline_runner` 用有界滑窗最小堆排序（内存上限与包大小无关）加任务队列背压，脱离实时时钟全速运行，回环任务不丢。
- **双速率纯定位**：`odom → base_link` 高频连续输出，`map → odom` 低频、限斜率修正，下游控制器看不到位姿阶跃。
- **`/tf_static` 外参解析**：可直接从 TF 读取雷达与 IMU 外参，同样走 `ConfigValidator`。

**运维**

- 单端口浏览器控制台，LIVE_ROS2 / OFFLINE / MOCK 三种运行态，同一套代码。
- 自定义 24 字节包头 SoA 二进制 WebSocket + Latest-Wins 背压，慢客户端不会拖住 SLAM 前端。
- 前端 Three.js 使用预分配定长 GPU 缓冲，渲染循环内不触发 React 重渲染。

---

## 实测结果

所有数字都来自 `offline_runner` 全速跑包 + `tools/benchmark/evaluate_and_plot.py` 评测，配置分别是 [`config/datasets/ntu_viral.yaml`](config/datasets/ntu_viral.yaml) 和 [`config/datasets/m2dgr_plus.yaml`](config/datasets/m2dgr_plus.yaml)。

### NTU VIRAL `tnp_01`

无人机在 NTU North Plaza 室内中庭做多层升降飞行。水平和垂直各装一颗 Ouster OS1-16（10 Hz），VectorNav IMU 388 Hz，Leica 全站仪提供毫米级 3D 真值。

| 指标 | 结果 |
| :-- | :-- |
| 时长 / 输入点数 | 579.52 s / 3.80 亿点 |
| 离线速度 | 2.6× 实时，均值 14.71 ms/帧，P95 28.56 ms/帧 |
| 排序堆峰值 / 迟到丢弃 | 402 事件 / 0 |
| 后端回环 / 地图 | 86 次 / 23 个子图，708,636 点 |
| RPE 平移 | RMSE 3.96 cm，中位数 2.40 cm |
| APE 平移（SE(3) Umeyama 对齐） | RMSE 0.394 m，中位数 0.257 m |
| Z 轴漂移 | 约 6 cm（飞行高度 0 → 9.2 m，航程约 325 m） |

<table>
<tr>
<td width="50%"><img src="docs/meeting/images/tnp01_ape_xy.png" alt="XY trajectory vs Leica ground truth"></td>
<td width="50%"><img src="docs/meeting/images/tnp01_xyz_time.png" alt="XYZ vs time"></td>
</tr>
<tr>
<td align="center"><sub>XY 轨迹与 Leica 真值，颜色为 APE</sub></td>
<td align="center"><sub>X / Y / Z 随时间对比，底部为 APE 曲线</sub></td>
</tr>
</table>

APE 曲线开头约 40 s 停在 1 m 左右，这是起飞前静止阶段估计原点与真值原点的固定偏置，起飞后迅速收敛到 20–40 cm。0.394 m 的 RMSE 里这一段占了不小的比例，看相对精度请参考 RPE。

### M2DGR-Plus `parking1`

地面车在半遮挡停车场，5 Hz RoboSense 16 线（**没有逐点时间戳**）+ 100 Hz IMU + 20 Hz 轮速。这个包最初直接跑会在静止段振荡并发散，借助 `inspect_and_convert_bag.py` 的体检结果定位了两个问题：

1. IMU 比力符号取反（静止时 `a_z = -9.817 m/s²`）→ 配置项 `sensors.imu.invert_accel: true`。
2. 雷达只有帧头时间戳 → `LioFrontend` 切片参考时刻对齐到包内最晚点。

| 指标 | 修复前 | 修复后 |
| :-- | :-- | :-- |
| 静止 10 s 位姿漂移 | 指数振荡，±1.68 m | 1.3 cm |
| 估计轨迹总长 | 153.81 m（发散） | 26.89 m（轮速积分参考 27.83 m） |
| 单帧耗时 | — | 10.83 ms，14.5× 实时 |

修复同时补了回归测试 `StationaryHeaderTimestampedLidarNoOscillation`。

---

## 架构

```mermaid
flowchart LR
  subgraph Clients["调用方"]
    ROS["omnicarto_ros2<br/>Lifecycle 节点"]
    OFF["offline_runner<br/>确定性离线跑包"]
    WEB["OmniCarto Studio<br/>FastAPI + React"]
  end
  subgraph Core["omnicarto_core (纯 C++17，无 ROS)"]
    MB["MapBuilder<br/>IDLE / MAPPING / PURE_LOCALIZATION"]
    FE["前端：切片 → 去畸变 → IESKF → iVox"]
    BE["后端：子图 / 回环 / 位姿图"]
    CV["ConfigValidator"]
    OM[".omap IO"]
  end
  ROS --> MB
  OFF --> MB
  WEB -->|"config_validator_cli / omap_cli / 子进程"| Core
  WEB -.->|"rclpy (LIVE_ROS2)"| ROS
  MB --> FE --> BE
  MB --> CV
  BE --> OM
```

约束写进了代码规范：核心库只通过抽象接口和值语义数据结构与外界通信；参数一律来自校验后的 `Config` 结构体；前后端数据交换靠无锁队列或极短临界区，持锁期间不做 I/O、配准或图优化；位姿运算只走李群/李代数，不用欧拉角做插值或状态更新。

---

## 安装

推荐 Ubuntu 22.04 + ROS 2 Humble。只用纯 C++ 核心，或只跑 Web 的 `--mock` 模式时不需要 ROS 2。

### 纯 C++ 核心与 CLI 工具（无 ROS 依赖）

```bash
sudo apt-get update && sudo apt-get install -y --no-install-recommends \
  build-essential cmake pkg-config \
  libeigen3-dev libtbb-dev libyaml-cpp-dev libspdlog-dev \
  libprotobuf-dev protobuf-compiler \
  libzstd-dev liblz4-dev zlib1g-dev libgtest-dev

cmake -S . -B build_native -DBUILD_ROS2=OFF -DBUILD_TESTS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build_native -j"$(nproc)"
ctest --test-dir build_native --output-on-failure
```

产物位于 `build_native/omnicarto_core/`（含 `omap_cli`、`config_validator_cli` 和 10 个核心单测）。使用独立构建目录 `build_native` 可避免与后续 `colcon build` 的 `build/` 目录冲突。

### ROS 2 Humble 完整工作空间

```bash
sudo apt-get update && sudo apt-get install -y --no-install-recommends \
  python3-colcon-common-extensions \
  ros-humble-ament-cmake-gtest ros-humble-fastcdr \
  ros-humble-rclcpp-lifecycle ros-humble-rclcpp-components \
  ros-humble-tf2 ros-humble-tf2-ros \
  ros-humble-sensor-msgs ros-humble-nav-msgs \
  ros-humble-geometry-msgs ros-humble-visualization-msgs \
  ros-humble-rosbag2-cpp ros-humble-rosbag2-storage-default-plugins \
  ros-humble-rosidl-default-generators ros-humble-ros2lifecycle

source /opt/ros/humble/setup.bash
colcon build --packages-select omnicarto_core omnicarto_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
source install/setup.bash
```

可选安装 `sudo apt-get install -y ros-humble-gtsam` 后重新 `colcon build`，会自动启用 GTSAM 4.2 因子图后端；未安装时使用内置稀疏流形求解器。

### Web 控制台（OmniCarto Studio）

需要 Python ≥ 3.10、Node.js ≥ 20。

```bash
# 如需在 ROS 2 Humble 下启用 LIVE_ROS2 实时桥接，必须安装到系统 Python 3.10（与 rclpy ABI 匹配，避开 Conda 环境）：
/usr/bin/python3 -m pip install --user -r omnicarto_web/backend/requirements.txt

# 仅使用 OFFLINE 或 --mock 模式时，也可直接安装到当前 Python：
# pip install -r omnicarto_web/backend/requirements.txt

# 构建前端静态产物（输出至 omnicarto_web/backend/static/，单端口托管）
cd omnicarto_web/frontend && npm install && npm run build && cd ../..
```

验证系统 Python 可同时导入 `rclpy` 与 `fastapi`：

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
/usr/bin/python3 -c "import rclpy, fastapi, uvicorn, omnicarto_ros2; print('LIVE_ROS2 READY')"
```

### Docker

```bash
docker build -f docker/Dockerfile.ros2_humble -t omnicarto3d:humble .
docker compose -f docker/docker-compose.yml up omnicarto_slam                    # SLAM 节点
docker compose -f docker/docker-compose.yml --profile studio up omnicarto_studio # Web, :8080
```

---

## 使用

> 运行任何 ROS 2 节点、launch 文件或 `offline_runner` 前，请先在当前终端执行：
> `source /opt/ros/humble/setup.bash && source install/setup.bash`

### 1. 数据包体检与 ROS 1 转换

接入新数据集前先跑体检脚本。脚本会检查话题清单与速率、PointCloud2 字段布局与时间戳格式、IMU 静止段比力模长（区分 m/s² 与 g、符号是否取反）、GNSS 状态分布以及冲突的 `/tf`。支持 ROS 2 `.db3` / `.mcap` 和 ROS 1 `.bag`；传入 ROS 1 `.bag` 且指定 `--convert-out` 时默认转为 ROS 2 `sqlite3`（`.db3`，也可加 `--dst-storage mcap`）。

```bash
# 体检 ROS 2 数据包
python3 tools/dataset/inspect_and_convert_bag.py dataset/tnp_01/tnp_01_ros2_db3

# ROS 1 .bag 转换并体检（需安装 rosbags：pip install rosbags）
python3 tools/dataset/inspect_and_convert_bag.py dataset/tnp_01/tnp_01.bag \
  --convert-out dataset/tnp_01/tnp_01_ros2_db3
```

### 2. 离线建图

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
mkdir -p output

ros2 run omnicarto_ros2 offline_runner \
  --bag dataset/tnp_01/tnp_01_ros2_db3 \
  --config config/datasets/ntu_viral.yaml \
  --mode mapping \
  --output-omap output/tnp01.omap \
  --output-tum  output/tnp01.tum \
  --output_stats_json output/tnp01_stats.json
```

常用选项：

| 选项 | 作用 |
| :-- | :-- |
| `--output-pcd <x.pcd\|.ply>` | 额外导出着色全局点云 |
| `--export_viz_mcap <x.mcap>` | 导出可在 Foxglove 里查看的轻量 MCAP |
| `--sort_window_sec <s>` | 排序窗口，默认 1.0；日志提示迟到消息时调大 |
| `--max_pending_tasks <N>` | 后端任务队列背压上限，默认 6 |
| `--initial-pose x y z yaw_rad` | 指定初始位姿 |

跑包过程中 stdout 会打印进度、倍速和回环计数。

### 3. 精度评测

有真值（TUM 格式）时：

```bash
python3 tools/benchmark/evaluate_and_plot.py \
  --est output/tnp01.tum --gt <gt.tum> \
  --stats-json output/tnp01_stats.json --out-dir output/eval
```

输出 APE/RPE 指标、`ape_xy_trajectory.png`、`xyz_vs_time.png`、`ape_error_distribution.png` 和 `report.md`。不传 `--gt` 时会改出 3D 轨迹视图和首尾闭合误差图。加 `--no-align` 可关闭 SE(3) 对齐。

### 4. 离线纯定位

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash

ros2 run omnicarto_ros2 offline_runner \
  --bag dataset/tnp_01/tnp_01_ros2_db3 \
  --config config/datasets/ntu_viral.yaml \
  --mode localization \
  --input-omap output/tnp01.omap \
  --output-tum output/tnp01_loc.tum \
  --initial-pose 0 0 0 0
```

### 5. 地图工具（`omap_cli`）

`colcon build` 后位于 `install/omnicarto_core/bin/omap_cli`（纯 C++ 独立构建位于 `build_native/omnicarto_core/omap_cli`）：

```bash
install/omnicarto_core/bin/omap_cli info output/tnp01.omap
install/omnicarto_core/bin/omap_cli crop output/tnp01.omap output/cropped.omap --min -20 -20 -2 --max 20 20 10
install/omnicarto_core/bin/omap_cli export_pcd output/tnp01.omap output/tnp01.pcd --color elevation --voxel 0.2 --binary
install/omnicarto_core/bin/omap_cli list_landmarks output/tnp01.omap
```

### 6. 配置校验（`config_validator_cli`）

`colcon build` 后位于 `install/omnicarto_core/bin/config_validator_cli`（纯 C++ 独立构建位于 `build_native/omnicarto_core/config_validator_cli`）：

```bash
install/omnicarto_core/bin/config_validator_cli --config config/datasets/ntu_viral.yaml
# 三层模式
install/omnicarto_core/bin/config_validator_cli \
  --platform config/platforms/platform_profile.yaml \
  --sensor config/sensors/sensor_rig.yaml \
  --preset config/presets/algorithm_preset.yaml
# 从 stdin 预校验
cat config/datasets/ntu_viral.yaml | install/omnicarto_core/bin/config_validator_cli --stdin
```

stdout 只输出 JSON：`{"valid": ..., "errors": [{"field": "...", "message": "..."}], "summary": {...}}`。Web 端调用的就是这个二进制，两边的校验规则不会出现分歧。

### 7. 在线运行与播包回放（ROS 2）

**实车在线运行**（真实传感器，默认 `use_sim_time:=false`）：

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash

# 在线建图
ros2 launch omnicarto_ros2 omnicarto.launch.py \
  config_path:=$PWD/config/datasets/ntu_viral.yaml mode:=MAPPING

# 在线纯定位（同时支持 map_path 或 omap_path，路径请用 $PWD / $HOME 或绝对路径）
ros2 launch omnicarto_ros2 omnicarto.launch.py \
  config_path:=$PWD/config/datasets/ntu_viral.yaml \
  mode:=PURE_LOCALIZATION \
  map_path:=$PWD/output/tnp01.omap
```

节点是 Lifecycle 节点，默认 `autostart:=true` 会自动 configure + activate；如需手动控制状态机可传 `autostart:=false`。

**播包回放（配对使用 `use_sim_time:=true` 与 `--clock`）**：

```bash
# 终端 1：启动定位节点（或建图节点）
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch omnicarto_ros2 omnicarto.launch.py \
  config_path:=$PWD/config/datasets/ntu_viral.yaml \
  mode:=PURE_LOCALIZATION \
  map_path:=$PWD/output/tnp01.omap \
  use_sim_time:=true

# 终端 2：发布仿真时钟回放数据包
source /opt/ros/humble/setup.bash
ros2 bag play dataset/tnp_01/tnp_01_ros2_db3 --clock
```

也可以直接用内置的一键 RViz2 回放 launch（参数：`bag_path`、`config_file`、`mode`、`map_path`、`gt_tum_path`、`rate`、`enable_rviz`、`enable_foxglove`）：

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch omnicarto_ros2 visualize_dataset.launch.py \
  bag_path:=$PWD/dataset/tnp_01/tnp_01_ros2_db3 \
  config_file:=$PWD/config/datasets/ntu_viral.yaml
```

---

## OmniCarto Studio

浏览器里的运维与调试台，单端口（默认 8080）同时提供 REST、WebSocket 和前端静态页。

```bash
./omnicarto_web/run_studio.sh --port 8080 --mock   # 合成数据，无需 ROS 2 和数据包
./omnicarto_web/run_studio.sh --port 8080          # 自动探测 ROS 2 节点
```

一条命令同时拉起 SLAM 节点和 Studio，另开终端 `ros2 bag play <bag_dir> --clock` 回放（纯定位模式将 `mode` 改为 `PURE_LOCALIZATION` 并加 `map_path:=$PWD/output/tnp01.omap`）：

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch omnicarto_ros2 omnicarto_studio.launch.py \
  config_path:=$PWD/config/datasets/ntu_viral.yaml \
  mode:=MAPPING \
  use_sim_time:=true \
  port:=8080
```

三种运行态：

| 状态 | 触发条件 | 可用功能 |
| :-- | :-- | :-- |
| `LIVE_ROS2` | 系统 Python 3.10 同时能 `import rclpy, fastapi` 且 `omnicarto_node` 在线 | 全部，含实时话题、Lifecycle、服务 |
| `OFFLINE` | 没有 ROS 2、解释器缺 `rclpy` 或节点未启动 | 配置编辑、地图管理、数据体检、离线跑包与评测 |
| `MOCK` | 加 `--mock` | 内置 10 Hz 双雷达仿真，用于前端开发和 E2E |

节点中途上线会被热探测，不用重启 Studio。若在 Conda 环境下启动后页面显示 `OFFLINE` / `UNINITIALIZED`，请按上文安装节用 `/usr/bin/python3 -m pip install --user -r omnicarto_web/backend/requirements.txt` 把后端依赖装入系统 Python 3.10。

所有接收路径的接口（bag、map、config）都过 `OMNICARTO_DATA_ROOTS` 白名单沙箱，做 `realpath` 校验，拒绝路径穿越。配置保存流程是：先走 `config_validator_cli` 校验，再写临时文件、`os.replace` 原子落盘，旧文件保留为 `.bak`。

### 四个工作区

> **说明**：以下四张静态截图均为 **界面示意，MOCK 数据**（`--mock` 合成点云，用于展示各工作区布局）；真实 ROS 2 数据包跑包与实操效果见顶部 [动态演示 / Demo](#动态演示--demo)。

**Live Ops**：Lifecycle 命令条（Configure / Activate / Deactivate / Cleanup，自动高亮合法的下一步，危险操作二次确认）、MAPPING ↔ PURE_LOCALIZATION 热切换、Save Map；3D 视口按 `sensor_id` 给多雷达点云分色，外参有偏差时墙面会出现双影；点选重定位后在地面拖拽出方向箭头，松手下发 `(x, y, z, yaw)` 先验；右侧是跟踪状态、6 轴退化特征值、各雷达频率与时间偏移、RTK 状态、分阶段 P95 耗时。

![Live Ops（界面示意，MOCK 数据）](docs/screenshots/live_ops.png)  
<sub>*界面示意，MOCK 数据（`--mock` 合成仿真）*</sub>

**Offline Workbench**：沙箱内选包 → 一键体检（检出 `invert_accel`、`imu_acc_unit_is_g` 等问题时可一键写入修复）→ 全速跑包（WebSocket 推进度、倍速、日志，支持进程组级中止）→ 自动评测并在同一页展示指标和图表。

![Offline Workbench（界面示意，MOCK 数据）](docs/screenshots/offline_workbench.png)  
<sub>*界面示意，MOCK 数据（`--mock` 合成仿真）*</sub>

**Map Studio**：自动索引 `.omap` 的元数据（版本、子图/关键帧数、点数、地标、WGS84 锚点）；SoA 二进制流预览点云；六个滑块调整包围盒后调用 `omap_cli crop` 另存，或导出按高程/强度着色的 `.pcd` / `.ply`。

![Map Studio（界面示意，MOCK 数据）](docs/screenshots/map_studio.png)  
<sub>*界面示意，MOCK 数据（`--mock` 合成仿真）*</sub>

**Config & Calib**：表单与 YAML 源码双模编辑，改动 400 ms 防抖后调用 C++ 校验，错误字段高亮并禁用保存；冻结当前多雷达帧后可拖动 `self_occlusion_box` 查看被剔除的车身点，也可用 1 mm / 0.05° 步长微调辅雷达 6-DoF 外参。滑块增量定义在 `base_link` 下的左乘 ΔT，写回时按 SE(3) 合成：

`T_imu^{L,new} = (T_base^imu)^{-1} · ΔT_base · T_base^imu · T_imu^{L,old}`

![Config & Calib（界面示意，MOCK 数据）](docs/screenshots/config_calib.png)  
<sub>*界面示意，MOCK 数据（`--mock` 合成仿真）*</sub>

---

## 配置

单文件 YAML 与「平台 / 传感器 / 预设」三层 YAML 两种形式均可。`config/` 下有：

- `datasets/`：`ntu_viral.yaml`、`m2dgr_plus.yaml`、`m2dgr.yaml`、`livox_avia_fastlio.yaml`
- `platforms/platform_profile.yaml`、`sensors/sensor_rig.yaml`、`presets/algorithm_preset.yaml`：三层组合的模板
- `uav.yaml`、`ugv_diff.yaml`、`legged.yaml`、`handheld_rtk.yaml`：按平台类型给出的完整示例

接入新传感器时，先跑体检脚本，根据报告填 `sensors.imu.invert_accel`、`imu_acc_unit_is_g`、雷达外参和时间戳格式，再用 `config_validator_cli` 或 Studio 的 Config 页校验。

---

## 测试与 CI

```bash
ctest --test-dir build/omnicarto_core --output-on-failure     # 10 个 C++ 核心测试
ctest --test-dir build/omnicarto_ros2 --output-on-failure     # 3 个 ROS 2 适配层测试

PYTHONPATH=$PWD/omnicarto_web/backend pytest -v omnicarto_web/backend/tests/    # 11 个后端测试
(cd omnicarto_web/frontend && npm run typecheck && npm run test)                 # tsc + 9 个 Vitest

PYTHONPATH=$PWD/omnicarto_web/backend pytest -s -v omnicarto_web/tests/e2e/test_studio_e2e.py  # Playwright E2E
```

E2E 覆盖四个工作区的完整流程，并包含一个 60 秒、10 Hz 持续推流的压测，期间在工作区之间来回切换 40 次，断言 WebGL 上下文不丢失、几何体计数不增长（可在本地安装 Playwright 后按需执行）。[`.github/workflows/ci.yml`](.github/workflows/ci.yml) 在每次提交时自动运行 4 个矩阵任务：纯 C++ 核心（无 GTSAM）、纯 C++ 核心（GTSAM 4.2）、ROS 2 Humble 完整构建与 E2E、OmniCarto Studio 后端与前端测试。

---

## 已知限制

- 目前只在 Ubuntu 22.04 + ROS 2 Humble 上验证过，其他发行版没有测试。
- `tnp_01` 的 APE 数字含起飞前静止段的固定偏置（见上文），不适合直接与只统计运动段的论文数字对比。
- 实测数据集只有 NTU VIRAL `tnp_01` 和 M2DGR-Plus `parking1` 两个序列，没有做多序列的系统性基准。
- `OmniCarto Studio` 章节的四张静态截图使用 MOCK 数据做界面示意；真实跑包效果见顶部「动态演示 / Demo」章节。
- Livox CustomMsg 目前走自带的 XCDR1 解码器，只覆盖测试过的消息布局。

---

## 目录结构

| 路径 | 内容 |
| :-- | :-- |
| `omnicarto_core/` | 纯 C++17 核心：数学、配置、前端、后端、`.omap` IO、`MapBuilder` |
| `omnicarto_ros2/` | ROS 2 适配层：Lifecycle 节点、消息转换、launch 文件 |
| `tools/offline_runner/` | 离线跑包器、合成数据生成器 |
| `tools/omap_cli/` | 地图信息、裁剪、导出 |
| `tools/config_validator_cli/` | 配置校验，输出 JSON |
| `tools/dataset/` | 数据包体检与转换 |
| `tools/benchmark/` | 轨迹评测与出图 |
| `omnicarto_web/backend/` | FastAPI 网关 |
| `omnicarto_web/frontend/` | React + TypeScript + Three.js |
| `omnicarto_web/tests/` | Playwright E2E 与压测 |
| `config/` | 数据集与平台配置 |
| `docker/` | Humble 镜像与 compose |
| `docs/` | 截图与图表 |

---

## License

Apache License 2.0，见 [LICENSE](LICENSE)。
