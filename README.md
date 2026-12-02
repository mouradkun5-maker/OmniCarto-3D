# OmniCarto-3D 零基础全流程使用指南

> **工业级、中间件完全解耦的多雷达 3D SLAM 与纯定位框架 + OmniCarto Studio Web 运维控制台**
>
> 本指南面向 **0 基础 SLAM 初学者与机器人一线部署工程师**，从“什么是建图与定位”讲起，手把手带你跑通 **无硬件 5 分钟体验 → 命令行（CLI）全流程建图/裁剪/定位/评测 → Web 浏览器图形化运维控制台（OmniCarto Studio）→ 实车外参标定与排坑指南**。

---

## 目录

- [1. 5 分钟理解 OmniCarto-3D（0 基础概念扫盲）](#1-5-分钟理解-omnicarto-3d0-基础概念扫盲)
- [2. 系统架构与仓库目录一览](#2-系统架构与仓库目录一览)
- [3. 环境准备与编译安装](#3-环境准备与编译安装)
- [4. 无硬件 5 分钟快速上手（新手第一步）](#4-无硬件-5-分钟快速上手新手第一步)
- [5. 接入真实数据包：体检、转换与配置校验](#5-接入真实数据包体检转换与配置校验)
- [6. CLI 命令行全流程：建图 → 地图编辑 → 纯定位 → 精度评测](#6-cli-命令行全流程建图--地图编辑--纯定位--精度评测)
- [7. Web 控制台全流程：OmniCarto Studio 图形化运维](#7-web-控制台全流程omnicarto-studio-图形化运维)
- [8. 实车部署前检查清单与参数调优](#8-实车部署前检查清单与参数调优)
- [9. 新手高频排坑 FAQ](#9-新手高频排坑-faq)
- [10. 自动化测试与开源协议](#10-自动化测试与开源协议)

---

## 1. 5 分钟理解 OmniCarto-3D（0 基础概念扫盲）

在敲第一条命令之前，先用大白话搞懂 6 个核心概念：

1. **什么是 3D 激光惯性 SLAM（LIO-SLAM）？**
   - 机器人装了 **3D 激光雷达（LiDAR）**（像眼睛一样每秒扫描几十万个三维点）和 **惯性测量单元（IMU）**（像内耳前庭一样感知加速度和旋转）。
   - **建图（Mapping）**：机器人在陌生环境走一圈，一边算自己走到哪了，一边把扫描到的三维点拼成一张全局 3D 地图，并在回到走过的地方时自动“回环闭合（Loop Closure）”消除累计误差。
   - **纯定位（Pure Localization）**：地图建好并冻结后，机器人在已知场地里工作时不再改地图，而是把实时雷达点云与先验地图对齐，持续输出厘米级位置给导航/避障系统（如 Nav2 / MPC）。
2. **`.omap` 和 `.pcd`/`.ply` 有什么区别？**
   - **`.omap`**：OmniCarto-3D 专用的二进制地图容器（Protobuf + Zstd/LZ4 压缩 + CRC32 校验），里面不仅有点云子图，还保存了位姿图、回环描述子、地标和 WGS84 经纬度锚点，用于**纯定位加载、裁剪与二次编辑**。
   - **`.pcd` / `.ply`**：通用 3D 点云格式，用于丢进 CloudCompare / Blender / MeshLab 查看或汇报展示，可随时用 `omap_cli` 从 `.omap` 一键导出。
3. **什么是 `map -> odom -> base_link` 坐标树（TF）？**
   - `base_link`：机器人车体中心；
   - `odom -> base_link`：高频、连续、绝不跳变的局部里程计位姿（供底盘控制使用）；
   - `map -> odom`：低频、限速平滑的全局纠偏量（消除长期漂移并把机器人钉在全局地图上）。
4. **什么是“外参（Extrinsic）”与“杆臂（Lever Arm）”？**
   - 雷达、IMU、轮速中心、RTK 天线不可能焊在同一个点上，它们之间的相对平移 `[x, y, z]`（米）和相对旋转四元数 `{w, x, y, z}` 就叫外参。
   - OmniCarto-3D 既支持在 YAML 配置文件中写外参，也支持在线直接读取实车 URDF 的 `/tf_static`（`extrinsic_source: "tf_static"` 或 `"auto"`）。
5. **什么是“几何退化（Degeneracy）”？**
   - 当机器人走进笔直无特征的长走廊或空旷大平地时，沿走廊方向的激光约束会消失。OmniCarto-3D 实时计算 Hessian 6 轴特征值，一旦低于阈值会自动触发解空间重映射（防沿走廊漂飞），并在界面高亮红色退化箭头。
6. **命令行（CLI）模式 vs Web（OmniCarto Studio）模式怎么选？**
   - **CLI 模式**：适合服务器批处理、无人值守脚本、CI 回归与最高吞吐离线跑包（10x–20x 实时倍速）。
   - **Web 模式（OmniCarto Studio）**：适合日常运维、新手入门、浏览器 3D 实时看图、**鼠标直接拖拽重定位**、可视化 3D 裁剪地图和肉眼拖拽微调双雷达外参。**两者共用同一套 C++ 核心与配置文件，结果 100% 一致。**

---

## 2. 系统架构与仓库目录一览

```mermaid
flowchart TB
  subgraph L5["Layer 5: OmniCarto Studio Web Console (omnicarto_web)"]
    UI["React + TypeScript + Three.js (Zero-GC SoA 3D Engine)"]
    GW["FastAPI Gateway (LIVE_ROS2 / OFFLINE / MOCK + Binary WS)"]
  end

  subgraph L4["Layer 4: ROS 2 Adapter & Standalone CLI Tools"]
    ROS2["omnicarto_ros2 (LifecycleNode + /tf_static Resolver)"]
    OFF["offline_runner (Streaming Bounded-Heap Full-Speed Runner)"]
    CLI["omap_cli / config_validator_cli"]
  end

  subgraph L3["Layer 3: Pure C++17 Core Facade (omnicarto_core, Zero ROS)"]
    MB["MapBuilder (IDLE / MAPPING / PURE_LOCALIZATION)"]
    IO["OmapIO (Protobuf + Zstd/LZ4/Zlib + CRC32)"]
  end

  subgraph L2["Layer 2: Tightly-Coupled Frontend & Multi-Modal Backend"]
    FE["MultiLidarTimeSlicer → ContinuousDeskewer → GeneralizedIESKF → IVoxMap"]
    BE["SubmapManager + ScanContext3D + Async FactorGraph (Native/GTSAM) + RTK + Relocalizer"]
  end

  UI <--> GW
  GW <--> ROS2
  GW --> OFF
  GW --> CLI
  ROS2 --> MB
  OFF --> MB
  CLI --> IO
  MB --> FE
  MB --> BE
  MB <--> IO
```

| 目录 | 作用说明 |
| :--- | :--- |
| `omnicarto_core/` | 纯 C++17 SLAM 核心算法库（严禁依赖 ROS，可独立编译与单测） |
| `omnicarto_ros2/` | ROS 2 Humble/Jazzy 生命周期节点、`launch` 文件与 RViz2 视图预设 |
| `tools/omap_cli/` | `.omap` 地图体检、3D 包围盒裁剪、着色 `.pcd`/`.ply` 导出命令行工具 |
| `tools/config_validator_cli/` | 复用 C++ `ConfigValidator` 输出标准 JSON 的只读配置校验器 |
| `tools/offline_runner/` | 离线全速流式跑包器（支持导出 `.omap` / TUM / Foxglove `.mcap`）与合成包生成器 |
| `tools/dataset/` | 真实数据集转换（ROS 1 `.bag` → ROS 2）与 5 项传感器体检脚本 |
| `tools/benchmark/` | APE / RPE 轨迹精度评估与自动出图脚本（`evaluate_and_plot.py`） |
| `config/` | 平台模板（`uav`/`ugv_diff`/`legged`/`handheld_rtk`）与公开数据集配置（`datasets/`） |
| `omnicarto_web/` | OmniCarto Studio 全栈 Web 运维控制台（`backend/` FastAPI + `frontend/` React/Three.js） |
| `docker/` | ROS 2 Humble 多阶段 Dockerfile 与 `docker-compose.yml` |

---

## 3. 环境准备与编译安装

推荐系统：**Ubuntu 22.04 + ROS 2 Humble**（仅跑纯 C++ 核心或 Web `--mock` 时无需安装 ROS 2）。

### 3.1 仅编译纯 C++17 核心与 CLI 工具（零 ROS 依赖）

```bash
# 安装 C++ 基础依赖
sudo apt-get update && sudo apt-get install -y --no-install-recommends \
  build-essential cmake pkg-config \
  libeigen3-dev libtbb-dev libyaml-cpp-dev libspdlog-dev \
  libprotobuf-dev protobuf-compiler \
  libzstd-dev liblz4-dev zlib1g-dev libgtest-dev

# 编译核心库 + omap_cli + config_validator_cli + 全部单元测试
cmake -S . -B build -DBUILD_ROS2=OFF -DBUILD_TESTS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure
```

### 3.2 编译完整 ROS 2 Humble 工作空间（推荐）

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select omnicarto_core omnicarto_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
source install/setup.bash
```

> 可选：安装 `sudo apt-get install ros-humble-gtsam` 后重新 `colcon build`，会自动启用 `OMNICARTO_HAS_GTSAM=1` 因子图后端；未安装时自动无缝使用内置稀疏流形求解器。

### 3.3 安装并构建 OmniCarto Studio Web 控制台（可选）

需要 **Python >= 3.10** 与 **Node.js >= 20**：

```bash
# 1. 安装 FastAPI 后端依赖
pip install -r omnicarto_web/backend/requirements.txt

# 2. 构建前端生产静态包（自动输出至 omnicarto_web/backend/static/，实现单端口托管）
cd omnicarto_web/frontend
npm install
npm run build
cd ../..
```

### 3.4 Docker 一键构建（不想折腾本机环境时）

```bash
docker build -f docker/Dockerfile.ros2_humble -t omnicarto3d:humble .

# 启动 SLAM 节点
docker compose -f docker/docker-compose.yml up omnicarto_slam

# 或启动 OmniCarto Studio Web 控制台（映射 8080 端口）
docker compose -f docker/docker-compose.yml --profile studio up omnicarto_studio
```

---

## 4. 无硬件 5 分钟快速上手（新手第一步）

手里还没有激光雷达和数据集？用下面任一方式 **5 分钟内** 体验完整功能！

### 方式 A：浏览器零硬件体验（Web `--mock` 内置 10 Hz 双雷达仿真器）

```bash
./omnicarto_web/run_studio.sh --port 8080 --mock
```

打开浏览器访问 **`http://127.0.0.1:8080`**，你可以立刻看到：
- 3D 视口中 10 Hz 实时旋转的双雷达分色点云（雷达 0 青色、雷达 1 琥珀色）与 3D 轨迹；
- 顶部一键体验 `Deactivate → Cleanup → Configure → Activate` 生命周期切换；
- 点击工具栏「点选重定位」，在 3D 地面上按住左键拖拽拉出绿色方向箭头，松手一键下发手动重定位；
- 右侧实时跳动的 6 轴几何退化柱状图、RTK Fix/Float/Single 切换与流水线耗时条。

### 方式 B：命令行一键跑通合成数据全链路（建图 → 存图 → 纯定位 → 评测）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
bash tools/benchmark/run_e2e_offline_test.sh
```

脚本会自动生成一段带真值的合成 rosbag2，先后完成离线建图、`.omap` 保存、纯定位与精度校验。

---

## 5. 接入真实数据包：体检、转换与配置校验

新手跑真实数据集最容易踩的 3 个坑是：**IMU 单位是 `g` 还是 `m/s²`、IMU 加速度符号是否取反、雷达点时间戳是相对起点还是终点**。OmniCarto-3D 内置了一键体检脚本帮你在跑包前全部查清！

### 5.1 数据集一键转换 + 5 项传感器体检

支持直接传入 **ROS 1 `.bag`**（自动调用 `rosbags-convert` 转成 ROS 2 Humble 兼容格式）或 **ROS 2 目录（`.db3` / `.mcap`）**：

```bash
python3 tools/dataset/inspect_and_convert_bag.py /path/to/your_dataset.bag
```

体检脚本会输出一份清晰报告，重点核对以下 5 项：

| 体检项 | 关注重点 | 出现告警时的配置修正 |
| :--- | :--- | :--- |
| **1. 话题与实测频率** | 核对 LiDAR（如 5/10 Hz）、IMU（100–400 Hz）实际频率 | 调整 `algorithm.frontend.slice_period_sec`（如 10 Hz 设 `0.10`，5 Hz 设 `0.20`） |
| **2. 点云布局与时间基准** | 自动识别 Velodyne/Ouster/Hesai/Livox 逐点时间或无逐点时间 | 按提示设置 `point_time_reference: "start"` / `"end"` / `"auto"` |
| **3. IMU 静止重力体检** | 检测 `|a|` 是 `~9.81` 还是 `~1.0`；检测静止 `a_z` 是否为负 | `|a|≈1.0` 时设 `imu_acc_unit_is_g: true`；驱动比力取反设 `invert_accel: true`（注：若物理倒装 Z-down 如 NTU VIRAL 则保持 `false`） |
| **4. GNSS 状态分布** | 查看 RTK Fix / Float / Single 占比 | 室内或无 Fix 时将 `sensors.gnss.enabled` 与 `enable_rtk_fusion` 设为 `false` |
| **5. `/tf` 冲突源检查** | 检查 bag 是否自带 `odom -> base_link` | 回放时由 launch 自动 remap 屏蔽冲突 `/tf`，实车时按需设 `publish_odom_tf: false` |

### 5.2 选择/编写配置文件并运行 C++ 强校验

仓库已内置开箱即用的公开数据集预设：
- [config/datasets/m2dgr.yaml](config/datasets/m2dgr.yaml)（M2DGR 轮式车）
- [config/datasets/m2dgr_plus.yaml](config/datasets/m2dgr_plus.yaml)（M2DGR-Plus：RoboSense 16 + IMU + 轮速）
- [config/datasets/ntu_viral.yaml](config/datasets/ntu_viral.yaml)（NTU VIRAL：双 Ouster OS1-16 水平+垂直点级融合 + UAV IMU）
- [config/datasets/livox_avia_fastlio.yaml](config/datasets/livox_avia_fastlio.yaml)（Livox Avia `CustomMsg` 零 SDK 直解）

**每次修改 YAML 后，用 `config_validator_cli` 做一次预检（和算法核心共用同一套校验器）**：

```bash
./install/omnicarto_core/bin/config_validator_cli --config config/datasets/ntu_viral.yaml
```

若输出 `"valid": true` 即可放心启动；若存在非单位四元数、非正定协方差或重复雷达 ID，会精确指出报错字段（如 `sensors.lidars[0].extrinsic.rotation`）。

> **实车直接读取 URDF `/tf_static`**：在 YAML 的 `ros2:` 段配置 `extrinsic_source: "tf_static"`（严格模式，缺失或非法直接拒绝启动）或 `"auto"`（优先 `/tf_static`，缺失时回退 YAML 并打印警告），即可免去两头维护外参，并自动读取 `imu_link -> base_link` 输出精确的车体旋转中心位姿。

---

## 6. CLI 命令行全流程：建图 → 地图编辑 → 纯定位 → 精度评测

所有 ROS 2 命令行操作前请先加载环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### 6.1 离线全速建图（推荐新手处理大包，可达 3x–15x 实时）

以双雷达 NTU VIRAL `tnp_01` 为例，一条命令同时导出 **`.omap` 地图 + TUM 轨迹 + Foxglove 轻量可视化 `.mcap` + 耗时统计 JSON**：

```bash
./install/omnicarto_ros2/lib/omnicarto_ros2/offline_runner \
  --bag dataset/tnp_01/tnp_01_ros2_db3 \
  --config config/datasets/ntu_viral.yaml \
  --mode mapping \
  --output-omap output/tnp_01.omap \
  --output-tum output/tnp_01.tum \
  --export_viz_mcap output/tnp_01_viz.mcap \
  --output_stats_json output/tnp_01_stats.json
```

> 原理：`offline_runner` 采用有界滑动时间窗最小堆排序（默认 `--sort_window_sec 1.0`）与后端背压同步，无论多大 GB 级数据包内存始终恒定且不丢回环。

### 6.2 在线实时建图 + RViz2 可视化回放

**回放数据包观看建图效果（自动启用 `use_sim_time`、屏蔽冲突 `/tf`、拉起预设 RViz2）**：

```bash
ros2 launch omnicarto_ros2 visualize_dataset.launch.py \
  bag_path:=~/omnicarto_3d_3d_slam/dataset/tnp_01/tnp_01_ros2_db3 \
  config_file:=~/omnicarto_3d_3d_slam/config/datasets/ntu_viral.yaml \
  mode:=mapping \
  gt_tum_path:=~/omnicarto_3d_3d_slam/dataset/tnp_01/tnp_01_gt.tum \
  rate:=2.0 \
  enable_rviz:=true
```

**连接实车传感器在线建图并手动保存地图**：

```bash
# 1. 启动实车节点（自动 configure -> activate）
ros2 launch omnicarto_ros2 omnicarto.launch.py \
  config_path:=$PWD/config/ugv_diff.yaml mode:=MAPPING autostart:=true

# 2. 跑完场地后，新开终端调用服务保存 .omap（含最终全局 BA 优化）和着色 .pcd
ros2 service call /omnicarto/save_map omnicarto_ros2/srv/SaveMap \
  "{omap_path: '$PWD/output/factory.omap', pcd_path: '$PWD/output/factory.pcd', run_final_ba: true}"
```

### 6.3 `.omap` 地图查看、3D 裁剪与导出点云（`omap_cli`）

```bash
# 1. 查看地图摘要（版本号、子图/关键帧数、点数、地标数、WGS84 地理锚点）
./install/omnicarto_core/bin/omap_cli info output/tnp_01.omap

# 2. 按三维包围盒裁剪掉边缘杂点，另存干净新地图
./install/omnicarto_core/bin/omap_cli crop output/tnp_01.omap output/tnp_01_clean.omap \
  --min -30 -30 -2 --max 30 30 12

# 3. 导出按高程彩虹（elevation）或反射强度（intensity）着色的 .pcd / .ply（支持体素降采样）
./install/omnicarto_core/bin/omap_cli export_pcd output/tnp_01_clean.omap output/tnp_01.pcd \
  --color elevation --voxel 0.2 --binary
```

### 6.4 纯定位模式（离线跑包 / 在线热切换 / 手动重定位）

**方式 1：直接以纯定位模式可视化回放**

```bash
ros2 launch omnicarto_ros2 visualize_dataset.launch.py \
  bag_path:=~/omnicarto_3d_3d_slam/dataset/tnp_01/tnp_01_ros2_db3 \
  config_file:=~/omnicarto_3d_3d_slam/config/datasets/ntu_viral.yaml \
  mode:=localization \
  map_path:=~/omnicarto_3d_3d_slam/output/tnp_01.omap \
  rate:=1.0 \
  enable_rviz:=true
```

**方式 2：建图完成后无需重启节点，直接热切换到纯定位**

```bash
ros2 service call /omnicarto/switch_mode omnicarto_ros2/srv/SwitchMode \
  "{target_mode: 'PURE_LOCALIZATION', omap_path: '$PWD/output/factory.omap'}"
```

**方式 3：触发自动四级全局重定位（或在 RViz2 顶部点 `2D Pose Estimate` 拖拽给初值）**

```bash
# 自动四级级联重定位（GNSS → Landmark → ScanContext3D → 手动先验）
ros2 service call /omnicarto/trigger_relocalization omnicarto_ros2/srv/TriggerRelocalization \
  "{use_initial_pose: false}"
```

**方式 4：离线全速纯定位批处理**

```bash
./install/omnicarto_ros2/lib/omnicarto_ros2/offline_runner \
  --bag dataset/tnp_01/tnp_01_ros2_db3 \
  --config config/datasets/ntu_viral.yaml \
  --mode localization \
  --input-omap output/tnp_01.omap \
  --output-tum output/tnp_01_loc.tum \
  --output_stats_json output/tnp_01_loc_stats.json
```

### 6.5 精度评估与自动出图（APE / RPE 报告）

有真值（如 Leica / 动捕 / RTK 真值 `.tum`）时自动执行 SE(3) Umeyama 对齐并计算 APE / RPE；无真值时也会自动绘制 3D 轨迹与帧耗时报告：

```bash
/usr/bin/python3 tools/benchmark/evaluate_and_plot.py \
  --est output/tnp_01.tum \
  --gt dataset/tnp_01/tnp_01_gt.tum \
  --stats output/tnp_01_stats.json \
  --out-dir output/eval_tnp_01
```

完成后打开 `output/eval_tnp_01/report.md`，即可查看量化表格与 `ape_xy_trajectory.png`、`xyz_vs_time.png`、`ape_error_distribution.png`。

---

## 7. Web 控制台全流程：OmniCarto Studio 图形化运维

OmniCarto Studio 将以上所有 CLI 操作封装进一个**单端口（`:8080`）、高帧率、零 GC Three.js WebGL** 浏览器控制台，支持三种运行态自动切换：
- **`LIVE_ROS2`**：检测到 `omnicarto_node` 在线时自动桥接实时点云（SoA 二进制 WebSocket）、Lifecycle 与控制服务，支持节点后启动热探测自动接入；
- **`OFFLINE`**：无 ROS 2 节点时自动降级，离线体检、跑包、地图裁剪与配置校验 100% 可用；
- **`MOCK`**（`--mock`）：内置 10 Hz 双雷达仿真器，零硬件纯浏览器演示与调试。

### 7.1 三种启动方式

```bash
# 1) 单机启动（自动加载 ROS 2 环境；无节点时自动进入 OFFLINE，加 --mock 进入仿真）
./omnicarto_web/run_studio.sh --port 8080
./omnicarto_web/run_studio.sh --port 8080 --mock

# 2) ROS 2 一键同启：同时拉起 omnicarto_node + OmniCarto Studio（回放 bag 时加 use_sim_time:=true）
ros2 launch omnicarto_ros2 omnicarto_studio.launch.py \
  config_path:=$PWD/config/datasets/ntu_viral.yaml \
  mode:=MAPPING \
  use_sim_time:=true \
  port:=8080

# 3) 仅开发前端热更新（HMR）时
# 终端 1：./omnicarto_web/run_studio.sh --port 8000 --mock
# 终端 2：cd omnicarto_web/frontend && npm run dev   # 访问 http://127.0.0.1:5173
```

启动后浏览器打开 **`http://<机器人IP或127.0.0.1>:8080`** 即可使用全部 4 大工作区：

### 7.2 工作区 1：`Live Ops`（实时 3D 监控、生命周期控制与鼠标拖拽重定位）

![Live Ops](docs/screenshots/live_ops.png)

- **顶部命令条**：查看运行态徽标（`LIVE ROS2` / `MOCK SIM` / `OFFLINE`）与 WS 连接灯；按当前状态智能高亮下一步合法 Lifecycle 按钮（`Configure → Activate → Deactivate → Cleanup`）；点击右侧模式按钮热切换 `MAPPING ↔ PURE_LOCALIZATION`，或点击 `Save Map` 一键保存 `.omap` + `.pcd`。
- **3D 视口**：左上角切换 `Follow Car` / `Top-Down 2D` / `Free Orbit` 视角；在「图层与着色」里可按 `sensor_id` 多雷达分色（一眼看出双雷达外参是否对齐）或切换全局地图高程彩虹/反射强度着色。
- **鼠标拖拽重定位**：点击「点选重定位」→ 按需微调「拾取 Z (m)」→ 在 3D 地面按下左键确定 `(x, y)` 并拖动拉出绿色朝向箭头 → 松手点「确认重定位」直接下发手动先验；也可直接点「自动四级重定位」。
- **右侧多源诊断抽屉**：实时查看 `TRACKING/DEGRADED/LOST` 状态、6 轴位姿、6 轴几何退化特征值柱状图（低于阈值红线告警并在车体渲染 3D 红色箭头）、各路雷达在线状态与 `t_d`、RTK 固定解/卫星数/HDOP、轮速打滑剔除数及前端 `Slicer/Deskew/IESKF` 耗时与 P95。

### 7.3 工作区 2：`Offline Workbench`（三步向导：体检 → 全速跑包 → 自动评测）

![Offline Workbench](docs/screenshots/offline_workbench.png)

1. **Step 1 数据体检**：点击「浏览」在白名单沙箱目录下选中 `.bag` / `.db3` / `.mcap`，点「体检与转换」查看话题频率表与告警；若检出 `invert_accel`、`imu_acc_unit_is_g` 或时间基准问题，直接点黄色条上的 **「一键应用修复到配置」** 自动修正并备份。
2. **Step 2 全速跑包**：选择 `mapping` 或 `localization`、勾选导出 Foxglove `.mcap`，点「启动全速跑包」实时观看进度条、`XX.Xx realtime`、帧数与终端日志；随时可点红色 **「中止任务」** 干净终止整个进程组。
3. **Step 3 评测回看**：跑包结束后自动生成 APE/RPE 卡片、内嵌展示精度 PNG 图表与 `report.md`，支持一键跳转 `Map Studio` 预览生成的 `.omap` 或下载 `.mcap`。

### 7.4 工作区 3：`Map Studio`（`.omap` 地图库、3D 交互裁剪与导出）

![Map Studio](docs/screenshots/map_studio.png)

- 左侧自动扫描白名单目录下的全部 `.omap`（带 `mtime` 缓存，展示版本、子图/关键帧、点数、地标、WGS84 锚点与体积）。
- 点击任意地图即以 SoA 二进制流在中间 3D 视口秒开预览；勾选右侧「显示裁剪盒」并拖动 `Min/Max X, Y, Z` 6 个滑块，暗红色区域实时标出将被裁除的杂点，点「执行裁剪并另存 `.omap`」即可生成干净地图。
- 下方选择「高程彩虹 / 反射强度」、`.pcd / .ply` 与体素分辨率，一键生成并在浏览器直接下载。

### 7.5 工作区 4：`Config & Calib`（C++ 实时强校验与 3D 6-DoF 外参/遮挡盒标定）

![Config & Calib](docs/screenshots/config_calib.png)

- **左侧配置编辑**：支持「常用表单」与「高级 YAML 源码」双标签切换；每次修改 400 ms 自动触发 C++ `config_validator_cli` 强校验，报错字段精确高亮且未通过时禁用「原子保存」；通过后点击「原子保存」自动写入并生成 `.bak` 备份，绝不破坏原配置。
- **右侧 3D 外参微调与自遮挡盒**：点击「冻结当前多雷达帧」（离线自动加载双雷达双墙样本帧），拖动红色半透明 `self_occlusion_box` 滑块实时观察将被剔除的车身自反光点；拖动某颗辅雷达的 6-DoF 滑块（1 mm / 0.05° 精度）在 3D 视口中肉眼把两颗雷达扫出的墙面重合为一条细线，点击 **「按 SE(3) 刚体合成写回配置」** 即可自动换算成标准单位四元数写回 YAML 并经 C++ 校验保存。

---

## 8. 实车部署前检查清单与参数调优

### 8.1 上车前必查 6 项

| 检查项 | 验收标准 | 填错时的典型症状 |
| :--- | :--- | :--- |
| **四元数单位模长** | `\|\|q\|\| = 1.0 ± 1e-3`（Hamilton `{w, x, y, z}` 顺序） | 启动时直接被 `ConfigValidator` 拦截并指明精确字段 |
| **IMU 比力方向与单位** | 静止平地 `\|\|a\|\| ≈ 9.81 m/s²`；`a_z < 0` 时区分驱动取反（`invert_accel: true`）与物理倒装（`false`） | 初始化姿态翻转 180° 或轨迹朝反方向跑 |
| **多雷达时间同步 `t_d`** | 优先硬件 PTP/PPS；否则设置 `time_offset_sec`（`t_sync = t_raw + t_d`） | 车辆转弯时主/辅雷达墙面出现重影分叉 |
| **自遮挡盒 `self_occlusion_box`** | 包裹车身/操作员/机臂点云 | 局部地图锁死在车体外壳上，机器人走动但定位不动 |
| **轮速 / RTK 杆臂** | 在 `imu_link` 下实测车体旋转中心 `wheel_odom.extrinsic` 与天线 `lever_arm_in_imu` | 急转弯时出现分米级侧向拉扯或触发轮速打滑误拒 |
| **TF 归属权 `publish_odom_tf`** | 若底盘 EKF 已发布 `odom -> base_link`，务必设为 `false` | RViz2 / Nav2 中 TF 树高频抖动闪跳 |

### 8.2 平台模板与核心参数调优建议

内置模板位于 [`config/`](config/)：[`uav.yaml`](config/uav.yaml)、[`ugv_diff.yaml`](config/ugv_diff.yaml)、[`legged.yaml`](config/legged.yaml)、[`handheld_rtk.yaml`](config/handheld_rtk.yaml)。

| 参数 | 默认值 | 推荐调优策略 |
| :--- | :---: | :--- |
| `algorithm.frontend.slice_period_sec` | `0.05` (20 Hz) | 需匹配雷达实际扫描周期（10 Hz 设 `0.10`，5 Hz 设 `0.20`）；高机动无人机可降至 `0.02–0.05` |
| `algorithm.frontend.ivox_resolution_m` | `0.40–0.50` | 狭窄室内走廊 `0.25–0.35`；开阔室外园区 `0.50–0.80` |
| `algorithm.frontend.degeneracy_eigenvalue_threshold` | `80–120` | 隧道仍有漂移可调高；低线束（16 线）雷达可适度调低至 `60–85` |
| `platform.wheel_slip_chi2_threshold` | `7.815` | 3-DoF 95% $\chi^2$ 门限；足式机器人有弹性触地时可放宽至 `9.348` |
| `sensors.gnss.z_cov_scale` | `2.0–2.5` | 城市峡谷高楼区调至 `3.0–5.0`，降低噪声 GNSS 高程权重 |
| `algorithm.localization.max_translation_correction_speed_mps` | `0.25–0.50` | 限制 `T_map_odom` 纠偏速率，确保 Nav2 / MPC 永不发生位姿阶跃跳变 |

---

## 9. 新手高频排坑 FAQ

1. **Q：打开 RViz2 看到空白或终端提示 `Message Filter dropping message`？**
   - 检查 RViz2 左侧 `Global Options -> Fixed Frame` 是否为 `map`。
   - 若偶尔出现 1~2 条 `discarding message because the queue is full` 属渲染瞬间队列满的正常现象；若 100% 丢帧，请确认启动时没有外部节点或 bag 同时发布冲突的 `/tf`。
2. **Q：用 `rosbags-convert` 转完的包 `ros2 bag play` 报 `yaml-cpp: bad conversion`？**
   - 新版 `rosbags-convert` 默认写入 ROS 2 Jazzy `version: 9` 元数据，Humble 不识别。直接改用本仓库自带的 `python3 tools/dataset/inspect_and_convert_bag.py <bag>`，脚本会自动降级修补 `metadata.yaml` 为 Humble `version: 5`。
3. **Q：Web 页面点击启动离线跑包报 `libomnicarto_ros2_component.so: cannot open shared object file`？**
   - 已在最新版 `jobs.py` 和 `run_studio.sh` 中自动注入 ROS 2 与 `install/` 动态库路径。确保已完成 `colcon build` 并使用 `./omnicarto_web/run_studio.sh` 启动即可。
4. **Q：Web 页面打开文件浏览器或保存配置报 `403 Access denied`？**
   - OmniCarto Studio 内置了路径白名单沙箱（防止路径穿越攻击）。请通过 `--data-roots /dir1:/dir2` 或环境变量 `OMNICARTO_DATA_ROOTS` 将你的数据目录加入白名单。
5. **Q：无逐点时间戳的 5 Hz 雷达建图会不会发散？**
   - 不会。前端 `LioFrontend` 会自动将切片参考时刻对齐到该切片内最晚实际点时间戳，已在 M2DGR-Plus `parking1`（5 Hz 无逐点时间）与回归单测 `StationaryHeaderTimestampedLidarNoOscillation` 上验证稳定。

---

## 10. 自动化测试与开源协议

```bash
# 1. C++ 核心库 + ROS 2 单元测试
ctest --test-dir build/omnicarto_core --output-on-failure
ctest --test-dir build/omnicarto_ros2 --output-on-failure

# 2. OmniCarto Studio 后端 Pytest
PYTHONPATH=$PWD/omnicarto_web/backend pytest -v omnicarto_web/backend/tests/

# 3. OmniCarto Studio 前端 TypeScript + Vitest
cd omnicarto_web/frontend && npm run typecheck && npm run test && cd ../..

# 4. Playwright 无头浏览器全链路回归 + 60s WebGL 压测
PYTHONPATH=$PWD/omnicarto_web/backend pytest -s -v omnicarto_web/tests/e2e/test_studio_e2e.py
```

本项目基于 **[Apache License 2.0](LICENSE)** 协议开源。
