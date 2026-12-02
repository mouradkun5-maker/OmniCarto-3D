# OmniCarto-3D 组会技术汇报：当前沿 3D SLAM 算法遇上 Cartographer 级极致工程化

> **汇报主题**：OmniCarto-3D 架构设计、真实多雷达建图实测与 OmniCarto Studio Web 运维闭环  
> **核心定位**：`前沿多源紧耦合 3D LIO-SLAM 算法` × `Google Cartographer 式极致工程架构` × `单端口 Web 3D 运维控制台`

---

## 一、背景与动机：为什么做 OmniCarto-3D？

在机器人团队的实际研发与落地过程中，常常面临一个典型的割裂困境：

| 常见路线 | 优势 | 落地痛点 |
| :--- | :--- | :--- |
| **学术界 3D LIO 开源方案**（FAST-LIO2 / LIO-SAM 等） | 算法前沿、精度高、前端实时性好 | 强耦合 ROS 回调与全局变量；无统一地图资产格式；配置写错静默跑飞；缺少无跳变纯定位与工程运维工具 |
| **Google Cartographer** | 工程化标杆：纯 C++ 解耦、`.pbstream` 资产化、离线全速跑包、强配置校验、双速率纯定位 | 架构偏重传统扫描匹配，面向现代多雷达高动态 3D LIO 融合与几何退化处理能力不足 |
| **OmniCarto-3D（本项目）** | **二者深度融合**：把多雷达点级紧耦合 IESKF、退化防护、RTK 杆臂融合装进 Cartographer 级纯 C++ 分层架构，并补齐浏览器一体化运维控制台 | — |

```mermaid
flowchart LR
  subgraph Algo["前沿 3D SLAM 算法能力"]
    A1["多雷达点级同步与 IMU 去畸变"]
    A2["点级加权 IESKF + 轮速/NHC + 退化投影"]
    A3["ScanContext3D + ICP + PCM 回环"]
    A4["RTK 杆臂 ENU 锚定 & 四级重定位"]
  end

  subgraph Eng["Cartographer 级极致工程化"]
    E1["纯 C++17 核心零 ROS 依赖"]
    E2["ConfigValidator 强校验 + /tf_static"]
    E3["版本化 .omap 资产 & 离线确定性跑包"]
    E4["双速率限速纠偏 + Web 零 GC 运维台"]
  end

  Algo --> Core["OmniCarto-3D\nMapBuilder 统一门面"]
  Eng --> Core
  Core --> Deploy["实车 ROS 2 / 离线批处理 / 浏览器单端口运维"]
```

---

## 二、四大核心优势（突出重点）

### 1. 纯 C++17 核心彻底解耦 + 契约化安全防线（Cartographer 工程哲学）
- **中间件完全隔离**：`omnicarto_core` 严禁引入任何 `rclcpp`/`sensor_msgs` 头文件，全部算法由单一门面 `MapBuilder` 统一托管 `IDLE / MAPPING / PURE_LOCALIZATION` 三态生命周期，ROS 2 节点（`omnicarto_ros2`）仅作为超薄适配层。
- **拒绝“带病运行”**：所有外部参数与 `/tf_static` 外参在启动前统一经过 C++ `ConfigValidator` 强校验（单位四元数模长、协方差正定性与条件数、重复雷达 ID、平移合理性），任何非法输入直接阻断并给出精确字段路径。
- **地图资产化（`.omap`）**：采用 Protobuf + Zstd/LZ4 压缩 + CRC32 校验的版本化地图容器，完整封存子图、位姿图、描述子索引、地标与 WGS84 地理锚点，配合 `omap_cli` 支撑「建图 → 3D 裁剪 → 着色导出 → 冻结纯定位」全生命周期。

### 2. 多雷达点级紧耦合前端 + 退化与异常防护（前沿 3D SLAM 算法）
- **真正的多雷达点级融合**：`MultiLidarTimeSlicer` 按全局水位线将任意 $N$ 路异步激光雷达切片合并，单路雷达断连超时后自动优雅降级至剩余在线雷达，恢复后无缝回归。
- **点级协方差加权 IESKF**：`ContinuousDeskewer` 逐点做 IMU SLERP 去畸变并传播径向/切向测量协方差；`GeneralizedIESKF` 在李群流形（$SO(3)/SE(3)$）上融合点面残差、轮速（含 3-DoF $\chi^2$ 打滑门控）与非完整约束（NHC）。
- **几何退化与时间基准鲁棒性**：实时对 6 轴 Hessian 做特征值分解，退化方向执行 Zhang 解空间重映射防走廊漂移；针对无逐点时间戳的雷达，自动对齐切片参考时刻至最晚实际点，彻底根治滤波滞后振荡。

### 3. 离线确定性全速跑包 + 双速率平滑纯定位
- **恒定内存离线全速建图**：`offline_runner` 采用有界滑动时间窗最小堆（$O(1)$ 内存上限）+ 后端任务队列背压，支持任意 GB 级大包以 **2.6×–14.5× 实时倍速**跑完且零丢回环。
- **面向控车友好的双速率纯定位**：前端高频连续输出 `odom -> base_link`，后端滑窗低频且限速平滑更新 `map -> odom`，确保下游 Nav2 / MPC 控制器永不遭遇位姿阶跃跳变。

### 4. 单端口 Web 运维控制台（OmniCarto Studio）
- **零 GC 高帧率 3D 传输与渲染**：后端采用自定义 24 字节包头 Little-Endian **SoA 二进制 WebSocket 协议** + 单槽 Latest-Wins 背压（慢客户端自动丢旧帧不堵前端）；Three.js 预分配定长 GPU `Float32Array` 缓冲，60 秒持续推流 + 40 次页面切换 **0 WebGL 上下文丢失、GPU 几何体计数完全锁平**。
- **三态优雅运行**：同一套 Web 服务支持 `LIVE_ROS2`（自动热探测上线节点）、`OFFLINE`（无 ROS 环境离线体检/跑包/裁图）与 `MOCK`（内置 10 Hz 双雷达仿真器）。

---

## 三、真实数据集建图实例与量化实测

### 实例 1：NTU VIRAL `tnp_01`（580 秒双 Ouster OS1-16 无人机室内 3D 多层飞行）

该序列为新加坡南洋理工大学室内大型挑高中庭无人机飞行，搭载**水平 + 垂直两颗 16 线 Ouster 雷达（各 10 Hz）**与 **388 Hz VectorNav IMU**，具备毫米级 Leica 全站仪 3D 轨迹真值，极具多雷达点级融合与三维高程稳定性验证价值。

![NTU VIRAL tnp_01 双雷达 3D 重建实景图](images/tnp01_3d_map.png)
*图 1：OmniCarto-3D 双雷达点级融合重建的 NTU North Plaza 室内中庭（左：俯视图与 86 次回环闭合轨迹；右：0–17 m 三维等轴测点云，墙面与屋顶桁架锐利无重影）。*

| 核心指标 | 实测结果 | 工程解读 |
| :--- | :---: | :--- |
| **飞行时长 / 输入总点数** | `579.52 s` / **`3.80 亿点`** | 双路 2048×16 Ouster 同步切片融合（~65.5 万点/秒） |
| **实时性能（离线全速）** | **`2.6× 实时`**（均值 `14.71 ms/帧`，P95 `28.56 ms/帧`） | 双雷达满负载下仍有 3.5× 以上实时计算余量（100 ms 预算） |
| **流式排序堆峰值 / 丢包** | 峰值 `402` 事件 / **`0` late drops** | 有界滑窗最小堆在 23.7 万消息流下内存恒定 |
| **后端回环闭合 / 地图规模** | **`86` 次回环** / `23` 子图（`708,636` 点） | `ScanContext3D + ICP + PCM` 在多层大空间稳定闭环 |
| **RPE 相对平移精度（vs Leica）** | **RMSE `3.96 cm`**（中位 `2.40 cm`） | 双雷达逐点去畸变与紧耦合里程计局部精度达厘米级 |
| **APE 绝对平移精度 / 高度漂移** | **RMSE `0.394 m`**（中位 `0.257 m`）/ Z 漂移 **~`6 cm`** | 10 分钟、325 m 飞行与 9.2 m 垂直爬升几乎无高度漂移 |

| 轨迹对比与 APE 空间分布 | 3D 位置 (X / Y / Z) 随时间贴合曲线 |
| :---: | :---: |
| ![APE XY Trajectory](images/tnp01_ape_xy.png) | ![XYZ vs Time](images/tnp01_xyz_time.png) |

*图 2：与 Leica 全站仪真值对比——左图展示全程轨迹重合度与 APE 分布；右图可见 580 秒内 Z 轴 0→9.2 m 多次升降与真值高度吻合。*

---

### 实例 2：M2DGR-Plus `parking1`（工程化体检工具赋能真实数据快速排障）

在接入另一份真实室外半遮挡停车场数据包（5 Hz RoboSense 16 线无逐点时间戳 + 100 Hz IMU + 20 Hz 轮速）时，通过内置的 `inspect_and_convert_bag.py` 5 项体检脚本与可视化诊断，迅速定位并闭环修复了 3 类典型工程暗坑：
1. **自动识别异常 IMU 驱动**：体检报告第一时间告警静止 `a_z = -9.817 m/s²`（比力取反），结合陀螺仪相关性确认后通过 `sensors.imu.invert_accel: true` 一键修正（并区分于 NTU VIRAL 的物理 Z-down 倒装）。
2. **根治无逐点时间戳雷达的观测滞后**：修复 `LioFrontend` 切片参考时刻对齐后，静止 10 秒漂移从指数振荡（`±1.68 m`）降至 **`1.3 cm`**，全程轨迹长度从发散的 `153.81 m` 收敛为 **`26.89 m`**（与轮速参考 `27.83 m` 高度一致），帧耗时仅 **`10.83 ms/帧`（`14.5×` 实时）**。
3. **沉淀为永久回归保护**：同步补充了 GoogleTest 回归测试 `StationaryHeaderTimestampedLidarNoOscillation`，确保同类问题永不复发。

---

## 四、Web 运维控制台（OmniCarto Studio）实操演示

为了让算法能力真正做到“开箱即用”，系统提供单端口（`:8080`）浏览器控制台，完整覆盖 **实时监控 → 离线跑包 → 地图编辑 → 配置标定** 四大日常运维场景：

### 1. `Live Ops` — 实时 3D 双雷达监控、生命周期控制与鼠标拖拽重定位
![Live Ops](../screenshots/live_ops.png)
- **顶部命令条**：一键驱动 ROS 2 Lifecycle 状态机（`Configure → Activate → Deactivate → Cleanup`，智能高亮下一步合法状态，危险操作二次确认），支持在线热切 `MAPPING ↔ PURE_LOCALIZATION` 与一键 `Save Map`。
- **交互式 3D 视口**：支持按 `sensor_id` 多雷达高对比度分色（L0 青 / L1 琥珀，外参错位肉眼立现）；点击「点选重定位」可在 3D 地面直接**按住鼠标拖拽拉出绿色方向箭头**，松手即下发 `(x, y, z, yaw)` 手动先验。
- **右侧多源诊断抽屉**：实时呈现 `TRACKING/DEGRADED/LOST` 状态、6 轴几何退化柱状图（低于阈值红线告警并在车体渲染 3D 红色退化向量箭头）、各路雷达在线频率与 `t_d`、RTK 固定解及前端分阶段 P95 耗时。

### 2. `Offline Workbench` — 体检 → 全速跑包 → 自动评测三步向导
![Offline Workbench](../screenshots/offline_workbench.png)
- 沙箱文件浏览器选择 `.bag`/`.db3`/`.mcap` 后一键体检，检出 `invert_accel`、`imu_acc_unit_is_g` 或时间基准告警时自动弹出**「一键应用修复到配置」**；
- 跑包期间通过 `/ws/jobs/{job_id}` 实时推送进度条、倍速（`XX.Xx realtime`）、帧数与终端日志，支持进程组级干净中止；结束后自动调用 `evaluate_and_plot.py` 同屏渲染 APE/RPE 指标卡片与 PNG 图表。

### 3. `Map Studio` — `.omap` 地图资产库、3D 交互裁剪与导出
![Map Studio](../screenshots/map_studio.png)
- 自动扫描并缓存目录内全部 `.omap` 元数据（版本、子图/关键帧、点数、地标、WGS84 地理锚点）；
- 中间 3D 视口以 SoA 二进制流秒开预览，拖动右侧 6 个包围盒滑块实时区分保留区与暗红裁除区，一键调用 `omap_cli crop` 另存干净地图，或一键导出高程/强度着色 `.pcd`/`.ply` 供浏览器下载。

### 4. `Config & Calib` — C++ 强校验编辑器与 6-DoF 外参肉眼标定
![Config & Calib](../screenshots/config_calib.png)
- 左侧提供「常用表单 + 高级 YAML」双模编辑，400 ms 防抖调用 C++ `config_validator_cli` 强校验；非法四元数/非正定协方差精准高亮报错并锁死「原子保存」按钮，校验通过后自动生成 `.bak` 备份原子落盘；
- 右侧可冻结实时多雷达点云，实时拖动红色半透明 `self_occlusion_box` 高亮待剔除车身自反光点，并以 **1 mm / 0.05°** 步长拖动辅雷达 6-DoF 滑块将双雷达墙面重合为一条细线，按严格 $SE(3)$ 刚体合成公式写回标准单位四元数。

---

## 五、全栈工程质量与持续集成基线

所有模块均已纳入自动化验证与 GitHub Actions 4 矩阵 CI（`.github/workflows/ci.yml`）：

| 验证维度 | 覆盖范围 | 实测状态 |
| :--- | :--- | :---: |
| **C++ 核心单测 (`omnicarto_core`)** | 数学流形、无锁缓冲、配置校验、切片去畸变、iVox、IESKF、因子图、`.omap` IO、纯定位 | **10 / 10 PASSED** |
| **ROS 2 适配单测 (`omnicarto_ros2`)** | Livox `CustomMsg` XCDR1 解码、有界滑窗事件排序器、`/tf_static` 外参解析与异常校验 | **3 / 3 PASSED** |
| **Web 后端单测 (`pytest`)** | 24B SoA 二进制协议、慢客户端 Latest-Wins 背压、403 路径穿越拦截、原子保存 `.bak`、异步任务取消 | **11 / 11 PASSED** |
| **Web 前端单测 (`tsc` + `Vitest`)** | 零拷贝二进制解码、生命周期状态机、斜装雷达 $SE(3)$ 刚体外参合成精度 | **0 Errors / 9 / 9 PASSED** |
| **Playwright 浏览器 E2E + 60s 压测** | 4 工作区全链路 UI 回归 + 60 秒 10 Hz 持续推流 & 40 次切页 WebGL 内存稳定度 | **PASSED（0 错误 / 0 泄漏）** |

---

## 六、会后现场 Demo 启动命令（1 分钟复现）

```bash
# 1. 无硬件直接演示 OmniCarto Studio（浏览器打开 http://127.0.0.1:8080）
./omnicarto_web/run_studio.sh --port 8080 --mock

# 2. 一键同启 ROS 2 节点 + Studio 控制台回放真实双雷达数据
ros2 launch omnicarto_ros2 omnicarto_studio.launch.py \
  config_path:=$PWD/config/datasets/ntu_viral.yaml mode:=MAPPING use_sim_time:=true port:=8080
```
