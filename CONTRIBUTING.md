# Contributing to OmniCarto-3D

感谢参与贡献。提交 Issue 或 Pull Request 前，请留意下面几条工程约束：

## 工程边界

1. **`omnicarto_core` 零中间件依赖**：核心库严禁引入任何 `rclcpp`、`sensor_msgs` 等 ROS 头文件，必须能通过 `-DBUILD_ROS2=OFF` 独立编译和测试。
2. **参数走强校验**：新增配置字段需同步在 `ConfigLoader` 与 `ConfigValidator` 中实现反序列化与合法性检查，不要在算法热路径硬编码魔法数字。
3. **李群流形运算**：位姿旋转与插值统一在 SO(3)/SE(3) 上完成，不使用欧拉角做状态更新或插值。
4. **单测同步补充**：修改核心算法或边界条件时，补充对应的 GoogleTest / pytest / Vitest 回归用例。

## 本地验证

提交 PR 前请确认对应层级构建与测试通过（编译无 `-Wall -Wextra` 警告）：

```bash
# 1. 纯 C++ 核心（无 ROS / 无 GTSAM）
cmake -S . -B build_native -DBUILD_ROS2=OFF -DBUILD_TESTS=ON -DOMNICARTO_USE_GTSAM=OFF
cmake --build build_native -j"$(nproc)"
ctest --test-dir build_native --output-on-failure

# 2. ROS 2 Humble 完整工作空间（若修改了 omnicarto_ros2 或 offline_runner）
source /opt/ros/humble/setup.bash
colcon build --packages-select omnicarto_core omnicarto_ros2 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
ctest --test-dir build/omnicarto_core --output-on-failure
ctest --test-dir build/omnicarto_ros2 --output-on-failure

# 3. OmniCarto Studio Web（若修改了 omnicarto_web）
PYTHONPATH=$PWD/omnicarto_web/backend pytest -v omnicarto_web/backend/tests/
(cd omnicarto_web/frontend && npm run typecheck && npm run test)
```

## 提交规范

推荐使用简洁的 Conventional Commits 前缀：`feat:`、`fix:`、`perf:`、`refactor:`、`docs:`、`test:`、`ci:`。
