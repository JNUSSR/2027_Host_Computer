# 目录迁移验证记录

本次记录日期为 2026 年 12 月 13 日。验证对象为算法拆分、ROS 包重命名、共用依赖迁移及统一启动入口，迁移前的仓库提交为 `b46d351`。

## 环境与构建

在本机 Windows 的 WSL 2 Ubuntu 22.04、ROS 2 Humble 中验证，使用 Cyclone DDS。当前工作空间为仓库内 `.workspaces/mid360`，迁移前源码快照及其工作空间分别为 `.workspaces/reference/Mid360` 和 `.workspaces/reference_ws`。这些目录均不进入 Git。

`bash scripts/build_workspace.sh` 已完成 SDK 构建和以下 7 个 ROS 包的编译，随后再次执行完整构建脚本，退出码为 0。

- `livox_ros_driver2`
- `vikit_common`
- `vikit_ros`
- `fast_lio`
- `fast_lio_weighted`
- `fast_livo2`
- `mid360_live`

构建日志保存在本机 `.workspaces/build.log` 和 `.workspaces/build-verify.log`。

## 自动检查

Python 单元测试共 7 项通过，覆盖包名唯一性、算法选择名与旧别名、安装路径检查、基线与加权版本分离、固定地图接口保留、Python 和 Bash 语法，以及实时启动命令和 weighted 静止提示。

`colcon test --packages-select fast_lio_weighted` 的 C++ 测试通过，`colcon test-result --verbose` 报告 1 项测试、0 错误、0 失败、0 跳过。测试覆盖体素逐帧计数、重复点去重、最低帧数、出现比例边界、负坐标和无效坐标。

三个 `run <算法名> --show-args` 入口及旧 `fastlio weighted --show-args` 入口均成功解析。运行时检查确认包来自新的工作空间，配置路径正确，独立 weighted 包默认启用加权。

## 同输入回放

使用本机已有 bag `/home/leonyeung/bags/mid360_1m_20261126_b` 的前 30 秒，按 0.5 倍速发布。每个算法运行 3 次，依次为迁移前版本两次、迁移后版本一次，共 9 次。每次发布 300 帧点云和 6001 帧 IMU。线程限制为 1，ROS 域为 176，通信限制在本机。

迁移前的 `fast_lio_comparison` 分别显式关闭、启用静态可信度，作为两个 FAST-LIO 包的参考。迁移前 FAST-LIVO2 使用旧包名 `fast_livo`，迁移后使用 `fast_livo2`。两侧均使用各自源码中的相同配置文件，FAST-LIVO2 关闭视觉输入，启用传感器时间戳。weighted 的三次日志均出现 `Static reference ready`，确认加权已生效。

比较同一传感器时间戳的原始位置与姿态，不做轨迹对齐。以下位置差单位为米，姿态差为旋转角，单位为弧度。所有比较的时间戳集合均相同。

| 算法 | 每次位姿数 | 旧版本重复运行最大位置差 | 迁移前后最大位置差 | 迁移前后位置差 RMS | 旧版本重复运行最大姿态差 | 迁移前后最大姿态差 |
| --- | --- | --- | --- | --- | --- | --- |
| `fast_lio` | 297 | 0 | 0 | 0 | 0 | 0 |
| `fast_lio_weighted` | 297 | 0.012604938 | 0.012080115 | 0.003623734 | 0.005627762 | 0.005622685 |
| `fast_livo2` | 294 | 0.000699468 | 0.000883671 | 0.000259815 | 0.001131783 | 0.000667264 |

回归脚本分别对最大位置差和最大姿态差采用 `max(1e-6, 2 × 旧版本重复运行最大差)` 作为本次容差，同时要求输入消息数量和输出时间戳集合一致。三个算法均通过。该容差是此次迁移检查的选择，只用两次旧版本运行估计波动，不构成统计置信区间。

详细轨迹、日志及 `summary.json` 保存在本机 `.workspaces/replay_regression_20261213/`。准备好迁移前快照及其已编译工作空间后，可在 `Mid360` 下复跑以下命令，输出目录每次使用新名称。

```bash
source /opt/ros/humble/setup.bash
source ../.workspaces/mid360/install/setup.bash
python3 tests/replay_regression.py \
  --reference-root ../.workspaces/reference/Mid360 \
  --reference-workspace ../.workspaces/reference_ws \
  --bag /home/leonyeung/bags/mid360_1m_20261126_b \
  --output ../.workspaces/replay_regression_repeat
```

## 验证范围

本次没有重新连接 MID360 实机，未验证长时间实时运行、视觉融合、新相机标定、动态人员干扰、人工地图标注或人工权重。回放使用 30 秒片段及较低播放速率，不能说明整份 bag 或实时负载下的表现。

表格反映迁移前后的输出差异，没有外部定位真值，不能当作绝对定位误差，也不能据此判断 weighted 是否提高定位精度。后续比赛场地精度和稳定性需要单独实测。
