# 独立地图定位验证

## 2026-12-16 单位更新

配置的位置和全部距离参数改为带 `_cm` 后缀的厘米值。
地图位置、局部位移、残差显示和新 CSV 位置字段使用 cm，保留两位小数。
算法内部、PCD 和 ROS 位姿消息继续使用米。原有米制日志保持原样。
下方 2026-12-15 的结果采用更新前的单位约定。

| 检查 | 结果 |
| --- | --- |
| 编译 | `fast_livo2_map_localizer` 重新编译并安装成功。 |
| Python | 37 项通过，包含厘米配置、旧字段拒绝、两位小数和几何阈值精度检查。 |
| C++ | CTest 核心检查通过。 |
| ROS 联调 | 使用非零初值 `(105.80, -50.20, 1.20) cm` 和 `0.51` 度，检查 ROS 输出对应的米制位置、厘米 CSV 字段与两位小数、残差、丢失恢复和重启处理。115 条地图位姿，47 次配准尝试，全部检查通过。 |
| 直接 ROS 启动 | 旧版 `initial_pose.x` 参数被明确拒绝，防止错误解释单位。 |
| 正式启动入口 | `localize --config --no-driver` 通过，实际配置保留两位小数和单位元数据，退出后子进程全部停止，无效地图未启动后续进程。 |

记录位于仓库外的 `mid360_data/localizer_cm_validation_20261216/integration` 和 `launcher`。
本次单位更新未连接硬件，也未重新测量定位精度。
两份现用 `manual_20261214_a/localization.yaml` 和 `manual_20261215_a/localization.yaml`
已按原数值等价换算，备份分别为同目录下的 `localization.yaml.meters.bak`。

## 2026-12-15

源码包与目录统一使用 `fast_livo2_map_localizer`。
本轮保持 `NOTE.md` 原样，未自动提交或推送 Git。
原始数据、编译产物和完整运行日志均保存在 Git 跟踪范围之外。

## 自动检查

| 检查 | 结果 |
| --- | --- |
| Python 单元检查 | 34 项通过，包括旧算法布局、环境隔离、配置类型与路径、绝对地图坐标显示和失效显示。 |
| C++ 核心检查 | CTest 通过，包括初始位姿变换、连续确认、候选不一致、校正门限、当前机体力臂、丢失恢复、过期、ERROR 锁定、三平面 GICP、单平面退化和空点云。 |
| ROS 联调 | 检查初始化、点云先到、重复帧、输入中断、错误匹配、恢复、点云与里程计时间戳不匹配、上游积压以及里程计时间戳倒退。 |
| 正式启动入口 | `localize --config --no-driver` 启动成功，退出后所拥有的三个子进程组全部停止。 |
| 旧环境变量隔离 | 故意设置不存在的旧 `.map` 输入，普通 LIVO2 仍正常启动。 |
| 无效地图 | 单点 PCD 被拒绝，没有启动驱动、转换节点或 LIVO2。 |

离线测试需要沿用 `config/cyclonedds.xml` 的 1400 B 消息和 1200 B 分片配置。
本机独立测试未设置该配置时，出现了大点云无法接收的情况。
正式 `mid360_ros.sh` 入口会自动设置该配置。

## 真实 Bag

输入为 `mid360_data/bags/mid360_20261214_a`，取前 20 秒。
每次输入 200 帧 LiDAR 和 4001 条 IMU。
初始位置和偏航均设为零，使用建图时的原始起点进行功能检查。
以下两个地图实验均输出 195 帧普通 LIVO2 里程计。

| 项目 | `retained.pcd` | `all.pcd` |
| --- | --- | --- |
| 0.12 m 下采样后地图点数 | 12,272 | 338,457 |
| 配准尝试数 | 108 | 83 |
| 接受的地图修正数 | 100 | 62 |
| 发布的有效地图位姿数 | 172 | 132 |
| 配准耗时中位数 | 152.70 ms | 168.95 ms |
| 配准耗时最大值 | 410.18 ms | 1311.05 ms |
| 接受匹配的最近邻 RMSE | 0.0494 至 0.0559 m | 0.0354 至 0.0376 m |
| 接受匹配的内点比例 | 0.739 至 0.818 | 1.000 |

两种地图均进入 `TRACKING`，并出现短暂过期和重新确认恢复。
完整地图有两次候选结果过期被拒绝。
回放结束后的数据中断也会转为 `LOST`。
有效位姿数量与接受修正数量不同，因为跟踪状态下会按局部里程计频率发布地图位置。

回放目标为 0.5 倍速，但本机这两轮实际分别花费约 61.83 秒和 55.58 秒，
最大调度落后约 21.94 秒和 15.71 秒，未稳定达到预定输入速率。
因此这些记录不能证明实时性能，也不能据此比较两种地图的定位精度。
残差是当前点云与建图数据的拟合指标，不是真实位置误差。

## 错误初值

使用相同 bag 的前 8 秒和 `retained.pcd`，每轮 80 帧 LiDAR、1600 条 IMU。

| 场景 | 普通里程计位姿 | 有效地图位姿 | 拒绝结果 |
| --- | --- | --- | --- |
| 初始 X 偏移 100 m | 75 | 0 | 36 次 `no_local_map`。 |
| 初始偏航偏移 90 度 | 75 | 0 | 9 次 `low_inlier_ratio`，14 次结果过期。 |

两轮均保持地图位置无效，普通 LIVO2 继续输出。
这只验证了上述错误初值，不能证明所有错误匹配都会被识别。
尤其是重复结构附近，质量门限仍可能接受错误位置。

## 普通 LIVO2 回归

成熟算法本轮只修改点云消息的可选时间戳，不修改状态估计计算。
环境变量 `LIVO_SENSOR_CLOUD_TIME` 未设置时保持原先的发布时间。
新入口设置该变量，使点云与里程计使用同一帧的传感器时间戳。

修改前的 20 秒回放得到 196 帧，修改后得到 195 帧。
195 个共有时间戳的位置差最大约 9.48 mm，均方根约 6.50 mm。
修改后的重复回放有一次只收到 145 帧，输入播放最大落后约 24.73 秒。
这轮与前一轮共有位姿最大位置差约 5.53 mm。

本轮未达到逐帧、位姿完全一致的严格回归条件。
启动和调度差异存在，不能将这些毫米数解释为精度变化。
保留原始轨迹供后续在稳定运行条件下进一步比较。

## 文件位置

完整记录位于 Windows 的下列目录，对应 Ubuntu `/mnt/f/Visual_Studying/mid360_data/localizer_validation_20261215`。

```text
F:\Visual_Studying\mid360_data\localizer_validation_20261215
  baseline_before.json
  baseline_after.json
  baseline_comparison.json
  baseline_repeat.json
  baseline_repeat_comparison.json
  retained_run/
  all_run/
  wrong_position/
  wrong_yaw/
  launcher/
  integration_verified/
```

联调目录中保留了开发时的失败记录和后续通过记录，以各目录的 `report.json` 为准。
真实地图和 bag 使用同一份数据源。本轮没有连接 MID360，也没有独立地面真值。
下一轮需要新录制的 bag、明确起点和朝向、若干已测量位置，以及连续输入时的处理延迟记录。

## 复现检查

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
source /opt/ros/humble/setup.bash
source ../.workspaces/mid360/install/setup.bash
python3 -m unittest discover -s tests -p 'test_*.py' -v
ctest --test-dir ../.workspaces/mid360/build/fast_livo2_map_localizer --output-on-failure
```

ROS 联调脚本为 `tests/localization_integration.py`，
启动检查脚本为 `tests/localization_launcher.py`，
真实回放脚本为 `tests/localization_replay.py`。
使用 `--help` 查看参数，每次指定新的输出目录，避免覆盖旧记录。
