# 独立地图定位

## 当前用途

`algorithms/fast_livo2_map_localizer/` 将现有 PCD 地图与成熟 FAST-LIVO2 的每帧点云进行配准。
FAST-LIVO2 继续建立局部地图并输出连续里程计。外部节点维护地图与局部里程计之间的变换。
配准失败不会将错误修正写回 FAST-LIVO2 的滤波器。

这是实验功能。支持手动初值和 PCL 全局搜索两种启动方式，以及跟踪丢失后的附近重新匹配。
全局搜索第一版用于同一层地面、安装高度基本不变、停车等待定位的场景。
首次定位成功后不会自动重新搜索整张地图。当前没有人工权重功能。
原有 `live --algorithm livo2`、人工 `.map` 分支和 weighted 分支保留。

## 地图和初始位姿

直接使用 CloudCompare 导出的 `retained.pcd`。对照实验可使用 `all.pcd`。
这条流程不读取 `original.map` 或 `clean.map`，无需重新运行 `manual_map_tool build`。
PCD 必须有有限的 XYZ 点，单位为米，保持原始地图坐标系。
在 CloudCompare 中分割点时不要平移、旋转、缩放地图。

手动模式的初始位姿描述第一帧有效局部里程计时刻，IMU 机体在 PCD 地图中的位置与偏航角。
YAML 中的位置和全部距离参数统一使用 cm，参数名以 `_cm` 结尾。
地图位置、局部位移、残差显示及新生成的 CSV 坐标使用 cm，保留小数点后两位。
`x_cm`、`y_cm`、`z_cm` 是地图绝对坐标。Z 表示相对地图原点的竖直坐标。
雷达回到建图起点且安装高度相同时，Z 通常接近 0.00 cm，与雷达的离地高度不同。
`yaw_deg` 使用地图 +X 为零度，向 +Y 旋转为正。
横滚和俯仰沿用重力对齐后的局部里程计。
角度继续使用度，时间使用秒，比例和几何指标保留所需精度。
PCD、ROS 位姿消息与算法内部继续使用米，节点在配置输入、显示和日志输出处进行换算。
CloudCompare 中读取的原始地图坐标需要乘以 100 后填写到 YAML，不要缩放 PCD。

地图原点和朝向在建图时确定。在相近位置启动并不保证偏航相同。
手动模式下，相对建图起始方向转了 90 度，需要在配置中反映这个变化。
不能仅凭“+X 朝室外”推断地图中的角度，先确认地图坐标轴和机器人机体坐标轴。

## 自动寻找启动位置

已有的 `retained.pcd` 可以继续使用，无需重新分割或生成 `.map`。
以下命令在 Ubuntu 中执行，给现有数据目录新增自动定位配置，不覆盖手动配置。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
cp algorithms/fast_livo2_map_localizer/config/global_localization.yaml \
  /mnt/f/Visual_Studying/mid360_data/manual_20261215_a/global_localization.yaml
```

该配置的地图相对路径为 `retained.pcd`，无需填写起点 XYZ 和偏航。
确认地图文件和配置位于同一目录后启动。

```bash
bash scripts/mid360_ros.sh localize \
  --config /mnt/f/Visual_Studying/mid360_data/manual_20261215_a/global_localization.yaml
```

把车放在地图覆盖的区域，保持静止，等待 `SEARCHING`、`INITIALIZING`、
`TRACKING` 的状态变化。只有进入 `TRACKING` 后再移动。
搜索可能失败或需要多轮，面板显示轮次、迭代数、候选数和耗时。
长时间未成功时保留日志，根据失败原因排查，不要把无效坐标当作定位结果。

```yaml
/**:
  ros__parameters:
    map_pcd: retained.pcd
    initialization_mode: global
    global_search:
      min_z_cm: -30.00
      max_z_cm: 30.00
```

`min_z_cm`、`max_z_cm` 是 IMU 机体在地图中的 Z 坐标范围，与离地高度不同。
默认用于与建图时相同的安装高度和地面。地图存在楼层或机器人高度变化时需要重新评估。
XY 使用地图范围，偏航不设初值限制。`global` 模式忽略 `initial_pose`，
不会在失败后将零值当作备用起点。省略 `initialization_mode` 时沿用 `manual`。

自动启动先合并约一秒的点云，再用 FPFH 和 PCL `SampleConsensusPrerejective`
寻找候选，接现有两级 GICP 精配准。最多保留八组不同候选，比较匹配比例与残差评分。
搜索同时尝试首选候选尚未解释的地图部分，以增加发现重复结构竞争位置的机会。
接近的竞争候选会被拒绝。选中的变换仍须在搜索结束后收到的三个不同时间戳点云上确认。
候选比较只检查搜索已发现的结果，不能证明不存在其他相似位置。

默认全局体素为 20.00 cm，法线和 FPFH 邻域分别为 40.00 cm、80.00 cm。
每批 256 次、单轮最多 50000 次采样，搜索预算为 20.00 s。
预算在分批处理边界检查，特征计算和 GICP 调用不能在中途强制打断，因此不是严格退出期限。
失败后间隔 2.00 s 重新采样。位移超过 10.00 cm 或转动超过 5.00 度会取消当前启动搜索及确认。
点云准备和搜索使用后台线程，地图特征在启动时计算并复用。

## 手动填写启动位置

以下命令在 Ubuntu 中执行，复制一份模板到仓库外的数据目录。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
cp algorithms/fast_livo2_map_localizer/config/localization.yaml \
    /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/localization.yaml
nano /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/localization.yaml
```

先填写地图路径和四项初始位姿。下面的零值仅为格式示例，需要根据实际起点填写。

```yaml
/**:
  ros__parameters:
    map_pcd: retained.pcd
    initialization_mode: manual
    initial_pose:
      x_cm: 0.00
      y_cm: 0.00
      z_cm: 0.00
      yaw_deg: 0.00
```

地图相对路径以配置文件所在目录为基准。也可以填写 `/mnt/f/.../retained.pcd` 绝对路径。
手动模式要求显式填写四项初始位姿，并在启动驱动前检查配置、地图内容和几何数据。
模板中其他阈值可以先保持默认。

例如，旧配置的 `(1.058, -0.502, 0.012) m` 改成以下写法，实际初始位置保持一致。

```yaml
initial_pose:
  x_cm: 105.80
  y_cm: -50.20
  z_cm: 1.20
  yaw_deg: 0.51
```

旧版米制参数需要将数值乘以 100，并给名称加上 `_cm`。
例如 `initial_translation: 1.0` 改为 `initial_translation_cm: 100.00`。
程序会拒绝旧版米制参数并提示换算，防止同一个数值被按错误单位解释。
角度、比例、时间和计数参数无需换算。

## 编译和启动

当前电脑已经编译过此模块。其他机器第一次使用时，先安装依赖并编译。

```bash
sudo apt install python3-yaml ros-humble-diagnostic-msgs
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/build_workspace.sh
```

实测启动命令如下。上电后保持雷达静止，等待 `TRACKING` 再移动。

```bash
bash scripts/mid360_ros.sh localize \
  --config /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/localization.yaml
```

此命令启动普通 FAST-LIVO2、外部地图定位节点、点云转换节点和必要的驱动。
它会清除旧的 `LIVO_FIXED_MAP_INPUT`、`LIVO_FIXED_MAP_OUTPUT`、`LIVO_OBSERVATIONS_OUTPUT`。
同一 ROS domain 的 `live` 和 `localize` 共用运行锁，请先退出上一次实时程序。
首次地图加载和法向量计算可能需要一些时间，完成前不会启动雷达驱动。

使用 bag 时，在终端一运行下面的命令。

```bash
bash scripts/mid360_ros.sh localize \
  --config /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/localization.yaml \
  --no-driver
```

然后在终端二播放 bag。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh play \
  /mnt/f/Visual_Studying/mid360_data/bags/mid360_20261214_a
```

手动模式回放前将初始位姿设置为录制这份 bag 时的起点和方向。
自动模式使用 `global_localization.yaml` 和同样的 `--no-driver` 参数，
并选择开头保持静止的 bag。
每次重新播放 bag 前重启 `localize`。时间戳倒退时节点会进入 `ERROR`，防止混用两次里程计坐标系。

## 显示和状态

屏幕中的“地图绝对位置”沿用 PCD 地图坐标，不会将首帧重新置零。
“本次启动的局部位移”是普通 LIVO2 相对本次起点的位移，两者含义不同。

| 状态 | 含义 |
| --- | --- |
| `SEARCHING` | 自动启动正在等待数据、搜索或等待重试，地图位置无效。 |
| `INITIALIZING` | 等待数据或连续匹配确认，地图位置无效。 |
| `TRACKING` | 匹配检查通过，可以发布有效地图位置。 |
| `LOST` | 匹配失败、结果过期或数据中断，停止发布地图位置。局部里程计继续运行。 |
| `ERROR` | 输入坐标系变化、时间戳倒退或程序异常，需要排查后重启。 |

定位在初始化和丢失恢复时，均要求连续三次满足一致性条件。
单次配准不通过会立即使地图定位无效。连续一秒没有新接受的配准结果也会失效。
恢复搜索以最后可信变换为基准，不能处理任意位置的重新放置。

| 拒绝原因 | 排查方向 |
| --- | --- |
| `no_local_map` | 初始位置附近没有足够地图，检查起点坐标。 |
| `low_inlier_ratio` / `too_few_inliers` | 当前点云与地图重合不足，检查地图、起点和遮挡。 |
| `large_residual` | 匹配误差过大。 |
| `weak_geometry` | 当前可见平面不能充分约束六自由度，尝试同时看见不同朝向的墙面、地面和门框。 |
| `correction_too_large` | 候选修正超过初始或跟踪门限，检查配置和失配。 |
| `registration_result_stale` | 配准处理或数据积压超过时限，查看处理耗时。 |
| `upstream_data_lag` | 最新原始 IMU 时间比局部里程计超前一秒以上，处理链存在积压。 |
| `cloud_odometry_not_synchronized` | 点云和里程计缺少相同传感器时间戳，检查是否使用本仓库重新编译后的普通 LIVO2。 |
| `odometry_reset_restart_required` | 里程计时戳倒退或坐标系变化，需要重启整个流程。 |
| `no_global_candidate` / `too_few_source_features` | 搜索没有找到可信结果或当前几何特征不足，检查地图与可见固定结构。 |
| `ambiguous_global_candidates` | 不同位置得到相近评分，暂时无法区分。 |
| `search_robot_moved` | 停车搜索或初始确认期间发生移动，保持静止后等待重新采样。 |
| `search_input_stale` / `odometry_stale` | 搜索输入没有持续更新，检查驱动、回放和处理延迟。 |

## 默认检查

两级 PCL GICP 的体素分辨率为 35.00 cm 和 12.00 cm。
只取机体附近 30.00 至 1500.00 cm 的当前帧点云，最多每秒配准两次。
等待处理的点云只有最新一帧，配准线程与 ROS 接收线程独立。
点云与里程计必须具有相同的传感器时间戳，重复点云不会增加初始化确认次数。

质量门限包括至少 100 个内点、内点比例至少 0.25、最近邻距离均方根不超过 12.00 cm。
六自由度点到平面信息矩阵按均方根力臂归一化后，最小与最大特征值比至少为 0.001。
这是局部几何条件检查，不能证明匹配位置一定正确。

手动初始化修正相对配置先验最多 100.00 cm、20 度。
全局搜索确认时以搜索选中的候选变换为基准使用上述门限，候选本身不受手动初值约束。
跟踪和附近恢复修正相对最后可信变换最多 30.00 cm、5 度。
横滚俯仰方向变化门限为 3 度。平移门限在当前机体位置处计算。
连续确认时，相邻候选变换在当前机体位置处最多相差 8.00 cm、2 度。
以上参数是待实测验证的初始值。结构重复的区域可能出现满足门限的错误匹配。

## 话题和日志

| 项目 | 内容 |
| --- | --- |
| `/mid360_live/fastlivo2/odom` | 普通 LIVO2 局部里程计。 |
| `/mid360_localization/map_pose` | `geometry_msgs/PoseStamped`，位置单位为米，仅定位有效时发布，坐标系为 `map`，使用传感器时间戳。 |
| `/mid360_localization/status` | `diagnostic_msgs/DiagnosticArray`，状态、原因、质量指标及处理耗时。 |

下游程序必须同时检查状态与消息新鲜度，不能在丢失后一直使用上一次地图位置。
本模块没有自动接入底盘控制。

每次运行生成独立日志目录，默认位于 Ubuntu 的 `~/.ros/log/mid360_localize_*`。
需要直接保存在 F 盘时，添加以下参数。

```bash
--log-root /mnt/f/Visual_Studying/mid360_data/localization_runs
```

日志包括 `requested.yaml`、`effective.yaml`、带地图 SHA256 的 `run.json`、
普通里程计的 `local_trajectory.csv`、有效地图位置的 `map_trajectory.csv`、
每次精配准的 `matches.csv`、状态变化的 `state_changes.csv`、
全局搜索的 `searches.csv`，以及各进程标准输出。
轨迹不会因为下一次运行而覆盖。
新轨迹文件的位置列为 `x_cm`、`y_cm`、`z_cm`。匹配记录的距离列为 `rmse_cm`、
`correction_cm`、`tx_cm`、`ty_cm`、`tz_cm`，均保留小数点后两位。
四元数和时间戳保留原有精度。`run.json` 记录配置、轨迹和 ROS 位置的单位。
`searches.csv` 保存每轮随机种子、源点云时间戳、迭代数、耗时、候选评分、评分差和拒绝原因。
其中 `tx_cm`、`ty_cm`、`tz_cm` 表示 `map -> odom` 变换的平移，
不能直接当作机体的地图位置。无候选的轮次使用 `candidate=-1`。
之前生成的米制日志保持原样，可以根据原有列名区分。
`mid360_data` 在仓库外，正常提交仓库不会包含这些地图和日志。

## 验证边界

本轮测试结果、运行耗时和未完成的严格回归条件见[验证记录](MAP_LOCALIZATION_VALIDATION.md)。

自动测试覆盖位姿初始化、连续确认、错误校正拒绝、丢失、恢复、过期和里程计重启。
全局搜索还需验证不同起点和朝向、候选歧义、停车条件、输入中断及取消。
真实 bag 回放只能验证链路与回归。建图和验证使用同一份 bag 时，不能据此推断独立实测精度。
下一轮实测应录制独立新 bag，同时记录真实起点、方向和若干测量位置，再比较 `all.pcd` 与 `retained.pcd`。
