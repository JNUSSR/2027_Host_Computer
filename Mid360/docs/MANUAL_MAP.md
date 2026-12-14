# FAST-LIVO2 人工地图与权重

本流程用于雷达和 IMU 模式。原版位于 `algorithms/fast_livo2`，人工地图版位于 `algorithms/fast_livo2_manual_map`，人工权重版位于 `algorithms/fast_livo2_manual_weighted`。三个目录是独立 ROS 包。人工地图版保存每次体素地图更新使用的观测点和点协方差，重建工具按原顺序重放人工保留的观测。人工权重版包含相同的地图能力，并可启用可信区域加权。

实验数据请放在仓库外，路径示例为 `~/manual_map_01`。使用前在 Ubuntu 中进入项目并编译。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/build_workspace.sh
mkdir -p ~/manual_map_01
```

## 1. 建图并记录观测

在终端 1 设置输出路径并启动算法，两个输出文件必须是不同的新文件。运行时会额外写盘并占用空间，不宜直接把此模式用于正式比赛。只设置 `LIVO_FIXED_MAP_OUTPUT` 而不记录观测时沿用原有行为，可能覆盖已有地图。

```bash
export LIVO_OBSERVATIONS_OUTPUT=~/manual_map_01/observations.bin
export LIVO_FIXED_MAP_OUTPUT=~/manual_map_01/original.map
bash scripts/mid360_ros.sh run fast_livo2_manual_map
```

在终端 2 启动驱动或回放 bag。开始时保持雷达静止，之后覆盖定位需要的区域。停止输入后，在终端 1 按 Ctrl+C 并等待程序正常退出。中途强制结束或磁盘写满会导致观测文件不完整，重建工具会拒绝该文件。存档记录的是原算法用于构图的观测和它们当时估计的协方差，并非原始传感器测量或独立真值。

```bash
bash scripts/mid360_ros.sh play /path/to/recording
```

使用不同终端运行后续步骤，避免沿用建图时的环境变量。

## 2. 人工清理

在 Ubuntu 终端导出 PCD。

```bash
source /opt/ros/humble/setup.bash
source ../.workspaces/mid360/install/setup.bash
ros2 run fast_livo2_manual_map manual_map_tool export ~/manual_map_01/observations.bin ~/manual_map_01/all.pcd
```

用支持读取和保存 PCD 的点云编辑器打开 `all.pcd`，例如安装了相应格式支持的 CloudCompare，删除人、可移动物品和明显杂点，将保留的点另存为 `retained.pcd`。保留足够的地面、墙面和不同朝向的固定结构。不要平移、旋转、缩放、重采样或重新计算点坐标。保存格式应为带 `x y z` 浮点字段的 PCD。

将相同导出点云中值得信任的部分另存为 `trusted.pcd`，可用于可选的人工加权。它和 `retained.pcd` 可以不同。编辑时应保持地图坐标系，标记是三维空间位置，不能跟随机器人移动。

## 3. 重建地图

```bash
ros2 run fast_livo2_manual_map manual_map_tool build \
  ~/manual_map_01/observations.bin \
  ~/manual_map_01/retained.pcd \
  ~/manual_map_01/clean.map
```

工具使用最大 0.1 毫米的空间距离将导出的保留点对应回原始观测，保留匹配到的全部观测及其协方差。相同或极近位置的重复点无法分别选择。请检查命令输出中的匹配数量和平面数量，遇到点数过少或没有有效平面时会拒绝保存。输出文件不能已存在。编辑器如果改变坐标，即使只发生一部分，也可能导致点被误删，因此请核对输出数量与场景。

## 4. 固定地图定位

新终端中启动定位，其他终端独立启动驱动或 bag。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
export LIVO_FIXED_MAP_INPUT=~/manual_map_01/clean.map
bash scripts/mid360_ros.sh run fast_livo2_manual_map
```

固定地图模式不再向地图插入新点。人工清理影响的是地图，实时扫描仍可能包含人或其他移动物体，并无动态物体检测保证。当前代码不会自动完成任意初始位姿重定位。先使用与建图一致的起点和朝向，并在实际场景验证坐标对齐。建图和定位的体素配置应一致，地图加载会检查体素尺寸。

如需实时坐标显示，可明确指定地图文件。回放 bag 时加上 `--no-driver`，并保持硬件驱动关闭。

```bash
bash scripts/mid360_ros.sh live --algorithm fast_livo2_manual_map \
  --fixed-map /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/clean.map
```

切回普通 `live --algorithm livo2` 时，启动器会隔离遗留的地图环境变量。若使用 `run` 或直接 ROS 命令，需要在同一终端清除地图设置后再运行常规建图。

```bash
unset LIVO_FIXED_MAP_INPUT LIVO_FIXED_MAP_OUTPUT LIVO_OBSERVATIONS_OUTPUT
bash scripts/mid360_ros.sh run fast_livo2
```

## 5. 可选人工权重

```bash
export LIVO_FIXED_MAP_INPUT=~/manual_map_01/clean.map
bash scripts/mid360_ros.sh run fast_livo2_manual_weighted \
  manual_trusted_pcd:=$HOME/manual_map_01/trusted.pcd \
  manual_radius:=0.1 \
  manual_unknown_weight:=0.3 \
  manual_trusted_weight:=1.0
```

匹配点在 `trusted.pcd` 任意点 0.1 米内时，原有测量信息权重乘以 1.0，否则乘以 0.3。参数范围要求 `0 < unknown <= trusted <= 1`，半径必须大于 0。该权重只作用于雷达点到平面更新，现有平面匹配门限不变。未指定可信点云时，保持原算法权重。人工可信度与传感器测量协方差是两个不同量，标记为可信不会移除原有不确定性计算。

## 6. 检查实验效果

先使用同一份录制、相同初始位姿和相同参数，比较原固定地图与人工清理地图。再开启人工权重进行第三组测试。记录沿途已测量参考点的位置误差、角度误差、失败次数和处理延迟。只比较首末闭合误差不能证明全程精度。

首次建图和定位建议保留原始 bag、`observations.bin`、`original.map` 和编辑后的 PCD，以便复现和重新标注。观测和 PCD 可能很大，不提交 Git。

仓库提供自动化回放检查。它按 X 坐标取一半点作为测试样例，并不等同于人工标注或精度评测。输出目录必须不存在。

```bash
source /opt/ros/humble/setup.bash
source ../.workspaces/mid360/install/setup.bash
python3 tests/manual_map_replay.py \
  --bag /path/to/recording \
  --output ~/manual_map_replay_01 \
  --duration 20 --rate 0.5
```

检查输出的 `report.json` 与日志，包括轨迹数量、全量地图重建结果、平均单帧处理时间和实际回放耗时。回放程序可能因处理负载达不到设定速度，应比较录制时长、实际回放耗时和最大发送延迟。这个示例以半速输入，不能证明实际 10 Hz 输入下没有积压。需要在比赛计算机上以真实数据频率测试处理延迟，特别是可信点云较大时。
