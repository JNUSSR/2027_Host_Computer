# Note

用于记录开发所需的命令

作者：Leon Yeung（2025级杨逸朗）

最后更新时间：2026.12.17 22:57

#纯手写，无 AI

##

### 0. 启动WSL

```bash
wsl -d Ubuntu
```

假设将本仓库克隆到 `F:\Visual_Studying\2027_Host_Computer`

假设将运行记录放在 `F:\Visual_Studying\mid360_data`

```bash
# 进入工作目录
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
```
##

### 1. 点云和 IMU 录制

```bash
# 终端1 - 启动驱动
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh driver
```

```bash
# 终端2 - 开始录制点云和IMU
mkdir -p /mnt/f/Visual_Studying/mid360_data/bags
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh record-raw /mnt/f/Visual_Studying/mid360_data/bags/mid360_20261214_a
```

Ctrl+C 退出

##

### 2. 实时定位

```bash
# 单独运行 FAST-LIO 原版
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh live --algorithm fast_lio
```
```bash
# 单独运行 FAST-LIVO2 雷达＋IMU
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh live --algorithm fast_livo2
```
```bash
# 同时运行两套算法
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh live --algorithm both
```
```bash
# 使用指定建图实时定位（用--fixed-map）
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh live \
  --algorithm fast_livo2_manual_map \
  --fixed-map /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/clean.map
```

Ctrl+C 退出

##

### 3. 播放旧 bag 并生成点云

```bash
# 终端1 - 启动地图程序
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360

mkdir -p /mnt/f/Visual_Studying/mid360_data/manual_20261214_a

# export命令用于设定当前终端的环境变量
export LIVO_OBSERVATIONS_OUTPUT=/mnt/f/Visual_Studying/mid360_data/manual_20261214_a/observations.bin

export LIVO_FIXED_MAP_OUTPUT=/mnt/f/Visual_Studying/mid360_data/manual_20261214_a/original.map

bash scripts/mid360_ros.sh run fast_livo2_manual_map

# Ctrl+C 退出
```

```bash
# 终端2 - 播放bag
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360

#旧 bag 的目录
bash scripts/mid360_ros.sh play /mnt/f/Visual_Studying/mid360_data/bags/mid360_20261214_a

# 自动退出
```

```bash
# 终端3 - 导出PCD
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360

# source命令用于让脚本设置的环境变量在这个终端里生效
source /opt/ros/humble/setup.bash
source ../.workspaces/mid360/install/setup.bash

ros2 run fast_livo2_manual_map manual_map_tool export \
  /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/observations.bin \
  /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/all.pcd

# 自动退出
```

最后，在 [`CloudCompare`](https://www.cloudcompare.org) 中打开：
`F:\Visual_Studying\mid360_data\manual_20261214_a\all.pcd`

##

### 4. 点云分割

原始点云：`mid360_data/manual_20261214_a/all.pcd`

分割噪声之后的点云：`mid360_data/manual_20261214_a/retained.pcd`

得到的干净地图：`mid360_data/manual_20261214_a/clean.map`

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360

source /opt/ros/humble/setup.bash
source ../.workspaces/mid360/install/setup.bash
```
```bash
ros2 run fast_livo2_manual_map manual_map_tool build \
  /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/observations.bin \
  /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/retained.pcd \
  /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/clean.map
```
##

### 5. 播放旧 bag 测试实时定位

```bash
# 终端1 - 运行定位脚本
# 单独运行 FAST-LIVO2 雷达＋IMU
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh live \
  --algorithm fast_livo2 \
  --no-driver

# 使用指定建图实时定位
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh live \
  --algorithm fast_livo2_manual_map \
  --fixed-map /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/clean.map \
  --no-driver
```

`--no-driver` 表示不使用驱动，不接收新数据

```bash
# 终端2 - 播放bag
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360

#旧 bag 的目录
bash scripts/mid360_ros.sh play /mnt/f/Visual_Studying/mid360_data/bags/mid360_20261214_a

# 自动退出
```
##

### 6. 重定位

本节与 `fast_livo2_map_localizer` 算法相关。

### 6.1 需要指定起始位置、姿态信息

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
cp algorithms/fast_livo2_map_localizer/config/localization.yaml \
  /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/localization.yaml
```

```bash
# 修改起始点信息
nano /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/localization.yaml
```

yaml 配置和面板参数都以`厘米（cm）`为单位。

```yaml
/**:
  ros__parameters:
    map_pcd: retained.pcd
    initial_pose:
      x_cm: 0.00
      y_cm: 0.00
      z_cm: 0.00
      yaw_deg: 0.00
```
##### *map_pcd 项需要填写对应地图的 pcd 路径

```bash
# 开始定位
bash scripts/mid360_ros.sh localize \
  --config /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/localization.yaml
```

### 6.2 无需指定起始信息

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
cp algorithms/fast_livo2_map_localizer/config/global_localization.yaml \
  /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/global_localization.yaml
```

```bash
# 修改起始点信息
nano /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/global_localization.yaml
```

```bash
# 开始定位
bash scripts/mid360_ros.sh localize \
  --config /mnt/f/Visual_Studying/mid360_data/manual_20261214_a/global_localization.yaml
```
##
