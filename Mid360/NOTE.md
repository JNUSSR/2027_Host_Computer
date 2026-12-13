
用于记录开发所需的命令。
作者：Leon Yeung（2025级杨逸朗）#纯手写，无 AI
最后更新时间：2026.12.13 23:16

### 启动WSL

```bash
wsl -d Ubuntu
```

假设将本仓库克隆到 F:\Visual_Studying\2027_Host_Computer

### 1.点云和 IMU 录制

```bash
mkdir -p ~/bags
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh record-raw ~/bags/mid360_20261213_a
```

### 2.实时定位

```bash
# 单独运行 FAST-LIO 原版
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh live --algorithm lio

# 单独运行 FAST-LIVO2 雷达＋IMU
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh live --algorithm livo2

# 同时运行两套算法
bash /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/scripts/mid360_ros.sh live --algorithm both
```

### 3.播放旧 bag 并生成点云

```bash
# 终端1 - 启动地图程序
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360

mkdir -p /mnt/f/Visual_Studying/mid360_data/manual_20261213_a

# export命令用于设定当前终端的环境变量
export LIVO_OBSERVATIONS_OUTPUT= \
/mnt/f/Visual_Studying/mid360_data/manual_20261213_a/observations.bin

export LIVO_FIXED_MAP_OUTPUT= \
/mnt/f/Visual_Studying/mid360_data/manual_20261213_a/original.map

bash scripts/mid360_ros.sh run fast_livo2_manual_map
```

```bash
# 终端2 - 播放bag
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360

#旧 bag 的目录
bash scripts/mid360_ros.sh play /home/leonyeung/bags/mid360_20261213_a
```

```bash
# 终端3 - 导出PCD
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360

# source命令用于让脚本设置的环境变量在这个终端里生效
source /opt/ros/humble/setup.bash
source ../.workspaces/mid360/install/setup.bash

ros2 run fast_livo2_manual_map manual_map_tool export \
  /mnt/f/Visual_Studying/mid360_data/manual_20261213_a/observations.bin \
  /mnt/f/Visual_Studying/mid360_data/manual_20261213_a/all.pcd
```

最后，在 [`CloudCompare`](https://www.cloudcompare.org) 中打开：
`F:\Visual_Studying\mid360_data\manual_20261213_a\all.pcd`
