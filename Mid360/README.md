# MID-360S 点云录制与定位

本项目在 Windows 的 WSL 2 Ubuntu 中采集 Livox MID-360S 的点云和 IMU，支持 ROS 2 bag 录制、数据检查、离线回放，以及五个独立算法包的实时定位。

各项目来源与许可信息见 [SOURCES.md](SOURCES.md)。

上位机整体结构见仓库根目录 [README](../README.md)。Rhino Pi 到 STM32 的 USB CDC 底盘速度测试程序见 [RhinoPi 使用说明](../RhinoPi/README.md)。当前定位坐标尚未自动接入底盘控制闭环。

## 1.目录结构

| 文件或文件夹 | 作用 |
| --- | --- |
| `README.md` | 项目结构、环境配置和操作说明。 |
| `SOURCES.md` | 第三方源码来源、版本和许可证信息。 |
| `.gitignore` | 指定 Git 通常忽略的录制数据、编译产物和缓存等文件。 |
| `scripts/` | 编译、启动、录制、检查和实时显示的脚本。日常操作主要使用这里的 `mid360_ros.sh`。 |
| `config/` | ROS 2 通信配置，`cyclonedds.xml` 用于 Cyclone DDS。 |
| `algorithms/fast_lio/` | FAST-LIO2 ROS 2 移植版的本地基线，保留 MID360 和固定地图适配。 |
| `algorithms/fast_lio_weighted/` | 独立的 FAST-LIO 自动静态可信度加权版本，默认启用加权。 |
| `algorithms/fast_livo2/` | FAST-LIVO2 ROS 2 版本，当前默认使用雷达和 IMU。 |
| `algorithms/fast_livo2_manual_map/` | 独立的 FAST-LIVO2 人工地图实验版本。 |
| `algorithms/fast_livo2_manual_weighted/` | 独立的 FAST-LIVO2 人工地图与可信区域加权实验版本。 |
| `drivers/livox_ros_driver2/` | Livox ROS 2 驱动。 |
| `third_party/livox_sdk2/` | Livox 设备通信 SDK。 |
| `third_party/rpg_vikit_rational_polynomial/` | FAST-LIVO2 使用的 Vikit 依赖库。 |
| `integration/mid360_live/` | 共用的点云转换节点及组合启动文件。 |
| `docs/` | [算法与命名规则](docs/ALGORITHMS.md)以及[迁移验证记录](docs/VALIDATION.md)。 |
| `tests/` | 目录、启动入口和回放回归检查。 |

### 1.1常用脚本

##### 常用脚本在`scripts`文件夹下：

| 脚本 | 作用 |
| --- | --- |
| `scripts/mid360_ros.sh` | 统一入口，提供 `driver`、`record-raw`、`inspect`、`live`、`play` 等命令。 |
| `scripts/record_livox_bag.py` | 录制点云和 IMU，显示接收情况，并在停止时检查写入的消息数量。 |
| `scripts/inspect_livox_bag.py` | 检查 bag 中的点云和 IMU 数据。 |
| `scripts/live_coordinates.py` | 启动选定的算法和所需进程，显示实时 XYZ、距离、方位角、朝向偏航与延迟指标。 |
| `scripts/build_workspace.sh` | 创建工作空间并编译 SDK、驱动和算法。首次配置或需要重新编译时使用。 |
| `scripts/livox_custom_to_mid360_cloud.py` | Python 版本的 Livox 点云格式转换程序。实时定位入口使用 `mid360_live` 中的 C++ 转换节点。 |

例如，`bash scripts/mid360_ros.sh live --algorithm fast_livo2` 会调用实时坐标程序，并启动所需的驱动、点云转换节点和 FAST-LIVO2。

### 1.2算法和配置文件

五个算法的目录名与 ROS 包名一致，各自可以修改、编译和启动。

| 算法选择名 | 配置文件，相对于算法目录 | 用途 |
| --- | --- | --- |
| `fast_lio` | `config/mid360.yaml` | 无静态可信度加权的基线。 |
| `fast_lio_weighted` | `config/mid360.yaml` | 开始得到有效位姿后，采集约 5 秒的静态参考，按体素出现频率设置匹配权重。 |
| `fast_livo2` | `config/mid360_recorded.yaml` | 当前雷达＋IMU 配置，保留视觉模块供后续开发。 |
| `fast_livo2_manual_map` | `config/mid360_recorded.yaml` | 人工清理固定地图实验。 |
| `fast_livo2_manual_weighted` | `config/mid360_recorded.yaml` | 人工清理固定地图及可选可信区域加权实验。 |

weighted 的方法与限制见[定位对比说明](algorithms/fast_lio_weighted/README_定位对比.md)。FAST-LIVO2 的人工清理固定地图及可选人工权重实验分别位于独立目录，见[人工地图使用说明](docs/MANUAL_MAP.md)。

驱动网络示例位于 `drivers/livox_ros_driver2/config/MID360s_config.json`。历史往返闭合误差不能代表全程绝对定位误差，当前文档不承诺毫米级定位精度。

### 1.3数据和编译产物的位置

主开发目录为 `F:\Visual_Studying\2027_Host_Computer\Mid360`。默认编译工作空间是仓库内的 `.workspaces/mid360`，该目录不进入 Git。下文示例将新录制的 bag 保存在 `F:\Visual_Studying\bags`，已有 Ubuntu `~/bags` 可继续使用。实时日志和延迟记录位于 Ubuntu 的 `~/.ros/log/`。

如有需要，请自行更改配置地址。

## 2.数据流

雷达通过网线连接电脑，Livox 驱动接收雷达数据并发布 ROS 2 话题。`/livox/lidar` 包含点云，`/livox/imu` 包含 IMU 数据。这两路数据可以录制成 bag，也可以送入定位算法。已有 bag 可以回放，让多种算法使用同一份输入数据。

```text
MID-360S
    │
    ▼
Livox SDK 和 ROS 2 驱动
    │
    ├── 点云 /livox/lidar ──┐
    └── IMU  /livox/imu   ──┤
                            ├── 录制成 bag，供检查和离线回放
                            │
                            ├── FAST-LIO ──────────────────┐
                            │                              ├── 实时显示 XYZ 坐标
                            └── 点云格式转换 → FAST-LIVO2 ──┘
```

FAST-LIVO2 也接收 `/livox/imu`。实时坐标以各算法的首帧位置为原点，单位为厘米。

## 3.环境与编译

以下操作在 Ubuntu 22.04、ROS 2 Humble 中执行。先安装 ROS 2 Humble，并确认 `/opt/ros/humble/setup.bash` 存在。项目使用 Cyclone DDS。安装依赖后下载源码并编译。

```bash
sudo apt update
sudo apt install -y git cmake build-essential python3-colcon-common-extensions \
  libapr1-dev libeigen3-dev libopencv-dev libfmt-dev libboost-all-dev libpcl-dev \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-cv-bridge \
  ros-humble-image-transport ros-humble-sophus ros-humble-cmake-modules \
  ros-humble-rmw-cyclonedds-cpp ros-humble-rosbag2
git clone https://github.com/JNUSSR/2027_Host_Computer.git /mnt/f/Visual_Studying/2027_Host_Computer
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/build_workspace.sh
```

默认工作空间为 `/mnt/f/Visual_Studying/2027_Host_Computer/.workspaces/mid360`。已有仓库可跳过 `git clone`。构建脚本会检查源码链接，启动脚本会显示并检查实际使用的包路径。旧的 `/mnt/f/Visual_Studying/mid360_ws` 保留原状，不再默认使用。

需要指定其他路径时，在构建和运行的每个终端设置同一个变量，例如 `export MID360_WORKSPACE=~/my_mid360_ws`。减少并发可使用 `MID360_BUILD_JOBS=1 bash scripts/build_workspace.sh`。更改算法源码后重新执行构建脚本。

已有分开的工作空间也可使用 `MID360_LIVOX_WS`、`MID360_LIVO_WS` 和 `MID360_SDK_PREFIX` 指定路径。脚本默认 ROS 路径可用 `MID360_ROS_SETUP` 修改。工作空间必须包含与此仓库源码兼容的驱动、算法及转换节点。

## 4.雷达网络

雷达通过有线网口发送数据，可以使用 USB 转以太网适配器连接电脑。按设备实际配置设置电脑网卡与雷达 IP，并确保 WSL 能访问该网卡。这里的默认配置只是本次设备的例子。

- 电脑网卡 `192.168.1.50`，子网掩码 `255.255.255.0`。
- 雷达 `192.168.1.191`。
- 主机 UDP 端口 `56000、56101、56201、56301、56401、56501`。

Windows 和 WSL 需要允许相应网络流量。采用 WSL 镜像网络时，可在 Windows 用户目录的 `.wslconfig` 启用 `networkingMode=mirrored`，执行 `wsl --shutdown` 后重新打开 Ubuntu。防火墙应允许上述 UDP 端口以及实际雷达 IP。运行前使用 `ip -4 addr` 检查 Ubuntu 可见的网卡地址。关闭 LivoxViewer2 后启动驱动，避免同时争用设备或端口。

默认网络配置在 `drivers/livox_ros_driver2/config/MID360s_config.json`。更换设备时，复制该文件并按实际情况修改 `host_ip` 和 `lidar_configs` 中的 `ip`，在启动驱动或实时程序的终端设置以下变量。无需修改仓库中的示例配置。

```bash
cp /mnt/f/Visual_Studying/2027_Host_Computer/Mid360/drivers/livox_ros_driver2/config/MID360s_config.json ~/mid360_network.json
nano ~/mid360_network.json
export MID360_LIDAR_CONFIG=~/mid360_network.json
```

## 5.录制和检查

每次打开 Ubuntu 后先进入仓库。以下各命令分别在独立终端执行。

终端 1 启动驱动，保持运行。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh driver
```

终端 2 查看数据话题。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh topics
```

确认出现 `/livox/lidar` 和 `/livox/imu` 后录制，路径每次使用新名称。开始移动前保持雷达静止，并确认终端显示点云和 IMU 持续增加。按 Ctrl+C 停止，等待保存结果。

```bash
mkdir -p /mnt/f/Visual_Studying/bags
bash scripts/mid360_ros.sh record-raw /mnt/f/Visual_Studying/bags/mid360_001
```

录制器每秒显示两路数据数量和接收频率，连续 5 秒收不到数据时会警告。停止后会检查实际写入的消息数量，任一路为零会报告失败。已有目录不会被覆盖，请更换名称。

```bash
bash scripts/mid360_ros.sh info /mnt/f/Visual_Studying/bags/mid360_001
bash scripts/mid360_ros.sh inspect /mnt/f/Visual_Studying/bags/mid360_001
```

`info` 显示 bag 总时长及话题数量，`inspect` 检查前几帧点云及 IMU。若没有数据，检查供电、USB 网卡、网卡地址、WSL 网络、防火墙和驱动日志。

## 6.实时坐标

启动后保持雷达静止，等待点云、IMU 和所选算法开始更新。程序通常会自动启动驱动，结束时按 Ctrl+C。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh live --algorithm fast_lio
bash scripts/mid360_ros.sh live --algorithm fast_lio_weighted
bash scripts/mid360_ros.sh live --algorithm fast_livo2
bash scripts/mid360_ros.sh live --algorithm fast_livo2_manual_map
bash scripts/mid360_ros.sh live --algorithm fast_livo2_manual_weighted
bash scripts/mid360_ros.sh live --algorithm both
```

前五条命令分别运行各自的算法包，`both` 表示 FAST-LIO 基线与 FAST-LIVO2 的组合。旧的 `lio`、`fastlio`、`livo2`、`fastlivo2` 选择名仍可使用。

普通 `live --algorithm livo2` 会忽略终端遗留的地图输入和输出环境变量。固定地图定位可使用 `live --algorithm fast_livo2_manual_map --fixed-map /path/to/clean.map`，回放时再加 `--no-driver`。界面显示地图模式和文件路径，日志目录中的 `run.json` 保存实际启动设置。人工实验算法仍兼容原有地图环境变量，`run` 和直接 ROS 启动方式保持原有行为。

固定地图模式需要使用地图对应的初始位姿。实时界面将各算法的首帧位置显示为零点，显示 X、Y、Z，单位为厘米，这与固定地图内部使用的地图坐标有所区别。FAST-LIO weighted 开始时需静止约 5 秒，并确认日志出现 `Static reference ready`。单独运行某个算法有助于减少计算负载。

界面同时显示以下距离和角度，所有实时算法及 `both` 模式均适用。

| 显示项 | 计算与含义 |
| --- | --- |
| `水平距离` | `sqrt(X² + Y²)`，当前位置到原点在 XY 平面的距离，单位 cm。 |
| `距原点(3D)` | `sqrt(X² + Y² + Z²)`，当前位置到原点的三维直线距离，单位 cm。 |
| `方位角` | `atan2(Y, X)` 换算为角度，表示原点指向当前位置的方向。以算法坐标系的 +X 为 0°，从 +X 朝 +Y 转动为正。 |
| `朝向偏航` | 从定位消息的姿态四元数计算雷达自身 X 轴在 XY 平面的朝向，再减去该算法首个有效姿态的偏航角。原地转动雷达也会改变此值。 |

例如 XYZ 为 `(300, 400, 120) cm` 时，水平距离为 `500.00 cm`，距原点为 `514.20 cm`，方位角为 `+53.13°`。两种角度范围均为 `[-180°, 180°)`，从 +Z 方向朝 XY 平面看，正方向为逆时针。它们采用算法的局部坐标系，不表示地理上的北向。水平距离为零时方位角显示 `--`，接近原点时方位角可能随定位噪声波动。尚无有效姿态或雷达 X 轴垂直于 XY 平面时，朝向偏航显示 `--`。朝向计算使用归一化的姿态四元数，无效姿态不影响有效 XYZ 和距离的显示。

每套算法分别记录自己的位置原点和朝向零点，重新启动实时程序会重新置零。距离表示当前与原点的直线间隔，不累计行走路程。以上显示功能直接使用 Python 脚本，更新代码后重新运行原来的 `live` 命令即可，无需重新编译算法。

“最近更新”是程序收到最新定位消息的时间间隔。FAST-LIVO2 的“数据延迟”是最新 IMU 传感器时间戳减去定位结果对应的传感器时间戳，反映处理滞后。延迟达到 1 秒时会提示数据积压。它依赖两种消息使用可比较的传感器时间戳。运行日志和逐秒 `latency.csv` 保存在 `~/.ros/log/mid360_live_日期_时间_进程号/`。

较长时间运行时 FAST-LIVO2 曾出现数据积压，具体原因仍待进一步排查。坐标仍持续更新不代表它一定对应当前时刻。

## 用同一份 bag 离线回放

关闭实时驱动和 LivoxViewer2。在终端 1 启动算法，`--no-driver` 使用回放数据。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh live --algorithm both --no-driver
```

在终端 2 回放数据。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh play /mnt/f/Visual_Studying/bags/mid360_001
```

回放结束后，在终端 1 按 Ctrl+C。重新启动并选择其他算法可重复使用同一份输入。也可以使用 `replay-compare` 代替 `play`，播放器会先暂停，按空格开始。开始时静止几秒，给算法完成初始化。

只启动算法节点时使用 `run`，驱动或 bag 播放器单独启动。FAST-LIVO2 的 `run` 会同时启动所需的点云转换节点。

```bash
# 终端 1
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh run fast_lio_weighted

# 终端 2
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh replay-compare /mnt/f/Visual_Studying/bags/mid360_001
```

如需保存单独启动的 FAST-LIO 输出，在回放前另开一个终端，运行 `bash scripts/mid360_ros.sh record-odom /mnt/f/Visual_Studying/bags/odom_weighted_001`。换用 `run fast_lio` 并为输出指定新名称，即可比较。旧命令 `fastlio baseline` 和 `fastlio weighted` 分别转到这两个包。实时坐标入口使用独立命名空间，话题映射见[算法说明](docs/ALGORITHMS.md)。

直接使用 ROS 命令时，FAST-LIVO2 包名已从 `fast_livo` 改为 `fast_livo2`，例如 `ros2 run fast_livo2 fastlivo_mapping`。该命令需要外部提供配置、输入和点云转换，日常使用优先采用统一入口。

## 7.开发验证

```bash
source /opt/ros/humble/setup.bash
source ../.workspaces/mid360/install/setup.bash
python3 -m unittest discover -s tests -p 'test_*.py' -v
cd ../.workspaces/mid360
colcon test --packages-select fast_lio_weighted
colcon test-result --verbose
```

命名约定和后续版本添加步骤见 [ALGORITHMS.md](docs/ALGORITHMS.md)。本次编译、单元测试和同输入回放结果见 [VALIDATION.md](docs/VALIDATION.md)。
