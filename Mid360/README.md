# MID-360S 点云录制与定位

作者：Leon Yeung（2025级杨逸朗）

最后更新时间：2026.12.16 20:56

本项目在 Windows 的 WSL 2 Ubuntu 中采集 Livox MID-360S 的点云和 IMU，支持 ROS 2 bag 录制、数据检查、离线回放，以及五个独立算法包的实时定位。

各项目来源与许可信息见 [SOURCES.md](SOURCES.md)。

Docker 镜像、首次部署、录包回放与版本更新见 [Docker 使用说明](docs/DOCKER.md)，首版结果见 [Docker 验证记录](docs/DOCKER_VALIDATION.md)。

上位机整体结构见仓库根目录 [README](../README.md)。Rhino Pi 到 STM32 的 USB CDC 底盘速度测试程序见 [RhinoPi 使用说明](../RhinoPi/README.md)。

Windows 原生桌面入口见 [MID360 桌面定位工作台](desktop_app/README.md)，支持任务选择、厘米制配置、二维地图、bag 播放控制和原始数据录制。命令行入口继续可用。桌面版本的软件验收范围见[桌面验证记录](desktop_app/VALIDATION.md)。

## 1.目录结构

本项目根目录为 `2027_Host_Computer/Mid360`。以下先说明根目录下的一级内容，算法包和脚本的具体用法见后续小节。

| 文件或文件夹 | 作用 |
| --- | --- |
| `algorithms/` | 各个定位算法及其独立实验版本。 |
| `config/` | ROS 2 通信配置，例如 Cyclone DDS 配置。 |
| `docs/` | 算法说明、地图定位说明和验证记录。 |
| `desktop_app/` | Windows PySide6 桌面程序、WSL 控制服务、打包入口及测试。 |
| `drivers/` | Livox ROS 2 驱动源码。 |
| `integration/` | 共用组件及组合启动入口。 |
| `scripts/` | 编译、启动、录制、检查和实时显示脚本。 |
| `tests/` | 布局、启动入口和回放等回归检查。 |
| `third_party/` | 项目依赖的第三方源码，例如 Livox SDK。 |
| `.gitignore` | 指定 Git 忽略的录制数据、编译产物和缓存等文件。 |
| `NOTE.md` | 项目开发备忘。 |
| `README.md` | 本项目的目录、环境配置和操作说明。 |
| `SOURCES.md` | 第三方源码的来源、版本和许可证信息。 |

### 1.1定位算法

定位算法源码集中在 [`algorithms/`](./algorithms/)，每个目录都是独立维护的 ROS 2 包。五个算法可通过 `live --algorithm` 选择；`fast_livo2_map_localizer` 是配合 FAST-LIVO2 使用的外部地图定位节点，通过 `localize` 单独启动。

| 算法目录 | 定位方式与用途 |
| --- | --- |
| `algorithms/fast_lio/` | 原版 FAST-LIO2 雷达惯性里程计基线 |
| `algorithms/fast_lio_weighted/` | FAST-LIO2 雷达惯性里程计，在基线基础上增加静态可信度加权。 |
| `algorithms/fast_livo2/` | 原版 FAST-LIVO2 雷达惯性里程计，当前使用 MID-360 点云和 IMU。 |
| `algorithms/fast_livo2_manual_map/` | FAST-LIVO2 人工地图实验版本，用于加载或构建人工清理的固定地图。 |
| `algorithms/fast_livo2_manual_weighted/` | FAST-LIVO2 人工地图实验版本，并支持人工可信区域加权。 |
| `algorithms/fast_livo2_map_localizer/` | 外部 PCD 地图定位节点，将 FAST-LIVO2 的局部里程计和当前点云配准到已有地图。 |

原版 FAST-LIO 和 FAST-LIVO2 系列用于在线里程计；人工地图版本用于固定地图实验。外部地图定位节点支持手动近似初值和 PCL 自动启动搜索，配准结果不反馈到 FAST-LIVO2 的滤波器。各版本的算法选择名、默认配置和启动方式见[算法与命名规则](docs/ALGORITHMS.md)及后续小节。

独立地图定位的 YAML 位置与距离参数使用 cm，名称以 `_cm` 结尾。坐标显示和新 CSV 日志保留两位小数。PCD 与 ROS 位姿消息继续使用米，完整单位约定见[独立地图定位说明](docs/MAP_LOCALIZATION.md)。

### 1.2常用脚本

脚本集中在 `scripts/`。日常操作优先使用统一入口 `mid360_ros.sh`，它会加载 ROS 2 环境和工作空间，再调用驱动、录制、检查、定位或回放程序。

| 脚本 | 作用 |
| --- | --- |
| `scripts/mid360_ros.sh` | 统一命令入口。支持驱动、算法启动、实时定位、地图定位、bag 录制与回放、数据检查和话题查看。 |
| `scripts/build_workspace.sh` | 创建并编译默认工作空间中的 SDK、驱动、算法和共用组件。首次配置或源码更新后运行。 |
| `scripts/live_coordinates.py` | 由 `live` 调用，启动所选算法及所需进程，并显示实时坐标和状态。 |
| `scripts/localize.py` | 由 `localize` 调用，启动 FAST-LIVO2 与独立 PCD 地图定位节点。 |
| `scripts/record_livox_bag.py` | 由 `record-raw` 调用，录制点云和 IMU，并在停止时检查写入数量。 |
| `scripts/inspect_livox_bag.py` | 由 `inspect` 调用，检查 bag 中的点云和 IMU 数据。 |
| `scripts/livox_custom_to_mid360_cloud.py` | Livox 点云格式转换的 Python 实现；实时定位使用 `mid360_live` 中的 C++ 转换节点。 |

常用命令示例：

```bash
# 编译工作空间
bash scripts/build_workspace.sh

# 启动驱动并查看话题
bash scripts/mid360_ros.sh driver
bash scripts/mid360_ros.sh topics

# 录制点云和 IMU，并检查录制结果
bash scripts/mid360_ros.sh record-raw /mnt/f/Visual_Studying/mid360_data/bags/mid360_001
bash scripts/mid360_ros.sh info /mnt/f/Visual_Studying/mid360_data/bags/mid360_001
bash scripts/mid360_ros.sh inspect /mnt/f/Visual_Studying/mid360_data/bags/mid360_001

# 运行实时算法，或启动独立地图定位
bash scripts/mid360_ros.sh live --algorithm fast_livo2
bash scripts/mid360_ros.sh localize --config /path/to/localization.yaml

# 回放已有数据
bash scripts/mid360_ros.sh play /mnt/f/Visual_Studying/mid360_data/bags/mid360_001
```

`live` 会启动所选算法及所需进程，默认也会管理驱动；回放时使用 `--no-driver`。`replay-compare` 可从暂停状态开始回放，便于对照算法输出。完整参数以 `bash scripts/mid360_ros.sh` 显示的用法为准。

### 1.3数据和编译产物的位置

源码、编译文件和实验数据分开放置。源码由 Git 管理，编译产物和运行数据不应提交到仓库。Windows 路径在 WSL Ubuntu 中通过 `/mnt/f/` 访问。

| 内容 | 默认或建议位置 | 说明 |
| --- | --- | --- |
| 项目源码 | Windows：`F:\Visual_Studying\2027_Host_Computer\Mid360`；WSL：`/mnt/f/Visual_Studying/2027_Host_Computer/Mid360` | 主开发目录，脚本和相对路径均以此为基准。 |
| 编译工作空间 | Windows：`F:\Visual_Studying\2027_Host_Computer\.workspaces\mid360`；WSL：`/mnt/f/Visual_Studying/2027_Host_Computer/.workspaces/mid360` | 默认包含 `build/`、`install/`、`log/` 和 SDK 依赖。由构建脚本生成，不提交 Git。 |
| bag 录制 | 建议放在 `F:\Visual_Studying\mid360_data\bags` | `record-raw`、`play`、`info` 和 `inspect` 使用命令参数指定 bag 路径。已有 bag 也可继续放在 Ubuntu 的 `~/bags`。 |
| 地图实验数据 | 建议每次实验单独放在 `F:\Visual_Studying\mid360_data\<实验名>` | 保存建图观测、地图和配置，便于把同一实验的输入、输出及参数放在一起。 |
| 实时运行日志 | Ubuntu：`~/.ros/log/mid360_live_*` | `live` 每次运行建立独立目录，包含各进程日志、`run.json`，以及 FAST-LIVO2 的 `latency.csv`。 |
| 地图定位日志 | 默认 Ubuntu：`~/.ros/log/mid360_localize_*` | `localize` 每次运行建立独立目录，保存实际配置、运行信息、轨迹、匹配与状态记录。可用 `--log-root` 指定根目录。 |
| 算法包输出 | `algorithms/<算法包>/Log/`、`algorithms/<算法包>/PCD/` | 部分算法会在源码包目录下写日志或点云。构建和运行可能自动创建这些目录，它们不进入 Git。 |

推荐的仓库外数据组织方式如下。目录名可按日期和场景自行命名，bag 与对应的地图实验通过文件夹名称关联。

```text
F:\Visual_Studying\mid360_data\
├── bags\
│   └── mid360_20261214_a\          # 点云和 IMU 的 ROS 2 bag
├── manual_20261214_a\              # 与该次录制关联的地图实验
│   ├── observations.bin             # FAST-LIVO2 记录的建图观测
│   ├── original.map                 # 算法生成的原始地图
│   ├── all.pcd                      # 导出的完整点云
│   ├── retained.pcd                 # 人工清理后的点云地图
│   ├── trusted.pcd                  # 可选的可信区域点云
│   ├── clean.map                    # 根据保留点重建的固定地图
│   └── localization.yaml            # 可选的 PCD 地图定位配置
└── localization_runs\               # 可选的地图定位日志归档目录
```

录制时将完整输出路径传给入口命令，回放和检查时使用同一个路径：

```bash
mkdir -p /mnt/f/Visual_Studying/mid360_data/bags
bash scripts/mid360_ros.sh record-raw \
  /mnt/f/Visual_Studying/mid360_data/bags/mid360_20261214_a
bash scripts/mid360_ros.sh play \
  /mnt/f/Visual_Studying/mid360_data/bags/mid360_20261214_a
```

FAST-LIVO2 人工地图流程通过环境变量指定观测和地图文件，例如 `LIVO_OBSERVATIONS_OUTPUT`、`LIVO_FIXED_MAP_OUTPUT` 和 `LIVO_FIXED_MAP_INPUT`。独立 PCD 地图定位则在配置文件中指定 `map_pcd`，日志根目录可通过 `localize --log-root` 调整。完整步骤见[人工地图使用说明](docs/MANUAL_MAP.md)和[独立地图定位说明](docs/MAP_LOCALIZATION.md)。

默认工作空间可通过 `MID360_WORKSPACE` 更改。构建与运行的路径设置见第 3 节。bag、地图和日志的保存位置由相应命令参数或输出配置决定。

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
  ros-humble-image-transport ros-humble-sophus ros-humble-eigen3-cmake-module \
  ros-humble-rmw-cyclonedds-cpp ros-humble-rosbag2 ros-humble-diagnostic-msgs python3-yaml
git clone https://github.com/JNUSSR/2027_Host_Computer.git /mnt/f/Visual_Studying/2027_Host_Computer
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/build_workspace.sh
```

默认工作空间为 `/mnt/f/Visual_Studying/2027_Host_Computer/.workspaces/mid360`。已有仓库可跳过 `git clone`。构建脚本会检查源码链接，启动脚本会显示并检查实际使用的包路径。旧的 `/mnt/f/Visual_Studying/mid360_ws` 保留原状，不再默认使用。

需要指定其他路径时，在构建和运行的每个终端设置同一个变量，例如 `export MID360_WORKSPACE=~/my_mid360_ws`。减少并发可使用 `MID360_BUILD_JOBS=1 bash scripts/build_workspace.sh`。更改算法源码后重新执行构建脚本。

### 工作空间变量

默认采用一个工作空间。未设置下表变量时，执行 `build_workspace.sh` 会将驱动、所有算法和共用组件编译到 `.workspaces/mid360`，运行入口也从这里加载已编译的包。

| 变量 | 构建与运行中的作用 |
| --- | --- |
| `MID360_WORKSPACE` | 指定统一构建工作空间，默认是 `2027_Host_Computer/.workspaces/mid360`。构建脚本在其 `src/` 下链接源码，并在其中编译整套包。运行时也用它作为工作空间默认值，独立地图定位包 `fast_livo2_map_localizer` 从这里查找。 |
| `MID360_LIVOX_WS` | 指定运行时加载驱动、FAST-LIO 两个算法包及 `mid360_live` 共用组件的工作空间，默认等于 `MID360_WORKSPACE`。 |
| `MID360_LIVO_WS` | 指定运行时加载 FAST-LIVO2 三个算法包的工作空间，默认等于 `MID360_WORKSPACE`。 |
| `MID360_SDK_PREFIX` | 指定 SDK 安装目录。构建时默认安装到 `$MID360_WORKSPACE/deps/sdk`，运行时默认从 `$MID360_LIVOX_WS/deps/sdk` 加载共享库。显式设置此变量后，两处都使用指定目录。 |
| `MID360_ROS_SETUP` | 指定 ROS 环境脚本，默认是 `/opt/ros/humble/setup.bash`。 |

`MID360_LIVOX_WS` 和 `MID360_LIVO_WS` 用于兼容已有的分离工作空间。构建脚本始终在 `MID360_WORKSPACE` 中编译整套包，设置这两个变量不会让它自动分别构建其他工作空间。若已有分离部署，需事先完成相应包的编译，运行入口会加载对应的 `install/setup.bash` 并检查包的实际安装位置。

日常开发使用默认统一工作空间即可。只想改变统一工作空间位置时，设置 `MID360_WORKSPACE`，并确认终端没有遗留的分离工作空间或 SDK 路径覆盖。采用分离部署时，还需核对 SDK 的实际安装位置，必要时在构建和运行终端显式设置同一个 `MID360_SDK_PREFIX`。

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
mkdir -p /mnt/f/Visual_Studying/mid360_data/bags
bash scripts/mid360_ros.sh record-raw /mnt/f/Visual_Studying/mid360_data/bags/mid360_001
```

录制器每秒显示两路数据数量和接收频率，连续 5 秒收不到数据时会警告。停止后会检查实际写入的消息数量，任一路为零会报告失败。已有目录不会被覆盖，请更换名称。

```bash
bash scripts/mid360_ros.sh info /mnt/f/Visual_Studying/mid360_data/bags/mid360_001
bash scripts/mid360_ros.sh inspect /mnt/f/Visual_Studying/mid360_data/bags/mid360_001
```

`info` 显示 bag 总时长及话题数量，`inspect` 检查前几帧点云及 IMU。若没有数据，检查供电、USB 网卡、网卡地址、WSL 网络、防火墙和驱动日志。

## 6.实时坐标

`live` 会启动实时坐标面板、所选算法及所需的点云转换节点；如果没有检测到现有驱动话题发布者，也会启动雷达驱动。启动后先保持雷达静止，等待点云、IMU 和定位结果稳定更新，再开始移动。按 Ctrl+C 结束。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh live --algorithm fast_lio
bash scripts/mid360_ros.sh live --algorithm fast_lio_weighted
bash scripts/mid360_ros.sh live --algorithm fast_livo2
bash scripts/mid360_ros.sh live --algorithm fast_livo2_manual_map
bash scripts/mid360_ros.sh live --algorithm fast_livo2_manual_weighted
bash scripts/mid360_ros.sh live --algorithm both
```

前五条命令分别运行对应算法，`both` 同时运行 FAST-LIO 基线与 FAST-LIVO2。回放已有 bag 时添加 `--no-driver`，并在另一终端启动 bag 播放器。

单独运行 FAST-LIVO2 系列时，可用 `--fixed-map` 加载人工地图包生成的 `.map` 文件。面板会显示当前为“实时建图”或“固定地图定位”，并在固定地图模式下显示地图路径；实际启动设置保存在运行日志的 `run.json`。此模式下仍要求算法从与地图相符的初始位置和朝向开始。面板中的 XYZ 仍以本次运行的首帧为原点，与固定地图内部的地图坐标不同。普通 `fast_livo2` 实时建图会清除当前终端遗留的人工地图输入、输出环境变量。人工地图实验算法仍可使用这些变量。独立 PCD 地图定位使用 `localize` 命令，不属于这里的 `live` 面板流程。

### 面板显示

面板先显示点云和 IMU 输入状态，再分别显示每个算法的状态和坐标。输入状态以近期收到的消息计算频率；超过约 1 秒未收到数据时会显示“等待数据 / 数据中断”。

| 面板字段 | 含义 |
| --- | --- |
| 点云输入、IMU 输入 | 各输入近期接收频率。没有数据或中断时会显示等待或中断状态。 |
| 算法状态 | 正常更新时显示定位消息接收频率及“最近更新”时间；等待首帧、定位中断、坐标无效或坐标系变化时显示相应提示。中断时仍会显示上次坐标，并标明经过时间。 |
| 地图模式、地图文件 | FAST-LIVO2 系列显示“实时建图”或“固定地图定位”；使用固定地图时同时显示地图路径。 |
| 数据延迟 | FAST-LIVO2 系列显示最新 IMU 时间戳与定位结果时间戳的差值。达到 1 秒会提示数据积压；缺少可比较时间戳或 IMU 输入已中断时显示等待状态，明显的负时间差会提示检查雷达时间。 |
| `X`、`Y`、`Z` | 各算法相对自身首帧定位的位置，单位为厘米，坐标轴沿用该算法初始化时的方向。 |
| `水平距离`、`距原点(3D)` | 分别为 `sqrt(X² + Y²)` 和 `sqrt(X² + Y² + Z²)`，表示当前位置到首帧原点的水平距离和三维直线距离，单位为厘米。 |
| `方位角` | `atan2(Y, X)`，表示从首帧原点指向当前位置的方向。 |
| `朝向偏航` | 雷达自身 X 轴在水平面上的朝向，相对首个有效姿态的变化量；原地转动也会改变此值。 |

方位角和朝向偏航均以 +X 为 0°、朝 +Y 为正，范围为 `[-180°, 180°)`。方位角在水平距离为零时显示 `--`；朝向无有效姿态，或雷达 X 轴无法投影到水平面时也显示 `--`。这些角度属于算法局部坐标系，不表示地理北向。每个算法分别以自己的首帧位置和首个有效姿态为零点，重新启动面板会重新置零。距离是当前位置到原点的直线距离，不是累计行走路程。

若所选算法包含 `fast_lio_weighted`，面板会提示首次出现“更新中”后继续静止至少 5 秒，让静态参考采集完成，再开始移动。其他算法在看到“更新中”后即可移动。等待输入时，面板提示检查雷达供电、192 网段网卡并关闭 LivoxViewer2。需要降低计算负载时，可单独运行一种算法。

FAST-LIVO2 系列的数据延迟依赖 IMU 与定位消息使用可比较的传感器时间戳。它是处理滞后的观测指标，不能单独说明定位是否准确。面板日志按秒记录在 Ubuntu 的 `~/.ros/log/mid360_live_日期_时间_进程号/latency.csv`，包含 IMU 与定位时间戳、数据延迟和定位消息接收间隔。完整运行日志目录在程序退出时打印。

### 用同一份 bag 离线回放

关闭实时驱动和 LivoxViewer2。在终端 1 启动算法，`--no-driver` 使用回放数据。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh live --algorithm both --no-driver
```

在终端 2 回放数据。

```bash
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh play /mnt/f/Visual_Studying/mid360_data/bags/mid360_001
```

回放结束后，在终端 1 按 Ctrl+C。重新启动并选择其他算法可重复使用同一份输入。也可以使用 `replay-compare` 代替 `play`，播放器会先暂停，按空格开始。开始时静止几秒，给算法完成初始化。

只启动算法节点时使用 `run`，驱动或 bag 播放器单独启动。FAST-LIVO2 的 `run` 会同时启动所需的点云转换节点。

```bash
# 终端 1
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh run fast_lio_weighted

# 终端 2
cd /mnt/f/Visual_Studying/2027_Host_Computer/Mid360
bash scripts/mid360_ros.sh replay-compare /mnt/f/Visual_Studying/mid360_data/bags/mid360_001
```

如需保存单独启动的 FAST-LIO 输出，在回放前另开一个终端，运行 `bash scripts/mid360_ros.sh record-odom /mnt/f/Visual_Studying/mid360_data/bags/odom_weighted_001`。换用 `run fast_lio` 并为输出指定新名称，即可比较。旧命令 `fastlio baseline` 和 `fastlio weighted` 分别转到这两个包。实时坐标入口使用独立命名空间，话题映射见[算法说明](docs/ALGORITHMS.md)。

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

命名约定和后续版本添加步骤见 [ALGORITHMS.md](docs/ALGORITHMS.md)。

[2026 年 12 月 13 日目录迁移验证历史记录](docs/VALIDATION.md)保存了当时的编译、单元测试和同输入回放结果。验证范围为当时的目录迁移及相关包，未覆盖后来新增的全部功能，也未验证实机长时间运行。当前版本的验证结果需以当前源码重新测试为准。
