<div align="center">

<h1>暨南大学 SSR 战队 · 2027赛季 Robocon 上位机仓库</h1>

<p>
  <a href="#系统数据流"><img src="https://img.shields.io/badge/Status-Developing-2ea44f?style=flat" alt="Status Developing"></a>
  <a href="https://github.com/JNUSSR"><img src="https://img.shields.io/badge/Team-JNUSSR-e67e22?style=flat" alt="Team JNUSSR"></a>
  <a href="#目录"><img src="https://img.shields.io/badge/Season-2027-8250df?style=flat" alt="Season 2027"></a>
  <a href="Mid360/README.md"><img src="https://img.shields.io/badge/ROS_2-Humble-22314e?style=flat&logo=ros&logoColor=white" alt="ROS 2 Humble"></a>
</p>

<p>
  <a href="Mid360/README.md"><img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?style=flat&logo=ubuntu&logoColor=white" alt="Ubuntu 22.04"></a>
  <a href="Mid360/README.md"><img src="https://img.shields.io/badge/C%2B%2B-00599C?style=flat&logo=cplusplus&logoColor=white" alt="C++"></a>
  <a href="RhinoPi/README.md"><img src="https://img.shields.io/badge/Python-3776AB?style=flat&logo=python&logoColor=white" alt="Python"></a>
  <a href="Mid360/docs/DOCKER.md"><img src="https://img.shields.io/badge/Docker-2496ED?style=flat&logo=docker&logoColor=white" alt="Docker"></a>
</p>

<p>
  <a href="#目录">目录</a> ·
  <a href="#系统数据流">系统数据流</a> ·
  <a href="#使用说明">使用说明</a>
</p>

</div>

本仓库存放 2027 赛季小车的上位机相关代码，主要包括 MID-360 雷达数据采集与定位，以及 Rhino Pi 上运行的底盘控制程序。

## 目录

| 目录 | 内容 |
| --- | --- |
| [`Mid360/`](Mid360/README.md) | Livox MID-360S 驱动、点云和 IMU 录制、FAST-LIO / FAST-LIVO2 定位及实时坐标显示。 |
| [`RhinoPi/`](RhinoPi/README.md) | Rhino Pi 上的 STM32 USB CDC 底盘速度指令发送程序。 |

## 系统数据流

```text
Livox MID-360S
    │ Ethernet / UDP
    ▼
Rhino Pi 或 Ubuntu 上位机
    │ Livox ROS 2 驱动
    ├── 点云与 IMU → ROS 2 bag 录制、离线回放
    └── 点云与 IMU → FAST-LIO / FAST-LIVO2 → 定位坐标

Rhino Pi
    │ USB CDC 虚拟串口
    ▼
STM32 底盘控制器 → 舵轮
```

`Mid360/` 负责雷达数据和定位，`RhinoPi/` 当前提供从命令行发送短时速度指令的程序。定位坐标尚未自动转换为底盘运动指令，二者之间的路径跟踪与坐标通信节点需要后续开发。

## 使用说明

- 雷达环境安装、网络配置、编译、录包、回放和定位步骤见 [`Mid360/README.md`](Mid360/README.md)。
- Docker 镜像下载、首次部署、录包回放及版本更新见 [Docker 使用说明](Mid360/docs/DOCKER.md)。
- Rhino Pi 与 STM32 的 USB CDC 接线、指令帧和低速测试见 [`RhinoPi/README.md`](RhinoPi/README.md)。
- 第三方源码来源及许可证说明见 [`Mid360/SOURCES.md`](Mid360/SOURCES.md)。
- 独立算法包、后续扩展命名及旧命令迁移见 [`Mid360/docs/ALGORITHMS.md`](Mid360/docs/ALGORITHMS.md)。

克隆仓库后，可分别按对应目录的说明安装和运行程序：

```bash
git clone https://github.com/JNUSSR/2027_Host_Computer.git
cd 2027_Host_Computer
```

第三方源码目录保留其上游许可证和说明。使用前请阅读各组件对应的许可条款。
