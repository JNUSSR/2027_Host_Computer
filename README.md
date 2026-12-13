# 2027 上位机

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
- Rhino Pi 与 STM32 的 USB CDC 接线、指令帧和低速测试见 [`RhinoPi/README.md`](RhinoPi/README.md)。
- 第三方源码来源及许可证说明见 [`Mid360/SOURCES.md`](Mid360/SOURCES.md)。
- 三个独立算法包、后续扩展命名及旧命令迁移见 [`Mid360/docs/ALGORITHMS.md`](Mid360/docs/ALGORITHMS.md)。

克隆仓库后，可分别按对应目录的说明安装和运行程序：

```bash
git clone https://github.com/JNUSSR/2027_Host_Computer.git
cd 2027_Host_Computer
```

第三方源码目录保留其上游许可证和说明。使用前请阅读各组件对应的许可条款。
