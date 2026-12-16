# 源码来源

各项目的源码和已包含的许可证随对应目录保留。这里记录引入时的上游版本。本仓库保留了 MID-360S 配置、静态可信度、传感器时间戳等本地修改。

| 目录 | 来源与基准提交 |
| --- | --- |
| algorithms/fast_lio | https://github.com/Ericsii/FAST_LIO_ROS2 ，2fffc570a25d0df172720bac034fbdb6a13d2162。保留本地适配，移出静态可信度功能。 |
| algorithms/fast_lio_weighted | 同上，由原 fast_lio_comparison 完整拆出，保留本地自动静态可信度算法。 |
| algorithms/fast_lio/include/ikd-Tree 与 algorithms/fast_lio_weighted/include/ikd-Tree | https://github.com/hku-mars/ikd-Tree ，e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4，fast_lio 分支 |
| algorithms/fast_livo2 | https://github.com/U-AMC/FAST-LIVO2-ROS2 ，a09599a288c56b832114d7ad9e898248a4111d9e。该项目基于 HKU MARS Lab 的 FAST-LIVO2。 |
| algorithms/fast_livo2_map_localizer | 本仓库新增的独立 ROS 2 地图定位模块，配准依赖系统 PCL 的 GICP 实现。 |
| drivers/livox_ros_driver2 | https://github.com/Livox-SDK/livox_ros_driver2 ，21445540f0d100dc86a7e6df312dd70bbdb4afdf |
| third_party/livox_sdk2 | https://github.com/Livox-SDK/Livox-SDK2 ，c0796f04c143143899c87a773d9f6b7136453c0b |
| third_party/rpg_vikit_rational_polynomial | https://github.com/U-AMC/rpg_vikit_rational_polynomial ，6f213c7fe6be1aff1fc79c7bd6103e3e9bc4a02d |

ikd-Tree 的上述分支快照没有单独的许可证文件，目录中的原始说明予以保留。Vikit 的上游 README 声明仅供教育和研究使用，使用前请阅读该说明和各项目的许可证。各组件的许可条款各自适用。

Docker 兼容构建为 FAST-LIVO2 系列及 Vikit 增加了可选的通用 x86-64 编译参数。Vikit 的 patch_score.h 中 SSSE3 实现改为依据 __SSSE3__ 宏选择，通用构建使用标量实现。以上补丁及原有许可证随镜像源码保留。
