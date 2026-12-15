# 算法目录与命名

## 开发位置

唯一主开发仓库为 `F:\Visual_Studying\2027_Host_Computer`，算法源码放在 `Mid360/algorithms/`。目录整理保留仓库外旧副本和旧工作空间，后续开发不再默认使用它们。

| 原目录 | 当前目录 | ROS 包 |
| --- | --- | --- |
| `fast_lio_comparison` 的基线 | `algorithms/fast_lio` | `fast_lio` |
| `fast_lio_comparison` 的 weighted 模式 | `algorithms/fast_lio_weighted` | `fast_lio_weighted` |
| `fast_livo2_ros2_src` | `algorithms/fast_livo2` | `fast_livo2` |
| 人工地图实验 | `algorithms/fast_livo2_manual_map` | `fast_livo2_manual_map` |
| 人工权重实验 | `algorithms/fast_livo2_manual_weighted` | `fast_livo2_manual_weighted` |
| 独立地图定位 | `algorithms/fast_livo2_map_localizer` | `fast_livo2_map_localizer` |
| `livox_ros_driver2` | `drivers/livox_ros_driver2` | 保留上游包名 |
| `Livox-SDK2` | `third_party/livox_sdk2` | 非 ROS 包 |
| `rpg_vikit_rational_polynomial` | `third_party/rpg_vikit_rational_polynomial` | 保留内部上游包名 |
| `mid360_live` | `integration/mid360_live` | `mid360_live` |

各算法包各自持有完整源码。两个 FAST-LIO 包内的 ikd-Tree、IKFoM 随各自快照维护。驱动、SDK 和 Vikit 共用，不从另一个算法目录引用内部实现。

## 命名约定

- 自有算法使用小写字母、数字和单下划线，目录名、ROS 包名、CMake 项目名和算法选择名一致。
- 扩展命名为 `<基础算法>_<功能>`。不在源码目录名中加入日期、`new`、`final`、`comparison` 或 `src`。
- 当前 `fast_lio` 实际基于 FAST-LIO2 的 ROS 2 移植版，沿用现有包名；确切上游版本记录在 `SOURCES.md`。
- FAST-LIVO2 人工地图和人工权重实验分别维护在独立包中，具体流程见 [人工地图使用说明](MANUAL_MAP.md)。
- 实验结果可采用 `<日期>_<算法名>_<场景>` 命名，保存到源码目录外。bag、地图、日志和构建产物不提交 Git。

## 算法行为

`fast_lio` 保留 MID360 配置、传感器时间处理、固定地图读写等适配，不含静态可信度代码。

`fast_lio_weighted` 默认启用 `static_confidence.enabled`。采集参考时间为 5 秒，体素边长为 0.5 米，出现比例阈值为 0.6，最低帧数为 20。未知区域匹配权重为 0.3，可信邻居越多，权重越接近 1。位移阈值为 0.1 米，旋转阈值为 0.1 弧度。校准无效时回退到权重 1，并在日志中说明。可通过 `static_confidence:=false` 关闭加权以回归检查。

`fast_livo2` 日常入口使用 `config/mid360_recorded.yaml` 的雷达＋IMU 配置。`fast_livo2_manual_map` 负责人工清理地图，`fast_livo2_manual_weighted` 在相同地图能力上增加可选的人工可信区域加权。当前人工实验仅覆盖雷达＋IMU 模式。

`fast_livo2_map_localizer` 是独立的外部 PCD 配准节点，读取普通 `fast_livo2` 的局部里程计和当前帧点云。
它通过初始位姿配置、匹配质量门限和定位状态管理输出地图位姿，校正不反馈给 LIVO2。
启动入口为 `localize --config`，使用方法见[独立地图定位说明](MAP_LOCALIZATION.md)。
它不加入 `live --algorithm` 选择表，也不改变 `both`。

## 启动接口

```bash
bash scripts/mid360_ros.sh run fast_lio
bash scripts/mid360_ros.sh run fast_lio_weighted
bash scripts/mid360_ros.sh run fast_lio_weighted static_confidence:=false
bash scripts/mid360_ros.sh run fast_livo2
bash scripts/mid360_ros.sh run fast_livo2_manual_map
bash scripts/mid360_ros.sh run fast_livo2_manual_weighted
bash scripts/mid360_ros.sh live --algorithm fast_lio_weighted
bash scripts/mid360_ros.sh localize --config /path/to/localization.yaml
```

`run` 启动算法及所需转换节点，数据由独立驱动或 bag 提供。`live` 还负责驱动管理和坐标显示。`both` 保持 FAST-LIO 基线与 FAST-LIVO2 两算法组合。

`live --algorithm fast_livo2` 和 `live --algorithm both` 默认实时建图，会清除传给基线算法的 `LIVO_FIXED_MAP_INPUT`、`LIVO_FIXED_MAP_OUTPUT` 和 `LIVO_OBSERVATIONS_OUTPUT`，避免继承同一终端之前的人工地图实验设置。人工地图及人工权重算法继续兼容这三个环境变量。`run` 和直接 ROS 启动方式仍按环境变量工作。

单独运行 FAST-LIVO2 系列时，可用 `live --fixed-map /path/to/clean.map` 明确加载固定地图。此参数优先于环境变量，并关闭本次运行的地图及观测输出。界面显示实际地图模式和路径，运行目录中的 `run.json` 保存算法命令和生效的地图设置。固定地图模式仍需与建图地图对应的初始位姿。

旧 `fastlio baseline|weighted` 命令保持可用。`live` 接受旧 `lio`、`fastlio`、`livo2` 和 `fastlivo2` 别名。直接 ROS 命令中的旧包名 `fast_livo` 需要改为 `fast_livo2`。

| 实时算法 | 定位话题 |
| --- | --- |
| `fast_lio` | `/mid360_live/fastlio/odom`，保留既有接口 |
| `fast_lio_weighted` | `/mid360_live/fast_lio_weighted/odom` |
| `fast_livo2` | `/mid360_live/fastlivo2/odom`，保留既有接口 |
| `fast_livo2_manual_map` | `/mid360_live/fast_livo2_manual_map/odom` |
| `fast_livo2_manual_weighted` | `/mid360_live/fast_livo2_manual_weighted/odom` |

单独使用 `run` 启动时，FAST-LIO 两个包保持 `/Odometry`，FAST-LIVO2 保持 `/aft_mapped_to_init`。需要并行比较时使用 `live` 的话题隔离，或自行传入 ROS 重映射。

## 添加新版本

从明确的基线复制完整算法源码，保留许可证，更新目录名、`package.xml`、CMake 项目名、生成消息命名空间和所有自身包引用。不要复制 `.git`、构建目录、地图或日志。

在 `scripts/algorithm_catalog.py` 登记算法及配置，在 `build_workspace.sh` 登记源码链接与构建目标，并为 `mid360_ros.sh run` 添加启动入口。保持 `both` 的现有定义。新增包须通过目录唯一性检查、独立构建和同输入回放验证，再更新本文及 `SOURCES.md`。
