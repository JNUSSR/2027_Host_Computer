# Note - Mid360

用于在犀牛派上使用 `Mid360` 所需的命令

作者：Leon Yeung（2025级杨逸朗）

最后更新时间：2026.12.24 15:39

##

命令与文件夹 `Mid360` 中所展示的命令类似，不过可以将 `~/2027_Host_Computer/Mid360/scripts/mid360_ros.sh` 替换成 `mid360`。

以下是部分命令的举例：

| 命令 | 作用 |
|---|---|
| `mid360 --help` | 查看帮助 |
| `mid360 driver` | 启动 MID360 雷达驱动 |
| `mid360 live --algorithm fast_lio` | 启动 FAST-LIO 实时定位 |
| `mid360 live --algorithm fast_lio_weighted` | 启动加权 FAST-LIO |
| `mid360 live --algorithm fast_livo2` | 启动 FAST-LIVO2 |
| `mid360 live --algorithm both` | 同时启动 FAST-LIO 和 FAST-LIVO2 |
| `mid360 live --algorithm fast_livo2 --no-driver` | 使用已经启动的驱动或回放数据 |
| `mid360 run fast_lio` | 只启动算法，不启动雷达驱动 |
| `mid360 run fast_livo2` | 只启动 FAST-LIVO2 |
| `mid360 fastlio baseline` | FAST-LIO 基线模式的兼容写法 |
| `mid360 fastlio weighted` | FAST-LIO 加权模式的兼容写法 |
| `mid360 localize --config 配置文件.yaml` | 使用外部 PCD 地图定位 |
| `mid360 record-raw ~/bags/test1` | 录制雷达点云和 IMU |
| `mid360 record-odom ~/bags/odom1` | 录制里程计 |
| `mid360 play ~/bags/test1` | 回放 rosbag |
| `mid360 replay-compare ~/bags/test1` | 暂停后开始回放，方便对比算法 |
| `mid360 info ~/bags/test1` | 查看 rosbag 信息 |
| `mid360 inspect ~/bags/test1` | 检查 rosbag 内容 |
| `mid360 topics` | 查看当前 ROS 话题 |