# Mid360 Docker 使用说明

当前部署版本为 `ghcr.io/jnussr/mid360:0.1.0-preview.2`，平台为 `linux/amd64`。镜像包含 ROS 2 Humble、Livox SDK、ROS 2 驱动、五个定位算法、外部地图定位节点及现有命令行脚本。

本版同步 PCL 全局地图定位、厘米单位配置和 FAST-LIVO2 运行优化。Windows Qt 桌面程序及其 WSL 控制服务继续按 [桌面使用说明](../desktop_app/README.md)单独运行，当前 Docker 镜像提供 ROS 算法和命令行入口。

首版镜像保留为 Private，供获授权的队友使用。源码和部署文件在 [2027_Host_Computer](https://github.com/JNUSSR/2027_Host_Computer)，镜像在 [团队 Packages](https://github.com/orgs/JNUSSR/packages)。实际程序在使用者自己的电脑或车载上位机上运行。

下载者需要对 `mid360` 包具有 Read 或更高权限。当前已启用 Inherit access from source repository，按关联仓库的权限管理。2026 年 12 月 16 日检查时，API 可见的 30 位 JNUSSR 组织成员均为该仓库的协作者，具有读取权限。以后新增成员时仍需确认仓库或包权限，组织成员身份本身不能保证有下载权限。

首版已通过镜像自检、35 项现有测试、五种算法的本机录包回放及实时面板回放检查，具体环境和验证范围见 [Docker 验证记录](DOCKER_VALIDATION.md)。

## 1. 首次准备

以下命令在 Ubuntu 或其他 Linux 的 Bash 终端执行。Windows 使用 Docker Desktop 时，先启动 Docker Desktop，并启用当前 WSL Ubuntu 的集成。使用 `docker version` 确认 Client 和 Server 都可连接，使用 `docker compose version` 确认 Compose 可用。

首次下载私有镜像前，用自己的 GitHub 用户名登录。密码提示处输入带 `read:packages` 权限的 Personal access token (classic)，无需提供写入权限。若组织使用 SSO，还需为令牌授权该组织。令牌不要写进源码、`.env` 或分享给其他队友。

```bash
docker login ghcr.io -u <自己的GitHub用户名>
```

登录成功后执行以下命令。后续更新通常可以复用 Docker 保存的登录信息。

```bash
git clone https://github.com/JNUSSR/2027_Host_Computer.git
cd 2027_Host_Computer/Mid360
mkdir -p data/bags data/maps data/logs
cp drivers/livox_ros_driver2/config/MID360s_config.json config/lidar.json
cp .env.example .env
docker compose pull
docker compose run --rm mid360 --help
```

按实际设备修改 `config/lidar.json` 中的主机和雷达 IP。原有驱动使用说明见 [README](../README.md)。离线回放不需要连接雷达。

默认 `data` 目录位于 `Mid360` 下，不进入 Git。若要使用已有实验数据，在 `.env` 中将 `MID360_DATA_DIR` 设置为其 Linux 绝对路径。例如，WSL 中可以使用 `/mnt/f/Visual_Studying/mid360_data`。该目录必须预先存在。配置目录由 `MID360_CONFIG_DIR` 指定。

首版容器以 root 运行。Linux 上新生成的文件可能归 root 所有，可用 `sudo chown -R "$(id -u):$(id -g)" <自己的数据目录>` 调整归属。

## 2. 实时定位与录制

原生 Linux 使用 host 网络。先设置连接雷达的网卡 IP，确保雷达 UDP 通信可达，再运行定位。不要同时启动会争用雷达的其他驱动或 LivoxViewer2。

```bash
# 默认启动 FAST-LIVO2，并管理所需驱动和点云转换进程
docker compose run --rm mid360 live --algorithm fast_livo2

# 切换算法
docker compose run --rm mid360 live --algorithm fast_lio
docker compose run --rm mid360 live --algorithm fast_lio_weighted
docker compose run --rm mid360 live --algorithm fast_livo2_manual_map
docker compose run --rm mid360 live --algorithm fast_livo2_manual_weighted

# 进入 Linux 终端
docker compose run --rm mid360 bash
```

录包需要持续运行的雷达驱动。在两个终端中分别运行以下命令。

```bash
# 终端 1
docker compose run --rm mid360 driver

# 终端 2，输出目录应为尚不存在的新目录
docker compose run --rm mid360 record-raw /data/bags/session_001
```

按 Ctrl+C 停止命令。首次录包后运行以下命令检查数据。

```bash
docker compose run --rm mid360 info /data/bags/session_001
docker compose run --rm mid360 inspect /data/bags/session_001
```

Docker Desktop 的 host 网络需要在设置中启用，且与原生 Linux 的实现存在差异。Windows 和 WSL 上真实雷达还受到网卡、WSL 镜像网络及防火墙影响，应按实际接收结果验证。本版首先以离线录包完成验证。RViz 图形显示需要另行配置显示转发。

## 3. 离线回放

把已有 bag 文件夹放到宿主机数据目录的 `bags` 下，保留其中的 `metadata.yaml` 和数据文件。下例使用现有 `mid360_20261214_a`。

为兼容 Docker Desktop，离线算法与播放器放在同一个容器中。在两个终端中分别执行以下命令。

```bash
# 终端 1
docker compose run --rm --name mid360-replay mid360 live --algorithm fast_livo2 --no-driver

# 终端 2，进入同一个容器执行回放
docker exec -it mid360-replay bash scripts/mid360_ros.sh play /data/bags/mid360_20261214_a
```

停止回放后，在终端 1 按 Ctrl+C。可以更换算法后重放同一份 bag。容器内的 `/data` 就是宿主机配置的数据目录。

## 4. 地图与日志

```bash
# 加载固定地图
docker compose run --rm mid360 live --algorithm fast_livo2 --fixed-map /data/maps/clean.map

# 独立 PCD 地图定位，配置里的 map_pcd 也要使用容器内路径
docker compose run --rm mid360 localize --config /config/localization.yaml
```

宿主机数据目录的结构如下。

```text
data/
├── bags/
├── maps/
├── logs/                 # ROS 日志、run.json、latency.csv、回放测试结果
└── algorithms/
    └── <算法包>/
        ├── Log/
        └── PCD/
```

各算法原有源码相对输出目录在镜像内连接到 `/data/algorithms`。容器删除和更新后，挂载目录内的数据仍然保留。直接使用 `docker run` 时也要添加 `--mount type=bind,src=<宿主机数据目录>,dst=/data`，才能长期保存输出。

## 5. 更新与复现

修改 `.env` 中的 `MID360_IMAGE`，然后重新下载并启动。已经运行的容器仍使用原镜像，需先正常结束再启动新容器。

```dotenv
MID360_IMAGE=ghcr.io/jnussr/mid360:0.1.0-preview.2
```

```bash
docker compose pull
docker compose run --rm mid360 live --algorithm fast_livo2
```

从 `0.1.0-preview.1` 更新时，独立 PCD 地图定位的旧米制 YAML 需要迁移。位置和距离数值乘以 100，并采用当前模板中的 `_cm` 参数名，例如 `initial_pose.x` 改为 `initial_pose.x_cm`。角度仍使用度，PCD 和 ROS 位姿消息仍使用米。完整参数与迁移约定见 [独立地图定位说明](MAP_LOCALIZATION.md)。已有宿主机 `.env` 和配置不会被镜像更新自动覆盖。

需要精确复现时，可将 `MID360_IMAGE` 设置为发布时记录的 `ghcr.io/jnussr/mid360@sha256:...`。版本标签及 `sha-<源码提交前12位>` 标签均指向对应发布镜像。

## 6. 本地构建与测试

在 `Mid360` 目录执行以下命令。完整编译需要下载依赖并消耗一定时间和内存，默认使用两个编译任务，内存不足时可设为一个。

```bash
docker build --platform linux/amd64 --build-arg MID360_BUILD_JOBS=2 -t mid360:local .
docker run --rm mid360:local python3 docker/smoke.py
docker run --rm mid360:local python3 -m unittest discover -s tests -p 'test_*.py' -v
```

验证本机数据中的五种算法。以下示例的宿主机数据目录需按实际情况替换。

```bash
docker run --rm --init \
  --mount type=bind,src=/mnt/f/Visual_Studying/mid360_data,dst=/data \
  mid360:local python3 docker/replay_smoke.py \
  --bag /data/bags/mid360_20261214_a --duration 30 --rate 0.5
```

测试确认每种算法连接输入话题、产生至少 20 个有效位姿且所有坐标和四元数数值有限，并检查 FAST-LIO 加权版的静态参考初始化。结果保存在 `data/logs/docker_replay_*`。

镜像使用 `MID360_PORTABLE_BUILD=ON`，以通用 x86-64 指令集编译项目组件。普通 WSL 源码构建默认仍为 `OFF`。第三方 vikit 的补丁使需要 SSSE3 的代码仅在编译器确实启用该指令集时使用。

## 7. 发布镜像

维护者在 GitHub Actions 中手动运行 `Publish Mid360 image`，填写版本号。工作流编译镜像、执行包和共享库检查、运行现有测试，通过后才发布镜像。

工作流使用仓库提供的 `GITHUB_TOKEN`，需要 `contents: read` 与 `packages: write`。无需把个人访问令牌写进仓库。当前采用私有发布，维护者在包设置中确认目标用户或团队具有 Read 权限，再由队友登录 GHCR 验证下载。若以后改为公开发布，需要组织策略允许 Public，并用未登录的客户端验证下载。

发布后还需重新拉取镜像，检查摘要并进行本地回放验证。源码、镜像中不包含个人录包、地图和日志。真实雷达和车载设备的验证状态单独记录。
