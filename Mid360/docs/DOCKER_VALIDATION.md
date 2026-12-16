# Docker 首版验证记录

验证日期为 2026 年 12 月 16 日。发布版本为 `ghcr.io/jnussr/mid360:0.1.0-preview.1`，平台为 `linux/amd64`，源码提交为 `f54632cb3576a01c76b4bf2a364e68a7ef433d6b`。

GHCR manifest 摘要如下，可用于固定镜像版本。

```text
ghcr.io/jnussr/mid360@sha256:03f58eb2659d8d10602cc4a02e105401ae316a09de930954774ab0faa634983e
```

镜像的配置摘要（本机 Image ID）为 `sha256:a361179d6a798fbec33d4884149b097bec9c26d82356d9bd535376957ec67693`，解压后大小约 3.32 GB。Image ID 与用于 GHCR 下载的 manifest 摘要分别标识不同对象。

## 构建与下载

[发布工作流](https://github.com/JNUSSR/2027_Host_Computer/actions/runs/49745916371)完成镜像构建、容器自检、35 项现有 Python 测试和推送。容器自检覆盖五个算法、Livox 驱动、点云转换节点、地图定位节点、共享库、消息类型及输出目录。

本机 Docker 构建在下载 Ubuntu 依赖时收到代理返回的 HTTP 502，未完成本地源码编译。随后通过[导出工作流](https://github.com/JNUSSR/2027_Host_Computer/actions/runs/49755136668)登录 GHCR 并重新下载已发布镜像，导出后在本机校验压缩文件 SHA-256 和 GHCR 摘要，再使用 `docker load` 加载。以下结果均来自该发布镜像。

本机环境为 Windows Docker Desktop，Linux 容器引擎为 x86_64。数据通过 bind mount 挂载，原始 bag 以只读方式挂载。

## 本机检查

- 帮助入口正常，容器自检通过，35 项现有 Python 测试全部通过。
- 在一个容器内写入挂载目录，删除容器后在另一个容器内读回相同内容，宿主机也能读到该文件。
- 未发现本机代理地址被写入镜像环境变量。
- `live --algorithm fast_livo2 --no-driver` 在同一容器内接收 bag 播放数据，记录到 78 个有效传感器延迟样本，容器停止时退出码为 0。

## 五种算法回放

输入为本机 `mid360_20261214_a` 的前 30 秒，按 0.5 倍速播放。每种算法收到 300 帧点云和 6001 帧 IMU，位置和四元数数值均有限。FAST-LIO 加权版日志中出现 `Static reference ready`。

| 算法 | 有效位姿数 | 结果 |
| --- | --- | --- |
| `fast_lio` | 297 | 通过 |
| `fast_lio_weighted` | 297 | 通过 |
| `fast_livo2` | 295 | 通过 |
| `fast_livo2_manual_map` | 295 | 通过 |
| `fast_livo2_manual_weighted` | 296 | 通过 |

本机详细结果位于 `F:\Visual_Studying\mid360_data\docker_validation\published_20261216_165207\verification.json`，相邻 `logs` 目录保留日志和逐帧轨迹。录包和结果没有提交到源码仓库或镜像。

## 可见性与验证范围

镜像保留为 Private，已启用源仓库权限继承。API 可见的 30 位组织成员均为该仓库协作者，具备读取权限。队友仍需使用自己的账号及带 `read:packages` 权限的令牌登录 GHCR，步骤见 [Docker 使用说明](DOCKER.md)。未代替其他成员登录测试其个人令牌。

本次没有连接真实雷达，没有验证真实网卡 UDP 通信、车载设备、ARM64、RViz 显示、视觉融合、人工地图加载、人工区域加权效果及长时间运行。外部地图定位节点已检查可执行文件和共享库，未在本次容器验证中执行地图配准。回放结果验证启动和数据链路，没有外部定位真值，不能作为定位精度结论。
