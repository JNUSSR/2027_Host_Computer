# MID360 桌面定位工作台

Windows 原生 Qt 窗口负责配置、任务控制和二维可视化。ROS 2 算法与雷达驱动继续在 WSL Ubuntu 中运行，现有命令行入口保持兼容。

## Windows 安装包

Windows x64 队友可以从 [v0.1.0-preview.2 发布页](https://github.com/JNUSSR/2027_Host_Computer/releases/tag/v0.1.0-preview.2) 下载 `MID360Desktop-0.1.0-preview.2-win-x64-setup.exe`，双击运行，再选择本机已下载的对应版本仓库目录。安装程序会把桌面应用放入 `Mid360\desktop_app\dist\MID360Desktop`，并在当前 Windows 账户下创建开始菜单快捷方式和卸载入口。桌面快捷方式会使用所选仓库中的 ROS 脚本。

使用安装包前需要一台 Windows x64 电脑、与安装包版本相匹配的仓库，以及已安装和配置好 ROS 2 Humble 工作空间的 WSL 2 Ubuntu。安装程序不下载或安装仓库、WSL、Ubuntu 或 ROS，也不要求 Windows 上另装 Python。若刚配置或更新了 ROS 工作空间，需在 WSL 中按仓库说明重新编译。

1. 从发布页获取项目源码或用 Git 克隆仓库，切换到匹配的 `v0.1.0-preview.2` 版本。
2. 双击 Windows 安装包，在项目目录页面选择包含 `Mid360` 文件夹的仓库目录。也可以直接选择 `Mid360` 文件夹。
3. 完成安装后，从开始菜单启动 MID360 定位工作台。桌面快捷方式和安装程序中的 WSL 发行版名称默认为 `Ubuntu`。
4. 迁移、备份或共享机器人数据仍按项目文档把数据保存在仓库之外。

## 启动

本机已打包的程序位于 `desktop_app\dist\MID360Desktop\MID360Desktop.exe`，可以直接双击。请保留旁边的 `_internal` 目录。程序仍需要本仓库和已有的 WSL ROS 环境。

在 Windows PowerShell 中运行以下命令。首次启动会在用户目录安装独立 Python 环境，不会修改 ROS 环境。

```powershell
cd F:\Visual_Studying\2027_Host_Computer
powershell -ExecutionPolicy Bypass -File .\Mid360\desktop_app\run.ps1
```

需要 Windows Python 3.10 或更高版本、WSL Ubuntu，以及已能运行仓库命令行任务的 ROS 2 工作空间。窗口自动启动 WSL 控制服务。若发行版名称不同，给 `run.ps1` 添加 `-Distro 发行版名称`。

## 任务选择

| 任务 | 需要填写 | 画布坐标 |
| --- | --- | --- |
| 实时里程计 | 算法、数据目录、是否启动驱动 | 本次启动的局部坐标 |
| .map 固定地图 | 人工地图算法、clean.map，可选配套 PCD 和参考位姿 | 局部坐标，或经过参考位姿换算的显示坐标 |
| PCD 地图定位 | retained.pcd、手动或全局初始化、配准参数 | 定位有效后为地图绝对坐标 |
| bag 回放定位 | bag 目录、上述三种算法模式、速度 | 随所选算法模式 |
| 原始 bag 录制 | 保存目录、一个新的 bag 名称 | 不产生定位轨迹 |

基础算法首先显示。勾选“显示高级算法”可选择加权变体。`.map` 任务会直接列出支持固定地图的人工地图和人工权重算法。

bag 选择包含 `metadata.yaml` 的目录。Windows 的 `F:\...`、WSL 的 `/mnt/f/...` 和 `\\wsl.localhost\Ubuntu\...` 路径均可填写。WSL UNC 路径需要属于窗口使用的同一个发行版。

## 一次运行

1. 选择任务，填写运行数据目录和所需地图或 bag 路径。
2. 在“常用参数”中修改数值，或切换到“高级 YAML”编辑完整参数。
3. 点击“检查路径与配置”，通过后点击“启动任务”。
4. 回放任务以暂停状态启动，点击“继续”开始播放。可以暂停并调整速度，点击“停止”结束整项任务。
5. 等待停止完成后再切换任务。关闭窗口也会先停止任务，录制任务会等待数据保存。

回放速度需要与本机处理能力匹配。PCD 定位出现 `upstream_data_lag` 时，说明输入与算法处理存在延迟，可以停止后用较低速度重新回放。验证中 Qt 完整地图回放采用 0.25 倍速。普通 FAST-LIVO2 旧 bag 在本机 1 倍速测试中仍有约 1 至 2 秒积压，0.5 倍速通过最后 10 秒的实时性检查，延迟中位数约 0.14 秒。实时 MID360 输入的两次启动和 Qt 实机绘图检查通过，不代表所有 bag 都能以 1 倍速处理。

“加载底图”读取 PCD 的二维投影。“适应视图”恢复自动缩放。地图可拖动和用滚轮缩放。

底图初始缩放采用点云主体范围，减少少量远处离群点导致主体过小的问题。完整点云仍保留，可以拖动和缩小查看。这只影响画布范围。

里程计和 `.map` 任务会显示降采样后的当前点云投影。PCD 地图定位使用静态地图与有效地图位姿叠图，避免把局部点云误当作地图坐标。

## 单位与配置

界面位置、距离和地图比例尺使用 cm，显示两位小数，角度使用度并显示两位小数。ROS 消息和算法计算仍使用各节点的原生单位。

高级 YAML 中，已知的距离参数转换为 cm，弧度参数转换为度。方差、比例、旋转矩阵、体素数量和时间参数保留自身含义。例如 `lio.beam_err` 原本就是角度，`local_map.half_map_size` 是体素数量，`min_geometry_ratio` 是比例。厘米显示精度不会用于截断这些小数参数。

桌面配置带有版本标记。恢复或导入早期版本保存的 `half_map_size: 10000.0` 时，会迁移为正确的默认体素数量 `100` 并在事件日志中说明。其它整数参数在启动前按算法配置核对类型，小数值会报错，数值为整数的浮点写法会保存为整数。

导出的桌面 YAML 带有 `# MID360 desktop` 注释。重新导入时按 cm 读取。没有此注释的算法 YAML 按原生单位读取并转换，因此可以导入仓库原配置。PCD localizer 的原配置本身使用 `_cm` 和 `_deg`。

用户配置目录下的 `presets` 保存任务预设，内容包括任务类型、路径、参考位姿和 YAML。高级 YAML 的“另存为”保存单独配置文件。上一次任务设置自动保存在 `session.json` 中。

## .map 的显示参考位姿

“使用地图参考位姿”仅将本次局部轨迹旋转、平移到画布的地图坐标，完全不传给 `.map` 算法做初始化。界面会标注“仅显示变换”。

参考位置是启动时机器人在配套 PCD 地图中的位置。参考偏航是启动朝向相对地图 +X 的角度。未启用参考位姿时显示局部轨迹。配套底图不改变算法定位，也不能证明匹配成功。

PCD localizer 的初始位姿则实际参与地图定位，与上述显示参考位姿用途不同。

人工权重的可信 PCD 必须与算法使用的地图坐标一致。实时里程计模式也允许选择可信 PCD，这种用法需要自行保证启动坐标与可信点云坐标相符。`.map` 的体素大小会与算法配置核对，值不一致时需要修改配置。

## 状态与数据

运行中失效或过期的位置保留为灰色，并显示更新时间。停止后保留最后位置，输入频率区显示“已停止”，不再显示不断增长的“几秒前”。不同算法未发布的匹配指标显示“不可用”。局部坐标采用首次有效位姿的位置和朝向作为参考。

普通里程计的“延迟 s”根据最新接收 IMU 与里程计消息的时间戳差计算，可用于旧 bag 回放，不会把录制日期与当天的差值当作积压。超过 1 秒时位置标为无效并显示“算法数据积压”。PCD 地图定位继续使用定位节点提供的延迟指标。位置更新时间表示最近收到结果的时间，两项指标含义不同。

桌面合并同批收到的遥测后绘制最新一帧，保留事件与控制响应。事件使用后台实际发生的时间，切换任务不会重新记录上一轮事件。配置检查和进程启动的文件操作放在后台线程中。

FAST-LIVO2 系列复用 ROS 执行器和 TF 广播器，逐条 IMU 控制台日志改为调试级别，同步警告每两秒最多输出一次。内部 `imu.txt`、`mat_pre.txt`、`mat_out.txt` 调试日志采用流缓冲，正常退出时完成写入，避免逐行同步刷新到 Windows 磁盘。每次配准迭代的特征统计和逐帧耗时表默认关闭，需要诊断时可在 WSL 设置 `LIVO_VERBOSE_LOG=1` 后运行命令行任务。异常终止时，尚未刷新的末尾调试日志可能缺失，此日志与原始 bag 录制相互独立。点云密度、迭代次数和配准参数不因这些日志调整而改变。

录制停止后读取实际数据库，检查点云和 IMU 两个话题的消息数量及元数据。结果写入该次日志目录中的 `recording-result.json`。录制目录已存在时会拒绝覆盖。

运行日志保存在所选数据目录的 `mid360_desktop_...` 子目录，包含任务参数和进程日志。地图、bag 和这些日志应放在仓库外，例如 `F:\Visual_Studying\mid360_data`，不会被仓库的 Git 提交自动包含。

窗口和 WSL 服务使用带随机令牌的本机连接。同一服务只允许一项任务运行。窗口断线后自动重连，超过约 8 秒失联时服务停止自己启动的任务。它不会停止用户另外运行的终端任务。

## 打包

本地重新生成 Windows 安装程序前，须先运行以下打包命令、安装 Inno Setup 7，并确保电脑已有当前版本的 ROS 仓库。安装程序的版本号可通过 `-Version` 指定。

```powershell
powershell -ExecutionPolicy Bypass -File .\Mid360\desktop_app\build.ps1
powershell -ExecutionPolicy Bypass -File .\Mid360\desktop_app\installer\build.ps1 -Version 0.1.0-preview.2
```

PyInstaller 生成 `desktop_app\dist\MID360Desktop` 文件夹，Inno Setup 把完整文件夹打进 `desktop_app\installer\output` 下的 Windows 安装程序。两类构建输出都已被 Git 忽略。该安装器源文件位于 `desktop_app\installer\MID360Desktop.iss`。

## 测试

Windows 上运行核心与 Qt 模拟遥测测试。

```powershell
$python = "$env:LOCALAPPDATA\MID360Desktop\venv\Scripts\python.exe"
& $python -m unittest discover -s Mid360/desktop_app/tests -p test_core.py -v
& $python -m unittest discover -s Mid360/desktop_app/tests -p test_gui.py -v
```

WSL 的 ROS 环境中可运行 `desktop_app/tests/test_backend.py`。Windows 的 `tests/integration.py` 使用真实 bag 验证 Windows 到 WSL 的连接、四种定位管线、暂停继续、速度切换和断线清理。需要提供 `--bag`、`--map`、`--fixed-map` 和 `--output`。

无硬件回放能够检查软件流程。本机已完成 MID360 实际连接和静止状态下的实时延迟检查。实机录制和车辆行驶定位仍需另行验收。详细结果见 `VALIDATION.md`。
