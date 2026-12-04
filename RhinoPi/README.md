# Rhino Pi 底盘控制

本目录包含在 Rhino Pi Ubuntu 上运行的 STM32 底盘速度指令发送程序。程序通过 USB CDC 虚拟串口向 STM32 发送低速平移、旋转或停车指令。

## 文件

| 文件 | 说明 |
| --- | --- |
| `pi_chassis_command.py` | 使用 Python 标准库构造并发送 USB CDC 速度帧的命令行程序。 |

## 连接要求

1. 将 STM32 的 USB OTG HS 设备接口连接到 Rhino Pi 的 USB Host 接口。
2. 确认 STM32 固件已启用 USB CDC，并实现本说明所述的 13 字节指令帧。
3. 在 Rhino Pi 上确认设备节点，通常为 `/dev/ttyACM0`。
4. 确认当前用户有串口设备的读写权限。设备节点不同时，通过 `--port` 指定实际路径。

USB CDC 使用虚拟串口传输，脚本提供的 `--baud` 参数只用于设置串口终端属性，对 USB 总线速率不起作用。

## 运行

程序只使用 Python 标准库，适用于 Linux。先确认车轮架空、急停可用，并确保底盘固件和电机处于可控状态。每次运动指令最长 2 秒，默认速度为 200 mm/s 或 200 mrad/s。

```bash
git clone https://github.com/JNUSSR/2027_Host_Computer.git
cd ~/2027_Host_Computer/RhinoPi
python3 pi_chassis_command.py --port /dev/ttyACM0 --direction forward --duration 0.5
```

可用方向如下：

| `--direction` | 指令 |
| --- | --- |
| `forward` / `backward` | 前进 / 后退 |
| `left` / `right` | 左移 / 右移 |
| `rotate-left` / `rotate-right` | 左转 / 右转 |
| `stop` | 保持停车 |

例子：

```bash
python3 pi_chassis_command.py --direction backward --duration 0.5
python3 pi_chassis_command.py --direction rotate-left --duration 0.5
python3 pi_chassis_command.py --direction stop
```

程序依次发送未使能停车帧、使能零速帧、短时运动帧和未使能停车帧。发送频率为 50 Hz。连接中断时，STM32 固件还应通过心跳超时停止底盘。

## USB CDC 指令帧

每帧 13 字节，按小端序编码：

| 字节偏移 | 长度 | 字段 |
| --- | --- | --- |
| 0–1 | 2 | 帧头 `A5 5A` |
| 2 | 1 | 协议版本，当前为 `1` |
| 3 | 1 | 使能标志，`0` 停车，`1` 使能 |
| 4 | 1 | 序号，循环递增 |
| 5–6 | 2 | `vx`，前向速度，单位 mm/s |
| 7–8 | 2 | `vy`，左向速度，单位 mm/s |
| 9–10 | 2 | `wz`，逆时针角速度，单位 mrad/s |
| 11–12 | 2 | CRC16-CCITT，覆盖字节 0–10，poly `0x1021`，初值 `0xFFFF` |

固件应校验帧头、版本和 CRC，并在持续 150 ms 未收到有效帧时停车。速度命令仍需经过 STM32 底盘控制器已有的限速、使能条件和故障停车逻辑。

## 当前功能边界

该程序用于人工触发短时低速测试，不会读取 MID-360 定位结果，也不会执行路径跟踪。雷达定位输出与底盘速度控制的闭环连接需要单独实现和验证。
