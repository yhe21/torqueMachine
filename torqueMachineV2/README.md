# 瓶盖拧紧 V2 试验版

用 Arduino IDE 打开本目录的 [torqueMachineV2.ino](torqueMachineV2.ino)。选择 Arduino Uno R3，依赖 Seeed Studio 的 CAN_BUS_Shield 库，编译测试使用 2.3.3。原版在上一级目录，Git 提交为 `21e542f`。两版共用接线。

**预拧坐实后，用 150 ms 把限流从 1.5 A 线性升到所选工作档，再保持 300 ms。** 两档共用 [Settings.h 的 `holdMs`](Settings.h#L10)，调整后需重新编译并烧录。升力时间由 `rampMs` 设置，预拧时间上限由 `preTimeoutMs` 设置。数值供试调，尚未按现场扭矩标定。

## 拧紧过程

| 阶段 | 默认设置 | 进入下一阶段的条件 |
|---|---|---|
| 回起点 | 松夹，目标 −0.15 rad，最高 5 rad/s、4 A | 位置误差小于 0.05 rad 且低速稳定 60 ms，2 s 未到位报错 |
| 夹紧 | 先设 1.5 A、4 rad/s，D3 拉高并保持至停机 | 等待至少 150 ms，位置仍在起点附近 |
| 预拧 | 负向转动，目标 −3.0 rad，忽略前 100 ms 的启动瞬态，含坐实确认共限时 1500 ms | −Iq ≥ 1.20 A、速度绝对值 ≤ 0.18 rad/s、角度变化 ≤ 0.02 rad，连续 100 ms |
| 升力 | 速度上限改为 1 rad/s，按经过时间约每 10 ms 更新限流，150 ms 升至 4.0 / 6.3 A | 最终限流值写入并回读确认后立即开始保持计时 |
| 定时保持 | 维持 −3.0 rad 目标、1 rad/s 速度上限和所选档位的工作限流 | 计满 `holdMs` 或提前到达终点，立即发送停机指令 |
| 松夹 | 确认电机复位后等待 100 ms，D3 失电松夹 | 工件开关连续释放 400 ms 后允许下一次触发 |

## 到达终点和预拧超时

提前到达终止角度或预拧超时只结束当前工件，串口记录 `CYCLE_END`，无需复位。停机后保留 100 ms 松夹等待，不再降流继续转动。工件开关始终压住不会重复夹紧。

- **预拧**期间进入最后 0.08 rad（−2.92 rad 起）后禁止判定坐实，仍然向 −3.0 rad 转动。先到终点或满 1500 ms 都直接停机，不再升力。
- **升力和保持**均允许瓶盖继续旋转，不设相对角度偏移限制。无需等待实测电流达到阈值或电机重新静止。打滑、负载回落和转速变化不会触发降流、补拧或重置计时。过流、反向越界、开关和 CAN 故障保护仍有效。
- 预拧、升力或保持期间检测到位置达到或越过 −3.0 rad 即停。距目标不超过 0.01 rad 且速度绝对值 ≤ 0.18 rad/s 也视为到位。

| 串口记录 | 当前工件结束条件 |
|---|---|
| `CYCLE_END ANGLE` | 到达终止角度 |
| `CYCLE_END PRE_TIME` | 预拧到达 `preTimeoutMs`，未确认坐实 |

`CYCLE_END` 不表示完成了规定的拧紧保持。若外部卡阻恰好也产生低速和高电流，单靠这些信号无法排除歪盖、错牙或夹具卡住。

## 接线与启动

- D3 高电平夹紧、低电平松夹。D4 低电平允许运行，D5 低电平表示有工件，D6 高电平选 4.0 A、低电平选 6.3 A。D4–D6 内部上拉。CAN 速率 1 Mbit/s，CS 接 D9，主机 ID 0，电机 ID 1。
- **上电或 Uno 复位后会自动找零**，须先确认工位空闲且正向有机械挡块。D4 低、D5 高持续 400 ms 后，电机以 1 A、1 rad/s 正向寻找挡块，搜索上限为当前位置加 6.2 rad。连续 500 ms 低速、有正向电流且位置稳定才停机置零。到达搜索终点或 8.5 s 超时会报错。
- 串口 115200 显示 `READY` 后，D4、D5 同时为低 250 ms 才触发，档位锁定至本次结束。移走工件 400 ms 后才能再次触发。循环中 D4 或 D5 变高会中止。必须确认夹具动作不会导致工件开关释放。
- 电机断电会丢失机械零位。若仅电机断过电，重新启动控制器并空载找零。请核实电机固件支持读取 0x7019、0x701A、0x701B，且正向找零时受力 Iq 为正、负向拧盖时为负。程序不改写电机持久参数。

## 用串口记录调试

一次正常循环结束后输出一行。以下为模拟示例，数值会随反馈和通信耗时变化。

```text
CYCLE_DONE work_A=4.00 pre_ms=510 seat_rad=-1.750 ramp_ms=150 hold_ms=300 hold_A=4.00-4.00 peak_A=4.00 pos=-1.750 vel=0.000 iq=-4.00
```

- `pre_ms` 是预拧时间，`seat_rad` 是坐实位置。`ramp_ms` 是从坐实到工作限流回读确认的时间，若提前到终点则记录已用时间。`hold_ms` 是进入保持后的实际计时。采样和 CAN 响应会影响计时精度。
- `hold_A` 给出保持阶段实测电流范围，`peak_A` 是预拧到保持期间采到的滤波电流峰值。滤波和采样可能漏掉短时冲击。`CYCLE_DONE` 表示完成了定时保持并已停机松夹，即使失载也可能出现。实际扭矩仍需单独测量。
- 先用相同规格的瓶盖做松、中、紧三组预拧，记录每只盖的串口数据和扭矩仪测量结果。固定测量方式与拧紧后等待时间，比较旧版与新版各组的平均值和离散程度。测开盖扭矩时应单独记录，不能直接当作施加的拧紧扭矩。
- 先确认空行程阻力与坐实时的电流能区分开，再调 `preA`、`preSpeed`。冲击明显可降低预拧限速，升力过快可延长 `rampMs`。最后标定两档工作电流和共用的保持时间 `holdMs`。程序没有瓶盖侧扭矩传感器，不把安培直接换成 N·m。

## 需要复位的设备故障

| 串口提示 | 含义 |
|---|---|
| `HOME_TRAVEL` / `HOME_TIMEOUT` / `ZERO_VERIFY` | 找零行程、受力条件或零位回读不符合预期 |
| `START_TIMEOUT` / `START_MOVED` | 未能稳定到达起点，禁止夹紧 |
| `CURRENT_HIGH` / `PRE_SPEED` / `REVERSE` | 电流、预拧速度或反向位置越界 |
| `CAN_TIMEOUT` / `READBACK` / `BAD_FLOAT` | 未收到匹配回复、参数回读不一致或数据无效，结合 `index` 定位 |
| `PERMIT_LOST` / `PART_CHANGED` | 运行许可或工件输入变化 |
| `STOP_UNCONFIRMED` | 未确认电机已复位，断线时可能仍有输出 |

故障时控制器请求停机，D3 失电，锁定新循环。未确认停机时每 250 ms 重试停机。即使后来收到确认，也要排除原因并复位控制器。先核实现场 D3 失电松夹的机械后果。CAN 中断时软件无法保证电机停止，必须独立验证现场停机、失联保护和防护装置。处理卡料或检修前按现场程序隔离危险能量，参见 [OSHA 危险能量控制](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.147)。

## 说明书与示例

- [CyberGear 微电机使用说明书](https://roboticscv.com/wp-content/uploads/pdf/CyberGear%E5%BE%AE%E7%94%B5%E6%9C%BA%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6.pdf#page=25) 第 4.1、4.2 节给出 CAN 扩展帧与位置模式。这里用 0x7017、0x7018 限速限流，轮询 0x7019 机械角度、0x701B 转速、0x701A 滤波 Iq。
- [CyberGear Arduino 控制模式示例](https://github.com/project-sternbergia/cybergear_m5/blob/main/examples/control_mode_example/control_mode_example.ino) 展示模式和速度限制的设置。该示例的硬件为 M5，本版采用现有 Uno 和 MCP2515。
- [CyberGear CAN 驱动示例](https://github.com/cybergear-robotics/cybergear/blob/master/cybergear.c) 展示参数读写和状态帧分流。两阶段判据和时间是本项目的试验设定。

## 离线验证

在仓库根目录执行以下命令。主机测试使用模拟引脚和 CAN 回复，不接触实机。

```sh
arduino-cli compile --fqbn arduino:avr:uno --warnings all torqueMachineV2
g++ -std=c++17 -Wall -Wextra -Itests/fakes tests/two_stage.cpp -o /tmp/two_stage
/tmp/two_stage
```

Windows 可在 Visual Studio 的 Developer PowerShell 中运行以下测试。

```powershell
cl.exe /std:c++17 /EHsc /W4 /WX /Itests\fakes tests\two_stage.cpp "/Fo$env:TEMP\two_stage.obj" "/Fe$env:TEMP\two_stage.exe"
& "$env:TEMP\two_stage.exe"
```
