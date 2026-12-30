# MicroPivot-M6 下位机

> r23 的启动步骤与固件编译参数见[工程入口](../../README.md)，联调请看[桌面 USB 协议](../../protocol/05-desk-usb.md)。下文保留各版本历史记录，部分早期压缩包已归档。

**J6 线束检查**　单独构建 `M6_JOG=ON` 和 `M6_J6_CHECK=ON`，使用 `package_jog.py --j6-check` 打包。USB 产品名仍为 MicroPivot-M6 Jog，需核对 `info.j6_check=true`、工位版本和 `info.j6_limits_deg` 返回的 Flash 关节限位。只有本机腕部面板的专用模式匹配该检查。启动后无电机输出，J1 至 J5 只读取反馈，禁止写驱动超时参数。每次启动仅能执行一次 J6 负向 1° 往返，运动时长 4.72 秒。测试起点须在 J6 当前限位的中点 ±0.25° 内，规划路径距关节限位预留 2°。起点要求只适用于本次往返检查，不修改机械臂限位或复位记录。

空载停稳后，使用 `bench_feedback.py` 采集失能快照，再用 `wrist_bench.py 起点.json 本次输出目录 --cable-test --level 2` 打开本机面板。人员离开运动范围，电源开关在手边。按住时重新检查六轴，松开、失焦、移出按钮或按 Esc 均请求停机。主控心跳超时为 60 毫秒，驱动通信超时为 100 毫秒。若失能未确认，使用电源开关停机。完成或故障后不会自动重试。此版本不提供六轴复位、通用点动或清故障指令。

**J1–J6 独立应用**　使用 `M6_JOINT_PROGRAM` 单独构建。默认构建不编译 H1.7/PE2 辅助输入，停止状态由 CAN 编码器反馈和软件任务状态提供。旧协议中的 `aux`、`aux_latched` 和 `aux_state` 字段仍保留，默认分别为 `0`、`false` 和 `disabled`，以兼容现有上位机。需要旧 PE2 输入的专用镜像可显式使用 `-DM6_AUX_INPUT=ON`，该选项不会被桌面构建脚本启用。主控重启时不保留旧任务或诊断锁存。电机单独断电重启时，主控可能仍在运行。

桌面程序 `motion_desk.py` 支持读取姿态和「清除故障」。`m6 info` 报告最近一次检查，`m6 inspect` 读取六轴并重新规划。掩码 63 表示全部六轴，`observed_disabled_mask` 表示已确认失能，`watchdog_ok_mask` 表示看门狗配置与控制要求相符。路径检查未通过不影响清除主控故障。`m6 ack-fault` 仅在诊断模式复查两次，确认六轴无报警、失能且停稳后清除诊断锁存。它不会清除驱动器报警、写入参数、使能或启动运动。

**六轴轨迹只读诊断版**　[M6_TRIP_CHECK](src/trip_check.h) 仅配合 M6_READONLY 构建。USB API 9 的 `info` 返回 `firmware=trip-check-ro`、`actuation=false` 和工作区版本。无参数命令 `m6 trip-check` 对锁定状态下的裸快换座做前后两轮六轴复读，核对 100 ms 超时与编码器，按编译时工作区 e2defb50 计算 4801 个参考点。区域版本与当前工位不同时应丢弃结果。返回的 `ok` 仅表示计算完成，`lift_height_ok` 单独报告，`motion_permitted` 恒为 false。18:51 已刷写并核验身份，未在板上运行往返检查。18:54 已恢复原 v13。[回读记录](../docs/j6-pd24-20261223.md)

**当前实机**　2026-12-23 17:17 已刷入 [v13 腕部双编码器诊断版](../docs/j6-pd24-20261223.md)。USB 产品名为 MicroPivot-M6 Wrist。上电锁定，实际电机输出仅供本机 J6 卸载试验。该构建在下文 v13 的基础上显式启用 `-DM6_WRIST_RESPONSE=ON`。默认 v13 构建仍为 `nearest-p-v1`。

[40 mm 和 40° 往返](../docs/arm-roundtrip-40-20261223.md)的 `m6_trip_audit` 已编入独立的 `m6_six_axis` 静态目标和专用只读诊断版。实机通过原有只读接口核对各个目标。该静态库未链接到 Wrist 应用。

**早期实机**　2026-12-22 23:07 已更新为 [v12 联调版](../docs/commission-v12-zh.md)，保留 USB API 9，六轴 TIMEOUT 已在 RAM 设为 100 ms 并回读。下文早期固件及读数按各自时间记录。

该工程把 [C 控制核心](../core/) 编进 Zephyr。在 H723 上可通过 USB 发送命令，在 QEMU 上可通过虚拟串口测试同一套固件逻辑。默认构建在两种平台都使用理想关节反馈，关节位置跟随控制目标，`state` 返回 `"source":"loopback"`。需要惯性、跟踪误差和仿真力矩时，用 [上层工程](../README.md) 的 MuJoCo 模式。

## 新构建与联调

[六轴 MIT 控制库](../docs/six-axis-mit-zh.md)是可单独交叉编译的 `m6_six_axis` 静态目标。其专用 [H723 适配器](src/h723_can.c)只在支持 CAN 和 64 位周期计数的 H723 库构建中编译，不与下列应用共用总线。六轴供电切换和承重接管接口尚未接入实机。当前 v13 沿用 USB API 9。

先阅读[联调边界和上位机接口](../docs/commissioning-zh.md)。2026-12-22 已在 H723 烧录并回读验证只读 v9。[在板只读报告](../docs/commission-v9-20261222.json)含 16 次静态采样及两轮计时。独立工装试验版只做了构建和离线回归，未上板。物理 CAN 的公共收发在 [arm_can.c](src/arm_can.c)。`M6_READONLY`、`M6_TIMEOUT_SETUP`、`M6_COMMISSION` 和 `M6_J2_FIXTURE` 四个选项互斥。默认全部关闭，使用回环。

- 只读 v9 的 `info` 包含 `api=9`、`actuation=false`。在六轴失能且静止时，支持 `solutions`、`plan-line`、`lift-plan`。软件锁定时也能预演。每次查询重新获取编码器和反馈。无运动指令入口。
- 上位机手动解锁后可发 `tool id x y z rx ry rz [mass_g]`。回读 `tool-info`、`state.tool`。v8 只支持长度。新版主控在更新前会查询六轴并再次检查解锁期限。
- [独立点动版](src/j2_fixture.c) 采用单独的构建目录 `build-micropivot-m6-j2-fixture` 和编译选项 `-DM6_J2_FIXTURE=ON`。这个版本有实体电机输出，已排除公共 Shell 的 OTA 重启命令。仅供专用机械卸载工装，禁止在腕部接地或带载时使用。已在本地测试逻辑，未验证真实响应。与只读构建分别使用 package_fixture.py 和 package_readonly.py 打包。两个程序只离线签名，不刷写设备。
- 调试包使用工作区开发密钥，主控只写 APP 与 manifest 区域的 HEX 和 USB OTA20 包分开保存。文件名含 ACTUATING 的包有实物输出。严禁把普通 zephyr.bin 直接烧到 Flash 基址。

## H723 只读实机诊断

与默认仿真分开构建。已通过 J-Link 将签名版本 9 的 APP 和 manifest 烧录到主板，读回确认 boot 和 settings 保留。工作区的 `build-micropivot-m6-ro/connect-20261222/` 保存本次烧录前后 Flash 与日志，`flash-v9/` 保存签名包。使用工作区 MCUboot 开发密钥签名，仅供调试。重新构建本身不会烧录。

```bash
cd ~/zephyrproject
. .venv/bin/activate
west build -d build-micropivot-m6-ro -b fk723m1_zgt6/stm32h723xx MicroPivot-M6/MCUMain/firmware -- -DM6_READONLY=ON
```

只读版 USB 产品名为 `MicroPivot-M6 Read Only`。FDCAN2 使用经典 CAN 1 Mbps，仅在查询时发送标准服务帧 0x7FF，限定 ID 1–6、读寄存器 0x33 和读反馈 0xCC，接收 Master ID 0。关闭 CAN Shell、CAN OTA 和 mcu_comm CAN。没有使能、写参数、保存、置零、运动或定时发送路径。发送错误会取消发送并停止总线，检查连接后重新启动主控。应用支持以下 m6 子命令。

- `info` 返回固件数据源、速率、CAN 初始化或发送错误及软件锁状态，不访问电机。
- `axis 1` 至 `axis 6` 读取地址、模式、超时、内部减速比、映射范围、pm、xout、速度、转矩、状态及温度。
- `state` 顺序读取所有关节 xout 和实时反馈并做正解。量程首次读取后缓存，可用 axis 更新。任一轴失败时整组返回 can_read 错误。角度按原工程 xout 单圈归一化，J5 取反，不额外除减速比。不同于原工程的连续跟踪，这里不累计跨圈。扭矩是关节方向的反馈换算值，电流为空。
- `estop` 在主控 RAM 中锁定工具长度设置，重启默认锁定。可以重复执行，`info` 与 `state` 均用 `estop` 布尔值表示该锁。这个命令不发送 CAN 帧，不能停止或失能已在运行的电机。
- `reset-estop` 会逐轴重读状态，六轴全部失能才可解除软件锁。读取失败或驱动状态异常时保持锁定。解锁不使能电机。
- `heartbeat` 在 v7 手动解锁后续期工具设置权限，期限为 750 ms，使用 MCU 自身的单调时钟。普通查询不续期，过期后心跳返回 `estop`，不能自动解锁。手动发送 `estop` 立即终止权限。停止心跳和仅保留轮询两种情况都已在 H723 上验证，[串口记录](../docs/usb-watchdog-v7.json)包括每次采样的时间和回包。只读构建没有电机控制出口，也没有实际制动功能。
- `tool 50` 仅在解锁后修改主控 RAM 中的 TCP 长度，单位 mm，默认 0。v8 最多三位小数，不发 CAN 指令。v9 支持浮点输入，写入前会发只读查询，回执含取整到 μm 的 tool_um。新网页支持此操作。
- `bench-fast` 和 `bench-full` 是 v8 和 v9 的只读计时测试。每次 120 轮，先检查软件锁、失能状态、MIT 模式、2000 计数超时和速度，再从当前姿态预解一条上移 5 mm、时长 3 秒的虚拟轨迹。测试中只有读请求，未发送控制帧。测试占用 USB Shell 约 0.62 秒，期间不能处理其他请求。网页不转发该命令。
- 其他 m6 子命令会被拒绝。下面的仿真动作命令只适用于默认构建。

[v8 实测记录](../docs/can-bench-v8.json)包含 5 轮交替测试。每个计时样本包含六轴 CAN 查询、当前位姿正解、虚拟轨迹插值和虚拟位姿正解。快速模式基于初始 pm 和 xout 配对值跟踪反馈变化，完整模式每轮再查询各轴 xout。对 3 秒虚拟路径等分采样，采样时间与轨迹时间独立。计时不含初始预检、整条路径逆解规划、等待下一周期和 USB 通信。报告的 overrun 表示本轮工作耗时达到或超过 5 ms，未测调度抖动或实际电机控制延迟。

实机六轴均为 MIT，状态 0，初次读取 TIMEOUT 全为 0。原工程的[调试手册](../../temp/lingjun_robot/firmware/docs/STM32H723_开发烧录与OTA操作手册.md)也记录该超时配置下断链不自动失能。前三轴减速比 40，后三轴 10，与预期电机分组一致，无法单凭这些寄存器确定具体型号。数字孪生与 MCU 的计算一致仅说明模型一致，未验证实物绝对精度。

## 临时 CAN 超时配置与验证

2026-12-21 用独立维护固件 v5 在六轴均失能时只修改运行中的 TIMEOUT，随后恢复只读 v6。两次均备份主控 Flash 并校验应用、清单、boot 和 settings。见[写入前后逐轴数据](../docs/timeout-v6.json)、[只读复测](../docs/static-v6.json)和[采样原始记录](../docs/static-v6.jsonl.gz)。

- 达妙 [J4340P 手册](../../../damiao/damiao/电机产品/关节电机/DM-J4340P-2EC/说明书/DM-J4340P-2EC%20V1.1%20减速电机使用说明书V1.4%202026-09-14.pdf)及 [J4310 手册](../../../damiao/damiao/电机产品/关节电机/DM-J4310-2EC/说明书/DM-J4310-2EC%20V1.1%20减速电机使用说明书%20V1.3%202026-09-14.pdf)中，TIMEOUT 为 0x09，每计数 50 µs。2000 个计数对应 100 ms。该初值覆盖 20 个计划中的 5 ms 控制周期。[原工程](../../temp/lingjun_robot/firmware/docs/motor_architecture_zh.md)按不超过超时窗口的三分之一刷新控制量。当前只读固件没有控制周期，HTTP 查询耗时不能用于证明实时控制满足要求。
- 维护构建单独使用 `M6_TIMEOUT_SETUP=ON`，与 `M6_READONLY` 互斥。USB 标识为 `MicroPivot-M6 Timeout Setup`，仅在收到专用命令 `m6 set-timeout-100ms` 后执行。先检查全臂，再逐轴复核 ID、Master、模式、减速比、失能状态和速度。已为 2000 的轴跳过，遇到其他非零值或异常则中止。每次写入核对回显，再独立读取寄存器。中途失败可能造成部分轴已修改，须重新读取全部六轴。
- 维护版新构建在全部写入结束后再扫描六轴，包含此前已为 2000 的轴。各次复读同时检查方向、P/V/T 量程、PM 与反馈位置的一致性、温度、总线及失能状态。最终扫描期间发现先前配置的轴掉电归零时，返回错误及轴号。已读过的轴仍可能再次掉电，结果不保证跨断电有效。无重试或开机自动设置。
- 维护版新增无参数只读命令 `m6 lift-audit`，仅在 `m6 info` 返回 `source=timeout_setup`、`lift_audit=true`、`actuation=false` 的构建提供。它独立读取两轮六轴数据，复核中间计算的[固定轨迹和电机位置编码](../docs/commissioning-zh.md#定姿上抬的整臂检查)。只报告汇总值和实际 `timeout_ticks`。即使为 0 也允许诊断，`ok=true` 只表示计算完成。它不会调用设置命令、切换模式或发送控制帧。当前只读 v9 上位机通过 `m6 lift-plan` 搭配本地计算实现检查，网页没有维护写入口。
- 新维护版已在 H723 目标构建并用[离线总线替身](../tests/test_maintenance_lift.py)和[超时流程回归](../tests/test_timeout_setup.py)验证，尚未上板。
- 未发送电机 Flash 保存命令。厂商的保存操作会将全部参数写入 Flash。只重启主控时实测电机运行值仍为 2000，电机重新上电后须复读。只读 v6 不含设置入口。
- 寄存器回读无法验证超时保护的触发与负载下停机。电机 CAN 超时、USB 失联、独立急停是不同故障路径。失能时关节可能失去支撑力，带动力测试前须完成防坠、急停与失联处置评估。

## 无设备回归

在工作区根目录使用已有的 Zephyr 环境。当前验证环境是 Zephyr 4.4.99、SDK 1.0.1、west 1.4.0。

```bash
cd ~/zephyrproject
. .venv/bin/activate
west build -b mps2/an386 MicroPivot-M6/MCUMain/firmware -d build-micropivot-m6-qemu
python3 MicroPivot-M6/MCUMain/firmware/test_qemu.py build-micropivot-m6-qemu
```

脚本从构建目录获取 QEMU 路径，运行 ARM 固件，通过 Linux 伪终端连接 `m6.py` 的 pySerial 客户端。测试覆盖状态、换头、非法输入、无电流反馈、关节与笛卡尔运动、正逆解、普通停止、急停锁定与解锁。QEMU 仿真的是 MPS2 Cortex-M4 的 CPU 与 UART，未验证 H723 的 USB、电气连接和实际周期。

要手动联调，可在第一个终端保持虚拟串口运行。

```bash
python3 MicroPivot-M6/MCUMain/firmware/test_qemu.py build-micropivot-m6-qemu --serve
```

在另一个终端中把下面的 `/dev/pts/7` 换成上一步打印的路径。可多次打开同一端口，QEMU 会保留虚拟机械臂状态。结束后在第一个终端按 Ctrl+C。

```bash
cd ~/zephyrproject
. .venv/bin/activate
python3 MicroPivot-M6/MCUMain/m6.py usb /dev/pts/7 state 'tool 40.5' 'movej 10 -10 15 0 10 0'
```

## 构建 H723 应用

```bash
cd ~/zephyrproject
. .venv/bin/activate
west build -b fk723m1_zgt6/stm32h723xx MicroPivot-M6/MCUMain/firmware -d build-micropivot-m6
```

应用产物在 `build-micropivot-m6/zephyr/`，其中 `zephyr.bin` 链接到 `0x08020000`，占用上限为 512 KiB。它需要匹配的 OTA20 引导程序和签名清单，不能把此 BIN 直接写到 Flash 基址。参考 [mcu_ota 的 STM32H723ZGT6 布局与打包流程](../../../mcu_ota/README.md)，打包目标为 `stm32h723zg`。应用侧保留 `ota` 命令，会请求进入 USB 恢复模式并重启。构建和 QEMU 回归都不刷写设备。

## 默认仿真构建的 USB 交互

对照 `../../hw/ProDoc_MCU主控板_2026-12-21.epro2`，芯片为 STM32H723ZGT6，HSE 8 MHz，PA11 和 PA12 分别连接 USB D− 和 D+。使用内部全速 PHY，Zephyr USB Device Next 的 CDC ACM 串口，沿用主控开发用 VID/PID `2fe3:000d`，产品名为 `MicroPivot-M6 Simulation`。打开串口启用 DTR，波特率参数可设 115200，等待应用枚举完成。若有多个同 VID/PID 的设备，请指定对应端口。

每条命令以 `m6 ` 开头，字段用 ASCII 空格分隔，用 CR 或 LF 结束。整行含前缀最多 254 个字符，限一个子命令和八个参数。没有提示符和回显。一次发一条，跳过空行，收到完整 JSON 回应后再发下一条。超时后先重新同步并查询状态，避免重复执行运动命令。

```text
m6 state
m6 tool 40.5
m6 fk 10 -10 15 0 10 0
m6 movej 10 -10 15 0 10 0
m6 state
```

`movej` 成功时返回计划时长 `duration_s`，轮询 `m6 state` 直到 `mode` 为 `idle` 才能换头或下发下一段。上位机读到工具长度后传入 `m6 tool <毫米>`，范围为 0 至 80，重启后需重新下发。独立的诊断命令 `app info`、`comm status`、`usb ping` 输出普通文本，其中 `usb ping` 仅在 H723 上提供。

## 默认仿真构建的复用与限制

- `mcu_main` 提供主控板时钟、引脚和分区 overlay 以及 USB ping。H723 应用初始化时预留 250 ms，让主机识别从恢复模式到应用的断开与重连。
- `mcu_base_app` 提供启动入口、设备描述和诊断命令，`mcu_comm` 仅注册 loopback。应用不启用 CAN、远程 OTA 或电机使能。设备树中禁用 FDCAN2，编译期也会拒绝打开 CAN 的配置。
- 模型与运动规划由 `core` 和 `digital_twin/c_kinematics` 完成。定时线程每 5 ms 更新一次虚拟关节，命令和控制循环互斥。耗时的逆解或调度延迟会导致跳过部分周期，轨迹可能比计划慢。回环固件收到运动命令后开始计时，750 ms 未收到 `m6 heartbeat` 时由控制线程中止并锁定虚拟轨迹。轮询 `state` 不续期。命令行 `m6.py usb` 在回环运动中约每 200 ms 发送心跳。此机制不适用于独立运行的 MuJoCo 网页实例。
- 当前没有实体电流或力矩传感数据，`current_a` 和 `effort_nm` 返回 `null`，开启非零电流监测阈值会收到 `current_missing`。不能把这个构建用于碰撞保护。
- 原理图的 FDCAN2 由 PB5 接收、PB6 发送，经 TJA1051T/3/1J 接到 CAN 总线。[达妙适配模块](../motor/) 只做离线编解码，未接入收发线程。实机联调前还需核对每台电机的 ID、模式、反馈量程、方向、机械零偏、关节限位和超时行为，并验证失联停机、急停与负载下的保持策略。

## 2026-12-22 构建产物

本次重新连接时六轴 TIMEOUT 均为 0。先用超时维护版将六轴临时值设为 2000，逐轴读回后恢复只读 v9。未发 SAVE。详见[超时寄存器记录](../docs/timeout-20261222.json)。重新上电须复查。

J2 工装面板还要核对本机保存的目标、区域、有效期及六轴起点。该检查位于上位机，独立工装固件没有接收区域，也不会校验本机文件。只读 v9 不接受工装命令。

| 版本 | 相对于工作区根目录的路径 | 能力 |
| --- | --- | --- |
| v9 | `build-micropivot-m6-ro/flash-v9/` | 只读 CAN、工具 RAM 参数和运动学预演 |
| v10 | `build-micropivot-m6-j2-fixture/unloaded-fixture-v10/` | 专用卸载工装 J2 试验，有真实动力输出，未在板验证 |
| v11 | `build-micropivot-m6-audit-TIMEOUT_SETUP/maintenance-v11/` | 六轴超时维护和只读检查，未烧录。此归档包早于重力估算字段 |
| v12 | `build-micropivot-m6-commission/commission-v12/` | API 9 兼容、显式超时 RAM 设置及 18 笔计时，已被 v13 替换 |
| v13 | `build-micropivot-m6-wrist/wrist-v13/` | 上电锁定、专用 J6 试验、19 笔查询计时，已烧录 |

版本号为调试签名清单编号，各版本是功能独立的构建。使用 `info` 核对实际程序身份。v9 应返回 can_readonly、api 9 和 actuation false，工装版应返回 j2_fixture、api 1 和 actuation true。未取得板上身份时不要由包名推定实际在运行的程序。工装版不能充当正常升级路径。刷写前先做好电源隔离、独立支撑与可恢复备份。

### 2026-12-22 晚间调试记录

换用 J-Link V9 后，在主控空闲时通过 AP0 读取程序，曾出现多个地址连续返回上次读取值的现象。现场确认电机动力隔离、独立支撑后，通过 AP2 临时开启 H723 的 D1/D3 调试时钟及 D1 休眠调试，SWD 频率 1 MHz，未复位或暂停主控。3 次核对 CPU、应用向量和清单后读出 1 MiB Flash，已将调试寄存器恢复原值。整片备份与上午 v9 烧录后文件逐字节一致，应用和清单与签名包一致。本次验证的是读取能力，未验证新探针的写入能力。

本机记录位于 `MCUMain/build/readings/jlink-59521599/verified-20261222-195133.json`，同目录保存本机备份。整片 Flash 含设备设置，避免随协议包分发。

[维护打包器](package_maintenance.py)对 H723、独立构建选项、USB 身份、CAN 配置、命令集、ELF 符号及加载段进行核对，使用项目现有开发密钥和 OTA20 库生成应用与清单，不访问设备。当前维护源码在 `m6 lift-audit` 回复中增加 `estimated_free_arm_nm`。解析历史维护包时该字段可能不存在。该字段使用[裸座静态载荷估算](../core/gravity.c)，不表示电机反馈或接触力。


## 构建 v12 联调版

在 Zephyr 工作区根目录执行。打包命令的输出目录须为新目录。此前 v12 的签名包保存在 `build-micropivot-m6-commission/commission-v12/`。

```bash
. .venv/bin/activate
west build -d build-micropivot-m6-commission -b fk723m1_zgt6/stm32h723xx MicroPivot-M6/MCUMain/firmware -- -DM6_COMMISSION=ON
.venv/bin/python MicroPivot-M6/MCUMain/firmware/package_maintenance.py build-micropivot-m6-commission build-micropivot-m6-commission/rebuild-v12 --commission --version 12
cmake --build build-micropivot-m6-commission --target m6_six_axis -j4
```

最后一行只构建六轴运动库。联调应用使用 `arm_can.c`，符号检查不允许混入上力、运动目标或单轴工装入口。

## 构建 v13 腕部调试版

该独立构建具有真实动力输出，禁止作为只读版本分发。以下命令只在工作区根目录构建及生成离线签名包，不操作设备。

```bash
. .venv/bin/activate
west build -d build-micropivot-m6-wrist -b fk723m1_zgt6/stm32h723xx MicroPivot-M6/MCUMain/firmware -- -DM6_COMMISSION=ON -DM6_WRIST=ON
.venv/bin/python MicroPivot-M6/MCUMain/firmware/package_wrist.py build-micropivot-m6-wrist build-micropivot-m6-wrist/rebuild-v13
```

打包目录需为未使用的目录。v13 只暴露专用 m6 shell，禁用 OTA 和通用 CAN shell。构建仍使用现有签名清单和引导。串口诊断、现场按住和停止验证见 [v13 现场说明](../docs/wrist-v13-zh.md)。
