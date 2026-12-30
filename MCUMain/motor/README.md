# 达妙六轴适配

[MIT 六轴控制库](../docs/six-axis-mit-zh.md)新增 [整组校验与编码](six_axis.c)、[分轴收发与错误处理](group_io.c)、[停机状态复核](retention.c)及[专用 H723 收发层](../firmware/src/h723_can.c)。后者只在单独的静态库目标中使用，不会改变 v9 的 CAN 能力。下文的位置速度接口仍仅供离线验证。

`dm.c` 是无 I/O 的经典 CAN 帧编解码层。Zephyr 工程编译它，当前固件的虚拟控制循环没有连接 CAN。这里没有使能、写寄存器、校零、保存参数或发送帧的入口。

在 `MicroPivot-M6/MCUMain` 下运行以下命令即可离线验证。

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

- `test_dm` 覆盖参数帧、迟到回包、ID、状态、量程、温度、过流故障、方向、零偏和成组编码失败时的输出一致性。
- `test_dm_control` 将六轴合成反馈送入 `m6_step`，检查 USB 命令层返回的扭矩和电流缺失标记，再将控制器的关节目标编码为六个位置速度帧。
- CMake 直接编译工作区 [VectorSpin 的编解码器](../../../VectorSpin/src/damiao_protocol.c)，不引入其驱动代码。单独复制工程时需带上 `damiao_protocol.c` 和 `.h`。可用 `-DM6_DM_CODEC_DIR=/path/to/src` 覆盖目录，本工作区的 `VectorStep/src` 也有相同实现。

## 轴号与标定

下表沿用 [参考固件的注册表](../../temp/lingjun_robot/firmware/app/src/l2_motor/motor_registry.c)。型号匹配 `step/` 中的两个单机文件。实际 CAN ID、Master ID、安装方向、零位和限位仍需逐轴核实。

| 关节 | 型号 | 预期 CAN ID | 参考方向 | 内部减速比 |
| --- | --- | --- | --- | --- |
| J1–J3 | DM-J4340P-2EC V1.1 | 1、2、3 | +、+、+ | 40 |
| J4–J6 | DM-J4310-2EC V1.1 | 4、5、6 | +、−、+ | 10 |

默认 Master ID 为 0，反馈首字节只有低四位可区分电机，本实现限定电机地址为 1–15 且不重复。地址配置可单独参考 [mcu_main 的达妙 ID 工程](../../../mcu_main/README.md)。普通 `mcu_comm` 的 VectorStep 代理报文与达妙原生帧格式不同。

从 `m6_dm_reference` 复制六轴配置时，量程、速度上限、控制模式和超时为空，`zero_pm` 为 NAN。初始状态无法编码位置指令。后续接入可按以下顺序处理。

1. 逐轴串行查询寄存器，先核对 MST_ID、ESC_ID、Gr、CTRL_MODE 和 TIMEOUT，再从 0x15–0x17 读取 PMAX、VMAX、TMAX 填入 `mapping`。映射上限与电机额定值用途不同。通过 `m6_dm_query` 生成请求，用 `m6_dm_read_reply` 核对回包和读取原始数值。0x14 及以上的受支持寄存器需用 `dm_bits_float` 转换。
2. 电机静止时，用已确认的关节姿态 `q_ref` 与同一时刻控制器位置 `pm_ref`（0x50）配对，取 `zero_pm = pm_ref - sign * q_ref`。0x51 是输出轴编码器读数，需单独核对装配零位、圈数和方向。直接连接时，位置换算为 `q = sign * (pm - zero_pm)`，单位 rad。控制器已使用内部减速比。没有自动解绕，重启后需重新确认参照。
3. 状态查询使用 SDK 的 `0x7ff / ID 00 CC 00`。只将经典 CAN 标准数据帧交给适配层。用 `m6_dm_feedback` 读取传感器值与原始状态码。返回成功仅代表解码完成，仍须检查 `motor.state`（0 失能、1 使能、其他按异常处理）。位置映射饱和或未标定时 `q_rad` 为 NAN。与参数应答无法区分的失能包会丢弃。超时、故障和失效数据均不能沿用上次角度继续控制。
4. 位置速度模式使用 `0x100 + ID`，数据为两个小端 float，分别代表目标位置和正的速度上限。将实测模式、非零通信超时、经验证的 `speed_cap` 和标定结果填入后，`m6_dm_positions` 依据 [共用关节限位](../model/m6_geometry.h) 检查所有轴，再一次性返回六帧。调用失败时不得发送旧缓冲区。此接口只做离线编码，无法保证物理总线上的原子执行。

## 电流与碰撞

达妙标准反馈包括位置、角速度、扭矩、MOS 和电机温度。12 位 T 表示 Nm。默认 `estimated_a` 为 NAN，只有提供单轴标定后的 `kt`（输出端 Nm/A）才返回沿关节正方向的等效电流估计。Imax 寄存器表示驱动板最大电流，不能用于直接读取实时相电流。真实电流传感器缺失时，`m6_step` 的电流参数应传 NULL。模拟器另用额定值比率演示电流阈值，不能直接拿来设置实机碰撞保护。

正式接入前仍需实测六轴反馈时效、总线故障处理和控制周期，验证电机超时与停机、掉电保护的配合，并针对不同末端的自重、载荷和加速度实测碰撞阈值。

## 本地协议依据

- `damiao/damiao/电机产品/关节电机/` 下 J4340P-2EC V1.1 说明书 V1.4 和 J4310-2EC V1.1 说明书 V1.3，均为 2026-09-14 版，参见反馈帧、位置速度模式、读取参数与寄存器表。
- [厂商 SDK 的 refresh_motor_status](../../../damiao/damiao/SDK/电机SDK/Python例程/u2canfd/damiao.py)。
- [参考固件的 pm 与输出轴位置配对逻辑](../../temp/lingjun_robot/firmware/app/src/l2_motor/motor_bus.c)。

## J2 工装测试的专用路径

[fixture.c](fixture.c) 仅在专用工装固件和本地单元测试中编译。它通过现有 MIT 编码器生成固定参数的单轴测试帧，同时检查模式、PM/XOUT、变化量和反馈。实际 CAN 发送位于 [arm_can.c](../firmware/src/arm_can.c) 的 M6_J2_FIXTURE 条件分支。只读、维护与虚拟控制器均不链接该使能路径。该实验构建尚未通过板上验证，使用边界见[联调说明](../docs/commissioning-zh.md)。
