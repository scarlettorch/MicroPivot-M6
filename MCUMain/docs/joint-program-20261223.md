# J1–J6 关节控制程序

**实机尚未完成六轴运动。** 18:54 [恢复的 J6 Wrist v13](j6-pd24-20261223.md) 经整片比对与 USB 复读，启动后锁定。新程序已在独立目录编译，没有刷入主控。电机隔离由现场人员报告，未复核重新供电后的驱动状态。

## 本机操作

在 MCUMain 目录运行。下列命令使用同一套 C 关节目标和六轴 MIT 控制代码，驱动 MuJoCo 模型，不访问串口或电机。

```bash
.venv/bin/python -m tools.six_loop --axis J2 --direction positive --return-home
.venv/bin/python -m tools.six_loop --sweep --return-home
.venv/bin/python -m tools.six_loop --joints -16 -57 33 -3 72 -53 --duration-ms 2000 --return-home
```

- `--axis` 选择 J1 到 J6。方向为 `positive` 或 `negative`。以保持结束时的反馈为基准，选中轴在 800 ms 内移动 ±0.15°，其余五轴保持各自参考角。J5 的电机反向由底层处理。
- `--sweep` 从相同的[存档起点](arm-after-fixture-20261223.json)分别测试 12 个方向。`--joints` 按 J1 到 J6 输入六个绝对角度，默认时长 6000 ms。省略 `--return-home` 时结束于请求目标。回位指回到存档起点。
- 无参数时复测[内收 16 mm、上抬 40 mm、偏航 40° 再返回](six-loop-20261223.md)。直上 40 mm 超出当时的可达范围。实测编码的[起步高度检查](arm-roundtrip-40-20261223.md)仍未通过。

## 验证结果

| 离线测试 | 结果 |
|---|---|
| 逐轴点动回位 | 12 组均完成，选中轴的仿真转角绝对值为 0.1527° 至 0.1532° |
| 六轴同时到位和回程 | 902 个控制周期，5412 个模拟回复，回到起始目标时最大关节误差约 0.0124° |
| [单次任务](../motor/test_session.c) | 模拟时钟和现场接口覆盖 12 个方向、整组、保持、许可丢失、启动太迟与停止确认 |
| [板端入口测试](../tests/test_joint_app.py) | 缺少现场接口时不调用控制循环，USB 拒绝运动请求 |

共通过 10 项 CTest、362 项 Python 测试和 11 项 Cortex-M3 QEMU 测试。模型以合成增益和零偏运行，板端实时性、机械交接、停机效果与实际电机响应仍未验证。

## H723 应用

[关节请求](../core/joint_program.h) → [独立工作线程](../firmware/src/joint_app.c) → [5 ms 任务调度](../motor/joint_worker.c) → [会话](../motor/session.c) → [FDCAN2](../firmware/src/h723_can.c)。每次上电仅处理一次本地任务。整组许可与逐轴许可互斥，运动期间需要持续按住本地启动控件。主机仿真的跨段返回不会触发板端自动往返。

已生成 [zephyr.elf](../build/joint-program-20261223/zephyr/zephyr.elf)。[链接符号](../build/joint-symbols.log)包含关节请求、控制循环、CAN 对齐和停车观察。USB 仅提供 `m6 info`。当前 [m6_local_joint_job](../firmware/src/joint_app.h) 没有现场实现，默认返回失败，应用报告 `site_unavailable`，不启动 FDCAN2 事务。

主控图纸中 U16 和 U17 共用 POWER、GND、CANL、CANH，未查到驱动动力抑制及反馈、独立防坠和停机信号的指定引脚。扩展排针上的实物接线未知。现场集成仍缺这些信号对应的[回调](../motor/session.h)、本地操作输入、验证过的六轴增益与前馈参数。仿真输入只编入主机测试库。当前镜像不能用于实机点动。

在 MCUMain 目录执行以下命令可重新编译，不连接主板。

```bash
source ../../.venv/bin/activate
west build -d build/joint-program-20261223 -b fk723m1_zgt6/stm32h723xx firmware -- -DM6_JOINT_PROGRAM=ON
```
