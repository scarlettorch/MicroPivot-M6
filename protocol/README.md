# MicroPivot-M6 上下位机联调协议

[离线单页手册](index.html)　｜　**联调包 2026-12-29 · 第 25 版**　｜　H723 桌面 POS_VEL · mcu_comm v2 · control-v1

## 从这里开始联调

**接入顺序为枚举 → 握手 → 读取状态和配置 → 核对解算 → 规划 → 单独授权执行 → 查询结果。** 首次连通可只做前四步。新 PC 客户端使用第二个 USB CDC，第一口保留 Shell。本文按 2026-12-29 工作区源码整理，板上能力以本次握手为准。线路上的应用版本仍为 1。r22 起自定义限位包含端点，r23 增加运行中关节越界的任务详情。r24 支持从模型范围外的失能静止起点直达有效的 Flash 复位角，并在 `STATE` 反馈失败时补充扫描错误。r25 新增只读 `SOLVE_TOOL` 和固定目标的电机侧到位条件 `done_pm_deg`。用 `HELLO.data.desk_rev` 区分版本。

| 要做的事 | 对照资料 |
| --- | --- |
| 解析 USB、验证 CRC 和 MASTER 标志 | [03 · 帧格式](03-mcu-comm.md) · [离线编解码器](examples/frame-codec.py) |
| 开发桌面客户端、查时序和限制 | [05 · 桌面 USB 实现](05-desk-usb.md) · [桌面请求 Schema](desk-v1.schema.json) |
| 对照 23 个操作的字段 | [4 个关节配置示例](examples/joint-config-v1.json) · [37 组 C 分发器离线回包](examples/desk-v1.json) · [末端目录](tool-catalog.json) |
| 临时末端试算 | [4 组 r25 主控解算结果](examples/solve-tool-r25.json) · 不改当前工具、无执行令牌 |
| 处理不可达目标 | [J4 受限、保留位置并复查两个候选](examples/desk-reach-r22.json) · 选择后重新 PLAN，禁止自动替换目标 |
| 比较模拟端和硬件端 | [04 · 通用控制协议](04-control-v1.md) · [完整草案 Schema](control-v1.schema.json) |

**本轮可验收的范围**　裸座的任务协议、吸盘和探针的参数同步、读回、FK、IK 和规划。当前桌面执行器在初次对齐时要求裸座变换，非裸末端会返回 `PLAN.data.preview_only=true`，`ENABLE` 报 `tool_unsupported`。本轮请将带末端联调停在规划回读。上位机换头采样、校准和后续执行的具体限制见 [05](05-desk-usb.md)。

**卡在 aux_stop 或只预览**　先查 `STATE.aux_state`。触点断开为 `open`，已闭合但锁存未确认是 `ack_required`。现场确认已释放、六轴失能并停稳后，显式发 `CLEAR_FAULT`。清除成功时正常显示 `LOCKED`，可以预览。只发 IK 或 PLAN 不会运动。人工确认后发 ENABLE，复查 STATE 为 READY，再执行刚确认的计划。详见 [排查步骤与两段实测](05-desk-usb.md)。

## 一次会话的最短流程

| 阶段 | PC 发什么 | 按什么判断 |
| --- | --- | --- |
| 发现 | 打开 `-if02`，广播空载荷 `ENUM_REQUEST` | 从 `ENUM_RESPONSE` 取节点 ID，设备类型 2。应用帧改为单播，PC 始终为 MASTER |
| 握手 | `HELLO`，不带 session | 核对 `device=MicroPivot-M6`、`source=hardware`、`profile=desk-posvel`、`axes=6`，保存响应顶层 session、data.ops 和 data.kinds |
| 只读 | `STATE`、`AXIS`、`GET_TOOL`、`GET_ZONE` | 读实时角度、驱动状态、工具和区域版本。工具类型与实物、工位与本地配置都要一致 |
| 试算工具 | `SOLVE_TOOL` | 提交临时工具描述和基座系 TCP 位姿，核对 `end_tcp`。不会换头或生成计划 |
| 换头 | 物理对接并确认失能静止后，`GET_TOOL → SET_TOOL → GET_TOOL → STATE` | `expected_rev` 取自读回，成功后版本加 1。核对完整工具对象、类型和 TCP，丢弃旧预览和计划 |
| 坐标 | `FK`、`IK`、可选 `REACHABILITY`、`PLAN` | `MOVEJ` 给六轴绝对角，`MOVEP` 给工作点基座位姿。检查 `end_deg`、`end_tcp`、版本和时长。到这里未发运动指令 |
| 裸座执行 | 人工确认后 `ENABLE → STATE (READY) → EXECUTE`，期间按期发 `HEARTBEAT` 并轮询 `TASK` | `ACCEPTED` 仅表示受理，等待 `DONE` 后核对 `STATE`。到位后继续保持，下一目标需重新 `PLAN → ENABLE → EXECUTE` |
| 结束或异常 | 保持时 `DISABLE`，中途 `STOP` 或 `ESTOP`，故障排除后显式 `CLEAR_FAULT` | 等待有效的 `STATE` 及任务终态。确认失能要看 `enabled=false` 和六个 `drive_state=0`，连续停稳另查 `stop_state` |

**时序速查**　每帧最多 1024 字节 JSON。建议请求号从 1 开始严格递增。应用心跳 250 ms，执行许可 2000 ms，建议回复超时 3000 ms。会话空闲 30 秒，计划有效 30 秒。新握手会重置任务查询历史。丢失执行回执时，先在原会话按 `execute_id` 查询，禁止自动补发动作。

**单位速查**　J1 至 J6 为度。TCP 为 `[X,Y,Z,Rx,Ry,Rz]`，单位为 mm 和度，固定轴旋转 `Rz × Ry × Rx`。`STATE.tcp`、`FK.tcp` 和规划位姿用基座系，`tool.tcp` 用快换座外参考面局部系。协议用 `duration_s` 秒，PC 脚本的 `--ms` 用毫秒。

## r15、r16 与当前桌面实现

- USB 帧和命令字保持兼容。r15 工具对象只有 `id/tcp/mass_g`，新版 `descriptor-v1` 还要求 `type/height_mm/center_mm/radius_mm`。旧三字段请求在当前固件会返回 `arguments`。先查 `HELLO` 回包的 `data.tool_contract` 和 `data.ops`，不能仅凭 `v=1` 认定支持换头。
- r18 桌面版新增 `REACHABILITY`。精确目标未通过时，PC 可按位置和角度容差获取最多 3 个备选点。由人选择后重新规划。新增 `aux_state` 和 `preview_only`，MOVEP 会依次检查多组逆解。
- r17 保留 r16 的七字段对象，补充了桌面专用 Schema、硬件握手示例、轮询时序和失败回包。桌面采用 `MOVEJ/MOVEP`，无 `MOVEL`、`SET_ZONE`、`SUBSCRIBE` 或任务推送。仿真样例中的事件和时间参数只适用于仿真。
- MCU 重启默认 `tool_rev=1`、`bare`，不会识别实际挂着的末端。每次重连先读回。换头检测、快换锁控制、吸盘开关、探针触发及独立校准命令均未在当前桌面协议中声明。

## 离线验收

解压后在 `protocol/` 执行下列命令，均不打开串口。前三条只需 Python 3.10+ 标准库，最后一条另需支持 Draft 2020-12 的 `jsonschema`。

```sh
python3 examples/frame-codec.py --self-test
python3 examples/check-desk.py
python3 examples/check.py
python3 examples/check.py --schema
```

[桌面对话](examples/desk-v1.json) 中的序号 1–7 覆盖握手和读取，8–16 覆盖裸座任务与保持释放，17–29 覆盖吸盘、探针、旧版本和失效计划，30–33 覆盖停止和清故障回包，34–37 恢复裸座并查询精确点与附近解。底层 I/O 与任务进度为模拟值，不能据此推断实际速度、停机行为或机械精度。**不可将样例整段发送给实机。**

联调反馈请附上固件握手、接口号、请求与原始回包、实测起点、工具和工位版本。遇到执行异常还需保留 `EXECUTE.id`、`task_id`、最后一次 `TASK` 和 `STATE`。共享日志前去除现场敏感信息。

## 历史镜像和虚拟端

下文为旧接口和仿真资料。原生桌面版按前面的流程接入。

**v12 联调扩展**　新产品名为 `MicroPivot-M6 Commission`，`info.firmware` 为 `commission-v12`。保留 API 9 的查询、工具和预演功能。另有专用的 TIMEOUT 检查、失能时临时配置及六轴总线计时。普通上位机连接时不自动改写设置。详见 [USB 协议第 7 节](01-usb-v9.md)。

**历史 v13 腕部版**　USB 产品为 `MicroPivot-M6 Wrist`，仍返回 API 9，`info.actuation=true`。驱动输出仅供本机 J6 卸载面板，网页保留实机监看和预演。仅支持只读版的客户端应在 `info` 后退出。见 [USB 协议第 8 节](01-usb-v9.md) 和 [实测应答](examples/wrist-v13.json)。

**J6 双编码器记录**　17:17 更新的试验版返回 `wrist_encoding=nearest-p-pd24-v1`。见 [17:20 原位保持的实测应答](examples/wrist-pd24-hold.json)和 [USB 协议第 8.2 节](01-usb-v9.md)。该版本在完整记录中提供每周期 PM，往返检查要求 PM 和 XOUT 两路都出现去程和回程。

**J6 现场观测**　见 [USB 协议第 8.4 节](01-usb-v9.md)。同机上位机通过 [只读示例](examples/j6-read.py) 获取实际输出角、量化目标和转矩。需要现场面板和支持 `wrist_live` 的固件。试验过程中不争用串口。

**上位机快速联调**　在解压后的 `protocol` 目录运行 `python3 examples/usb-v13-check.py`，默认离线验证[随包实机报文](examples/usb-v13-check.json)。核对端口后，装有 `pyserial` 的 Linux 主机可用 `python3 examples/usb-v13-check.py --port /dev/ttyACM0` 独占已登记的主控，读取反馈并预演定姿上抬 1 mm。两种模式均输出 JSON。[检查脚本](examples/usb-v13-check.py)不会解锁、改写参数或执行运动。详见 [USB 协议第 8.3 节](01-usb-v9.md)。

**v13 可选记录接口**　样机已于 12 月 23 日 10:55 刷入，见[启动与空记录实测](examples/wrist-trace-boot.json)。仅在 `info.wrist_trace=true` 且试验结束、已确认失能后可用。详见 [USB 协议第 8.2 节](01-usb-v9.md)。

**v1 虚拟联调**　[控制流程](04-control-v1.md)已有内存模拟实现，可以用[三段慢动作完整通信记录](examples/control-v1-virtual.json)调试上位机。包含一次规划拒绝、三次虚拟执行、心跳、状态订阅与终态对账。全程不连接硬件。

**六轴自动验证**　实机镜像的 [HTTP 接口](02-host-and-sim.md)新增只读 POST /verify-arm。见[实测摘要](examples/verify-arm.json)，不会启动电机。

**定姿上抬**　[HTTP 检查与示例](02-host-and-sim.md)说明如何识别末点有解但直线失败。主机返回的几何结果不授权任何运动。

**v13 诊断更新**　检查 `info.bench_feedback_detail`，按 [USB 协议第 8.1 节](01-usb-v9.md) 解析失败读数。附[旧版实机故障和新版离线注入样例](examples/wrist-feedback.json)。

**单轴维修**　[HTTP 接口](02-host-and-sim.md)新增单轴反馈和独立仿真。实机端口 8766 只接受单轴查询，8767 提供虚拟保持、点动、停止和失能。附[实机反馈与仿真动作样例](examples/axis-debug.json)。

### 只读版与 v12 的串口联调

1. 确认 USB 产品名为 `MicroPivot-M6 Read Only` 或 `MicroPivot-M6 Commission`。J-Link 也可能占用 `ttyACM0`，不要按端口序号猜测设备。实机网页服务和直接串口客户端只能选一个占用端口。
2. 使用 115200、8N1。先发送 `m6 info` 加一个回车，逐条读取单行 JSON。核对 `ok=true`、`source="can_readonly"`、`api=9` 和 `actuation=false`。来源或版本不符就停止套用本协议。
3. 发送 `m6 state`。显示 `q_deg` 和 `tcp`，保留 `current_a=null`。发送 `m6 tool-info` 核对实际工具。反馈异常、工具不符或已失联时，不沿用旧读数。
4. 六轴失能静止后，可发送 `m6 lift-plan`，检查 `actuation=false`、`start_tcp` 和 `end_tcp`。这一步仅对固定朝向上移 5 mm 做预演。上述操作全程无需解锁。

### 旧接口参考文件

| 入口 | 状态与用途 |
| --- | --- |
| [01 · 实机 USB v9](01-usb-v9.md) | 已实现，含全部文本指令、字段、错误、换头时序 |
| [02 · 本机 HTTP 与回环](02-host-and-sim.md) | 已实现，含数字孪生、区域预演和仿真运动 |
| [USB 报文](examples/usb-v9.json) · [回环记录](examples/loopback.json) | 实机采集、重组、构造样例均有标记。包含失败回包 |
| [草案报文](examples/control-v1.json) · [请求 Schema](control-v1.schema.json) | 仅供离线开发和一致性测试，含应拒绝的用例 |

在本目录执行 `python3 examples/check.py` 即可校验示例与帧测试向量。若环境有 Python 的 `jsonschema` 包，加 `--schema` 可用 JSON Schema 2020-12 校验草案请求。**不要把样例文件逐行发给机械臂**，其中含不同状态下的独立用例。

### 三个容易混淆的地方

- 现有固件的 API 9、公共帧版本 2、应用协议版本 1 各自编号。v9 接收 ASCII 命令，不能向它试发二进制帧。
- v9 的 `estop` 只锁定工具参数写入。上位机软件按钮、几何预演和通信超时均不能替代独立的现场防护。模型 Z 值不能判定工具是否接触支撑。
- 实机 `state` 由 MCU 返回。HTTP `/state` 还会加入上位机缓存和投影字段。只要顶层 `ok=false` 就按失败处理，不能用上一次的成功结果代替。

### 历史版与回环验收清单

| 用例 | 应观察到的结果 |
| --- | --- |
| v13 的 `wrist_phase=fault`、`reason=response_unresolved`，且六轴反馈均失能 | 显示 J6 往返响应不足，禁止实机执行。即使逆解和预演成功也保留故障 |
| v9 识别、串口首行为空、回复被拆成数段 | 忽略空行，收齐 LF 后再解析并核对来源。设备错误时不继续 |
| `axis 5` 和 `state` | 已按关节方向换算，J5 不重复反号。电流缺失显示“不可用” |
| 工具偏移为 [1,0,80]、无有效工具写入权限 | 前者向量超长，后者锁定。可分别使用离线用例测试。无写入权限时固件优先返回 estop |
| HTTP 规划终点有解、直线失败 | 仍能查看候选解，明确提示直线失败，不自动改走关节路径 |
| 禁入区覆盖活动连杆 | `/trace` 可能返回顶层 ok=true 和 check.ok=false。显示受限位置，不放行 |
| 回环运动中再次请求运动 | 收到 busy，首段继续，第二条未排队 |
| 草案端缺少动力能力或配置版本过期 | 分别显示 unsupported、stale_config。不能把预演、受理或心跳当成完成 |

联调反馈建议附上所用接口、固件身份、工具参数、原始请求及完整回包、预期行为、实际结果和时间。分享前去除本机路径、设备序列号和现场敏感数据。
