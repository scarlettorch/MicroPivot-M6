# MicroPivot-M6 实机 USB 协议 v9

[协议目录](README.md) · [可供解析测试的报文](examples/usb-v9.json)

适用于 H723 的 `MicroPivot-M6 Read Only` 固件。上位机能读取真实六轴反馈、更新 MCU 内存中的工具参数、提交末端位姿做逆解和直线预演。**v9 没有六轴运动、使能、制动、换头机构驱动或电机参数写入接口。** `estop` 只锁定工具参数写入。成功预演不会排队或执行运动。

新产品 `MicroPivot-M6 Commission` 仍使用 API 9，额外功能按第 7 节独立识别。主控软件锁在锁定状态下也允许专用的 TIMEOUT 维护命令，`estop` 不承担独立停机功能。

遇到 `MicroPivot-M6 Wrist` 或 `info.actuation=true` 时先查看第 8 节。禁止按只读固件自动接管。

## 1. 建立会话

1. 独占 USB CDC ACM 端口并置 DTR 有效。参考客户端使用 115200、8N1、无流控。开发板 VID/PID 为 `2FE3:000D`，多个构建共用，需用 `info` 核对固件。
2. 发送 ASCII 文本 `m6 <子命令> [参数...]`。命令区分大小写，使用小写、单个空格、十进制有限数和小数点。下文方括号表示可选参数。每条命令含 `m6 ` 最多 254 字节，另加一个 CR（`0x0D`）。固件也接受 LF。示例里的 `\r`、`\n` 表示实际控制字符。
3. 等待单行 JSON 对象，以 LF 截止，允许前面有 CR。打开 DTR 时可能有空行。无回显、无主动推送、无请求序号、无采样时间戳。**同一时间只发一条请求**，收齐并核对回复后再发下一条。

```text
→ m6 info\r
← {"ok":true,"source":"can_readonly","bitrate":1000000,"api":9,"actuation":false,"bus_error":0,"estop":true,"heartbeat_ms":750}\r\n
```

基础 v9 命令的成功回复均有 `ok: true` 和 `source: "can_readonly"`。下文只列其余字段。失败回复有 `ok: false` 和字符串 `error`，不带 `source`。扩展命令的来源和错误格式见第 7、8 节。按字段名和 JSON 类型解析，浮点数可能以整数或指数形式输出。

| `m6 info` 字段 | 类型 | 含义 |
| --- | --- | --- |
| `api`、`actuation` | 整数、布尔 | 分别为 `9`、`false`。缺失、不同或来源不符时不能按本协议继续 |
| `bitrate` | 整数 | 电机侧经典 CAN 速率，1 000 000 bit/s |
| `bus_error` | 整数 | CAN 初始化或发送的错误码。0 表示未记录此类错误，六轴在线情况另查 `axis` 或 `state` |
| `estop`、`heartbeat_ms` | 布尔、整数 | 工具写入是否锁定、每次解锁或续期的有效期 750 ms |

`info` 不访问电机。常规只读联调顺序为 `info` → `axis 1` 至 `axis 6` → `tool-info` → `state`，之后按需轮询 `state`。这里和下文省略的 `m6 ` 前缀在串口上必须发送。

参考客户端每次写超时 1 s，每次读行超时 3 s、上限 1024 字节，最多跳过两个前导空行。半帧、超时、无效 JSON 或回复结构与请求不匹配时，结束本次会话。重新连接后先核对身份、锁和工具状态。写入超时后结果未知，避免自动重发。

## 2. 角度、坐标与反馈

- 关节数组固定按 J1 至 J6 排列。模型零位为机械臂直立，关节局部正向轴依次为 `+Z, −Y, +Y, +Z, +Y, +Z`。规划软件范围依次为 ±180°、±75°、±120°、±180°、±90°、±180°。
- 位姿为六个数 `[x,y,z,rx,ry,rz]`，前三项单位 mm，后三项为固定轴 XYZ 欧拉角，单位 °。按列向量计算，旋转矩阵为 `Rz(rz) × Ry(ry) × Rx(rx)`。等价姿态可有不同角度表示，核对朝向时可比较旋转矩阵。
- 基座原点是 J1 轴线与底座安装面的交点。顶层 `tcp`、规划目标和起终点位姿均在基座系表达。嵌套的 `tool.tcp` 在裸快换座外侧安装面中心表达。`T基座→TCP = T基座→快换座 × T快换座→TCP`。顶层 Z 是模型高度，不能当作实际离地间隙。

### `m6 state` 读取六轴

以下是实机记录的一次解码结果。六轴依次采样，各轴采样时刻有差异。任一轴读取失败，整次查询返回错误。

```json
{"ok":true,"source":"can_readonly","mode":"readonly","q_deg":[0.75199,-46.96196,75.8869,2.5616,58.93467,-55.63395],"tcp":[175.51222,5.96388,11.301,177.29193,0.75519,-124.98805],"tool_mm":0.0,"tool":{"id":0,"tcp":[0,0,0,0,0,0],"mass_g":null},"velocity_rad_s":[-0.00244,-0.00244,-0.00244,0.02198,-0.00733,-0.00733],"effort_nm":[0.06154,-0.00684,-0.03419,-0.00244,0.00244,0.00244],"current_a":null,"current_source":"none","drive_state":[0,0,0,0,0,0],"estop":true}
```

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `mode`、`estop` | 字符串、布尔 | 固定 `"readonly"`，以及回复时的工具写入锁状态 |
| `q_deg` | 6 个数 | 输出编码器得到的关节角，° |
| `tcp` | 6 个数 | 用本次关节角和当前工具正解得到的工作点位姿 |
| `tool`、`tool_mm` | 对象、数 | 工具记录及平移向量长度，mm。详见第 3 节 |
| `velocity_rad_s`、`effort_nm` | 各 6 个数 | 已转换至关节正方向的角速度 rad/s、反馈转矩 N·m |
| `drive_state` | 6 个整数 | 驱动器状态码，0 表示失能。非零时保留原码，不满足失能条件 |
| `current_a`、`current_source` | null、字符串 | 固定为 `null`、`"none"`。没有实测电流，不能将缺失值填成 0 或把转矩当作电流 |

USB 的 `state` 不含 `api`、`axes`、`target_deg` 或网页端的误差统计。应用需要轴配置和温度时单独请求 `axis`。

### `m6 axis N` 读取单轴

`N` 为单个数字 1 至 6。每次刷新该轴完整配置、位置和反馈。`state` 首次读取缺失的配置，随后复用配置缓存，每次重新读 XOUT 和反馈。

```text
→ m6 axis 5\r
← {"ok":true,"source":"can_readonly","id":5,"sign":-1,"master":0,"mode_id":1,"timeout_ticks":2000,"ratio":10,"pvt_max":[12.5,30,10],"pm_rad":-1.0395465,"xout_rad":-1.0285077,"q_deg":58.92915,"velocity_rad_s":0.0073261,"effort_nm":0.0024424,"current_a":null,"drive_state":0,"mos_c":26,"motor_c":24}
```

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `id`、`master`、`sign` | 整数 | 电机 ID 1–6、反馈 CAN ID 0、方向符号。仅 J5 为 −1，其余为 +1 |
| `mode_id`、`ratio` | 整数、数 | 驱动模式编号（实测 1 为 MIT）及减速比 |
| `timeout_ticks` | 整数 | 电机 TIMEOUT 寄存器，每计数 50 µs。2000 对应 100 ms，0 表示未启用。易失设置在电机重新上电后需逐轴复读 |
| `pvt_max` | 3 个数 | 位置、速度、转矩报文映射范围，依次为 rad、rad/s、N·m，不能当作运动限值 |
| `pm_rad`、`xout_rad` | 数 | 驱动器坐标下的控制位置 PM 和输出编码器位置 XOUT，rad |
| `q_deg`、`velocity_rad_s`、`effort_nm` | 数 | 与 `state` 相同的量，每项仅返回此轴的单值 |
| `drive_state`、`current_a` | 整数、null | 单轴状态码及不可用的电流 |
| `mos_c`、`motor_c` | 整数 | 功率管和电机温度，°C |

`q_deg = sign × remainder(xout_rad, 2π) × 180 / π`，按单圈归一化，不累计跨圈。上位机无需再除以减速比或对 J5 再次反号。方向与零位取自当前模型，报文不包含现场标定结果。

## 3. 快换工具与软件锁

上位机完成工具识别后提交参数。MCU 重启时恢复裸快换座和锁定状态。工具写入只更新 RAM 中的整份记录及运动学模型。重新锁定会保留该记录。

| 请求 | 固件行为 | 成功回复的其他字段 |
| --- | --- | --- |
| `m6 tool-info` | 从 RAM 读当前工具，无需查询电机 | `tool`、`tool_um` |
| `m6 reset-estop` | 仅锁定时可用。重新读取六轴，全部 `drive_state=0` 才解锁 | `estop=false` |
| `m6 heartbeat` | 仅在解锁有效期内续期 | `heartbeat_ms=750` |
| `m6 tool z` | 沿安装面局部 +Z 设置 0–80 mm。ID 和其他五个分量归零，质量恢复未知。`tool 0` 恢复裸座 | `tool`、`tool_um` |
| `m6 tool id x y z rx ry rz [mass_g]` | 设置完整工具。写入前和提交前均检查解锁状态 | `tool`、`tool_um` |
| `m6 estop` | 立即锁定，可重复，无 CAN 写入 | `estop=true` |

两种 `tool` 写入均要求六轴报告失能，且各轴角速度绝对值 ≤ 0.05 rad/s。有效期从 MCU 成功解锁或处理有效心跳起算 750 ms。普通查询、写工具和 USB 连接本身均不续期。到期自动锁定，过期心跳无法解锁。这个时间与驱动器的 `timeout_ticks`、串口读写超时相互独立。

工具对象含整数 `id`（0–65535）、六个数的 `tcp` 和质量 `mass_g`。要求 `z ≥ 0`、`√(x²+y²+z²) ≤ 80 mm`、各安装角在 ±180° 内。质量为非负克数，仅作记录。未知时省略最后一个参数，回复中为 `null`。`tool_um` 是平移向量长度换成 μm 后四舍五入得到的整数，偏心工具的长度可大于 z。

以下示例用虚构的 42 号工具，展示已解锁情况下的写入回执。

```text
→ m6 tool 42 3 -2 34 0 15 25 75\r
← {"ok":true,"source":"can_readonly","tool":{"id":42,"tcp":[3,-2,34,0,15,25],"mass_g":75},"tool_um":34191}
```

换头时先读 `info`、`state`。手动解锁后，在有效期内写入工具，必要时用 `heartbeat` 续期。收到成功回复后用 `tool-info` 和 `state` 核对完整记录及正解，最后用 `estop` 锁定。通信失败后重新读回确认。仅查看工具或预演位姿时可一直保持锁定。

## 4. 逆解与路径预演

三条命令都重新读六轴，以当次关节角为起点。要求六轴失能、各轴角速度绝对值 ≤ 0.05 rad/s，且起点在模型范围内。成功回复都有 `actuation=false` 和六个数的 `start_deg`。

| 请求 | 计算方式 | 其他回复字段 |
| --- | --- | --- |
| `m6 solutions x y z rx ry rz` | 求指定末端位姿的关节解，按距起点的关节欧氏距离升序排列 | `solutions_deg` 为 1–8 组关节角，每组 6 个数，° |
| `m6 plan-line x y z rx ry rz` | TCP 直线插值，朝向沿最短旋转插值，逐段求连续关节解 | `end_deg`、`start_tcp`、`end_tcp`、`duration_s`、`segments` |
| `m6 lift-plan` | 保持当前朝向，沿基座 +Z 预演 5 mm，固定 3 s | 同 `plan-line` |

前两条必须传齐六个数，XYZ 各分量绝对值 ≤ 10000 mm，角度各分量绝对值 ≤ 360°。这是输入校验范围。若要保持朝向，可把最近一次 `state.tcp` 的后三项填到目标中。若要斜向到达，填入所需的绝对姿态。USB 不直接接收倾角、接近距离、候选解编号或指定时长。

```text
→ m6 solutions 175.48219 6.01843 16.21884 177.2892 0.74986 -124.97115\r
→ m6 plan-line 175.48219 6.01843 16.21884 177.2892 0.74986 -124.97115\r
```

上面是两次独立请求，需分别等待回复。逆解成功只说明找到候选终点。直线预演独立求解，可能得到不同的关节终点或失败。路径结果不含碰撞、支撑接触或工作区检查。

`end_deg` 为六个关节角，`start_tcp` 和 `end_tcp` 为起点、终点正解，各 6 个数。`segments` 为分段数（整数 1–128），不含逐点轨迹。`duration_s` 为规划秒数，普通直线按估计最短时间向上取整到毫秒，上限 120 s。以下为一次实机预演的解码结果。

```text
→ m6 lift-plan\r
← {"ok":true,"source":"can_readonly","actuation":false,"start_deg":[0.75146,-46.97194,75.88158,2.55586,58.92888,-55.6418],"end_deg":[0.75146,-45.40457,75.81892,2.5138,60.5573,-55.55834],"start_tcp":[175.52042,5.95393,11.27932,177.29585,0.75219,-124.97779],"end_tcp":[175.52034,5.95393,16.27933,177.29587,0.7522,-124.97781],"duration_s":3.0,"segments":3}
```

## 5. CAN 查询计时

`m6 bench-fast` 每轮读取 6 次驱动反馈，依据初始 PM 和 XOUT 及反馈位置变化估算关节角。`m6 bench-full` 每轮另读 6 次 XOUT。两者均要求工具写入锁定、各轴失能且角速度绝对值 ≤ 0.05 rad/s、MIT 模式、`timeout_ticks=2000`，并能通过 5 mm 虚拟抬升预演。

每次命令连续运行 120 轮，期间占用串口命令处理线程，约 0.6 s 后一次性回复。统计包含 CAN 读取、正解与虚拟轨迹采样计算，不含初始预检、等待下一周期或 USB 往返。

| 成功回复字段 | 类型与含义 |
| --- | --- |
| `reads_per_cycle`、`cycles`、`budget_us` | 整数，每轮查询 6 或 12 次，共 120 轮，预算 5000 µs |
| `min_us`、`mean_us`、`max_us`、`overruns` | 整数，最小、平均、最大耗时（µs）以及耗时 ≥ 预算的轮数 |
| `max_delta_deg` | 数，各轴相对起点的最大绝对角偏差，° |
| `measured_tcp`、`virtual_tcp` | 各 6 个数，最后一轮反馈和虚拟路径终点的基座系位姿 |

## 6. 错误处理

```text
→ m6 tool 50\r
← {"ok":false,"error":"estop"}
```

| `error` | 含义与附加字段 |
| --- | --- |
| `starting` | 主控通信尚未就绪 |
| `readonly` | 未识别或未开放的子命令、部分参数格式错误。示例为 `axis 7` |
| `arguments`、`number` | 参数数量不符或规划参数无法解析、非有限、超出输入范围 |
| `can_read` | 读取失败，附整数 `id`、`reg`、`rc`。见下方说明 |
| `estop`、`not_latched` | 锁定时尝试写工具或续期，或已解锁时重复解锁 |
| `not_disabled` | 解锁时发现驱动状态非零 |
| `not_stationary_disabled` | 写工具或预演时发现驱动状态非零或速度超限 |
| `tool_invalid`、`unconfirmed` | 工具格式或范围无效，或生成工具回复失败、提交前权限已到期 |
| `joint_limit`、`ik_failed` | 起点超出关节范围，或未找到满足限制的逆解 |
| `line_failed`、`duration`、`buffer` | 无法生成连续路径或分段超限，估计时长异常或超限，规划回复缓冲区不足 |
| `lock_required`、`preflight`、`preview_ik` | 计时测试未锁定、轴预检未通过（附整数 `id`）或虚拟抬升规划失败 |
| `feedback` | 计时过程中状态、速度或偏差异常，附整数 `id` 和从 0 开始的轮次 `cycle`。偏差限值为 0.20° |

`can_read.id` 通常为轴号，`rc` 为固件负错误码。`reg` 在 JSON 中为十进制整数，−1 表示驱动反馈查询，7/8/9/10 对应 Master/电机 ID/TIMEOUT/模式，20/21/22/23 对应减速比和 P/V/T 映射范围，80/81 对应 PM/XOUT。回复缓冲区不足也可能返回 `can_read`，此时 `reg=0`，整组错误可带 `id=0`。CAN 发送失败会锁存总线错误并停止总线，单次未收到匹配回包则可能仍有 `info.bus_error=0`。

## 7. H723 联调版 v12 扩展

仅在产品名为 `MicroPivot-M6 Commission` 且 `m6 info` 返回下列身份时使用。这里的 v12 为签名程序版本，USB 文本协议仍为 API 9。查询接口保留原来源名，`actuation=false` 表示没有运动输出。普通客户端仅发查询，禁止连接时自动改参数。

```json
{"ok":true,"source":"can_readonly","bitrate":1000000,"api":9,"actuation":false,"firmware":"commission-v12","timeout_setup":true,"bench_six":true,"lift_audit":true,"bus_error":0,"estop":true,"heartbeat_ms":750}
```

以下四个命令均无参数，需要软件锁定、无总线异常且驱动失能。设备返回单行 JSON。维护接口避免与孪生页面同时占用串口。

| 命令 | 回复与行为 |
| --- | --- |
| `m6 timeout-status` | 两轮读取六轴。回复来源为 `commission`，`operation=check`。六个 `timeout_ticks` 依 J1 到 J6 排列。每计数 50 µs，0 代表本项目按保护关闭处理。 |
| `m6 set-timeout-100ms` | 仅限现场专门授权的失能维护。对 0 值逐轴设为 2000，已是 2000 的轴跳过，其他非零值阻止写入。逐轴核对回显及独立回读，最后复读全组。`operation=ram`，未发保存，电机掉电后重新检查。 |
| `m6 bench-six` | 需六轴 2000 计数。120 轮，每轮 6 组 XOUT 和反馈查询，再查 6 次反馈。返回 `source=can_readonly`、`reads_per_cycle=18`、`budget_us=5000` 及耗时统计。`status_only_proxy=true` 表示没有测量 MIT 目标响应。 |
| `m6 lift-audit` | 只读核对裸座定姿上抬 5 mm 的轨迹与位置编码。回复来源为 `timeout_setup`。重力值是模型估算。该命令按裸座计算，装有工具时不适用。 |

`before_zero_mask` 和 `conflict_mask` 的 bit 0 到 5 对应 J1 到 J6。成功读完并不表示超时设置正确，需检查 `verified_100ms` 和六个计数。成功写入后另发 `timeout-status` 和 `axis N` 核对。超时、掉线、`timeout_check` 或 `reread_required` 表示结果未确认，可能已有部分轴修改。结束本次会话，重新连接后只读复核，禁止自动重发。`budget`、`deadline` 或其他计时错误不能视为通过。见[去掉设备标识的实测应答](examples/commission-v12.json)。

## 8. v13 腕部调试版

USB 产品 `MicroPivot-M6 Wrist` 的 [实机应答](examples/wrist-v13.json) 保留 `api=9`。普通客户端先检查 `info.firmware=wrist-v13`、`actuation=true`、`wrist_axis=6`、`bus_error=0`。数据来源 `can_readonly` 和 `state.mode=readonly` 描述诊断通路，不能据此判断固件没有电机输出。以 `info` 核对固件能力，各诊断回复的 `actuation=false` 只说明本次命令不产生运动。

- 只有空闲且串口未被现场面板占用时才做诊断。启动为 `wrist_phase=locked`。第一轮结束并确认失能后为 `held`，第二轮结束为 `done`。任何试验中的无关请求都可能中止试验。遇到故障、忙、失联或失能未确认时停止轮询，交给现场人员处理。
- 保留 API 9 的读取、工具与预演，也支持第 7 节的联调功能。新增 `m6 bench-cycle19`，120 轮，每轮在 18 笔查询前轮流核对一轴 TIMEOUT。返回 `max_start_late_us`、`max_period_jitter_us`、`max_elapsed_us`。计时不含真实的 MIT 目标。网页没有电机命令或驱动参数写入口。
- `wrist-check-off` 是在六轴已静止失能时发给 J6 的真实失能帧测试。它会发 CAN 控制帧，普通客户端不得自动执行。回复 `reply_us` 仅是这笔收发用时，`quiet_ms` 是随后复查前的静默间隔。该测试不验证运动中停车。
- 专用本机面板独占串口，分原位保持和往返两轮，分别需要现场持续按住。准备、续期和试验应答使用 `source=wrist`，不可经网页或业务客户端透传、记录许可令牌或自动重放。阶段依次为 `ready`、`starting`、`active`、`stopping`，最终进入 `held`、`done` 或 `fault`。未通过预检时直接拒绝。低位返回 `low_tcp`，预检失效后不恢复。试验期间 `estop` 会撤销许可，空闲时仍只锁定工具设置。它不切断硬件电源。
- `wrist-result` 无参数，读取阶段、轮次、原因、J6 正向峰值、末次偏差和反馈转矩绝对峰值。仅在已执行的本轮终态检查 `disabled`。初始 `locked` 时它为 false，表示没有试验后的失能确认，并不表示驱动正在使能。读取实时状态以六轴 `drive_state` 为准。本版没有通用 MOVEJ、MOVEL 或整机跟随。

### 8.1 识别 19 笔检查的反馈异常

2026-12-23 的诊断更新仍使用 API 9 和 `wrist-v13`。以 `info.bench_feedback_detail=true` 识别新增能力。见[实测版本信息、旧版故障和新版离线注入样例](examples/wrist-feedback.json)。

仅对 `m6 bench-cycle19` 的 `ok=false, error=feedback` 解析以下字段。主控在首次判定失败后立即退出，保留当时的读数。上位机应保存原始回复并结束本轮。旧版只有 `id`、`cycle`、`rc=-5` 等基础信息，须显示“触发项未知”。不要自动重试或以之后的正常读数补填。总线读取失败、TIMEOUT 改变和周期超时分别报告 `can_read`、`timeout_changed`、`deadline`。

| 字段 | 解释 |
| --- | --- |
| `id`、`cycle` | 轴号 1–6。计时循环编号从 0 到 119，例 `118` 为第 119 轮。 |
| `step`、`reg` | 触发检查前最后一笔查询。0 读轮值轴 TIMEOUT，1–12 按 J1 至 J6 交替读 XOUT、STATUS，13–18 依次读六轴 STATUS。整轴前扫和后扫使用 `-1`、`FULL`，对应 `cycle=0` 和 `120`。 |
| `reason`、`value`、`limit` | 首个未通过的检查、带符号的读数和判定基准。部分检查使用该轴已有的最近读数，应以 `reason` 判断异常项。非有限浮点值为 JSON `null`。 |
| `elapsed_us` | 从当轮计划开始到失败的微秒数，含启动延迟。前扫和后扫为 0。 |
| `q0_rad`、`pm0_rad` | 该轴前扫的关节角和 PM 位置基准，单位 rad。 |

| `reason` | 通过条件 |
| --- | --- |
| `lock`、`bus`、`not_ready`、`timeout`、`mode`、`drive_state` | 分别要求软件锁定、总线无错误、轴已就绪、2000 计数、MIT 模式、失能，读数与基准相等。 |
| `mos_c`、`motor_c` | 温度低于 55 °C。 |
| `velocity_rad_s` | 速度绝对值 ≤ 0.05 rad/s。 |
| `position_rad`、`effort_nm` | 反馈位置与转矩的绝对值分别严格小于该轴映射上限。 |
| `pm_delta_deg`、`q_delta_deg`、`pm_register_delta_deg` | 反馈位置、关节角、PM 寄存器位置相对各自基准的偏移绝对值 ≤ 0.15°。 |

以主控返回的 `ok` 为准，显示时的浮点舍入可能掩盖越界。成功也只表明本轮只读检查通过。

### 8.2 J6 试验结束后读取逐周期记录

此能力属于可选诊断版，仍使用 API 9。[样机实测](examples/wrist-trace-boot.json)中，启动后两次查询均为 `wrist_trace=true`、`wrist_phase=locked`，空记录查询返回 `trace_unavailable`。旧版无此字段，无法补取旧试验的过程数据。业务客户端不要自动探测、轮询或在现场面板占用串口时查询。试验中无关命令会撤销许可。

1. 现场试验结束且串口已释放后，专用诊断客户端独占串口。检查 `m6 info` 的 `wrist_trace=true`、`firmware=wrist-v13`、`wrist_axis=6`、`estop=true`、`bus_error=0`，并确认 `wrist_phase` 为 `held`、`done` 或 `fault`。
2. 查询 `m6 wrist-result`，核对同一终态、`seq=0` 和 `disabled=true`。故障轮次只供诊断。`response_unresolved` 表示往返反馈不足。所有版本要求 XOUT 正向峰值至少 0.06°，`nearest-p-pd24-v1` 还要求双编码器确认去程和回程。仅凭该错误无法定位机械原因。
3. 发送 `m6 wrist-trace 0`，按应答的 `count` 依次查询至 `count-1`，一问一答。索引为无符号十进制，不带前导零。复核索引、轮次、总数、初始值和时间顺序，最后复读 `info`、`wrist-result`。异常或中断时停止导出。

| 单条记录字段 | 含义 |
| --- | --- |
| `ok=true`、`source=wrist_trace`、`actuation=false` | 从主控 RAM 读出，不发 CAN 帧，不改变试验阶段。 |
| `trial`、`count`、`index` | `hold` 最多 60 条，`jog` 最多 160 条，每周期 5 ms。索引从 0 开始。故障时可能只有部分已完成的周期。 |
| `t_us` | 从本轮发送使能前的计时起点到本周期 MIT 目标回复通过检查的微秒数。 |
| `target_code` | 实际发送并取得回复的 MIT 目标位置码，0 至 65535。按该轴 ±12.5 rad 映射，位置为 `target_code × 25 / 65535 − 12.5` rad。 |
| `pm0_rad`、`mit_rad` | 使能前 PM 基准与本周期 MIT 回复位置，单位 rad。 |
| `pm_rad` | 仅 `nearest-p-pd24-v1`。同周期 J6 XOUT 及 STATUS 之后读取的 0x50 电机侧折算位置，单位 rad。请与 `pm0_rad` 相减。 |
| `xout0_rad`、`xout_rad` | 使能前关节角基准与 MIT 回复之后独立读取的 XOUT 关节角，单位 rad。 |
| `torque_nm` | 本周期 MIT 目标回复的有符号反馈转矩，单位 N·m。 |

只保留最近一次试验，准备下一轮成功或复位时失效。非法索引返回 `trace_index`，未满足读取条件、无记录或超出本轮条数返回 `trace_unavailable`，格式化失败返回 `trace_buffer`。错误使用 `source=wrist`、`ok=false`。读取不会授予运动许可。

### 8.3 v13 上位机只读联调

在解压后的 `protocol` 目录运行[检查脚本](examples/usb-v13-check.py)。默认读取同目录的[实机报文](examples/usb-v13-check.json)，离线检查不打开串口。

```sh
python3 examples/usb-v13-check.py
```

现场试验已结束、面板和网页服务均已释放串口时，可在安装了 `pyserial` 的 Linux 主机上执行一次实机检查。先核对设备，以下端口仅为示例。脚本按 USB 产品名 `MicroPivot-M6 Wrist` 和已登记的序列号识别样机。

```sh
python3 examples/usb-v13-check.py --port /dev/ttyACM0
```

脚本以 JSON 输出结果。用 `info` 核对身份和阶段，试验终态再查 `wrist-result`。用 `state`、`axis 1` 至 `axis 6` 和 `tool-info` 对照六轴读数和工具状态。目标取本轮 `state.tcp`，将基座系 Z 增加 1 mm，保持 X、Y 和姿态角不变。用 `solutions` 查候选关节角，再用 `plan-line` 查直线规划。两次查询各自读取起点，允许静止反馈有微小差异。脚本不解锁、不写参数、不启动运动。

**故障处理**　业务客户端检测到 `wrist_phase=fault` 应停用实机执行并停止自动轮询。本次 J6 往返记录为 `response_unresolved` 且 `disabled=true`，专用脚本可在核对终态后单次只读复核。界面应分别显示试验结论、六轴失能状态和规划结果。即使规划成功，故障仍然保留。`info.actuation=true` 仅说明 v13 具备 J6 专项试验能力，六轴运动接口尚未接入。

本包记录来自 12 月 23 日 15:48 的样机，共 15 组请求与应答。使用裸快换座，六轴为 MIT、失能，TIMEOUT 均为 2000。脚本仅适用于这一样机配置，关节读数变化超过 0.15° 会中止。保存的是解码后的 JSON 对象和带有 CR 的请求字符串。耗时是主机观测值。

| 上位机应显示的内容 | 本轮记录 |
| --- | --- |
| 通信及预演 | `usb_check_ok=true`，4 组逆解，1 段直线，预计 0.281 s |
| 本次动作 | `actuation=false`，`motion_permitted=false` |
| 板上试验终态 | `phase=fault`，`reason=response_unresolved`，原试验确认失能 |
| 六轴实时反馈 | `drive_state` 全为 0，`current_a=null` 代表没有电流数据，`effort_nm` 为转矩 |
| 数据来源 | `mode=usb_readonly` 表示实机采样，`offline_replay` 表示离线重放 |

主机若要显示运动流程、进度和停车结果，请在独立仿真端使用 [v1 虚拟联调报文](examples/control-v1-virtual.json)。本固件不接受业务客户端的 `MOVEJ`、`MOVEL` 或 `EXECUTE` 实机运动请求。

### 8.4 可选 J6 实测观测

在同一台 Linux 主机运行的业务上位机可以从 `http://127.0.0.1:8768/` 查看现场面板的抽样。下表描述这个独立只读服务。使用前检查固件能力，旧版 `wrist-v13` 缺少 `wrist_live` 时不会提供实时曲线。现场面板独占串口，业务客户端不得同时打开 USB。无控制、续期和重启接口。

| 路径 | 含义 |
| --- | --- |
| `GET /api/live` | 未收到面板快照时 HTTP 204。有数据时 HTTP 200 且 `schema=1`。损坏时 HTTP 503。 |
| `GET /api/trial` | 固定 2026-12-23 11:07 的 160 帧实机历史记录，带 `source=archive`。不会自动切换到现场。 |

现场 JSON 中 `source=panel` 表示本机面板抽样，`source=wrist_trace` 表示终态确认失能并与同一轮抽样核对后的完整记录。每次读取返回本轮截至当前的全量数据，直接替换，勿累加。可按 100 ms 间隔查询。HTTP 错误、断开、`timestamp` 与本机 Unix 秒相差超过 1 秒且无终态时，显示状态未知。禁止用目标填充缺失读数。

| 字段 | 含义 |
| --- | --- |
| `timestamp`、`phase`、`trial`、`active` | 上位机生成快照时的 Unix 秒、阶段、保持或点动、是否处于现场采样。无数据或未更新时无法推断实际使能。 |
| `samples[].ms` | 从本轮开始至 MIT 应答的毫秒数。XOUT 在同周期稍后读取。 |
| `samples[].target_deg` | 量化后的位置目标相对起始 PM 的角度。 |
| `samples[].xout_deg` | 实际输出轴角相对起始 XOUT 的角度。 |
| `samples[].torque_nm` | 有符号反馈转矩，单位 N·m，无实测电流。 |
| `result` | 尚无结果时为 null。有结果时核对 `phase`、`reason`、`disabled` 和 `peak_deg`。只在本轮终态正确且 `reason=complete`、`disabled=true` 时显示主控完成。 |

已验证的实时观测格式对应 `info.wrist_live=true`，`wrist_encoding` 为 `nearest-p-v1` 或 `nearest-p-pd24-v1`。合法的现场按住应答处于 active 且已有完整样本时才附带 `live` 对象，含整数 `us`、`xout_udeg`、`target_udeg`、`torque_unm`。单位为微秒、微度、微度和微牛米。初帧可无数据。抽样可能漏掉峰值，试验结论以主控完整记录为准。业务上位机只读取本机 HTTP，不发按住命令。

在 `nearest-p-pd24-v1` 的 160 帧往返记录中，分别计算 XOUT 和 PM 的第 0–19、70–89、140–159 帧角度均值，索引从 0 开始。两路的中段减首段、中段减末段都必须至少为 0.06°。原有峰值、回位和停机检查仍适用。PM 仅在失能后的完整记录里提供，HTTP 实时快照不包含 PM。

可在本机运行 `python3 examples/j6-read.py` 读取一次当前快照，或加 `--archive` 验证历史记录。脚本不打开串口。正常采样、历史记录及失联分别显示，均不返回运动许可。
