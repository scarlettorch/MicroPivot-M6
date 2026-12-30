# M6 上下位机控制协议 v1

[协议目录](README.md) · [外层帧](03-mcu-comm.md) · [请求 Schema](control-v1.schema.json) · [桌面对话](examples/desk-v1.json) · [草案样例](examples/control-v1.json)

**桌面 POS_VEL 实现范围见 [05 · 桌面六轴 USB](05-desk-usb.md)。** 本文描述 v1 的完整结构与已落地能力；未实现项仍保留为草案。请始终按实际 `HELLO.ops` 与 `kinds` 判断能力。应用协议 v1 载荷放入 mcu_comm v2 的 DATA 帧，Shell 保留独立文本接口。

当前 H723 桌面构建已经实现 `HELLO、STATE、AXIS、GET_TOOL、SET_TOOL、GET_ZONE、GET_JOINT_CONFIG、SET_HOME、SET_JOINT_LIMIT、CLEAR_JOINT_LIMIT、FK、IK、REACHABILITY、PLAN、ENABLE、HEARTBEAT、EXECUTE、TASK、STOP、ESTOP、DISABLE、CLEAR_FAULT`，运动类型为 `MOVEJ` 与 `MOVEP`。`MOVEL`、`SET_ZONE`、`SUBSCRIBE` 仍是完整 v1 草案能力，其中运动类型查 `HELLO` 回包的 `data.kinds`，操作查 `data.ops`。

**联调边界**　[桌面请求 Schema](desk-v1.schema.json) 只包含上述 18 个操作与两种目标。[通用 Schema](control-v1.schema.json) 用于虚拟端与草案，不含桌面 r18 的 REACHABILITY。桌面当前能同步和解算吸盘、探针，但执行器的初始对齐要求裸座。带末端请在 PLAN 后核对结果，不进入实机执行。工具描述七字段从 r16 开始使用，与 r15 的三字段请求不兼容。

## 0. 电机控制边界

达妙驱动器的位置速度模式（POS_VEL）自己执行位置环、速度环和电流环，并在内部按写入 RAM 的加减速参数完成运动。主控负责读取并核对当前状态、确认起点与工具/工位版本、检查整段路径、向六轴驱动器下发最终位置和速度上限、每 20 ms 刷新同一目标并监控反馈、到位后保持、处理停止与故障。主控不再为每次运动生成逐周期关节插补轨迹。

因此一次 `MOVEJ` 或 `MOVEP` 对应驱动器内部的一段完整运动，`PLAN.data.segments` 为 1。上位机只有在完整路径被主控明确拒绝、且确实需要绕开障碍时，才应重新规划多个目标；不要为了“平滑”把同一个最终目标人为拆成许多 `EXECUTE`。主控反馈刷新不等于重新下发轨迹，保持阶段继续使用同一个最终目标。

## 1. 上位机如何选目标

用 `PLAN` 请求计算路径，`args.kind` 指定运动方式。角度、坐标系与工具定义沿用 v9。下面两条为桌面回环中的独立规划示例。使用实际的会话、工具、区域和目标。第三条只说明 MOVEL 草案格式。

```json
{"v":1,"id":8,"op":"PLAN","args":{"kind":"MOVEJ","q_deg":[-91.39492,58.74285,74.65324,-2.27389,69.46178,-83.08146],"tool_rev":1,"zone_rev":1,"duration_s":4.0},"session":"000003e8-00000001"}
```

```json
{"v":1,"id":22,"op":"PLAN","args":{"kind":"MOVEP","xyz_mm":[-5.83478,-122.3834,302.01266],"rpy_deg":[-78.58866,65.86933,-173.09413],"tool_rev":2,"zone_rev":1,"duration_s":8.0},"session":"000003e8-00000001"}
```

```json
{"v":1,"id":23,"op":"PLAN","session":"s1","args":{"kind":"MOVEL","xyz_mm":[170,20,75],"rpy_deg":[180,-15,0],"approach_mm":10,"tool_rev":2,"zone_rev":3}}
```

| `kind` | 必填目标 | 插补与可选项 |
| --- | --- | --- |
| `MOVEJ` | `q_deg[6]` | 下发六个最终关节角，由六台驱动器各自完成一段加减速运动。需要明确指定肘、腕分支时先调用 `IK` 再选关节角 |
| `MOVEP` | `xyz_mm[3]`、`rpy_deg[3]` | 按当前工具描述求逆解，桌面 r18 依关节距离选首个通过路径检查的解，再把六个最终关节角作为一段下发。TCP 路径不保证为直线 |
| `MOVEL` | `xyz_mm[3]` | 草案能力；当前桌面主控未在 `HELLO.kinds` 声明。省略 `rpy_deg` 时保持起始朝向，给出时沿最短旋转插值 |

- 三种目标都要携带当前 `tool_rev` 和 `zone_rev`。可选 `duration_s` 为整条路径的总秒数，范围 (0,120]。省略时由 MCU 选择满足约束的最短规划时间，不满足时返回 `duration` 和 `detail.min_s`。
- `approach_mm` 仅适用于 MOVEL，默认 0，范围 0–80。大于 0 时先规划到 `目标位置 − 距离 × 目标工具 +Z 单位向量`，再按目标姿态沿 +Z 直线接近。两段都要通过检查，第一段末端到达目标朝向。
- 所有目标用基座绝对坐标。XYZ 各分量范围 ±1000 mm，RPY 各分量 ±180°。关节按 J1–J6，模型角度上限分别为 ±180、±75、±120、±180、±90、±180°。数值格式合格仍需验证可达性、区间限位和整条路径。桌面 J6 还受线束范围和动态余量约束，详见 [05](05-desk-usb.md)。
- TCP 目标描述安装工具后的工作点，MCU 反算安装面目标。上位机不可再减一次工具长度。倾角、方位和自转可沿用 [本机转换](02-host-and-sim.md) 得到 RPY。

### 1.1 末端描述与自动换头

上位机与末端完成机械对接并读取末端信息后，通过 `SET_TOOL` 把同一份描述同步给 MCU。之后 `FK`、`IK`、`PLAN`、路径碰撞检查和 `STATE.tcp` 都使用该描述；更换工具会推进 `tool_rev` 并作废旧计划。

工具对象固定为以下字段：

| 字段 | 单位/范围 | 含义 |
| --- | --- | --- |
| `id` | uint16 | 上位机识别出的工具记录号 |
| `type` | ASCII 标识符，1–32 字符 | 末端类型，如 `bare`、`suction`、`probe`、`gripper`、`custom` |
| `height_mm` | 0–80 mm | 工作参考点在固件 `flange` 参考平面以上的轴向高度，必须等于 `center_mm[2]` |
| `center_mm` | `[x,y,z]` | 工作点在固件 `flange` 系中的中心坐标；吸盘取顶部圆形小孔中心 |
| `tcp` | `[x,y,z,rx,ry,rz]` | 运动学工作点，必须满足 `tcp[:3] == center_mm`；角度为固定轴 `Rz × Ry × Rx`，单位° |
| `radius_mm` | 0–2000 mm | 工具在工位碰撞检查中的保守回转半径；非裸工具必须大于 0 |
| `mass_g` | 非负数或 null | 质量记录，未称量时显式为 null |

所有坐标以固件 kinematic `flange`（快换座外参考面中心）为零点，`+Z` 沿工具向外。不要把 CAD 中 J6 实体输出面直接当作该零点：本机两者轴向相差 9.7 mm。整体偏移模长必须不大于 80 mm；`bare` 必须全零且半径为 0。

`mass_g` 目前只作为识别记录，不自动改变速度、加减速、电流或力矩限幅；若后续按工具质量切换运动参数，应另加明确字段和版本化策略，不能根据类型名隐式推断。

根据 `2026-12-27` 更新的 STEP 文件推导的目录见 [tool-catalog.json](tool-catalog.json)：

- `suction`：吸盘顶部圆形小孔中心，`height_mm=79.2`，`center_mm=[-4.5,-7.79423,79.2]`，`tcp=[-4.5,-7.79423,79.2,0,0,60]`，`radius_mm=28.5`。物理高度相对 J6 输出面为 88.9 mm。
- `probe`：探针未压缩端面中心，`height_mm=59.8`，`center_mm=[0,0,59.8]`，`tcp=[0,0,59.8,0,0,60]`，`radius_mm=28.5`。物理高度相对 J6 输出面为 69.5 mm。
- `bare`：裸快换面，全部偏移为 0、`radius_mm=0`。

上位机可用 `make_tool(type, height_mm=..., center_mm=...)` 把读取到的高度、中心及已知类型封装成完整对象，再调用 `NativeProtocolClient.set_tool()`。MCU 不把工具写入 Flash；重启后回到默认裸座，重新对接后必须再次同步。

## 2. 会话、响应和重发

USB 二进制帧内是一份 UTF-8 JSON 对象，命令号为 `0x4D36`，单播。最大载荷以 `HELLO` 回包的 `data.max_payload` 为准。桌面 H723 构建为 1024 字节，虚拟端为 2048 字节。禁止 NaN、Infinity、重复键和额外请求字段。操作名用大写。以下为握手请求。

```json
{"v":1,"id":1,"op":"HELLO","args":{}}
```

| 消息 | 字段及规则 |
| --- | --- |
| 请求 | `v=1`、`id`（1–4294967295）、`op`、`args` 对象。除 HELLO 外都带 `session` |
| 成功回复 | `v,id,op,session,ok=true,data`。原样回显请求 id 与 op。成功握手返回新 session |
| 失败回复 | `v,id,op,session,ok=false,error`，可附 `detail` 对象。无有效会话时 session 为 null。无可解析请求 ID 的坏帧丢弃，接收端记录计数 |
| 主动事件（仅虚拟端） | `v=1,id=0,session,event,seq,at_ms,data`。事件 seq 从 1 递增，按会话计数。发现跳号重新查询 STATE 或 TASK |
| 标识 | session、plan_id、task_id 均为 MCU 生成的 1–64 位不透明 ASCII 标识，字符集为字母、数字、下划线、短横线。区分大小写。示例使用短占位值 |
| 时间 | `at_ms` 是 MCU 本次启动后的单调毫秒，非负整数，JSON 安全整数范围。外层帧的 sequence 与 timestamp 独立于请求号和采样时间 |

桌面版为单控制端，请按序请求并复用同一会话。上位机按 `session + id + op` 匹配。当前 H723 的应用请求进入同一条 FIFO，未实现对在途操作的抢占。草案所述优先停止和主动事件不可作为当前桌面版的时序保证。HELLO 仅用于首次连接或确需重建会话，活动任务期间会被拒绝。同源重新握手成功将清空旧计划、许可、缓存及任务查询历史。

会话内请求 ID 严格递增，回绕前重新握手。桌面版在验证会话后，对已分发的普通请求按原始载荷字节缓存最近 32 条。相同 ID 和相同载荷返回缓存结果，不重复产生副作用或刷新心跳。相同 ID 且内容不同返回 `id_conflict`，已淘汰的旧 ID 返回 `id_expired`。HELLO 和解析失败的请求不适用普通请求的重放约定。写配置或 EXECUTE 超时后先在原会话查询状态、工具或任务，不自动重发。

## 3. 读写与规划

下表列出 `args` 的内容。无参数时使用空对象。除 HELLO 和 STATE 外的能力以握手返回的 `ops` 数组为准。对未声明的接口不发请求。桌面端可能先因未知字段报 `arguments`，也可能返回 `unsupported`。数值为有限十进制数，版本号为非负 uint32。版本 0 表示未确认，禁止执行。

| op | 请求参数 | 成功时的 data |
| --- | --- | --- |
| `HELLO` | 无 | `device="MicroPivot-M6"`、`source`（hardware 或 simulator）、`actuation`（是否支持动力输出）、`ops`、`max_payload`、`heartbeat_ms`、`lease_ms`、`request_timeout_ms`。能力不等于授权 |
| `STATE` | 无 | 返回下节所述状态快照 |
| `AXIS` | `axis` 为 1–6 | `at_ms` 加 v9 单轴成功回复中除 ok、source 外的字段，id 为电机编号 |
| `FK` | `q_deg[6],tool_rev` | `tcp[6],tool_rev` |
| `IK` | `xyz_mm[3],rpy_deg[3],tool_rev` | `start_deg[6],solutions_deg[1..8][6],tool_rev`。从离实测起点最近的解开始排列 |
| `REACHABILITY` | `xyz_mm[3],rpy_deg[3],tool_rev,zone_rev` | 仅桌面 r18。返回原目标可达性及容差内的备选目标，详见 [05](05-desk-usb.md)。不生成计划 |
| `GET_TOOL` | 无 | `tool_rev,tool`。当前工具描述；桌面实机默认是 `rev=1` 的 `bare`，虚拟完整草案初始可为 null |
| `SET_TOOL` | `expected_rev,tool` | 原子替换并回读 `tool_rev,tool`。只允许无活动任务且六轴确认失能、静止时执行；成功后版本加 1、重建主控运动学和工作区包络、作废旧计划。桌面实机初始裸座为 rev 1 |
| `GET_ZONE` | 无 | `zone_rev,spec`。未设置时为 0、null |
| `GET_JOINT_CONFIG` | 无 | 读取 MCU Flash 中的 `home_deg[6]`、`home_valid[6]`、`limits_deg[6][2]` 和 `limit_valid[6]` |
| `SET_HOME` | `q_deg[6]` | 六轴失能且停稳时保存整组复位角，成功后回读完整配置 |
| `SET_JOINT_LIMIT` | `axis,min_deg,max_deg` | 修改一个关节的持久化限位，范围必须位于模型原始范围内 |
| `CLEAR_JOINT_LIMIT` | `axis` | 删除一个关节的自定义限位，恢复模型默认范围 |
| `SET_ZONE` | `expected_rev,spec` | 仅虚拟端。原子替换并回读 `zone_rev,spec`。spec 沿用本机 bounds、keepouts、margin_mm 和 tool_radius_mm。整包过长返回 `too_large`，不截断、不分片 |
| `PLAN` | 见第 1 节 | `plan_id,expires_ms,start_deg,end_deg,end_tcp,duration_s,segments,tool_rev,zone_rev`。桌面 r18 另有 preview_only。expires_ms 是 MCU 单调时钟的绝对截止时刻。仅在整条路径通过检查后签发计划 |
| `SUBSCRIBE` | `period_ms` 为 0 或 50–1000 的整数 | 仅虚拟端。回显实际的 `period_ms`。0 取消，其余按期发送 STATE 事件，data 与 STATE 一致。断线取消，重连不自动恢复 |

工具写入要求 `expected_rev` 与当前版本完全相等。桌面端检查任务、使能、六个驱动状态和速度阈值（绝对值不超过 0.05 rad/s）。主机另行确认六轴连续停稳。成功后版本加 1，旧计划作废。虚拟端未确认时为 rev 0、tool null。桌面固件重启为 rev 1、bare，需先 GET_TOOL 再按实际工具同步。GET_ZONE 返回编译工位及 zone_rev，当前为 1。工位的 32 位十六进制摘要不能代替数字版本。

## 4. 状态、执行与停止

`STATE.data` 与 STATE 事件都含以下字段。传感或总线数据不可用时，应拒绝使用旧值，返回 `feedback` 并进入相应故障处理。缺失的可选电流不影响其余字段解析。

| 字段 | 类型及含义 |
| --- | --- |
| `at_ms,mode,enabled,locked,fault` | 采样时刻、模式、六轴是否已使能、软件是否锁定、故障字符串或 null。桌面端状态与驱动反馈不一致时可直接返回 feedback |
| `q_deg,target_deg,tcp,velocity_rad_s,effort_nm,drive_state` | 各 6 项，沿用 v9 单位。target_deg 为当前周期参考角，无参考时为 null。drive_state 为驱动原始状态 |
| `current_a,current_source` | 六项 A 或 null。来源为 sensor、estimate 或 none，none 对应 null。估算值不能冒充测量值 |
| `tool_rev,zone_rev,task_id` | 当前工具版本、区域版本、活动任务 ID 或 null。终态另查 TASK |
| `tool_type` | 桌面 descriptor-v1 返回工具类型，模拟端可省略。其余桌面扩展见 05 |

**执行方式**　上位机先完成规划和预演，现场确认后才请求 EXECUTE。MCU 在受理前重新核对会话、计划有效期、工具/工位版本、起点误差、关节限位、线束和区域。受理后把最终关节目标与速度上限写入六轴驱动器的 RAM；驱动器自行完成加减速并保持，MCU 只刷新同一目标并监视状态。到位后保持；PC 断开不会自动释放保持，显式 DISABLE/STOP 或故障才结束。

| op | 请求参数 | 行为及回执 |
| --- | --- | --- |
| `ENABLE` | 无 | 桌面端要求已有有效计划。确认执行条件后申请短期许可，进入 READY 后返回 `mode,enabled,locked`。不启动任务 |
| `HEARTBEAT` | 无 | 续期已建立的控制会话，返回 `at_ms,lease_ms`。到期后不能借心跳重启 |
| `EXECUTE` | `plan_id` | 重新核对会话、计划有效期、工具、区域、起点误差和授权。仅 READY 可接受。消费计划一次，回 `task_id,status="ACCEPTED"`。不排队 |
| `TASK` | `task_id` 或 `execute_id` 二选一 | 查询最近任务。execute_id 为本会话 EXECUTE 的请求 id，供丢回执时使用。回 `task_id,execute_id,status,at_ms,error`，error 无错误时为 null |
| `STOP` | 无 | 取消活动计划并请求受控停止。返回 `mode`。不保留可恢复路径 |
| `ESTOP` | 无 | 软件请求停止并锁定，作废计划。重复有效。回 `mode,locked`。无独立硬件急停能力 |
| `DISABLE` | 无 | 桌面端在到位保持阶段请求失能。回 `mode,enabled,locked`。反馈未确认不得宣称失能 |
| `CLEAR_FAULT` | 无 | 故障原因已消失且现场确认复位后才可回到 LOCKED，回 `mode,enabled,locked`。不重新使能、不恢复旧任务 |

**桌面实现**　STATE 模式包括 `LOCKED`、`READY`、`RUNNING` 和 `FAULT`。停止或释放的应答可为 `STOPPING`。主动任务按 TASK 轮询，状态包括 `ACCEPTED`、`RUNNING`、`DONE`、`FAILED`、`CANCELLED`。历史共 32 个任务槽，含活动记录。执行受理和终态要分开判断。停止后复查 STATE、TASK 和驱动反馈，不能假设自动回 READY。

**仿真和完整草案**　`SETTLING`、TASK 事件和周期 STATE 事件用于虚拟执行。当前桌面固件只支持轮询。失联后未确认的任务标为结果未知，不能自动重启。

### 联调对话与判定

随包 [control-v1.json](examples/control-v1.json) 演示模拟端从 HELLO 到订阅取消的完整对话。第 6 条规划成功，第 7 条 EXECUTE 被拒绝，因为模拟端没有声明该能力。第 8 条尝试用旧区域版本写入，被拒绝并返回当前版本。第 9 条订阅后可插入一条 STATE 事件，第 10 条取消订阅。

开发任务状态界面时，另用下列**仅供仿真的离线回复和事件**。假设未来另一个会话已经满足执行条件。上位机应先按请求 id 41 关联受理回包，再按 task_id 关联任务终态。中间事件省略。

```json
{"v":1,"id":41,"op":"EXECUTE","session":"demo","ok":true,"data":{"task_id":"t9","status":"ACCEPTED"}}
```

```json
{"v":1,"id":0,"event":"TASK","session":"demo","seq":7,"at_ms":12000,"data":{"task_id":"t9","execute_id":41,"status":"DONE","at_ms":12000,"error":null}}
```

## 5. 异常与尚未定案的部分

| error | 上位机处理 |
| --- | --- |
| `unsupported`、`version`、`arguments`、`too_large` | 核对握手、字段、单位和帧长度。拒绝未知参数，禁止截断 |
| `session`、`id_conflict`、`id_expired`、`busy` | 停止旧请求流，读取当前任务和会话状态 |
| `tool_invalid`、`zone_invalid`、`stale_config`、`plan_expired`、`start_changed` | 重新读取版本和起点，重新规划 |
| `joint_limit`、`ik_failed`、`line_failed`、`duration`、`collision` | 修改目标或路径。受限可附 `detail.link,detail.zone,detail.clearance_mm` |
| `locked`、`not_ready`、`feedback`、`fault`、`unknown_task` | 中止自动流程，核实现场状态、反馈与任务结果 |

握手中的超时值均用整数毫秒。无动力会话中 heartbeat_ms 和 lease_ms 均为 0，表示不建立动力许可。启用动力能力前必须确定大于零的保活间隔及更长的许可期限，按 heartbeat_ms 发送新的应用心跳。握手中的超时值仅用于对应会话，软件读超时不代表机械臂停止。动力控制的心跳周期、超时、停止距离、起点容差、碰撞阈值和授权来源仍待台架验证。桌面构建按 HELLO 声明的能力执行，具体超时和重连流程见 05。样例中的超时只用于离线测试。外层通信心跳不替代应用层控制心跳。

圆弧 MOVEC、连续轨迹 TRAJECTORY、暂停与恢复、四元数、硬件换头动作编排、碰撞保护参数暂未定义载荷。先按 `unsupported` 处理。加入这些操作时应补齐参数范围、失败语义和兼容性测试后再声明能力。速度上限和加减速当前由桌面构建的 RAM 参数配置；`duration_s` 只决定这一段目标的最短允许时间，主控不会据此逐周期生成位置轨迹。

## 6. v1 虚拟执行与联调记录

[完整通信记录](examples/control-v1-virtual.json)来自一次实际运行的 MuJoCo 测试。只在内存中传递带长度前缀的 v2 DATA 帧，JSON 文件按收发顺序保存解包后的 messages。测试用了已记录的失能起始角度、裸快换座和虚构示例区域。没有实机动力输出，也没有把区域写入现场配置。

**请先核对 HELLO。** 默认模拟端保持无动力能力集，未声明的操作均返回 unsupported。为调试上位机执行界面，专门的离线进程可在构造模拟器时显式选择虚拟执行。该配置同时返回 `source="simulator"`、`profile="m6-v1-virtual"` 和 `actuation=false`。仅在这个离线测试配置里，ops 包含 ENABLE、HEARTBEAT、EXECUTE、TASK、STOP、ESTOP、DISABLE。enabled 和 drive_state 此时仅描述虚拟模型。严禁用这个例外推导实机能力、重放到串口或将模拟端切换成硬件端。AXIS、CLEAR_FAULT 和真实驱动电流未模拟。

| 记录中的操作 | 应看到的结果 |
| --- | --- |
| HELLO、SET_TOOL、SET_ZONE、SUBSCRIBE | 新会话、工具及区域版本各为 1，订阅周期 50 ms |
| 请求 6，定姿上抬 5 mm | 返回 line_failed，不签发 plan_id，不进入执行 |
| MOVEL 上抬 1 mm，MOVEP 保持位置并增加 0.25° 偏航，MOVEJ 回到初始角度 | 每段使用新计划，各自经历 ENABLE、EXECUTE、HEARTBEAT、TASK、STATE、DISABLE。每段受理后均收到 ACCEPTED、RUNNING、SETTLING、DONE 四条 TASK 事件 |
| 查询 TASK | 用 execute_id 找回相同的 task_id、终态及时间戳。任务记录保留最近 32 个终态和当前任务 |
| 取消订阅、查询 STATE | 最终 LOCKED，enabled 为 false，task_id 为 null |

虚拟时钟按 5 ms 前进，心跳间隔 50 ms，租期 250 ms，计划有效期 10 秒。单个进程同步处理请求，未模拟阻塞规划时的抢占和真实 USB 调度。重复握手只有相同原包仍在缓存时才返回原回复，已有会话时其它握手返回 busy。每次仅保留一个计划。执行前重新核对起点，模拟器容差为每轴 0.001°。两段接近路径各自有完整的加减速过程。规划总时间向上取整至 5 ms，日志中每段还包含 50 ms 稳定观察。

STOP 在模型中保持当前角度并等待速度稳定。ESTOP、DISABLE、失联与租期耗尽均取消未完成的路径并冻结虚拟模型。租期失效后单独发送心跳不解锁。上述时间、误差、冻结行为只用于测试，不能代替实机停车或保持性能。用 `python3 examples/check.py --schema` 校验 352 组请求和应答、335 条连续事件与终态查询结果。
