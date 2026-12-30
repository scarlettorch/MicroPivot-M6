# H723 桌面 USB 联调指南

[协议目录](../../protocol/README.md) · [帧格式](../../protocol/03-mcu-comm.md) · [桌面请求 Schema](../../protocol/desk-v1.schema.json) · [C 分发器对话样例](../../protocol/examples/desk-v1.json)

适用构建为 `desk-posvel`、`fixed_target=true`、`tool_contract=descriptor-v1`。r22 已在板上验证自定义限位端点和候选建议。r23 增加相同目标的保持处理和任务越界详情，已验证离线回环。r24 更新失能复位的起点检查和 CAN 扫描错误报告。r25 新增临时工具解算、固定目标到位条件和握手字段。带末端仅做几何预览。连接后请记录本板 `HELLO`，未在 `ops`、`kinds` 中声明的操作不要发送。下文 JSON 是解包后的对象，发送时需压成紧凑 UTF-8 并封入 DATA 帧。

## 首轮联调的验收边界

| 项目 | 当前可核对的结果 |
| --- | --- |
| 裸座 | `GET_TOOL`、`FK`、`IK`、`PLAN` 和裸座单段任务流程。到位后六轴持续保持，允许接下一段 |
| 吸盘和探针 | 可写入、读回、计算 TCP、求逆解、检查工位和规划。**带末端暂止于 PLAN**。当前桌面执行路径在对齐时还会检查裸座变换 |
| PC 软件 | 原生客户端支持七字段工具。失能快照允许换回裸座后的新版本，整段采样必须同为裸座且工具版本一致、区域版本为 1。复位、近桌脚本和 `desk_run.py run --pose` 的本地预览仍有裸座假设。不要将这些预览用于带末端执行 |
| 精度、换头 | 可把实测局部 TCP、方向、碰撞半径封装成完整描述后写入 RAM。当前没有自动识别、快换锁动作、传感器读数、校准求解或补偿表的独立指令，也没有配套的桌面 TCP 校准页 |

**为何工具写入成功仍不能验收带末端运动**　`firmware/src/desk_site.c` 的 `apply_tool` 更新模型和工具半径，但桌面构建还选择了 `M6_PASSIVE_RETENTION`。`motor/six_axis.c` 的 `m6_group_plan` 在此模式下要求末端变换和裸座完全相同。用该函数离线对照，裸座通过，两个目录工具均在此处返回 `LIFT_CONFIG`。r18 提前在 `PLAN` 返回 `preview_only=true`，`ENABLE` 返回 `tool_unsupported`。回环测试替代了硬件执行器，不能作为带末端运动验收。不要在实物已装工具时把描述改成裸座来规避该检查。

## USB 接入与握手

| Linux 接口后缀 | 功能 | 使用方式 |
| --- | --- | --- |
| `-if00` | Zephyr Shell | 保留 `m6 info`、`m6 desk-status`、`m6 desk-telemetry` 诊断。不要向该口写二进制控制帧 |
| `-if02` | 原生控制口 | 按设备序列号匹配，PC 示例以 115200、8N1、独占方式打开。不要依赖 `ttyACM` 编号 |

1. PC 用固定的主机 ID，示例为 `0x11223344`。先以 MASTER 向 `0xFFFFFFFF` 发送类型 3、命令 0、空载荷的枚举帧。等类型 4、设备类型 2、目的为本机的 NODE 回复，从源地址取主控 ID。
2. 后续请求使用类型 1、命令 `0x4D36`、MASTER 标志 1 和主控单播地址。USB 前缀为大端 uint16，值为 32 加载荷字节数。每个请求和回包最多 1024 字节载荷，整帧最多 1058 字节。按长度拼包、验 CRC、筛选地址、角色和命令，再解析 JSON。忽略框架心跳。
3. 首帧应用请求为下列握手。成功回复中 `session` 在顶层，设备能力在 `data` 内。记录设备、来源、构建、轴数、能力、工位、版本和时间参数。`actuation=true` 只说明固件支持带动力任务。

```json
{"v":1,"id":1,"op":"HELLO","args":{}}
```

```json
{"v":1,"id":2,"op":"STATE","args":{},"session":"000003e8-00000001"}
```

4. 第二条起替换实际 `session`，每个新请求使用严格递增的 uint32 `id`，从 1 开始。键、操作名和标识符使用未转义 ASCII，整数参数用整数字面量。无额外键、重复键、非有限数、行尾换行或 NUL。单控制端按序处理，响应按 `session + id + op` 匹配。成功取 `data`，失败取 `error` 和可选 `detail`，无有效会话时 `session` 可为 null。
5. 主控同一时刻只保留一个计划。相同源在无活动任务时再次成功握手会创建新会话，清空计划、许可、请求缓存和任务记录，**不清空 RAM 工具**。执行中重握手会收到 `busy`。多次运行 CLI 会分别建会话，不能把上个进程的计划交给下个进程执行。

## 23 个操作速查

每个操作都带 `args` 对象，无参数时传 `{}`。方括号内的数字表示数组长度。所有位姿均按 `[X,Y,Z,Rx,Ry,Rz]` 排列，采用 mm、度和固定轴 `Rz × Ry × Rx`。速度用 rad/s，力矩用 N·m。关节顺序固定为 J1 至 J6。

| op | args 必填内容 | 成功 data 及处理 |
| --- | --- | --- |
| `HELLO` | 空 | `device,source,profile,desk_rev,axes,actuation,fixed_target,done_pm_deg,ops,kinds,max_payload,tool_contract,tool_rev,zone_rev,station,heartbeat_ms,lease_ms,request_timeout_ms,j4_arrive_deg` |
| `STATE` | 空 | 六轴状态、工作点、故障和任务，见下表 |
| `AXIS` | `axis` 为 1–6 | `at_ms,axis,id,sign,master,mode_id,timeout_ticks,ratio,pvt_max,pm_rad,xout_rad,q_deg,velocity_rad_s,effort_nm,current_a,drive_state,mos_c,motor_c`。这里的 data.id 为电机编号 |
| `GET_TOOL` | 空 | `tool_rev,tool`。读回七字段描述，重启默认 rev 1 裸座 |
| `SOLVE_TOOL` | `tool,xyz_mm[3],rpy_deg[3],zone_rev` | r25 只读试算，返回 `tool_id,start_deg,end_deg,end_tcp,min_s,zone_rev,preview_only`，不生成计划 |
| `SET_TOOL` | `expected_rev,tool` | 新 `tool_rev,tool`。旧计划与执行许可作废 |
| `GET_ZONE` | 空 | `zone_rev,spec`。编译工位只读，当前 rev 1。与 `HELLO.station` 的配置摘要用途不同 |
| `GET_JOINT_CONFIG` | 空 | 读取 MCU Flash 中的复位角和六轴限位，回 `home_deg/home_valid/limits_deg/target_limits_deg/j6_limits_deg/limit_valid/persistent` |
| `SET_HOME` | `q_deg[6]` | 六轴失能且停稳时保存整组复位角 |
| `SET_JOINT_LIMIT` | `axis,min_deg,max_deg` | 写入一个关节的自定义限位，必须在模型范围内 |
| `CLEAR_JOINT_LIMIT` | `axis` | 恢复该关节的模型默认限位 |
| `FK` | `q_deg[6],tool_rev` | `tcp[6],tool_rev`，当前工具工作点的基座位姿 |
| `IK` | `xyz_mm[3],rpy_deg[3],tool_rev` | `start_deg[6],solutions_deg,tool_rev`。最多 8 组解。需要指定分支时选解再规划 MOVEJ |
| `REACHABILITY` | `xyz_mm[3],rpy_deg[3],tool_rev,zone_rev` | 只读，返回原目标可达性、原因与候选。可选容差和策略见下文 |
| `PLAN` | `kind,tool_rev,zone_rev` 和目标 | MOVEJ 给 `q_deg[6]`，MOVEP 给 `xyz_mm[3],rpy_deg[3]`。均可选 `duration_s`。返回 `plan_id,expires_ms,start_deg,end_deg,end_tcp,duration_s,segments,tool_rev,zone_rev,preview_only` |
| `ENABLE` | 空 | 已有计划时申请短期执行许可，返回 `mode,enabled,locked`。此时可为 READY 且 enabled=false |
| `EXECUTE` | `plan_id` | 一次消费计划，回 `task_id,status=ACCEPTED`。PC 保留此次请求的 id 作为 execute_id |
| `HEARTBEAT` | 空 | 返回 `at_ms,lease_ms`。仅延续已建立的许可，过期不能复活 |
| `TASK` | `task_id` 或 `execute_id`，二选一 | `task_id,execute_id,status,at_ms,error` 及可选 `detail`。任务失败时顶层仍可为 ok=true |
| `STOP` | 空 | 取消计划并请求停止，返回 `mode=STOPPING,locked=true`。另查实际结果 |
| `ESTOP` | 空 | 上述停止请求另置软件禁止标志，返回 `mode=STOPPING,locked=true`。硬件急停独立 |
| `DISABLE` | 空 | 在稳定的带电保持阶段申请释放，回 `mode=STOPPING,enabled=true,locked=true`。运动中或已失能时可报 busy |
| `CLEAR_FAULT` | 空 | 排除故障并确认现场状态后显式请求。成功回 `mode=LOCKED,enabled=false,locked=true`。不启动任务 |

## 状态判断与单位

| STATE 字段 | 如何使用 |
| --- | --- |
| `at_ms,mode,enabled,locked,fault,task_id` | 采样时刻、设备模式、动力状态、锁定标志、故障或 null、活动任务或 null。完成后另查 TASK |
| `q_deg,target_deg,tcp` | 实测关节角、当前参考角或 null、工作点基座位姿。J5 已换算方向，勿再次取反 |
| `velocity_rad_s,effort_nm,pm_rad,drive_state` | 各六项。pm_rad 是电机反馈角，AXIS.xout_rad 是输出编码器原始方向。原始驱动状态 0 为失能，1 为使能 |
| `current_a,current_source` | 当前为 null 和 none，不能当作 0 A |
| `tool_rev,tool_type,zone_rev` | 与 GET_TOOL 和 GET_ZONE 对账。工具描述、数字版本和工位摘要分别核对 |
| `phase,run_seq` | 当前可读阶段常见 −1 监视、3 起始保持、4 运动、5 到位交接。run_seq 为控制会话记录，不能替代 task_id |
| `aux,aux_latched,desk_inhibit,aux_state` | 辅助触点原始状态、触点锁存、软件禁止、触点诊断。正常值依次为 0、false、false、closed |
| `watchdog_ok_mask,timeout_ticks` | 期望掩码 63 和六个 2000，表示驱动通信超时 100 ms。与 USB 许可期分开 |
| `stop_state,quiet_ms` | 失能采样可能为 sampling、moving、sample_gap、watchdog_mismatch 或 observed_still。保持和运动期间为 active |

从 r24 起，若 `STATE` 返回 `ok=false`、`error=feedback`，顶层 `detail` 可含 `reason`（例如 `can_tx_error`、`can_bus_off`、`can_rx_timeout`、`can_tx_timeout`）和 `axis`（1–6 表示扫描到的关节，0 表示未定位）。旧版和部分错误可能省略详情。此时仍可单独读 `GET_JOINT_CONFIG`，实时角度应显示为不可用。启动时，仅对上述临时 CAN 错误在总线干净停机后重试只读扫描，最多 4 次，等待 250、500、1000、2000 ms。不会自动清驱动故障、使能或重发运动。

失能静止确认可连续读取 `STATE`，建议间隔 150–250 ms。主控在采样间隔超过 500 ms 时重新计时。至少连续 3000 ms，所有驱动失能、各轴角度跨度小于 0.1°、各轴电机速度绝对值不超过 0.05 rad/s 且超时配置正确，才得到 `observed_still`。一次 `STATE` 返回 `feedback` 时不能使用上次读数代替。到位保持用 `TASK=DONE`、`enabled=true`、六轴状态均为 1、`phase=5`、无故障及实际角度误差综合确认。

## 处理 aux_stop 和只预览

| STATE.aux_state | 含义和处理 |
| --- | --- |
| `open` | H1.7 / PE2 断开。检查物理急停、辅助停止与接线，软件无法解除物理断开 |
| `input_error` | GPIO 读取异常，排查硬件及配置 |
| `ack_required` | 触点已闭合，仍有停止锁存。上电后也可能出现。先核实现场、六轴失能和连续停稳，再由操作员点击清除故障，发送一次 `CLEAR_FAULT` |
| `closed` | 触点闭合、无辅助锁存。仍需核对 `fault`、`desk_inhibit`、通信与实际驱动状态 |

旧板未报 `aux_state` 时，先查 `aux`，负数为读取异常，正数为断开，0 时再查 `aux_latched`。r18 拒绝规划时也可能在 `error=fault` 的 `detail` 中报告 `reason=aux_stop` 和 `aux_state`。不要自动循环清故障。

1. 清除成功后重读 `STATE`。六轴失能、无故障、`mode=LOCKED` 是正常待规划状态。等待 READY 才允许 PLAN 会卡住。保持中可能已显示 READY，仍要为每段重新申请执行许可。
2. 完成 IK 和 PLAN，把 `plan_id`、起点、目标、时长、工具与工位版本绑定到本次预览，展示给操作者。只有 `preview_only=false` 的裸座计划可执行。若只发 IK 和 PLAN，实机始终不会动。
3. 人工确认后，在同一会话内发 `ENABLE`，读 `STATE`，核对 `mode=READY, locked=false, fault=null` 且没有活动任务。初次动作前的 `enabled=false` 正常。发送一次 `EXECUTE`，其 `args` 为 `{"plan_id":"本次计划号"}`，必须用实际计划号。按下文轮询并保活。计划过期、输入或起点变化都需重新预览。
4. 实机已验证从约 27.5 mm 高度回本工位 home，再从实测保持姿态到裸座水平点。两段计划各 9 秒，均收到 DONE，全程保持供力。水平点单独保存，未覆盖 home。[点位记录](../../protocol/examples/desk-home-level.json) 仅供本工位核对，不能替代现场读取、规划与确认。

## 查询原目标和附近可达点

先核对 `HELLO.data.ops` 含 `REACHABILITY`。在未申请执行许可、无活动任务且状态正常时调用。查询不签发或替换计划，不延长许可，不启动电机。使用本次读回的工具与区域版本。下面是[离线回环](../../protocol/examples/desk-v1.json)第 37 组，已写回裸座，所以工具版本为 4。

```json
{"v":1,"id":37,"op":"REACHABILITY","args":{"xyz_mm":[13,-111,195],"rpy_deg":[-107.67419,-10.32012,-171.96492],"policy":"BEST_EFFORT","position_tolerance_mm":10,"orientation_tolerance_deg":5,"max_candidates":3,"tool_rev":4,"zone_rev":1},"session":"000003e8-00000001"}
```

| 可选参数 | 取值与默认值 |
| --- | --- |
| `policy` | `STRICT` 仅查原目标，`KEEP_POSITION` 固定 XYZ 只调角度，`KEEP_ORIENTATION` 固定 RPY 只调位置，默认 `BEST_EFFORT` 允许两类备选 |
| `position_tolerance_mm` | 0–100 mm，默认 0 |
| `orientation_tolerance_deg` | 0–45°，默认 0 |
| `max_candidates` | 整数 1–3，默认 3 |

- `ok=true` 表示查询完成。只有 `data.reachable=true` 表示原目标可达，此时只返回原目标。否则 `reason` 可为 `ik_failed`、`joint_limit` 或 `collision`，`axis` 为 1–6 或 0（无特定轴）。多组解均失败时报告首组原因。
- `data.tool_rev,zone_rev` 用于核对版本。`execution_supported` 表示工具类型支持执行。它不代表本次目标可达或已获得许可。
- `candidates[]` 含 `xyz_mm,rpy_deg,q_deg,position_error_mm,orientation_error_deg`。误差表示相对请求的名义调整量。上面 r18 历史样例的首个建议是姿态不变、Z 从 195 提到 200 mm。r22 的[主控回读示例](../../protocol/examples/desk-reach-r22.json)中 J4 受限，固定 XYZ 后首个建议只改俯仰角 0.46875°。若必须水平，使用 `KEEP_ORIENTATION`。
- 当前只检查从实时起点直达的关节路径，依距离尝试最多 8 组逆解。原目标不通过后，依次按容差的 50%、75%、100% 尝试逐轴正负偏移，每次只改一个分量，最多粗查 36 次。从 r22 起，每个找到解的方向再向原目标二分细查至多 4 次，按所用容差比例从小到大返回，达到请求数量后结束。时限或报文空间不足时 `truncated=true`。空数组表示本轮没找到，无法推断全局不可达，也不保证找到最近点或绕障路径。
- PC 展示候选，选中后重新 PLAN，核对 `end_tcp`、`end_deg` 和时长，再单独确认执行。需要固定某组关节解时使用 `MOVEJ`。若流程先复位，还要从实际复位姿态复查第二段。不要在运动或已申请许可期间搜索，主控会返回 `busy`。

## r25 临时工具解算

按 `HELLO.ops` 判断是否支持 `SOLVE_TOOL`。传入与 `SET_TOOL` 相同的七字段描述和当前 `zone_rev`。位置以基座系毫米表示，RPY 单位为度。例见[探针、吸盘和两种偏心工具](../../protocol/examples/solve-tool-r25.json)。示例保留板上计算结果，请替换会话和序号。

- 可在失能静止或已经到位保持时试算。运动中或已取得执行许可时返回 `busy`。使用临时几何、有效半径、实测起点、关节范围及工位检查。失败会返回 `tool_invalid`、`stale_config`、`ik_failed`、`joint_limit` 或 `collision` 等原因。
- 成功结果为 `preview_only=true`，没有 `plan_id`，不写入当前工具、Flash 或待执行计划。`min_s` 是规划时长下限。执行前仍要用已安装的实际工具重新规划。不得把试算的 `end_deg` 当成裸座执行许可。
- 临时工具不需要 `tool_rev`。已安装工具的 FK、IK、PLAN 和 REACHABILITY 仍要使用实机最新版本。当前工具中心向量的长度上限为 80 mm，约 90 mm 的夹爪不在本版范围内。

在 MCUMain 中可以运行以下只读命令，工具名也可换成七字段工具描述 JSON 的路径。

```sh
.venv/bin/python protocol_v1_client.py solve-tool probe 52.75981 -138.30103 237.29510 114.95814 -68.43021 -3.02916
```

## 吸盘和探针联调

1. 确认无活动任务、六轴失能停稳、机械对接已完成，读取 `GET_TOOL` 响应的 `data.tool_rev`。工具身份由上位机获得，主控没有自动读头指令。当前写入分支只直接检查任务、驱动使能和速度阈值等条件，连续停稳由上位机另行确认。
2. 取 [目录](../../protocol/tool-catalog.json) 中匹配的 `tools[].tool` 完整对象。工具局部原点是快换座外参考面中心，+Z 朝外。吸盘取顶部圆孔中心，探针取未压缩端面中心。不要把 J6 输出面的总高度直接填入工具高度。
3. 用刚读到的版本写 `SET_TOOL`。以下为初始裸座写入吸盘的离线请求。已知实测偏移时保持 `height_mm=center_mm[2]` 且 `center_mm=tcp[:3]`。平移向量模长 ≤80 mm。非裸工具提供正半径，裸座偏移和角度均为零。质量未知时明确写 null。质量不参与动力补偿。
4. 读回 `GET_TOOL`、`STATE`，确认版本递增一次、全部参数和工具类型相符。用同一帧 `q_deg` 调用 `FK` 和 `STATE.tcp` 比较，再用该 TCP 做 `IK`、`PLAN kind=MOVEP`。不要二次扣除工具高度。工具半径与编译工位半径取较大者，`GET_ZONE` 仍返回编译基值。
5. 每次换头都重新读取和规划。MCU 仅保存在 RAM，重启后必须再次核对实际工具并同步。超时先读回版本和内容，不能盲目重写。

```json
{"v":1,"id":17,"op":"SET_TOOL","session":"000003e8-00000001","args":{"expected_rev":1,"tool":{"id":2,"type":"suction","height_mm":79.2,"center_mm":[-4.5,-7.79423,79.2],"tcp":[-4.5,-7.79423,79.2,0,0,60],"radius_mm":28.5,"mass_g":null}}}
```

| id / type | 局部 XYZ，mm | 局部 RPY，° | 半径，mm |
| --- | --- | --- | --- |
| 0 / bare | 0, 0, 0 | 0, 0, 0 | 0 |
| 1 / probe | 0, 0, 59.8 | 0, 0, 60 | 28.5 |
| 2 / suction | −4.5, −7.79423, 79.2 | 0, 0, 60 | 28.5 |

手工补偿可在上位机按工具和装配位置保存实测的局部 TCP，用 `tool_profiles.make_tool` 构造新描述。只改轴向高度时同步修改三个 Z 值。局部偏移随法兰旋转，基座系中一次测得的 XYZ 残差不能直接当作所有姿态的固定局部偏移。此接口不会改变关节零点。

## 裸座任务时序与异常恢复

1. 先读实时配置与起点。MOVEJ 给六个绝对角。MOVEP 按当前工具求逆解，按关节距离依次选择首个通过路径检查的解，再以关节目标下发，TCP 不保证直线。桌面固件每段只有一个目标，默认每 20 ms 刷新相同的电机目标。从 r23 起，固定目标模式下，连续带电换点时目标角完全相同且仍在到位窗口内的轴沿用上段电机位置与速度指令，实测起点与限位仍逐段复核。速度上限默认 0.55 rad/s，加减速度默认 1.0 rad/s²，Shell 调参会影响后续计算。
2. `duration_s` 可省略，指定时范围为 (0,120] 秒，向上按 20 ms 对齐。最小时长含 1 秒余量，过短返回 `duration` 和 `detail.min_s`。该值不代表实际墙钟耗时。检查 `start_deg/end_deg/end_tcp` 和版本，计划在签发后 30 秒过期，`expires_ms` 使用主控单调时钟。重新规划前丢弃旧计划。
3. 人工确认后发 `ENABLE`，复查 `STATE.mode=READY`，再用同一会话发一次 `EXECUTE`。主控核对起点每轴变化不超过 0.1°、版本、工位及状态。进入许可后按 250 ms 间隔发新 ID 的 `HEARTBEAT`，执行许可 2000 ms。USB 框架心跳不能代替控制心跳。不要让普通查询的 3000 ms 回复超时阻塞心跳或停止处理。当前固件使用串行队列，不能假设 STOP 可抢占已经开始的请求。
4. 轮询 `TASK`。可能看到 `ACCEPTED`、`RUNNING`，终态为 `DONE/FAILED/CANCELLED`。允许跳过中间状态。桌面版没有 SETTLING 事件，也不主动推送。历史共 32 个任务槽，按本会话查询。失败时 `data.error` 可为 `worker`。从 r23 起，若运动中输出轴实测越过关节限位，`data.detail` 还包含 `reason=joint_limit`、`axis`（1–6）及触发周期角度 `measured_deg`。详情可缺省。与 PLAN 拒绝时的顶层 `detail` 区分，切勿拿失能后的角度代替触发值。失联或执行超时后禁止自动重发，原会话尚在时按此次 EXECUTE 的请求 id 查询，失去原会话后先对账并将未确认结果记为未知。
5. 到位后由主控本地保持，任务结束即停止发送该任务心跳。即使断开 PC，保持也可继续。下一段需重新申请许可。释放后轮询 `STATE` 确认失能与停稳。中途停止可能锁存禁止或故障，不假设自动返回 READY。

| 异常 | 联调时的处理 |
| --- | --- |
| 无回包 | 核对 CDC 接口、枚举、MASTER 标志、单播地址、长度和 CRC。超长帧、非法身份或队列拥塞也可能被丢弃 |
| `arguments / tool_invalid / unsupported` | 比对七字段工具和操作能力。未实现操作有可能因未知参数先报 arguments |
| `session / id_conflict / id_expired` | 核对会话、原始请求字节和请求号。普通有效请求缓存最近 32 条，重复同一原包不产生新动作，也不会刷新心跳 |
| `stale_config / plan_expired / start_changed` | 重读工具、工位和实测起点，重新规划。修改数据后必须换请求号 |
| `duration / joint_limit / collision / ik_failed` | 查看最短时长、关节范围、J6、工位和工具 TCP，不能把 IK 有解当成路径已通过 |
| `busy / locked / feedback / fault / unknown_task` | 暂停提交，查询当前任务、驱动和停止状态。未确认停稳不能宣称已停机 |

## 运行当前工作区的客户端

在 `MCUMain` 目录执行只读检查，路径中的设备名由系统实际枚举决定。以下命令仅适用于带项目虚拟环境的工作区，独立联调包可直接使用随附的离线报文。每条命令单独打开并关闭连接。显式选口时在子命令前加 `--port` 和实际协议口路径。

```sh
ls -l /dev/serial/by-id/
.venv/bin/python protocol_v1_client.py hello
.venv/bin/python protocol_v1_client.py state
.venv/bin/python protocol_v1_client.py reachability 0 -130 50 180 0 -166 --mm 10 --policy KEEP_ORIENTATION
.venv/bin/python protocol_v1_client.py axis 5
.venv/bin/python protocol_v1_client.py get-tool
.venv/bin/python protocol_v1_client.py get-zone
```

### 在同一会话内做只读联调

在 `MCUMain` 目录用项目的 Python 运行下面的示例。先关闭其他控制客户端。示例沿用工作区登记的设备，客户端会将其 Shell 路径的 `-if00` 后缀换成 `-if02`。其他主板请将 `DEVICE` 换成枚举出的协议口路径。此例只读取数据并核对配置版本，不写工具、不申请使能。首次握手会建立新会话，已有待查任务时请先在原会话对账。

```python
from contextlib import closing
from desk_run import DEVICE
from protocol_v1_client import NativeProtocolClient

with closing(NativeProtocolClient(DEVICE)) as pc:
    hello = pc.hello()
    print("HELLO", hello)
    if (hello.get("profile") != "desk-posvel" or hello.get("axes") != 6
            or hello.get("tool_contract") != "descriptor-v1"):
        raise RuntimeError("固件与桌面联调版本不匹配")
    state = pc.state()
    tool = pc.get_tool()
    zone = pc.get_zone()
    print("STATE", state)
    print("GET_TOOL", tool)
    print("GET_ZONE", zone)
    for key, reply in (("tool_rev", tool), ("zone_rev", zone)):
        if not hello[key] == state[key] == reply[key]:
            raise RuntimeError(f"{key} 不一致，请重新读取")
    if state["tool_type"] != tool["tool"]["type"]:
        raise RuntimeError("工具类型不一致，请核对实际末端")
    print("FK", pc.request("FK", {"q_deg": state["q_deg"], "tool_rev": tool["tool_rev"]}))
```

比较此处 `FK.tcp` 与刚读到的 `STATE.tcp`，注意关节角和位姿输出已四舍五入。两者由同一模型计算，只能核对数据传递和坐标约定，实物精度还需外部测量。Python 的 `request()` 和各读取方法直接返回成功回包的 `data`。查看原始响应结构请对照离线报文。

### 配置与桌面入口

`protocol_v1_client.py` 支持 `--port`、`plan-movej`、`plan-movep` 及配置写入 `set-tool-catalog`、`set-tool-json`。目录模式可选 bare、probe、suction。JSON 文件只放单个完整工具对象。Python 客户端 `NativeProtocolClient.set_tool(tool, expected_rev=rev)` 可绑定读取时的版本。接入时先看 [37 组离线报文](../../protocol/examples/desk-v1.json)，其中任务进度、采样时间、速度与驱动反馈均为测试值。

在 `MCUMain` 中启动桌面程序可使用 `DISPLAY=:1 .venv/bin/python motion_desk.py`，按本机桌面会话设置 DISPLAY。原生客户端查找相同板号的第二口，可用 `M6_PROTOCOL_PORT` 指定。旧单口 Shell 适配器缺少原生会话和工具写入能力，不可用作二进制命令失败后的重试通道。

### 同事接手后的桌面操作

1. 先关闭其他使用控制口的程序，启动桌面程序并读取姿态。若已带电保持，可直接选择“复位后到指定位姿”。复位使用本工位的 home，水平点填写 `0, -130, 50, 180, 0, -166`，到点秒数填 9。这里是本工位裸座示例，不能用作其他装配的默认值。
2. “附近可达点”按实际起点查询，可选保持朝向、保持位置、位置或朝向可调、仅查原目标。点击候选只回填参数。以原生 USB 连接时，“验证并预览”按 POS_VEL 估算复位和目标两段，主控先检查第一段，PC 检查后续路径，实机每次只执行一轮。离线模拟轮数和间隔不用于实机。
3. 核对图形、目标、时长和现场后，点击“执行当前轨迹到实机”确认。上位机先回 home，已在保持 home 时跳过重复复位。随后从实测姿态重新检查目标段、锁定已预览的关节分支并下发 MOVEJ。任一段失败均不自动重试。到位持续保持。
4. 本次实机联调先用原生 USB 客户端执行并核对两段任务。到位保持约 5 分钟后，12 次输出轴编码器正解的中位高度为 47.39 mm，端面相对水平倾角约 1.74°。这是模型估算，未使用外部量具。更新后的图形入口以 C 分发器回环复测。

## 裸座复位与 Flash 限位

控制协议没有 HOME 命令。上位机用实测起点和已核对的复位记录生成一段或多段 MOVEJ，每段均重新规划和检查。记录属于具体工位，不能把历史样例角度当成默认复位角。

Flutter 调试台从 `GET_JOINT_CONFIG` 取得复位姿态。仅当 `home_valid` 六项均为 true 且 `home_deg` 为六个有限数时可用。空记录可能返回六个零，部分记录可能仍带有旧角度。设备序列号和工位均匹配时，可点击“导入复位角到 MCU”，核对后用 `SET_HOME` 保存本机记录，再独立读取配置验证。角度以 0.001° 为单位保存。导入不会启动运动。示例见[关节配置](../../protocol/examples/joint-config-v1.json)。

从 r21 起，J6 与 J1–J5 共用 Flash 关节配置。用 `SET_JOINT_LIMIT` 写入 `axis=6`，从 `GET_JOINT_CONFIG.limits_deg[5]` 回读。兼容字段 `j6_limits_deg` 仅回显这一对数值。规划及保存复位角时直接使用 `target_limits_deg[6][2]`。从 r22 起，`limit_valid[i]=true` 的轴按 Flash 闭区间取值，两端均可指定。只有未配置的轴继续使用模型默认余量。主机不得再次收窄。早期固件可能缺少这两个附加字段或仍有独立限制，连接时核对 `HELLO.data.desk_rev`。若目标范围下界大于上界，当前限位下没有可用目标。保存成功会使之前的计划与许可失效。实机运动前仍须从实测起点执行 PLAN。

更新限位后，超出新区间的复位角会失效。每次更新后重新读取六轴 `home_valid` 与 `target_limits_deg`。六轴失能停稳后，在 Flutter 顶栏选择“设置复位姿态”，输入六个绝对角度，也可从实测角、关节目标或匹配的本机记录填入。按“预览姿态”查看目标，再按“核对并保存”和“确认写入”。主机发送 `SET_HOME` 并独立回读 `GET_JOINT_CONFIG`，不会启动运动或覆盖电脑的 `home.json`。

从 r21 起允许从自定义限位外向内复位。若实测起点超出自定义限位超过 1°，仅允许直达已保存且六轴有效的复位目标。应将 `GET_JOINT_CONFIG.home_deg` 原样用作 `PLAN` 的 `MOVEJ` 目标。主控在规划和执行前都会核对。r21–r23 还要求起点不超过模型范围 1°。r24 对该复位动作取消模型起点容差限制。使用实测有符号绝对角（−180° 至 +180°）计算路径，不能裁剪到限位。普通运动和中间点不享有该例外。

“复位到保存姿态”优先于模拟、点动和坐标任务。普通任务尚未发送 EXECUTE 时可让位，已经执行的单段先完成并确认保持，再优先复位。停止或任务异常会取消待执行复位。每段最短 8 秒，必要时延长。失能时以小于 500 毫秒的间隔读取 STATE，待 `stop_state=observed_still` 且 `quiet_ms>=3000` 再规划执行。等待时无需使能或清故障。

Python 桌面程序和命令行仍从 `config/home.json` 读取目标。在 Python 桌面程序中点击“重新采样并预览复位”，确认预览后点击“执行当前轨迹到实机”。也可选择“仅复位”后验证。保持中可以复位，已在保持同一复位目标时只复查反馈，不再发送动作。命令行分别用下面两条命令只读预览和重新采样执行。

```sh
.venv/bin/python desk_run.py plan-home --ms 8000
.venv/bin/python desk_run.py run --home --ms 8000
```

`--ms` 是每段的最短计划时长，取 1000 至 120000 之间的 20 毫秒整数倍。主机按电机速度和加速度估算实际运动曲线，驱动器完成位置闭环，额外的到位确认时间不计入预览。直达路径无法通过时，规划器会尝试先收拢肩肘、调整腕部或在收拢后转向，最多三段。每段前复查实测起点、目标和工位。绕行仅在离线模拟端点验证过。

- 失能时要求主控确认连续停稳至少 3 秒。越界轴只能向限位内收回。复位目标、工位和运行中实际关节角仍会检查。带电保持时不接受越界起点。
- J6 按有符号绝对角度规划，不跨 ±180° 自动绕行。未设置或清除自定义限位后，`limit_valid[5]=false`，使用模型范围 −180° 至 +180°。实际装配有线束约束时，应在 Flash 中配置实际可用范围。
- 例如 Flash 中 J6 为 −100° 至 +180° 时，r22 起可保存的目标为 −100° 至 +180°。J4 设为 0° 至 90° 后，MOVEJ 可取 0° 或 90°，−0.001° 和 90.001° 均返回 `joint_limit`。能否执行还取决于其余关节、工位与整条路径检查。
- 起点带跟踪余量时若超出工位，恢复路径可按实测几何检查，目标仍需足够余量。实测姿态与桌面或禁入区冲突时停止。不得假设任意起点均能复位。
- 真实回落起点 J3 为 120.33° 时，实机完成了一段复位，扣除 5 毫米工位余量后预计最小净余量为 5.78 毫米。该结果仅对应这次实测姿态。
- 首轮第三段反向时，J4 输出角仍差约 2.05°，导致超时。固定目标版仅在 J4 电机侧距指令不超过 0.1° 时允许输出轴误差到 2.2°，仍须连续 20 个控制周期满足速度和位置条件。这个窗口用于判定到位，不能消除反向偏差。复测第三段 J4 实测误差为 −2.012°。

首次使用新版主机代码需要在 `MCUMain` 中运行 `cmake --build build`，以更新与固件共用的工位检查库。

## r25 复位和到位判定

- 上位机从 `GET_JOINT_CONFIG` 获取六个有效的 Flash 复位角，使用 MOVEJ。起点已在目标保持时无需再提交。J6 目标正好等于配置上限且起点接近该上限时，本项目复位规划器优先使用上限内侧 12° 的过渡点，条件包括行程足够、起点不处于仅允许直达复位的范围。末段至少 3.5 秒，过渡点与最终目标各走独立的规划及执行流程。此策略属于上位机，第三方直接发 MOVEJ 不会自动拆分。
- 对固定目标版，`HELLO.data.done_pm_deg=0.15` 表示电机位置与本段固定电机目标的到位差上限。连续 20 周期同时检查速度、输出轴和电机位置后报告 DONE。J4 扩展到位区仍要求电机侧误差不超过 0.1°。PM 与 XOUT 的绝对差、末端定位精度都不由这个值表示。MOVEP 逆解与原保持目标的单轴差小于 0.002° 时，可沿用该轴原目标以避免数值噪声重新触发回差。显式 MOVEJ 保留输入。
- 收到 DONE 后核对 `STATE.enabled=true,phase=5,drive_state=[1,1,1,1,1,1]`、目标、无任务、无故障。上位机检查约 50 ms 间隔的连续 6 次采样，要求各轴角度范围不超过 0.1°、反馈速度绝对值不超过 0.2 rad/s，并核对到位误差。超时暂停队列。保持期间无需继续发送目标。
- `STOP` 取消待执行计划，运行中请求停机并失能。`DISABLE` 用于正常结束保持。两者都不能作为带电暂停。停稳后要保持姿态时，等任务 DONE 并继续读取 STATE 即可。收到停机回包或失能掩码 63 仍需核对停稳和故障状态。实测 J5 可能在失能后继续回落。

## 抖动排查

历史实机记录（r16）中，三个近桌目标和一个复位点各用一条 MOVEJ，共约 24.49 秒，最后持续保持。该记录只作旧路线对照，当前构建、工位和工具需单独核验。

达妙 POS_VEL 接收目标位置和速度上限，驱动器内部负责加减速和位置闭环。主控只下发最终目标和 RAM 运动参数，不生成逐周期位置轨迹。每 20 毫秒刷新同一目标是驱动器看门狗和状态监控需要。旧版在接近目标时根据反馈逐次修正目标角，停车后仍可能继续修正。桌面版默认将每段目标角固定到保持结束。沿用原来的电机增益设置。取消微调可能留下更大的静态偏差，需对比实机输出轴误差、速度和反馈力矩。

用同一组静止 J4 反馈回放 25 帧，旧版接近目标和保持阶段各改动 21 次目标，新版均为 0 次。这个测试测的是指令变化次数，无法衡量机械振幅。近桌脚本默认按三个正式点和复位点直达，去掉原来的六个插值点。每段保留停稳确认，额外停留由 `--hold-ms` 控制。传入 `--max-step-deg 30` 恢复原十段路线。离线预览同时检查关节插值和六轴按默认参数独立加减速的估算路径。开始前会先复位，已经在复位点稳定保持时不重复下发复位命令。

```sh
./desk_low_table.py --ms 1000 --hold-ms 300 --dry-run
```

## 重新上电后排查 CAN

桌面固件在监视状态出现扫描故障时，可以通过 Shell 运行 `m6 probe-axis 3`。轴号为 1 到 6。该命令单独查询指定轴的状态、驱动 ID、模式和通信超时寄存器，不写参数、不使能、不清除故障。仅在 `ok=true` 时使用返回的驱动状态，超时时的零值不能证明失能。可用 `m6 probe-drives` 复查整条总线。每轴重新上电后都要核对 `timeout_ticks=2000`，若为零，确认六轴失能、急停及面板停止均解除后，在桌面程序点击“清除故障”或执行 `.venv/bin/python desk_run.py clear`。新版桌面固件在明确清除故障时才会将为零的通信超时恢复为 100 毫秒，并复查六轴读回值。该操作不保存到电机闪存，不覆盖其他非零配置，也不触发运动。

## 构建和打包

在 `MCUMain` 目录运行下列命令。这里仅生成文件，不会刷板。共享工程需要配套的 `mcu_comm` 和 `mcu_base_app` 修改。测试旧版微调逻辑可另建构建目录并设 `-DM6_DESK_FIXED_TARGET=OFF`。

```sh
../../.venv/bin/west build -b fk723m1_zgt6 firmware -d build/joint-protocol-check -- -DM6_JOINT_PROGRAM=ON -DM6_DESK_MOVE=ON -DM6_DESK_POS_VEL=ON -DM6_DESK_FIXED_TARGET=ON
../../.venv/bin/python firmware/package_joint.py build/joint-protocol-check build/desk-usb-v1-$(date +%Y%m%d-%H%M%S) --desk
```
