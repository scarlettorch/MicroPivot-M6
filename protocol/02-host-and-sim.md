# 上位机 HTTP 接口与仿真运动命令

[协议目录](README.md) · [主控 USB v9](01-usb-v9.md)

**当前只读 v9 没有通用六轴运动和孪生跟随接口。** 上位机可读取实机反馈、更新主控 RAM 中的工具参数、查询解算结果。预演关节角和末端位姿都不会驱动电机。下文的运动命令仅供 MuJoCo 和回环固件调试。

| 入口 | 默认地址 | 从 `state` 识别数据源 | 可用范围 |
| --- | --- | --- | --- |
| 实机镜像 `live` | `http://127.0.0.1:8766` | `source="can_readonly"`、`mode="readonly"`、`api=9` | 实机反馈、工具、规划、本机区域和轨迹预演 |
| MuJoCo `web` | `http://127.0.0.1:8765` | `source="mujoco"` | 仿真反馈、工具、规划、虚拟运动、外力演示 |
| 独立单轴仿真 | `http://127.0.0.1:8767/axis-debug` | `GET /axis-debug/state` 返回 `control="simulation"` | 单个虚拟电机维修操作，不连接串口 |
| Zephyr 回环 | USB CDC 或虚拟串口 | `source="loopback"` | 理想关节反馈、虚拟运动，CAN 关闭 |

端口可改。先查状态确认数据源。关节向量按 J1 到 J6 排列，软件限位依次为 ±180°、±75°、±120°、±180°、±90°、±180°。位姿为 `[x,y,z,roll,pitch,yaw]`，位置用 mm，角度用 °，旋转为 `Rz(yaw) Ry(pitch) Rx(roll)`。目标和反馈使用基座坐标系，原点在底座安装面中心。工具偏移使用裸快换座局部坐标系。

v13 的本机镜像仍不转发动力控制。HTTP `/state` 的 `firmware=wrist-v13` 与 `wrist_phase` 可供显示，阶段在镜像独占串口连接时读取。启动本机卸载面板前关闭镜像。两者不能同时使用。

## 本机调试入口

已启动服务时，同一台电脑可直接用下面的请求查看状态及预演。只读镜像占用板端串口，直接做 USB 联调前应先退出镜像。

```sh
curl -sS http://127.0.0.1:8766/state
curl -sS -H 'Content-Type: application/json' -d '{"xyz_mm":[170,20,75],"rpy_deg":[180,0,-110]}' http://127.0.0.1:8766/plan
```

完整工程中进入 `MicroPivot-M6/MCUMain`，在已安装依赖和已生成 `build/libm6.so` 的环境中运行 `python3 m6.py web` 可启动仿真。实机镜像用 `python3 m6.py live <主控串口路径>`。独立协议包无需工程即可使用 [仿真回包记录](examples/loopback.json) 测试解析。

## HTTP 约定

服务仅监听本机。POST 使用 UTF-8 JSON，请求头 `Content-Type: application/json` 须精确匹配，带 `Content-Length`。Host 仅接受 `127.0.0.1:端口` 或 `localhost:端口`，Origin 可省略，提供时须等于 `http://` 加 Host。正文非空，`/command`、`/plan`、`/tool` 最多 512 字节，其余 POST 最多 16384 字节。实机镜像拒绝重复字段、NaN 和 Infinity。

先检查 HTTP 状态，再解析业务结果。未知 GET 返回 404，未知 POST 或媒体类型不符返回 400，来源不符或实机镜像拒绝转发命令返回 403，这些响应可为 HTML。HTTP 200 仍可能返回 `{"ok":false,"error":"busy"}`。错误文本有时包含底层异常。超时或 `unconfirmed` 时重新读取状态和工具，避免自动重发写请求。

| 方法与路径 | 请求及返回 |
| --- | --- |
| `GET /`、`GET /view` | 分别返回 HTML 控制台和最近渲染的 JPEG。实机画面随反馈更新，读取图片不会刷新 CAN 状态。 |
| `GET /state` | 返回当前状态，附加 `sim_s`、`contacts`、`limits`。三者分别是模型时间、模型接触数和六轴正限位角。实机镜像只更新运动学，不能据此推断实机接触。 |
| `POST /command` | 正文可为相机数组 `[105,-18,0.62]`，依次为方位角、仰角和距离（°、°、m），成功返回 `{"ok":true}`。命令用 JSON 字符串传入，例如 `"estop"`。 |

实机 `/state` 包含 USB `state` 的 `q_deg`、`tcp`、`tool`、`tool_mm`、`velocity_rad_s`、`effort_nm`、`drive_state` 和 `estop` 等字段。实测电流暂缺，`current_a=null`、`current_source="none"`。另有 `api`、`heartbeat_ms`、正解位置偏差 `fk_error_mm` 和六份 `axes` 详情。主状态逐次读取，`axes` 首次及缓存超过 5 秒时刷新。符合工作区条件时附带 `points_mm` 和当前 `view_id`，无预演时 ID 为 `null`。

v13 实机镜像的 `GET /state` 可选返回 `wrist_geometry`。该字段由上位机利用已有反馈计算，不向主控发送额外命令。它始终带有 `actuation=false` 和 `motion_permitted=false`，只对本机已保存的 `revision` 生效。区域修改、状态丢失或版本不符时请清除旧结果。

| `wrist_geometry.status` | 显示方式 |
| --- | --- |
| `no_workcell`、`invalid_workcell`、`workcell_changed` | 工作区未保存、不可读或已变化。无间隙结论 |
| `pose_unavailable` | 当前状态或位姿不适用。无间隙结论 |
| `model_clear`、`restricted` | 读取 `geometry.link`、`geometry.zone` 和 `geometry.clearance_mm`。对应限制最大的连杆、边界或障碍物、带符号的模型余量。该值已扣除 `geometry.deviation_mm` 等偏差余量 |

计算覆盖裸座 J6 从当前姿态正向 0.15° 再返回，包含其余轴的双向偏差。模型无法测量实际净空、工装受力、线缆或故障后的运动。即使未检出越界，也不会自动执行或替代现场面板的独立复核。

实机 `/command` 仅接受相机数组和三个精确字符串 `"estop"`、`"reset-estop"`、`"heartbeat"`。前两者成功回传 `ok,source,estop`，心跳回传 `ok,source,heartbeat_ms`。**这里的锁仅控制工具参数写入**。主控上电锁定，六轴失能才可解锁，750 ms 内有效心跳可续期，状态轮询不续期。无会话时心跳返回 `no_session`。不支持任意 USB 命令透传。

## 单轴维修

8766 与 8767 的 `GET /axis-debug` 返回独立页面，`GET /axis-debug/state` 返回六轴反馈和控制状态。检查 `ok`、`source` 和 `control`。仅当来源为 `mujoco` 且 `control="simulation"` 时才可调用仿真控制接口。两种来源都返回 `actuation=false`、`motion_permitted=false`，没有真实运动许可。见[逐次请求及反馈样例](examples/axis-debug.json)。

- 8766 提供 `source="can_readonly"`、`control="readonly"`、`mode="readonly"`。单轴页重新获取逐轴寄存器和整组状态。单轴 POST 返回 `ok=false, error=readonly`，没有对应的实机运动 USB 命令。
- `axes` 按 J1 至 J6 提供 `id, q_deg, velocity_rad_s, effort_nm, drive_state, current_a, timeout_ticks, motor_c, mos_c, mode_id`。未知值为 null。当前真实反馈没有电流读数。力矩单位为 N·m。实机时间计数 2000 对应 100 ms。
- 8767 的 `mode` 为 `disabled`、`hold` 或 `jog`。同时仅允许一个轴，`selected` 为轴号，`target_deg` 为目标关节角，失能时两项均为 null。`limits_deg` 是六组模型关节下限和上限。仿真中未选轴由虚拟工装固定，没有桌面接触模型。

仅限 8767 上的 `POST /axis-debug`。使用 JSON 对象，每次传入 `axis`（整数 1 至 6）、`revision`（上一次读取或应答中的版本整数）和 `action`。仅 `jog` 另需 `direction`。不接受额外字段。成功返回完整状态，失败返回 `ok=false` 及 `error`。

| action | 效果 |
| --- | --- |
| hold | 从 disabled 开始，用选中关节的即时角度建立保持 |
| jog | 从 hold 开始。direction 必须是整数 −1 或 1。目标变化率 1°/s，单次最多 2°，到限转入 hold |
| stop | 从 jog 回到 hold，按停止时的反馈角保持。已经保持时幂等 |
| disable | 撤销选中轴的位置伺服输出，确认 disabled 后才可换轴 |
| refresh | 仅为当前轴续期，不能开始或恢复动作 |

状态转换时版本递增。使用本机时间，仿真操作有效期 800 ms，页面前台操作期间约每 200 ms 续期。查询不续期。失焦后请求失能并停止续期。旧版本返回 `stale_revision`，其他轴返回 `axis_busy`。到限和操作同时发生时，前一版本的 stop 或 refresh 可读回新保持状态但不续期，前一版本的 disable 可撤销同轴刚进入的保持。发生未知结果时停止续期，重新查询，避免自动重发。仿真续期和驱动器的通信超时为两个独立参数。

## 工具和位姿预演

### POST /tool

上位机读取工具并确认换头后，提交以下两种正文之一。简写 `{"length_mm":50}` 代表 ID 0、沿快换座 +Z 偏移 50 mm、零安装角、质量未知。完整示例如下。

```json
{"id":42,"tcp":[3,-2,34,0,15,25],"mass_g":75}
```

`id` 为 0–65535 整数，偏移向量长度 ≤80 mm 且 z ≥0，每个安装角在 ±180° 内。`mass_g` 可省略或为 `null`，数值须非负，仅记录。工具信息用于计算 TCP，接口不驱动换头机构。

实机 v9 要求工具写入权限有效、六轴均失能且各轴绝对速度 ≤0.05 rad/s。服务写入后独立回读，成功返回 `{"ok":true,"source":"can_readonly","tool":{"id":42,"tcp":[3,-2,34,0,15,25],"mass_g":75}}`。仿真成功返回完整状态。旧版兼容路径（`api=8`）只接受最多三位小数的 `length_mm`，回传 `tool_mm`，完整资料会返回 `requires_v9`。

### POST /plan

两种 HTTP 服务均可预演。下例指定工具轴相对竖直向下倾斜 20°，朝基座 +X 偏转，绕工具轴自转 110°，最后沿工具轴接近 10 mm。

```json
{"xyz_mm":[170,20,75],"tilt_deg":[20,0,110],"approach_mm":10}
```

- `xyz_mm` 必填，三个分量各在 ±1000 mm 内。省略姿态时保持当前 TCP 朝向。指定姿态只能选 `rpy_deg:[roll,pitch,yaw]`（各 ±180°）或 `tilt_deg:[倾角,方位角,自转角]`（0–180°、±360°、±360°）。方位角从 +X 朝 +Y 增加，完整旋转为 `Rz(方位角) Ry(-倾角) Rx(180°) Rz(自转角)`。
- `approach_mm` 可选，范围 0–80，默认 0。正值表示先到达“目标位置减去接近距离乘以目标 TCP 的 +Z 单位向量”，再定姿进入目标。
- 仿真须处于 `idle`。实机要求六轴失能且各轴绝对速度 ≤0.05 rad/s，可保持软件锁定。v9 在主控求逆解和第一段直线，第二段接近由本机计算。仿真和旧版兼容路径均在本机计算。
- 成功字段为 `ok,actuation=false,input,planner,pose,start_deg,solutions_deg,approach_mm,line`。`input` 表示反馈源，`planner` 表示逆解来源。`solutions_deg` 最多 8 组六轴角，按与起点的关节距离排序。无解返回 `ik_failed`。
- **终点有解仍可能无法走直线。** 顶层 `ok=true` 时另查 `line.ok`。成功时 `line.segments` 为一或两段，每段含 `source,start_deg,end_deg,start_tcp,end_tcp,duration_s,segments,actuation`，段内 `segments` 为插补段数。失败时如 `"line":{"ok":false,"error":"line_failed"}`。本接口不检查工作区域。

用 MuJoCo 默认零关节角和裸快换座测试上述请求，得到 4 组终点解，同时 `line.error="line_failed"`。这一组合可用于测试上位机如何分别显示逆解和路径结果。

## 实机镜像的工作区与轨迹

### POST /verify-arm

仅登记的 v13 实机镜像，主控软件锁定、腕部阶段 locked、六轴静止失能、裸快换座。请求正文只接受空对象 `{}`。一次调用完成一轮，不排队、不重发、不调整 TIMEOUT、不向电机发送目标。浏览器等待上限为 20 秒。自检期间不应解锁或切换工具。只在需要时手动发起，勿轮询此接口。

```sh
curl --max-time 20 -sS -H 'Content-Type: application/json' -d '{}' http://127.0.0.1:8766/verify-arm
```

[实测摘要与字段示例](examples/verify-arm.json)中 `ok=true` 表示诊断完成。即使一条或两条路径失败，仍会返回已完成的诊断结果。成功应答始终有 `actuation=false` 和 `motion_permitted=false`。不要将结果转换为运动请求或许可。其他错误应答可能只有 `ok=false` 和 `error`。

如果 19 笔计时中的反馈检查失败，可能额外返回 `feedback` 对象。先检查 `ok=false`，再读取 `feedback.id, cycle, rc`。当采样位置和诊断字段完整时，另含 `step, reg, reason, value, limit, elapsed_us, q0_rad, pm0_rad`，含义见 [USB 协议 8.1 节](01-usb-v9.md)。具体原因缺失时按未知处理，勿解析中文 `error` 推测。若有 `report_file`，在本机报告的 `evidence.diagnostic.log` 中可找到原始回复。

| 字段 | 含义 |
| --- | --- |
| `started_at, checked_at, report_file` | 带 UTC 偏移的起止时间和本机 build/readings 中的文件名。原始文件分为 summary 和 evidence |
| `samples, q_deg, tcp, drive_state, timeout_ticks` | 61 轮逐轴复读和主状态采样，返回最后一组角度、位姿、状态和超时计数。正常为 6 个 2000，等于 100 ms |
| `span_deg, pm_span_deg, peak_speed_rad_s, peak_effort_nm, max_temp_c, max_fk_error_mm` | 轴序 J1 至 J6，统计角度与电机 PM 极差、速度及力矩绝对值峰值、电机或 MOS 最高温。极值含计时前后附加读数。最后一项是主控与模型的最大正解位置差 |
| `bench` | 主控 bench-cycle19 读回。每轮 19 笔查询，共 120 轮。max_elapsed_us 含启动延迟，status_only_proxy=true，未测试控制帧或负载 |
| `plans` | 逐项判读 dz_mm、solutions、line_ok、error。成功时 delta_deg 为直线末点增量，失败时为第一组末点候选的角度增量，无解时为 null。失败绝不自动改走关节路径 |
| `zone_revision, plans[].zone_check, unverified` | 工作区缺失或直线未通过时不返回净空结论。未验证项始终包括校准、承重支撑、独立断电、载荷交接、带载停机及六轴执行 |

### POST /lift-check

仅本机实机镜像可用。正文只接受空 JSON 对象 `{}`。固定裸座、保持 XY 及朝向、沿基座 +Z 上移 5 mm、计划 3 秒。主控须锁定且六轴静止失能。主机重新读取轴状态和 USB `lift-plan`，不执行动作，不接受距离、任意目标或执行字段。

- 成功见[低位实测与主机复算](examples/lift-check.json)。`ok=true` 表示完成验算。顶层 `actuation=false` 和 `clearance_confirmed=false`。未保存的区域得到 `zone_revision=null` 和 `zone_check=null`。`links` 为理想几何采样。
- `motor_audit` 按截断位置码复算。`code_audit` 为新增主机结果，使用最接近目标的整数位置码，旧端可能省略。整组采样 `samples=601`，间隔 5 ms。`min_dz_mm`、`end_dz_mm` 为相对起点最低和最终 TCP 高度变化。`max_backstep_mm` 为最大单步回落，`max_xy_mm` 为最大平面偏移。
- `combinations` 统计相邻周期中已改变位置的轴采用新旧目标的非空更新组合，未变化的重复采样不再计数。第一组以实测关节角为旧值。`min_mixed_dz_mm` 计入实测起点，`above_start` 只表示该离散模型的 TCP 未低于起点。`coupler_min_z_mm` 是计入起点的整组快换座网格最低高度，相对底座安装面。`coupler_min_dz_mm` 和 `coupler_mixed_min_dz_mm` 分别是整组和含混合端点的最低高度相对起点的变化。任一结果均不能反映实际支撑或承重。
- 规划失败可返回 `{"ok":false,"error":"line_failed"}`。不得沿用上一次成功轨迹或自动切换为关节运动。[新姿态两次 /plan 查询](examples/upright-plans.json)展示末点有解、直线路径失败以及小行程可解的情况。检查外层 `ok` 后还需要检查 `line.ok`，两次都没有运动输出。

### GET /zones 与 POST /zones

首次读取且尚未保存时返回 `{"ok":true,"actuation":false,"revision":null,"spec":null}`。保存时只传 `revision` 和 `spec`，成功返回 `ok,actuation=false,revision,spec`。更新时提交上次读取的 32 个小写十六进制字符组成的版本号。版本冲突返回 `zones_changed`，应重新读取并核对。保存仅更新本机区域配置，并清除当前预演。

下面是一份 **POST /trace** 草稿示例，其中的 `spec` 也适用于 `/zones`。尺寸仅用于格式示范。提交草稿不会保存区域。

```json
{
  "revision": null,
  "spec": {
    "bounds": {"min":[-500,-500,-20],"max":[500,500,600]},
    "keepouts": [{"name":"挡板","min":[200,50,0],"max":[220,130,120]}],
    "margin_mm": 5,
    "tool_radius_mm": 10
  },
  "request_id": 7,
  "mode": "joint",
  "target": [20,-25,35,10,-30,15]
}
```

所有区域均为基座系轴对齐长方体，`min`、`max` 各含 XYZ 三个数，每项在 ±2000 mm 内且逐项严格递增。`bounds` 是允许范围，`keepouts` 是禁入区数组，可为空。名称去首尾空格后须非空、可打印、唯一且不能为 `bounds`。`margin_mm` 和 `tool_radius_mm` 均为 0–2000 mm。

### POST /trace

仅支持 v9 只读反馈，沿用实机预演的失能和速度条件。五个顶层字段均必填。`request_id` 为 0 至 2⁵³−1 的整数，原样回传用于匹配请求。`mode="joint"` 对应绝对关节目标六元数组，可直接使用选中的 `solutions_deg[i]`。`mode="line"` 对应 XYZ 三元数组或 XYZ+RPY 六元数组，位置各 ±10000 mm，角度各 ±360°，省略姿态则保持起点朝向。该接口不接收 `tilt_deg` 或 `approach_mm`。

| 成功回包字段 | 含义 |
| --- | --- |
| `ok,actuation,source,request_id,view_id,saved` | 计算完成时 `ok=true,actuation=false`。`source="can_readonly"` 表示起点来源，路径由本机计算。`view_id` 标识本次预演。`saved` 仅表示区域内容和版本均匹配已保存配置。 |
| `start_deg,tool,end_deg,end_tcp,duration_s,samples` | 起点、工具、关节目标、计算所得 TCP、计划秒数、完整检查采样数。普通路径最多 1500 个样本，按关节行程采样，时间间隔不均匀。 |
| `actual,target,frames,path,frame,critical` | `actual`、`target` 和每个显示帧均为 8×3 的 mm 坐标，依次是 J1–J6、法兰、TCP。`path` 为显示帧 TCP 点列。`frame` 和 `critical` 是默认显示帧和最小余量帧的零起始索引。 |
| `check,collision,handoff` | 单独检查 `check.ok`。受限时 `collision` 给出限制处的八个点，通过时为 `null`。普通路径 `handoff=null`。 |

`check` 含 `ok,reason,link,zone,index,clearance_mm`，通常还有 `sweep_mm`。`index` 针对完整采样序列，显示帧已抽稀。余量扣除扫掠和预留距离后须大于零才返回 `clear`。其余原因有 `bounds`、`keepout`、`step_too_large`。检查仅覆盖模型活动连杆包围盒和简化工具，不覆盖固定底座、自碰撞、线缆和跟踪偏差。结果不代表实机放行。

| 后续 POST | JSON 正文与结果 |
| --- | --- |
| `/trace/frame` | `{"view_id":"替换为返回值","frame":0}` 仅回看显示帧，目标保持不变。 |
| `/trace/verify` | `{"view_id":"替换为返回值"}` 让主控按预演终点独立求解，回传 `view_id,source,solutions,closest_deg,line_delta_deg`。后两项是最近候选、直线终点与预演目标之间的最大单轴差。主控直线失败时 `line_delta_deg=null`。此处只比对终点。 |
| `/trace/clear` | 发送 `{}` 清除预演。以上三项成功均含 `ok=true,actuation=false`。 |

服务共享一份当前预演。新预演、保存区域、提交工具、锁定或解锁都可能使旧 ID 失效。若返回 `busy`，等待当前计算结束。`feedback_changed`、`preview_changed` 或 `zones_changed` 时重新读取状态和区域再预演。工具变化或任一轴相对起点偏差超过 0.20° 会使起点校验失败。

**J2 工装专用分支** 单独保留 `mode="fixture"`（固定往返曲线）及 `POST /fixture/target`。此分支的目标字段指峰值点，`handoff` 仅用于向独立工装程序交接本机记录，成功返回 `{"ok":true,"actuation":false}`。实机镜像没有执行入口，独立工装固件和面板不属于通用上位机协议。

## MuJoCo 与回环的文本命令

MuJoCo 通过 `POST /command` 接收 JSON 字符串，例如 `"movej 20 -25 35 10 -30 15"`。可选仿真 PTY 和回环串口使用单行 ASCII，例如 `m6 movej 20 -25 35 10 -30 15\r`，逐条等待单行 JSON 应答。下表省略串口前缀 `m6 `，方括号表示可选参数。

| 命令 | 行为或成功字段 |
| --- | --- |
| `state` | 返回 `mode,source,q_deg,target_deg,tcp,tool_mm,tool,effort_nm,current_a,current_source,monitor_a,fault,axis,estop`。`target_deg` 是当前周期参考角。 |
| `fk j1 j2 j3 j4 j5 j6`、`ik x y z roll pitch yaw` | 分别返回 `tcp` 和一组 `q_deg`，不运动。 |
| `solutions x y z roll pitch yaw`、`plan-line x y z roll pitch yaw`、`lift-plan` | 查询候选、直线或定姿沿基座 +Z 上移 5 mm 的预演。返回格式参见 [USB v9](01-usb-v9.md)，来源随实例变化。 |
| `tool length`、`tool id dx dy dz roll pitch yaw [mass_g]`、`tool-info` | 更新后返回状态，单独回读返回 `ok,tool`。 |
| `movej j1 j2 j3 j4 j5 j6 [s]` | 六轴同步到达绝对关节角。 |
| `movep x y z roll pitch yaw [s]` | 对目标位姿求逆解再做关节插补，TCP 路径可弯曲。 |
| `movel x y z [roll pitch yaw] [s]` | TCP 近似直线，省略 RPY 时保持当前姿态，给出 RPY 时同步改变姿态。 |
| `monitor a1 a2 a3 a4 a5 a6` | 各轴绝对电流阈值，单位 A，0 关闭。达到阈值触发 `overcurrent`。MuJoCo 电流为 `estimate`，回环为 `none`，无电流时正阈值返回 `current_missing`。 |
| `stop`、`estop`、`reset-estop`、`clear` | 依次为取消并保持、取消并锁定仿真运动、稳定后解除锁定、异常消失后清故障。清故障保留锁定，解锁不会续跑。 |

运动、换工具和修改阈值要求 `mode="idle"` 且 `estop=false`。运动命令的 `s` 是总秒数，省略时自动计算，上限 120 s。时长越界返回 `error="duration"` 和 `min_s`。其他拒绝原因包括 `joint_limit`、`ik_failed`、`line_failed`、`busy`、`fault` 和 `estop`。命令不排队。

MuJoCo 裸快换座、零关节角时，上述 `movej` 示例返回 `{"ok":true,"duration_s":3.27249}`，表示已受理。轮询状态观察 `moving → settling → idle`。若进入 `fault`，读取 `fault` 和 `axis`（1–6，0 表示非单轴故障）。`state.ok=true` 仅说明查询成功。

回环固件在虚拟运动期间以 `m6 heartbeat` 续期，750 ms 超时取消并锁定虚拟运动，`state` 不续期。独立 MuJoCo 不使用该心跳。MuJoCo 网页还支持 `POST /command` 发送 `"push"`，在虚拟腕部沿基座 +X 施加 5 N 外力 0.35 s，仅用于仿真。

## 本机摄像头与回放

在实机镜像的 `/#localCamera` 手动打开本机相机，浏览器优先选择能唯一识别的 Action 5。首次取设备名可能短暂启用默认视频设备。画面只在本页预览，页面隐藏或停止时释放设备。音频、录制、上传、动作触发和视频联锁都没有启用。相机视角和照片不能证明承重、人员位置、急停状态或机械净空。

`GET /replay` 返回独立 HTML，显示实测起点的三段 MuJoCo 慢动作记录。播放、拖动进度、切换轴号只读取该文件内的数据，不请求硬件。该页面为历史仿真，不表示当前关节角度。报文顺序见 [v1 虚拟联调记录](examples/control-v1-virtual.json)。
