# mcu_comm v2 帧格式与 M6 桌面 USB 接口

[协议目录](README.md) · [历史 USB v9](01-usb-v9.md) · [控制协议 v1](04-control-v1.md) · [离线编解码器](examples/frame-codec.py)

**桌面关节 POS_VEL 构建提供独立的二进制 CDC 端点。** 刷入该构建后，Linux 预期在 `-if00` 接收 Shell 文本命令，在同一设备的 `-if02` 接收二进制帧。

## 公共库已实现的 USB 封装

USB CDC 字节流按 `[2 字节 L][32 字节帧头][N 字节载荷]` 连续排列。多字节整数均为无符号大端。每次先读满 2 字节，检查 `32 ≤ L ≤ 32 + 本机载荷上限`，再累计读取 L 字节。一次读取可以只返回半帧，也可以跨多帧。长度前缀的值为 `L = 32 + N`，线上共 `2 + L` 字节。

下表偏移从帧头第一个字节 `4D` 起算，不含 USB 前缀。

| 偏移 | 字节 | 字段 | 取值 |
| ---: | ---: | --- | --- |
| 0 | 2 | magic | `4D 43`，即 ASCII 的 `MC` |
| 2 | 1 | version | `02` |
| 3 | 1 | type | 1 DATA，2 HEARTBEAT，3 ENUM_REQUEST，4 ENUM_RESPONSE，5 GOODBYE |
| 4 | 1 | flags | bit 0 为 MASTER，NODE 写 0，其余位发送时置 0 |
| 5 | 1 | header_length | `20`（十六进制，即 32 字节） |
| 6 | 2 | payload_length | N，载荷字节数 |
| 8 | 2 | command | 应用命令号 |
| 10 | 2 | device_type | 发送方设备类型，0 表示未指定，M6 当前配置为 `0x0002` |
| 12 | 4 | source | 源设备 ID，范围 `1..0xFFFFFFFE` |
| 16 | 4 | destination | 目的设备 ID，公共库额外允许 `0xFFFFFFFF` 广播 |
| 20 | 4 | sequence | 发送方帧序号，按 32 位回绕 |
| 24 | 4 | timestamp_ms | 发送方启动以来的毫秒数，按 32 位回绕 |
| 28 | 4 | crc32 | CRC-32/IEEE，大端存放 |
| 32 | N | payload | 原始载荷 |

CRC 覆盖帧头偏移 0–27 以及载荷，跳过 USB 前缀和 CRC 字段本身。以去掉前缀的字节串 `frame` 为例，Python 等价算法为 `zlib.crc32(frame[:28] + frame[32:32+N])`。校验使用收到的原始字节，先验 CRC 再解码 JSON。

## M6 当前采用的约定

- PC 以 MASTER 身份广播 ENUM_REQUEST，依据 ENUM_RESPONSE 选择设备。应用命令仅单播，使用 `type=1`、`command=0x4D36`。回复交换源、目的 ID，使用回复方自己的帧序号。按 v1 载荷中的 `id` 匹配回复。框架心跳与应用控制保活相互独立。
- 每帧一个紧凑的 UTF-8 JSON 对象，末尾不附加 NUL、CR 或 LF。桌面关节镜像当前载荷上限为 1024 字节，实际按双方较小的载荷上限执行。无应用分片。严格检查 `L == 32 + N`，校验或格式错误的帧不交给控制逻辑。
- USB 传输层核对实际帧长，公共库事件携带目的地址。M6 应用拒绝广播控制帧。

### 桌面设备枚举

PC 使用 MASTER 标志。枚举的命令与载荷长度均为 0，源 ID 示例为 `0x11223344`。下列第一行是广播请求，第二行是离线节点的单播回复，均包含 2 字节 USB 长度前缀。回复的源地址 `0x4730129A` 仅供测试。实机应取实际回复地址，并在同一连接中保持 PC 的源 ID 不变。

```text
00204d430203012000000000000011223344ffffffff00000001000000002e57690f
00204d43020400200000000000024730129a1122334400000003000000643c9d5b65
```

### 桌面 HELLO 参考报文

示例上位机使用 MASTER、设备类型 0，源 ID `0x11223344`、目的 ID `0x4730129A`、序号 `2`、时间戳 0 ms。地址仅供离线对照。以下 JSON 有 37 字节，帧长 69，含前缀共 71 字节，CRC 为 `0x81B9464B`。

```json
{"v":1,"id":1,"op":"HELLO","args":{}}
```

```text
00 45
4d 43 02 01 01 20 00 25 4d 36 00 00 11 22 33 44
47 30 12 9a 00 00 00 02 00 00 00 00 81 b9 46 4b
7b 22 76 22 3a 31 2c 22 69 64 22 3a 31 2c 22 6f
70 22 3a 22 48 45 4c 4c 4f 22 2c 22 61 72 67 73
22 3a 7b 7d 7d
```

在 `protocol/` 目录使用 Python 3 标准库复现。工具只做 DATA 帧和 JSON 基本检查，不会打开串口。通用编解码器默认使用历史回环 NODE 向量（CRC 0xBB8CE248、上限 2048 字节），生成桌面请求时需附带 `--master` 并限制在 1024 字节以内。

```sh
python3 examples/frame-codec.py --self-test
python3 examples/frame-codec.py pack --master --dst 0x4730129A --seq 2 --timestamp-ms 0
python3 examples/frame-codec.py pack --master --dst 0x4730129A --seq 2 --timestamp-ms 0 '{"v":1,"id":1,"op":"HELLO","args":{}}' | python3 examples/frame-codec.py unpack
```

## 桌面关节镜像的接入状态

1. 桌面关节镜像已适配 Zephyr `USB_DEVICE_STACK_NEXT`，并提供独立于 Shell 的第二个 CDC 接口。`0x4D36` 的 JSON control-v1 应用处理在关节固件中实现。
2. 当前支持状态轮询、正逆解、MOVEJ 与 MOVEP 规划、带保活的任务执行与停止等操作。详见 [05 · 桌面六轴 USB](05-desk-usb.md) 和实际 HELLO 返回值。
3. `CONFIG_MCU_COMM_MAX_PAYLOAD` 当前为 1024。公共库 CAN FD 单帧最多承载 32 字节应用数据，本文约定的桌面原生接口走 USB，不把 JSON 拆到 CAN FD。

核对源码可查 `mcu_comm/lib/mcu_comm/` 下的 `src/protocol.c`、`src/transport_usb_cdc.c`、`src/core.c` 和 `Kconfig`，测试在 `mcu_comm/tests/protocol/src/main.c`。
