#!/usr/bin/env python3
"""M6 DATA 帧的离线封装示例，桌面请求需加 --master。只读写十六进制文本，不访问设备。"""

import argparse
import json
import struct
import sys
import zlib


PREFIX = struct.Struct(">H")
HEADER = struct.Struct(">2sBBBBHHHIIII")  # CRC 前的 28 字节
CRC = struct.Struct(">I")
HEADER_SIZE = HEADER.size + CRC.size
MAX_PAYLOAD = 2048
COMMAND = 0x4D36
HELLO = '{"v":1,"id":1,"op":"HELLO","args":{}}'
VECTOR = bytes.fromhex(
    "0045 4d43020100200025 4d360000 11223344 55667788 aabbccdd 0001e240 bb8ce248"
    "7b2276223a312c226964223a312c226f70223a2248454c4c4f222c2261726773223a7b7d7d"
)


DESK_VECTOR = bytes.fromhex(
    "0045 4d43020101200025 4d360000 11223344 4730129a 00000002 00000000 81b9464b"
    "7b2276223a312c226964223a312c226f70223a2248454c4c4f222c2261726773223a7b7d7d"
)


def check_addresses(src, dst):
    if src == dst or not (0 < src < 0xFFFFFFFF and 0 < dst < 0xFFFFFFFF):
        raise ValueError("请提供不同的单播源地址和目的地址")


def unique_keys(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("JSON 对象含有重复键")
    return obj


def parse_payload(text):
    obj = json.loads(text, object_pairs_hook=unique_keys)
    if not isinstance(obj, dict):
        raise ValueError("载荷须为一个 JSON 对象")
    # 重新编码时同时检查非有限浮点数和无效 Unicode。
    data = json.dumps(obj, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    return obj, data.encode("utf-8")


def pack(
    text,
    src=0x11223344,
    dst=0x55667788,
    seq=0xAABBCCDD,
    timestamp_ms=123456,
    device_type=0,
    master=False,
):
    check_addresses(src, dst)
    _, payload = parse_payload(text)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("UTF-8 载荷超过 2048 字节")
    head = HEADER.pack(
        b"MC",
        2,
        1,
        int(master),
        HEADER_SIZE,
        len(payload),
        COMMAND,
        device_type,
        src,
        dst,
        seq,
        timestamp_ms,
    )
    crc = CRC.pack(zlib.crc32(head + payload))
    return PREFIX.pack(HEADER_SIZE + len(payload)) + head + crc + payload


def unpack(packet):
    frame = packet[PREFIX.size :]
    if len(frame) < HEADER_SIZE or PREFIX.unpack_from(packet)[0] != len(frame):
        raise ValueError("需要完整的单个 USB 包，包含两字节长度前缀")
    (
        magic,
        version,
        kind,
        flags,
        size,
        n,
        command,
        device_type,
        src,
        dst,
        seq,
        timestamp_ms,
    ) = HEADER.unpack_from(frame)
    if (magic, version, kind, size, command) != (b"MC", 2, 1, HEADER_SIZE, COMMAND):
        raise ValueError("仅支持 M6 的 mcu_comm v2 DATA 帧")
    if flags not in (0, 1) or n > MAX_PAYLOAD or size + n != len(frame):
        raise ValueError("标志或载荷长度无效")
    crc = CRC.unpack_from(frame, HEADER.size)[0]
    payload = frame[size:]
    if crc != zlib.crc32(frame[: HEADER.size] + payload):
        raise ValueError("CRC32 校验失败")
    check_addresses(src, dst)
    obj, _ = parse_payload(payload.decode("utf-8"))
    return {
        "src": f"0x{src:08X}",
        "dst": f"0x{dst:08X}",
        "device_type": f"0x{device_type:04X}",
        "master": bool(flags),
        "seq": seq,
        "timestamp_ms": timestamp_ms,
        "command": f"0x{command:04X}",
        "payload_bytes": n,
        "crc32": f"0x{crc:08X}",
        "payload": obj,
    }


def self_test():
    if pack(HELLO) != VECTOR or unpack(VECTOR)["payload"] != json.loads(HELLO):
        raise AssertionError("HELLO 参考向量不匹配")
    limit = '{"x":"' + "测" * 680 + '"}'
    if unpack(pack(limit))["payload_bytes"] != MAX_PAYLOAD:
        raise AssertionError("UTF-8 长度计算错误")
    for invalid in (
        lambda: unpack(VECTOR[:-1]),
        lambda: unpack(VECTOR + VECTOR),
        lambda: unpack(VECTOR.replace(b"\xaa\xbb", b"\xab\xbb")),
        lambda: unpack(VECTOR.replace(b"HELLO", b"HELLo")),
        lambda: pack(limit.replace("x", "xx")),
        lambda: pack(HELLO, dst=0xFFFFFFFF),
    ):
        try:
            invalid()
        except ValueError:
            continue
        raise AssertionError("错误向量未被拒绝")
    if pack(HELLO, master=True, dst=0x4730129A, seq=2, timestamp_ms=0) != DESK_VECTOR:
        raise AssertionError("桌面 MASTER HELLO 参考向量不匹配")
    print("OK  desktop MASTER HELLO  71 bytes  CRC32=0x81B9464B")
    print("OK  legacy NODE HELLO     71 bytes  CRC32=0xBB8CE248")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--self-test", action="store_true", help="校验参考向量和异常输入"
    )
    commands = parser.add_subparsers(dest="action")
    encoder = commands.add_parser("pack", help="JSON 转十六进制，桌面请求请加 --master")
    encoder.add_argument("text", metavar="JSON", nargs="?", default=HELLO)
    for name in ("src", "dst", "device-type", "seq", "timestamp-ms"):
        encoder.add_argument(
            "--" + name, type=lambda v: int(v, 0), default=argparse.SUPPRESS
        )
    encoder.add_argument("--master", action="store_true", help="设置发送方 MASTER 标志")
    decoder = commands.add_parser(
        "unpack", help="解析一个 USB 包，省略参数则从标准输入读取"
    )
    decoder.add_argument("hex", nargs="?")
    args = vars(parser.parse_args())
    action = args.pop("action")
    try:
        if args.pop("self_test"):
            if action:
                parser.error("--self-test 请单独使用")
            self_test()
        elif action == "pack":
            print(pack(**args).hex())
        elif action == "unpack":
            text = args["hex"] if args["hex"] is not None else sys.stdin.read()
            print(json.dumps(unpack(bytes.fromhex(text)), ensure_ascii=False, indent=2))
        else:
            parser.print_help()
    except (ValueError, struct.error, RecursionError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
