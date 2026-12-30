"""Offline interoperability with the protocol team's published examples."""

import json
from pathlib import Path
import runpy
import unittest
import zlib

from protocol_v1_wire import (
    FrameDecoder,
    MAX_PAYLOAD,
    RequestError,
    decode_request,
    dumps,
    encode_frame,
)


EXAMPLES = Path(__file__).resolve().parents[2] / "protocol/examples"
CODEC = runpy.run_path(str(EXAMPLES / "frame-codec.py"))
CASES = json.loads((EXAMPLES / "control-v1.json").read_text())
HELLO = CODEC["HELLO"].encode()
VECTOR = CODEC["VECTOR"]


def changed_header(offset, value):
    """Mutate a single field and recompute the CRC so only metadata can reject it."""
    packet = bytearray(VECTOR)
    packet[2 + offset : 2 + offset + len(value)] = value
    packet[30:34] = zlib.crc32(packet[2:30] + packet[34:]).to_bytes(4, "big")
    return bytes(packet)


class WireTests(unittest.TestCase):
    def test_golden_vector_every_split_point_and_back_to_back(self):
        self.assertEqual(encode_frame(HELLO, 0xAABBCCDD, timestamp_ms=123456), VECTOR)
        for i in range(len(VECTOR)):
            rx = FrameDecoder()
            self.assertEqual(rx.feed(VECTOR[:i]), [])
            self.assertEqual(rx.feed(VECTOR[i:] + VECTOR), [HELLO, HELLO])
            self.assertEqual(rx.dropped, 0)

    def test_round_trip_against_published_codec(self):
        for case in CASES["cases"]:
            request = case["request"]
            sent = CODEC["pack"](json.dumps(request))
            rx = FrameDecoder()
            received = [raw for b in sent for raw in rx.feed(bytes([b]))]
            self.assertEqual(received, [dumps(request)])
            self.assertEqual(decode_request(received[0]), request)
            raw = dumps(case["reply"])
            packet = encode_frame(raw, 0xFFFFFFFF, reply=True, timestamp_ms=42)
            decoded = CODEC["unpack"](packet)
            self.assertEqual(decoded["payload"], case["reply"])
            self.assertEqual(decoded["src"], "0x55667788")
            self.assertEqual(decoded["dst"], "0x11223344")
            self.assertEqual(decoded["device_type"], "0x0002")
            self.assertEqual(decoded["seq"], 0xFFFFFFFF)
            self.assertEqual(decoded["timestamp_ms"], 42)
            self.assertEqual(FrameDecoder(reply=True).feed(packet), [raw])
            self.assertEqual(FrameDecoder().feed(packet), [])
            self.assertEqual(FrameDecoder(reply=True).feed(sent), [])

    def test_payload_byte_limit_and_uint32(self):
        raw = dumps({"x": "测" * 680})
        self.assertEqual(len(raw), MAX_PAYLOAD)
        self.assertEqual(FrameDecoder().feed(encode_frame(raw, seq=0)), [raw])
        with self.assertRaisesRegex(ValueError, "too_large"):
            encode_frame(raw + b" ")
        with self.assertRaisesRegex(RequestError, "too_large"):
            decode_request(raw + b" ")
        for bad in (-1, 2**32, 1.5, False):
            with self.assertRaises(ValueError):
                encode_frame(raw, bad)
            with self.assertRaises(ValueError):
                encode_frame(raw, timestamp_ms=bad)

    def test_bad_frames_are_counted_and_never_dispatched(self):
        invalid = [
            b"\0\x1f",
            b"\xff\xff",
            VECTOR.replace(b"HELLO", b"HELL0"),
            VECTOR.replace(b"\xbb\x8c", b"\0\0"),
            b"\0F" + VECTOR[2:] + b"!",  # Extra byte after a valid payload.
            CODEC["pack"](CODEC["HELLO"], src=21),
            CODEC["pack"](CODEC["HELLO"], dst=22),
            changed_header(0, b"xx"),
            changed_header(2, b"\x01"),
            changed_header(3, b"\x02"),
            changed_header(4, b"\x02"),
            changed_header(5, b"\x21"),
            changed_header(6, b"\0\x26"),
            changed_header(8, b"\0\0"),
            changed_header(12, bytes(4)),
            changed_header(16, b"\xff" * 4),
        ]
        rx = FrameDecoder()
        self.assertEqual(rx.feed(b"".join(invalid) + VECTOR), [HELLO])
        self.assertEqual(rx.dropped, len(invalid))
        self.assertEqual(rx.feed(VECTOR[:-1]), [])
        rx.reset()
        self.assertEqual(rx.feed(VECTOR), [HELLO])
        self.assertEqual(rx.dropped, len(invalid) + 1)


class RequestTests(unittest.TestCase):
    def test_published_schema_cases(self):
        for req in CASES["valid_requests"]:
            self.assertEqual(decode_request(dumps(req)), req)
        for case in CASES["invalid_requests"]:
            req = case["request"]
            with self.subTest(case["reason"]):
                with self.assertRaises(RequestError) as caught:
                    decode_request(dumps(req))
                self.assertEqual(caught.exception.request, req)
        # These pass schema validation and are rejected by configuration semantics.
        for case in CASES["semantic_rejections"]:
            req = case["request"]
            self.assertEqual(decode_request(dumps(req)), req)

    def test_invalid_json_and_numbers(self):
        for raw in (
            b"null",
            b"[]",
            b"\xff",
            HELLO + HELLO,
            HELLO + b"\0",
            HELLO.decode().encode("utf-16"),
            b"[" * 1000 + b"]" * 1000,
            HELLO.replace(b'"op"', b'"id":2,"op"'),
            HELLO.replace(b"{}", rb'{"x":1,"\u0078":2}'),
            HELLO.replace(b"HELLO", rb"\ud800"),
            *(
                HELLO.replace(b"1", x)
                for x in (b"NaN", b"Infinity", b"-Infinity", b"1e309")
            ),
        ):
            with self.assertRaises(RequestError) as caught:
                decode_request(raw)
            self.assertIsNone(caught.exception.request)
            self.assertEqual(caught.exception.code, "arguments")
        for suffix in (b"\r", b"\n", b"\r\n "):
            with self.assertRaisesRegex(RequestError, "arguments"):
                decode_request(HELLO + suffix)

    def test_bad_envelopes_and_tokens(self):
        state = dict(v=1, id=2, session="sim", op="STATE", args={})
        for error, changes in (
            ("version", dict(v=2)),
            ("version", dict(v=True)),
            ("unsupported", dict(op="MOVEC")),
            ("arguments", dict(op=[])),
            ("arguments", dict(id=1.0)),
            ("arguments", dict(id=True)),
            ("arguments", dict(session="sim\n")),
            ("arguments", dict(session="测")),
            ("arguments", dict(op="EXECUTE", args={"plan_id": "p1\n"})),
            ("arguments", dict(op="TASK", args={"task_id": "t1\n"})),
            ("arguments", dict(op="AXIS", args={"axis": 2.0})),
            ("arguments", dict(op="SUBSCRIBE", args={"period_ms": 0.0})),
        ):
            req = state | changes
            with self.subTest(request=req):
                with self.assertRaises(RequestError) as caught:
                    decode_request(dumps(req))
                self.assertEqual(caught.exception.request, req)
                self.assertEqual(caught.exception.code, error)
