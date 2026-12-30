"""Shared simulator and USB client codec for mcu_comm v2 and control-v1."""

import json
from pathlib import Path
import struct
import zlib

from jsonschema import Draft202012Validator


MAX_PAYLOAD = 2048
_PREFIX = struct.Struct(">H")
_HEAD = struct.Struct(">2sBBBBHHHIIII")
_CRC = struct.Struct(">I")
_HEADER_SIZE = _HEAD.size + _CRC.size
_COMMAND = 0x4D36
_HOST, _SIMULATOR = 0x11223344, 0x55667788


def _addresses(reply):
    return (_SIMULATOR, _HOST) if reply else (_HOST, _SIMULATOR)


def encode_frame(
    payload: bytes,
    seq: int = 1,
    *,
    reply: bool = False,
    timestamp_ms: int = 0,
    source: int | None = None,
    destination: int | None = None,
    device_type: int | None = None,
    master: bool = False,
    frame_type: int = 1,
) -> bytes:
    """Wrap raw bytes in a v2 DATA frame including the USB length prefix."""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("too_large")
    if any(type(v) is not int or not 0 <= v <= 0xFFFFFFFF for v in (seq, timestamp_ms)):
        raise ValueError("uint32")
    default_source, default_destination = _addresses(reply)
    source = default_source if source is None else source
    destination = default_destination if destination is None else destination
    if any(
        type(v) is not int or not 0 <= v <= 0xFFFFFFFF for v in (source, destination)
    ):
        raise ValueError("address")
    if device_type is None:
        device_type = 2 if reply else 0
    if type(device_type) is not int or not 0 <= device_type <= 0xFFFF:
        raise ValueError("device_type")
    if frame_type not in (1, 3, 4) or (frame_type != 1 and payload):
        raise ValueError("frame_type")
    header = _HEAD.pack(
        b"MC",
        2,
        frame_type,
        1 if master else 0,
        _HEADER_SIZE,
        len(payload),
        _COMMAND if frame_type == 1 else 0,
        device_type,
        source,
        destination,
        seq,
        timestamp_ms,
    )
    crc = _CRC.pack(zlib.crc32(header + payload))
    return _PREFIX.pack(_HEADER_SIZE + len(payload)) + header + crc + payload


class FrameDecoder:
    """One direction per stream. Bad headers and CRCs never reach the application."""

    def __init__(
        self,
        reply: bool = False,
        *,
        source: int | None = None,
        destination: int | None = None,
        frame_type: int = 1,
        device_type: int | None = None,
    ):
        self._addresses = _addresses(reply)
        self._reply = reply
        self._kind = frame_type
        self._device_type = device_type
        self._source = source
        self._destination = destination
        self._buffer = bytearray()
        self.dropped = 0

    def reset(self):
        """Discard a partial frame on disconnect."""
        self.dropped += bool(self._buffer)
        self._buffer.clear()

    def _valid(self, frame):
        magic, ver, kind, flags, size, n, cmd, dtype, src, dst, _, _ = (
            _HEAD.unpack_from(frame)
        )
        address_ok = (
            (src, dst) == self._addresses
            if self._source is None and self._destination is None
            else (self._source is None or src == self._source)
            and (self._destination is None or dst == self._destination)
        )
        return (
            (magic, ver, kind, size) == (b"MC", 2, self._kind, _HEADER_SIZE)
            and (cmd == _COMMAND if kind == 1 else cmd == 0 and n == 0)
            and (self._device_type is None or dtype == self._device_type)
            and flags in (0, 1)
            and (not self._reply or flags == 0)
            and address_ok
            and size + n == len(frame)
            and _CRC.unpack_from(frame, _HEAD.size)[0]
            == zlib.crc32(frame[: _HEAD.size] + frame[size:])
        )

    def feed(self, data: bytes) -> list[bytes]:
        """Consume any number of partial or joined frames, retaining the last fragment."""
        return [payload for payload, _, _ in self.feed_frames(data)]

    def feed_frames(self, data: bytes) -> list[tuple[bytes, int, int]]:
        """Like :meth:`feed`, retaining source and destination for discovery."""
        buf = self._buffer
        buf.extend(data)
        pos = 0
        frames = []
        while len(buf) - pos >= _PREFIX.size:
            size = _PREFIX.unpack_from(buf, pos)[0]
            start = pos + _PREFIX.size
            if not _HEADER_SIZE <= size <= _HEADER_SIZE + MAX_PAYLOAD:
                self.dropped += 1
                pos = start
                continue
            if len(buf) < start + size:
                break
            pos = start + size
            frame = bytes(buf[start:pos])
            if self._valid(frame):
                _, _, _, _, _, n, _, _, src, dst, _, _ = _HEAD.unpack_from(frame)
                frames.append((frame[_HEADER_SIZE : _HEADER_SIZE + n], src, dst))
            else:
                self.dropped += 1
        del buf[:pos]
        return frames


class RequestError(ValueError):
    """Application rejection. Unparseable input has no trusted request identity."""

    def __init__(self, code: str, request: dict | None = None):
        super().__init__(code)
        self.code = code
        self.request = request


def dumps(obj) -> bytes:
    return json.dumps(
        obj, ensure_ascii=False, allow_nan=False, separators=(",", ":")
    ).encode("utf-8")


def _unique(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("duplicate key")
    return obj


def _validators(filename="control-v1.schema.json"):
    path = Path(__file__).resolve().parents[1] / "protocol" / filename
    schema = json.loads(path.read_text(encoding="utf-8"))
    validator = Draft202012Validator(schema)
    # Each branch has a distinct op. Preserve the root scope for local $refs.
    return {
        branch["properties"]["op"]["const"]: validator.evolve(schema=branch)
        for branch in schema["oneOf"]
    }


_REQUESTS = _validators()
# The desktop extension is negotiated via HELLO, independent of the simulator.
_DESK = _validators("desk-v1.schema.json")
for _operation in ("REACHABILITY", "SOLVE_TOOL", "GET_JOINT_CONFIG", "SET_HOME",
                   "SET_JOINT_LIMIT", "CLEAR_JOINT_LIMIT"):
    _REQUESTS[_operation] = _DESK[_operation]


def decode_request(payload: bytes) -> dict:
    """Check encoding, envelope and request schema. Configuration semantics,
    session ownership, capabilities and machine state belong to the endpoint.
    """
    if len(payload) > MAX_PAYLOAD:
        raise RequestError("too_large")
    try:
        req = json.loads(payload.decode("utf-8"), object_pairs_hook=_unique)
        # Also reject exponent overflow, NaN, Infinity and lone UTF-16 surrogates.
        dumps(req)
    except (ValueError, RecursionError) as exc:
        raise RequestError("arguments") from exc
    if not isinstance(req, dict):
        raise RequestError("arguments")
    if payload.rstrip(b" \t").endswith((b"\r", b"\n")):
        raise RequestError("arguments", req)
    if type(req.get("v")) is not int or req["v"] != 1:
        raise RequestError("version", req)
    op = req.get("op")
    if not isinstance(op, str):
        raise RequestError("arguments", req)
    if op not in _REQUESTS:
        raise RequestError("unsupported", req)
    if not _REQUESTS[op].is_valid(req):
        raise RequestError("arguments", req)

    # JSON Schema accepts 1.0 as an integer and '$' can match before a final LF.
    # Keep identifiers and discrete parameters exact for lookup and replay.
    args = req["args"]
    for fields in (req, args, args.get("tool", {})):
        for key in (
            "id",
            "axis",
            "max_candidates",
            "expected_rev",
            "tool_rev",
            "zone_rev",
            "period_ms",
            "execute_id",
        ):
            if key in fields and type(fields[key]) is not int:
                raise RequestError("arguments", req)
    if any(
        "\n" in word
        for word in (
            req.get("session", ""),
            args.get("plan_id", ""),
            args.get("task_id", ""),
        )
    ):
        raise RequestError("arguments", req)
    return req
