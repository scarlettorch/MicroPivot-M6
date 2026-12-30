"""Build C test vectors from the shared M6 JSON fixtures and Python frame codec."""

import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from protocol_v1_wire import decode_request, dumps, encode_frame  # noqa: E402


def examples():
    path = ROOT.parent / "protocol/examples/control-v1.json"
    source = json.loads(path.read_text(encoding="utf-8"))
    for case in source["cases"]:
        yield False, case["request"]
        yield True, case["reply"]
    for req in source["valid_requests"]:
        yield False, req
    yield True, source["event_after_9"]
    yield (
        True,
        dict(
            v=1,
            id=16,
            op="TASK",
            session="s1",
            ok=True,
            data=dict(
                task_id="t7", execute_id=7, status="DONE", at_ms=1234, error=None
            ),
        ),
    )
    # Fill the largest permitted payload exactly, including multibyte UTF-8.
    zone = next(
        c["request"] for c in source["cases"] if c["request"]["op"] == "SET_ZONE"
    )
    zone["args"]["spec"]["keepouts"][0]["name"] += "X" * (2048 - len(dumps(zone)))
    yield False, zone


def literal(data):
    return '"' + "".join(f"\\x{b:02x}" for b in data) + '"'


def main():
    with Path(sys.argv[1]).open("w", encoding="ascii") as output:
        for i, (reply, body) in enumerate(examples()):
            raw = dumps(body)
            if not reply:
                decode_request(raw)
            frame = encode_frame(
                raw, 0xAABBCCDD + i, reply=reply, timestamp_ms=123456 + i
            )
            print(
                f"VECTOR({int(reply)}, {literal(raw)}, {literal(frame)}),", file=output
            )


if __name__ == "__main__":
    main()
