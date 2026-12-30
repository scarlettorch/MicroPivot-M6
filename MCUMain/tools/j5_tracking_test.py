"""Pure host model for evaluating reference tracking without a live arm."""

from pathlib import Path
import argparse
import json

from tools.j5_compare import compare, reference_tracking


def evaluate(trace):
    """Inject deterministic faults on the existing command time base only."""
    recorded = compare(trace, disable_segment=True, disable_cumulative=True)
    samples = trace["samples"]
    if not samples or not all(t["mask"] & 16 for t in samples):
        raise ValueError("回放需要每帧都包含 J5 的输出轴读数")
    band = recorded["reference_tracking"]["simulated_limit_deg"]
    rows = []
    for case in (
        "nominal",
        "output_frozen",
        "motor_frozen",
        "both_frozen",
        "reversed_output",
        "output_frozen_midway",
    ):
        synthetic = []
        lock = next((t for t in samples if abs(t["ref"]) >= 0.2), None)
        for t in samples:
            ref = t["ref"]
            motor = 0 if case in ("motor_frozen", "both_frozen") else ref
            output = ref
            if case in ("output_frozen", "both_frozen"):
                output = 0
            elif case == "reversed_output":
                output = -ref
            elif (
                case == "output_frozen_midway"
                and lock is not None
                and t["ms"] >= lock["ms"]
            ):
                output = lock["ref"]
            synthetic.append(
                dict(
                    ms=t["ms"],
                    ref=ref,
                    mask=16,
                    motor=[None] * 4 + [motor, None],
                    out=[None] * 4 + [output, None],
                )
            )
        stats = reference_tracking(
            dict(
                info=dict(disabled=True, axis=5, phase=trace["info"]["phase"]),
                samples=synthetic,
            )
        )
        times = [
            a["first_over_ms"]
            for a in stats["channels"].values()
            if a["first_over_ms"] is not None
        ]
        rows.append(
            dict(
                case=case,
                first_over_ms=min(times, default=None),
                peak_output_deg=stats["channels"]["output"]["peak_deg"],
                peak_motor_deg=stats["channels"]["cached_motor"]["peak_deg"],
            )
        )
    return dict(
        source="synthetic_fault_injection",
        actuation=False,
        motion_permitted=False,
        limit_deg=band,
        recorded=recorded,
        cases=rows,
        note="只重放实际采到的指令，故障场景中两路位置均为合成数据。未触发表示在已有区段内没有越线。",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", type=Path, nargs="+")
    args = parser.parse_args()
    print(
        json.dumps(
            [
                dict(file=str(p), **evaluate(json.loads(p.read_text())))
                for p in args.files
            ],
            ensure_ascii=False,
            allow_nan=False,
            indent=2,
        )
    )
