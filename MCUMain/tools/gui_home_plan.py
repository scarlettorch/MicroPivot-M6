"""Read-only route planner for the Flutter GUI. No USB connection or drive I/O."""

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from desk_home import Planner  # noqa: E402
from jog import require  # noqa: E402


def plan(request):
    q, home = request["start"], request["home"]
    held = request["held"]
    require(type(held) is bool, "未取得使能状态")
    limits = {"limits_deg": request["limits"]}
    if request.get("target_limits_deg") is not None:
        limits["target_limits_deg"] = request["target_limits_deg"]
    # Flutter obtains this vector via flashHome(), after checking all six
    # validity bits. The MCU rechecks it at PLAN and EXECUTE.
    planner = Planner(goal=home, limits=limits, flash_home=home)
    require(planner.cfg["revision"] == request["station"], "本地工位与主控不匹配")
    route = planner.plan(q, request["ms"], held)
    return {"legs": [{"q_deg": leg.goal, "ms": leg.ms} for leg in route.legs]}


if __name__ == "__main__":
    try:
        result = plan(json.loads(sys.argv[1]))
    except Exception as exc:
        result = {"error": str(exc)}
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
