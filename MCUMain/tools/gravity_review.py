"""Offline mass and center-of-mass sensitivity for an H723 home preview.

Run from MCUMain with python -m tools.gravity_review PLAN.json REPORT.html.
Accept the 'home-preview' response itself or the live field of a review.
"""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from m6 import ROOT
from jog import require
from tools.joint_home_check import validate_plan
from twin_workspace import strict_loads


def coefficients(data, ids):
    # Each row maps [m, m*cx, m*cy, m*cz] in kg and local mm to a
    # signed model-axis torque. Exclude bodies upstream of each joint.
    result = np.zeros((6, 6, 4))
    for j in range(6):
        arm = np.cross([0, 0, 9.81], data.xaxis[j])
        for b in range(j, 6):
            i = ids[b]
            result[j, b, 0] = arm @ (data.xpos[i] - data.xanchor[j])
            result[j, b, 1:] = arm @ data.xmat[i].reshape(3, 3) / 1000
    return result


def review(plan):
    validate_plan(plan, "live")
    model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
    model.body_gravcomp[:] = 0
    ids = [model.body(f"link{i}").id for i in range(1, 7)]
    data = mj.MjData(model)
    mass = model.body_mass[ids]
    centers = model.body_ipos[ids] * 1000
    params = np.column_stack((mass, mass[:, None] * centers))
    rows = []
    for name in ("q_deg", "mid_deg", "end_deg"):
        data.qpos[:] = np.radians(plan[name])
        mj.mj_forward(model, data)
        basis = coefficients(data, ids)
        pieces = np.einsum("ijk,jk->ij", basis, params)
        require(
            np.max(abs(pieces.sum(axis=1) - data.qfrc_bias)) < 1e-8,
            "连杆分解与 MuJoCo 静力学不符",
        )
        rows.append(
            dict(
                q=plan[name],
                baseline=data.qfrc_bias.tolist(),
                basis=basis.tolist(),
                contributions=pieces.tolist(),
            )
        )
    return dict(
        links=np.column_stack((mass * 1000, centers)).tolist(),
        poses=rows,
        sample_us=plan["sample_us"],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    doc = strict_loads(args.plan.read_text())
    result = review(doc.get("live", doc))
    template = Path(__file__).with_suffix(".html").read_text()
    require(template.count("/*INPUT*/null") == 1, "模板错误")
    with args.output.open("x", encoding="utf-8") as out:
        out.write(
            template.replace("/*INPUT*/null", json.dumps(result, allow_nan=False))
        )


if __name__ == "__main__":
    main()
