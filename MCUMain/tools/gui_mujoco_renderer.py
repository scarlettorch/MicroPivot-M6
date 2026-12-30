#!/usr/bin/env python3
"""Small line-oriented MuJoCo renderer used by the Flutter desktop GUI.

The GUI sends one JSON object per line with an ``id`` and six joint angles in
degrees.  The renderer replies with a base64 encoded PNG.  Keeping MuJoCo in a
separate process avoids loading its OpenGL runtime into the Flutter process.
"""

from __future__ import annotations

import argparse
import base64
import io
import json
from pathlib import Path
import sys

import mujoco
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from protocol_v1_planner import inverse  # noqa: E402
from twin_workspace import BARE  # noqa: E402


def reply(payload: dict) -> None:
    sys.stdout.write(json.dumps(payload, separators=(",", ":")) + "\n")
    sys.stdout.flush()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True)
    parser.add_argument("--width", type=int, default=620)
    parser.add_argument("--height", type=int, default=460)
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(args.model)
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=args.height, width=args.width)
    reply({"ready": True})

    for line in sys.stdin:
        try:
            request = json.loads(line)
            request_id = request.get("id")
            if request.get("op") == "ik":
                seed = np.asarray(request.get("seed", []), dtype=float)
                pose = np.asarray(request.get("pose", []), dtype=float)
                if seed.shape != (6,) or pose.shape != (6,):
                    raise ValueError("需要六个关节角和六个位姿参数")
                solutions = inverse(seed.tolist(), BARE, pose.tolist())
                reply({"id": request_id, "solutions": solutions})
                continue
            angles = np.asarray(request.get("angles", []), dtype=float)
            if angles.shape != (6,) or not np.isfinite(angles).all():
                raise ValueError("需要六个有效关节角")
            data.qpos[:6] = np.radians(angles)
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera="overview")
            path = request.get("path")
            if isinstance(path, list) and len(path) > 1:
                tcp_points = []
                for waypoint in path:
                    waypoint = np.asarray(waypoint, dtype=float)
                    if waypoint.shape != (6,) or not np.isfinite(waypoint).all():
                        continue
                    data.qpos[:6] = np.radians(waypoint)
                    mujoco.mj_forward(model, data)
                    tcp_points.append(data.site("tcp").xpos.copy())
                data.qpos[:6] = np.radians(angles)
                mujoco.mj_forward(model, data)
                for start, end in zip(tcp_points, tcp_points[1:]):
                    if renderer.scene.ngeom >= renderer.scene.maxgeom:
                        break
                    geom = renderer.scene.geoms[renderer.scene.ngeom]
                    mujoco.mjv_initGeom(
                        geom,
                        mujoco.mjtGeom.mjGEOM_LINE,
                        np.zeros(3),
                        np.zeros(3),
                        np.eye(3).ravel(),
                        np.array([1.0, 0.36, 0.05, 1.0], dtype=np.float32),
                    )
                    mujoco.mjv_connector(
                        geom,
                        mujoco.mjtGeom.mjGEOM_LINE,
                        3.0,
                        start,
                        end,
                    )
                    renderer.scene.ngeom += 1
            image = Image.fromarray(renderer.render())
            output = io.BytesIO()
            image.save(output, format="PNG", optimize=True)
            reply(
                {
                    "id": request_id,
                    "png": base64.b64encode(output.getvalue()).decode("ascii"),
                }
            )
        except Exception as exc:
            reply({"id": request.get("id") if "request" in locals() else None, "error": str(exc)})


if __name__ == "__main__":
    main()
