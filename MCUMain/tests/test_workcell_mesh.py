"""Compare firmware envelope rejection with actual transformed MJCF vertices."""

import ctypes as ct
import json
import unittest

import mujoco as mj
import numpy as np

from m6 import F6, ROOT
from model.generate_envelopes import header


class Box(ct.Structure):
    _fields_ = [("low", ct.c_float * 3), ("high", ct.c_float * 3)]


class Cell(ct.Structure):
    _fields_ = [
        ("bounds", Box),
        ("keepouts", Box * 16),
        ("count", ct.c_uint),
        ("margin", ct.c_float),
        ("radius", ct.c_float),
    ]


class WorkcellMesh(unittest.TestCase):
    def test_envelopes_match_model(self):
        self.assertEqual(header(), (ROOT / "model/m6_envelopes.h").read_text())

    def test_rejects_obstacles_at_mesh_vertices(self):
        lib = ct.CDLL(str(ROOT / "build/libm6.so"))
        lib.motion_model.argtypes = [ct.c_void_p, ct.c_float]
        lib.motion_model.restype = None
        lib.m6_pose_in_cell.argtypes = [ct.POINTER(Cell), ct.c_void_p, F6]
        lib.m6_pose_in_cell.restype = ct.c_bool
        # kin_model_t of six single-precision joints plus the TCP transform.
        kin = (ct.c_float * (6 * (12 + 3 + 2) + 12))()
        lib.motion_model(kin, 0)
        model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        data = mj.MjData(model)
        w = Cell(bounds=Box((-900,) * 3, (900,) * 3))
        plan = json.loads((ROOT / "docs/mit-lift-20261222.json").read_text())["plan"]
        rng = np.random.default_rng(20261222)
        angles = [np.deg2rad(plan[key]) for key in ("start_deg", "end_deg")]
        angles.extend(rng.uniform(*model.jnt_range.T, size=(6, 6)))
        for q in angles:
            data.qpos[:] = q
            mj.mj_kinematics(model, data)
            w.count = 0
            self.assertTrue(lib.m6_pose_in_cell(w, kin, F6(*q)))
            w.count = 1
            for i, mesh in enumerate(model.geom_dataid):
                if model.geom_type[i] != mj.mjtGeom.mjGEOM_MESH:
                    continue
                if model.geom_bodyid[i] not in model.jnt_bodyid:
                    continue
                index = model.mesh_vertadr[mesh] + rng.integers(
                    model.mesh_vertnum[mesh]
                )
                point = (
                    data.geom_xpos[i]
                    + data.geom_xmat[i].reshape(3, 3) @ model.mesh_vert[index]
                )
                mm = point * 1000
                w.keepouts[0] = Box(tuple(mm - 0.01), tuple(mm + 0.01))
                with self.subTest(mesh=i, q=q):
                    self.assertFalse(lib.m6_pose_in_cell(w, kin, F6(*q)))
