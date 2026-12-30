"""Check the offline form against independently projected CAD face centres."""

import base64
import json
import re
import shutil
import subprocess
import unittest

import mujoco as mj
import numpy as np

from m6 import ROOT


STEM = ROOT / "docs/calibration-20261223-1156"


class SheetTest(unittest.TestCase):
    def test_standalone(self):
        page = STEM.with_suffix(".html").read_text()
        self.assertIn("connect-src 'none'", page)
        self.assertNotIn("fetch(", page)
        self.assertNotIn("http", page.replace("http-equiv", ""))
        image = re.search(r"data:image/png;base64,([^\"]+)", page).group(1)
        self.assertEqual(base64.b64decode(image), STEM.with_suffix(".png").read_bytes())
        template = (ROOT / "tools/calibration_form.html").read_text()
        cfg = re.search(r"const cfg=(.+);", page).group(1)
        self.assertEqual(
            page, template.replace("__IMAGE__", image).replace("__DATA__", cfg)
        )

    @unittest.skipUnless(shutil.which("node"), "requires Node.js")
    def test_derived_angles(self):
        page = STEM.with_suffix(".html").read_text()
        model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        d = mj.MjData(model)
        fixed = json.loads(STEM.with_suffix(".json").read_text())
        cases = []
        for j2, j3 in [fixed["q_deg"][1:3], (-61, 42), (-56, 31), (-55, 37)]:
            q = fixed["q_deg"].copy()
            q[1:3] = [j2, j3]
            d.qpos[:] = np.deg2rad(q)
            mj.mj_forward(model, d)

            def height(name, offset):
                body = d.body(name)
                return float(body.xpos[2] * 1000 + body.xmat.reshape(3, 3)[2] @ offset)

            a = height("link1", [0, 33.5, 40.1])
            b = height("link3", [0, 6, -0.02055])
            c = height("link5", [0, 6.0531, 0])
            cases.append([b - a, c - b, j2, j3])
        code = page.split("<script>")[1].split("</script>")[0]
        code = (
            code.split("const rows=")[0]
            + code[code.index("function estimate(") : code.index("function update(")]
        )
        code += """
const assert=require("node:assert/strict");
for (const [ab,bc,j2,j3] of CASES){
 const both=estimate(ab,bc);
 assert.ok(Math.abs(both.j2_deg-j2)<1e-5);
 assert.ok(Math.abs(both.j3_deg-j3)<1e-5);
 const pair=estimate(ab,null);
 assert.ok(Math.abs(pair.j2_deg-j2)<0.01);
 assert.equal(pair.j3_deg,null);
}
assert.equal(estimate(110,null),null);
assert.equal(estimate(52,140),null);
""".replace("CASES", json.dumps(cases))
        subprocess.run(["node", "-"], input=code, text=True, check=True, timeout=5)
