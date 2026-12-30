"""Replay a saved v9 log and exercise the lift card without a browser or server."""

import json
import shutil
import subprocess
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from lift_check import LiftCheck
from live import Live
from m6 import ROOT
from twin_workspace import Workspace


@unittest.skipUnless(shutil.which("node"), "requires Node.js")
class TestLiftPanel(unittest.TestCase):
    def test_invalidate_on_workcell_change(self):
        arm = Live("mock")
        self.addCleanup(arm.close)
        data = json.loads((ROOT / "docs/commission-v9-20261222.json").read_text())
        board = {r["command"]: r["reply"] for r in data["log"]}
        usb = self.enterContext(patch("live.USB")).return_value
        usb.command.side_effect = board.__getitem__
        temp = self.enterContext(tempfile.TemporaryDirectory())
        ws = Workspace(arm.model, Path(temp) / "workcell.json")
        state = arm.snapshot(fixture=True)
        ws.observe(state)
        state.update(zone_config_ok=True, zone_revision=None)
        report = LiftCheck(arm.model).run({}, arm, threading.Lock(), ws)
        html = (ROOT / "lift.html").read_text()
        panel = html.split("<script>")[1].split("</script>")[0]
        script = """
const assert = require("node:assert/strict");
const elements = {};
const el = id => elements[id] ??= {
  hidden:true, rows:[], replaceChildren(){this.rows=[]},
  insertRow(){
    const cells=[];
    this.rows.push(cells);
    return {insertCell(){const cell={}; cells.push(cell); return cell}}
  }
};
let onState;
const document = {getElementById:el};
const window = {addEventListener(k,f){if(k==="m6-state") onState=f}};
let reply=report;
const fetch = async (url,options) => {
  assert.equal(url,"/lift-check");
  assert.equal(options.method,"POST");
  assert.equal(options.body,"{}");
  return {ok:true,json:async()=>reply};
};
const emit = detail => onState({detail});
/* LIFT_CARD */
(async () => {
  emit(state);
  const button=el("liftTest"), box=el("liftReport");
  assert.equal(button.disabled,false);
  const codes=el("liftCodeRows"), mixed=el("liftMixed"), coupler=el("liftCoupler");
  const rim=el("liftRim"), note=el("liftNote");
  const audit={samples:601,combinations:2741,min_mixed_dz_mm:-0.0123,min_dz_mm:-0.004,
    end_dz_mm:4.99,max_xy_mm:0.115,max_backstep_mm:0.031,above_start:false,
    coupler_min_z_mm:6.45,coupler_min_dz_mm:-0.019};
  report.code_audit={...audit,coupler_mixed_min_dz_mm:-0.027};
  await button.onclick();
  assert.equal(box.hidden,false);
  assert.equal(el("liftMotors").rows.length,6);
  assert.equal(el("liftRows").rows.length,6);
  assert.deepEqual(codes.rows.map(r=>r[1].textContent),
    ["end_dz_mm","min_dz_mm","max_xy_mm","max_backstep_mm"]
      .map(key=>report.motor_audit[key].toFixed(3)));
  assert.deepEqual(codes.rows.map(r=>r[2].textContent),["4.990","-0.004","0.115","0.031"]);
  assert.match(mixed.textContent,/未上板.*2741.*-0[.]012.*未全部通过.*未执行/);
  assert.match(coupler.textContent,/底座.*6[.]450.*-0[.]019/);
  assert.match(rim.textContent,/快换座底缘.*下移 0[.]027 mm.*未开放/);
  report.code_audit={...audit,above_start:true,min_mixed_dz_mm:0,min_dz_mm:0,
    coupler_min_dz_mm:-0.00013,coupler_mixed_min_dz_mm:0};
  await button.onclick();
  assert.match(mixed.textContent,/均通过/);
  assert.match(coupler.textContent,/-0[.]00013/);
  assert.match(rim.textContent,/未见快换座底缘下移.*未开放/);
  report.code_audit=audit;
  await button.onclick();
  assert.match(rim.textContent,/缺少快换座混合端点检查.*净空未知/);
  reply={ok:false,error:"line_failed"};
  await button.onclick();
  assert.equal(box.hidden,true);
  assert.equal(button.disabled,false);
  assert.equal(rim.textContent,"");
  assert.match(note.textContent,/主控定姿直线规划失败.*末点有逆解.*未必.*未下发运动/);
  assert.doesNotMatch(note.textContent,/奇异/);
  reply={ok:false,error:"can_read"};
  await button.onclick();
  assert.match(note.textContent,/未获得有效上抬结果/);
  assert.doesNotMatch(note.textContent,/定姿直线规划失败|奇异/);
  reply=report;
  for(const invalid of [undefined,{...audit,samples:600},{...audit,above_start:"false"},
      {...audit,combinations:0},{...audit,coupler_min_z_mm:null}]){
    report.code_audit=invalid;
    await button.onclick();
    assert.equal(box.hidden,false);
    assert.match(mixed.textContent,/仅显示截断/);
    assert.equal(coupler.textContent,"");
    assert.equal(rim.textContent,"");
    assert.deepEqual(codes.rows.map(r=>r[2].textContent),["—","—","—","—"]);
  }
  report.code_audit=audit;
  await button.onclick();
  const saved = {...state,zone_revision:"1".repeat(32)};
  emit(saved);
  assert.equal(box.hidden,true);
  assert.equal(mixed.textContent,"");
  assert.equal(coupler.textContent,"");
  assert.equal(rim.textContent,"");
  assert.equal(codes.rows.length,0);
  await button.onclick(); // Old response from before the save.
  assert.equal(box.hidden,true);
  emit(state);
  reply={ok:false,error:"line_failed"};
  const pending=button.onclick();
  emit(saved);
  emit(state); // Deleted again before the response arrived.
  await pending;
  assert.equal(box.hidden,true);
  assert.doesNotMatch(note.textContent,/定姿直线规划失败/);
  reply=report;
  await button.onclick();
  assert.equal(box.hidden,false);
  emit({...state,zone_config_ok:false});
  assert.equal(box.hidden,true);
  assert.equal(button.disabled,true);
})().catch(e=>{console.error(e);process.exitCode=1});
"""
        fixture = json.dumps([state, report], allow_nan=False)
        harness = script.replace("/* LIFT_CARD */", panel)
        subprocess.run(
            ["node", "-"],
            text=True,
            input=f"const [state,report]={fixture};\n{harness}",
            check=True,
            timeout=10,
        )
