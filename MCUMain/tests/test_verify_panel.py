"""Exercise the isolated verification card in Node with a synthetic DOM and fetch."""

from pathlib import Path
import shutil
import subprocess
import unittest


HARNESS = """
const assert=require("node:assert/strict");
const elements={};
const el=id=>elements[id]??={
  hidden:true, disabled:true, rows:[], textContent:"",
  replaceChildren(){this.rows=[]},
  insertRow(){
    const cells=[];
    this.rows.push(cells);
    return {insertCell(){const cell={};cells.push(cell);return cell}};
  }
};
const document={getElementById:el};
let onState;
const window={addEventListener(type,f){assert.equal(type,"m6-state");onState=f}};
const emit=detail=>onState({detail});
const AbortSignal={timeout:ms=>ms};
const six=v=>Array(6).fill(v);
const state={ok:true,source:"can_readonly",api:9,firmware:"wrist-v13",wrist_phase:"locked",
  estop:true,drive_state:six(0),zone_config_ok:true,zone_revision:null,tool_mm:0,
  tool:{id:0,mass_g:null,tcp:six(0)},q_deg:[1,-12,32,4,5,6],
  axes:Array.from({length:6},(_,i)=>({id:i+1,drive_state:0,timeout_ticks:2000}))};
const one={dz_mm:1,line_ok:true,error:null,delta_deg:six(0.125),solutions:3};
const five={dz_mm:5,line_ok:false,error:"line_failed",delta_deg:six(-1.1),solutions:2};
const result={ok:true,actuation:false,motion_permitted:false,checked_at:"2026-12-23T11:30:00+08:00",
  firmware:"wrist-v13",zone_revision:null,q_deg:state.q_deg,timeout_ticks:six(2000),
  samples:61,span_deg:six(0.034),max_fk_error_mm:0.00023,peak_speed_rad_s:six(0.023),
  peak_effort_nm:six(0.12),max_temp_c:six(28),report_file:"audit.json",plans:[five,one],
  bench:{cycles:120,reads_per_cycle:19,budget_us:5000,max_elapsed_us:4503,overruns:0,max_period_jitter_us:9,status_only_proxy:true,actuation:false}};
let reply=result, calls=0;
const fetch=async(url,opts)=>{
  calls++;
  assert.equal(url,"/verify-arm");
  assert.equal(opts.method,"POST");
  assert.deepEqual(opts.headers,{"Content-Type":"application/json"});
  assert.equal(opts.body,"{}");
  assert.equal(opts.signal,20000);
  assert.equal(opts.redirect,"error");
  if(!reply)throw {name:"TimeoutError"};
  return {ok:reply.ok,json:async()=>reply};
};
/* CARD */
(async()=>{
  const run=el("verifyRun"), box=el("verifyReport"), note=el("verifyNote"), rows=el("verifyRows");
  const txt=id=>el("verify"+id).textContent;
  for(const change of [
    {ok:false},{api:8},{firmware:"commission-v12"},{source:"mujoco"},{estop:false},
    {wrist_phase:"held"},{wrist_phase:"done"},{drive_state:[0,0,0,0,0,1]},
    {drive_state:[0]},{axes:[]},{axes:state.axes.map(a=>({...a,drive_state:1}))},
    {tool_mm:3},{tool:{...state.tool,tcp:six(1)}},{tool:{...state.tool,mass_g:0}},
    {zone_config_ok:false},{zone_revision:undefined},
  ]){
    emit({...state,...change});
    assert.equal(run.disabled,true);
    await run.onclick();
    assert.equal(calls,0);
  }
  emit(state);
  assert.equal(run.disabled,false);
  const first=run.onclick();
  assert.equal(run.disabled,true);
  await run.onclick();
  await first;
  assert.equal(calls,1);
  assert.equal(run.disabled,false);
  assert.equal(box.hidden,false);
  assert.match(note.textContent,/未保存.*未授予运动许可/);
  assert.match(txt("Sample"),/61.*0[.]0340.*0[.]00023/);
  assert.match(txt("Bench"),/120.*19.*4503.*5000.*超限 0.*9/);
  assert.match(txt("One"),/1 mm.*规划成功.*3 组.*未检查工作区/);
  assert.match(txt("Five"),/5 mm.*规划失败.*line_failed.*2 组/);
  assert.match(txt("OneHead"),/直线/);
  assert.match(txt("FiveHead"),/候选/);
  assert.match(txt("File"),/audit.json/);
  assert.equal(rows.rows.length,6);
  assert.deepEqual(rows.rows[1].map(c=>c.textContent),
    ["J2","-12.000","0.0340","0.02300","0.12000",28,2000,"0.1250","-1.1000"]);
  for(let i=0;i<12;i++)emit({...state,q_deg:state.q_deg.map(x=>x+0.01)});
  assert.equal(box.hidden,false);
  assert.equal(rows.rows.length,6);
  assert.equal(calls,1);
  emit({...state,q_deg:six(2)});
  assert.equal(box.hidden,true);
  assert.equal(rows.rows.length,0);
  assert.equal(txt("File"),"");
  const saved={...state,zone_revision:"a".repeat(32)};
  emit(saved);
  reply={...result,zone_revision:saved.zone_revision,plans:[
    {...one,zone_check:{ok:false,clearance_mm:-1.25}},{...five,solutions:0,delta_deg:null}]};
  await run.onclick();
  assert.match(txt("One"),/受工作区限制.*-1[.]25/);
  assert.equal(rows.rows[5][8].textContent,"—");
  emit(state);
  assert.equal(box.hidden,true);
  await run.onclick(); // stale report from the saved workcell
  assert.equal(box.hidden,true);
  reply=result;
  const pending=run.onclick();
  emit(null);
  emit(state);
  await pending;
  assert.equal(box.hidden,true);
  for(const bad of [
    {actuation:true},{motion_permitted:true},{firmware:"wrong"},{samples:60},{q_deg:six(1)},
    {timeout_ticks:six(0)},{plans:[one,one]},{plans:[{...one,delta_deg:null},five]},
    {bench:{...result.bench,overruns:1}},{span_deg:[null]},{max_temp_c:six(NaN)},
    {bench:{...result.bench,actuation:true}},{bench:{...result.bench,status_only_proxy:false}}
  ]){
    reply={...result,...bad};
    await run.onclick();
    assert.equal(box.hidden,true);
    assert.equal(run.disabled,false);
  }
  reply={ok:false,error:"can_read"};
  await run.onclick();
  emit(state);
  assert.match(note.textContent,/can_read.*未下发运动/);
  reply={ok:false,error:"J1 第 119 轮第 2 笔 XOUT",report_file:"verify-20261223-060604-471288.json"};
  await run.onclick();
  emit(state);
  assert.match(note.textContent,/第 119 轮.*XOUT.*本机报告.*verify-20261223-060604-471288/);
  reply={...reply,report_file:"../bad.json"};
  await run.onclick();
  assert.doesNotMatch(note.textContent,/bad.json/);
  reply=null;
  const before=calls;
  await run.onclick();
  emit(state);
  assert.equal(calls,before+1);
  assert.equal(box.hidden,true);
  assert.match(note.textContent,/超时.*未自动重试/);
  reply=result;
  await run.onclick();
  assert.equal(box.hidden,false);
  emit({...state,axes:state.axes.map(a=>({...a,timeout_ticks:0}))});
  assert.equal(box.hidden,true);
  emit(null);
  assert.equal(run.disabled,true);
})().catch(e=>{console.error(e);process.exitCode=1});
"""


@unittest.skipUnless(shutil.which("node"), "requires Node.js")
class TestVerifyPanel(unittest.TestCase):
    def test_verify_card(self):
        card = (Path(__file__).resolve().parents[1] / "verify.html").read_text()
        self.assertIn('id="verifyArm"', card)
        self.assertIn("只读查询代替控制帧", card)
        self.assertIn("承重及带载停机", card)
        script = card.split("<script>")[1].split("</script>")[0]
        subprocess.run(
            ["node", "-"],
            text=True,
            input=HARNESS.replace("/* CARD */", script),
            check=True,
            timeout=10,
        )
