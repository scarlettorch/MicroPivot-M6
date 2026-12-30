"""Run the camera card in a Node sandbox with no browser, media or network APIs."""

import json
from pathlib import Path
import shutil
import subprocess
import unittest


HARNESS = """
const assert=require("node:assert/strict");
const vm=require("node:vm");
const device=(id,label)=>({kind:"videoinput",deviceId:id,label});
const action=device("a","DJI Osmo Action 5 Pro");
const webcam=device("b","Built-in camera");
const other=device("c","DJI Camera");
const tick=()=>new Promise(resolve=>setImmediate(resolve));
function deferred(){
  let resolve,reject;
  const pending=new Promise((a,b)=>{resolve=a;reject=b});
  return {pending,resolve,reject};
}
function target(){
  const events={};
  return {
    addEventListener(k,listener){events[k]=listener},
    emit(k){return events[k]?.()}
  };
}
function fakeStream(d){
  const track={...target(),readyState:"live",label:d.label,
    getSettings:()=>({deviceId:d.deviceId}),stop(){this.readyState="ended"}};
  return {track,getTracks:()=>[track],getVideoTracks:()=>[track]};
}
function card(list=[webcam,action]){
  const calls=[], attached=[], streams=[], window=target();
  const elements={};
  const el=id=>elements[id]??={disabled:false,hidden:true,value:"",options:[],
    replaceChildren(...opts){this.options=opts}};
  const document={...target(),hidden:false,getElementById:el,createElement:()=>({})};
  const source=el("cameraSource"), video=el("cameraVideo");
  const start=el("cameraStart"), stop=el("cameraStop");
  source.disabled=stop.disabled=true;
  video.pause=()=>{};
  video.play=async()=>{};
  let src=null;
  Object.defineProperty(video,"srcObject",{
    get(){return src},set(s){src=s;if(s)attached.push(s)}
  });
  const media={
    ...target(),list,
    async enumerateDevices(){calls.push("list");return this.list},
    async getUserMedia(opts){
      assert.equal(opts.audio,false);
      const id=opts.video===true?"probe":opts.video.deviceId.exact;
      calls.push(id);
      const s=fakeStream(id==="probe"?webcam:this.list.find(d=>d.deviceId===id));
      streams.push(s);
      if(id==="probe")this.list=[webcam,action];
      return s;
    }
  };
  vm.runInNewContext(panel,{window,document,navigator:{mediaDevices:media}});
  assert.equal(calls.length,0);
  assert.equal(video.hidden,true);
  assert.equal(stop.disabled,true);
  return {calls,attached,streams,media,source,video,start,stop,window,document,
    status:()=>el("cameraStatus").textContent,
    choose(id){source.value=id;source.onchange()},
    hide(){document.hidden=true;document.emit("visibilitychange")},
    checkOff(){
      assert.equal(video.hidden,true);
      assert.equal(video.srcObject,null);
      assert.equal(stop.disabled,true);
      assert.equal(start.disabled,false);
      assert(streams.every(s=>s.track.readyState==="ended"));
    }
  };
}
(async()=>{
  const p=card();
  await p.start.onclick();
  assert.deepEqual(p.calls,["list","a"]);
  assert.equal(p.video.hidden,false);
  assert.equal(p.video.muted,true);
  assert.equal(p.source.value,"a");
  assert.match(p.status(),/DJI Osmo Action 5 Pro/);
  assert.equal(p.source.options[1].value,"a");
  assert.equal(p.start.disabled,true);
  await p.start.onclick();
  assert.equal(p.calls.length,2);
  p.choose("b");
  p.checkOff();
  await p.start.onclick();
  assert.equal(p.video.srcObject,p.streams[1]);
  assert.deepEqual(p.calls,["list","a","b"]);
  p.streams[0].track.emit("ended");
  assert.equal(p.video.hidden,false);
  p.stop.onclick();
  p.checkOff();
  const probe=card([device("","")]);
  await probe.start.onclick();
  assert.deepEqual(probe.calls,["list","probe","list","a"]);
  assert.equal(probe.streams[0].track.readyState,"ended");
  assert.deepEqual(probe.attached,[probe.streams[1]]);
  probe.hide();
  probe.checkOff();
  probe.document.hidden=false;
  probe.document.emit("visibilitychange");
  assert.equal(probe.calls.length,4);
  for(const list of [[webcam],[webcam,other],[action,device("d","Action5")]]){
    const c=card(list);
    await c.start.onclick();
    assert.deepEqual(c.calls,["list"]);
    c.checkOff();
    assert(!c.source.disabled);
    assert.equal(c.source.value,list.includes(other)?"c":"");
    assert.match(c.status(),/无法唯一识别/);
  }
  for(const failure of ["NotAllowedError","NotFoundError","NotReadableError","OverconstrainedError"]){
    const c=card([]);
    c.media.getUserMedia=async()=>{throw {name:failure}};
    await c.start.onclick();
    c.checkOff();
    assert(c.status());
  }
  for(const d of [webcam,device("a","different label")]){
    const c=card(), wrong=fakeStream(d);
    c.media.getUserMedia=async()=>wrong;
    await c.start.onclick();
    c.checkOff();
    assert.equal(wrong.track.readyState,"ended");
    assert.equal(c.attached.length,0);
  }
  for(const event of ["ended","mute","devicechange","pagehide","error"]){
    const c=card();
    await c.start.onclick();
    if(event==="devicechange"){
      c.media.list=[webcam];
      await c.media.emit(event);
    }else if(event==="pagehide")c.window.emit(event);
    else if(event==="error")c.video.onerror();
    else c.streams[0].track.emit(event);
    c.checkOff();
  }
  const noPlay=card();
  noPlay.video.play=async()=>{throw new Error()};
  await noPlay.start.onclick();
  noPlay.checkOff();
  const failScan=card([]);
  failScan.media.enumerateDevices=async()=>{
    if(failScan.streams.length)throw new Error();
    return [];
  };
  await failScan.start.onclick();
  failScan.checkOff();
  assert.equal(failScan.attached.length,0);
  for(const list of [[],[action]]){
    const c=card(list), answer=deferred(), late=fakeStream(action);
    c.media.getUserMedia=()=>answer.pending;
    const pending=c.start.onclick();
    await tick();
    assert.equal(c.stop.disabled,false);
    c.stop.onclick();
    answer.resolve(late);
    await pending;
    assert.equal(late.track.readyState,"ended");
    assert.equal(c.attached.length,0);
    c.checkOff();
  }
  const race=card(), play=deferred();
  race.video.play=()=>play.pending;
  const old=race.start.onclick();
  await tick();
  race.stop.onclick();
  race.checkOff();
  race.video.play=async()=>{};
  await race.start.onclick();
  play.reject(new Error());
  await old;
  assert.equal(race.video.srcObject,race.streams[1]);
  assert.equal(race.video.hidden,false);
  const scan=deferred();
  race.media.enumerateDevices=()=>scan.pending;
  const stale=race.media.emit("devicechange");
  race.stop.onclick();
  await race.start.onclick();
  scan.resolve([]);
  await stale;
  assert.equal(race.video.srcObject,race.streams[2]);
  race.hide();
  race.checkOff();
})().catch(e=>{console.error(e);process.exitCode=1});
"""


@unittest.skipUnless(shutil.which("node"), "requires Node.js")
class TestCameraPanel(unittest.TestCase):
    def test_local_only_camera(self):
        card = (Path(__file__).resolve().parents[1] / "camera.html").read_text()
        self.assertIn("不能充当安全联锁", card)
        self.assertIn("不录像、不上传", card)
        self.assertNotIn("autoplay", card)
        panel = card.split("<script>")[1].split("</script>")[0]
        for api in ("fetch", "XMLHttpRequest", "WebSocket", "sendBeacon", "MediaRecorder"):
            self.assertNotIn(api, panel)
        subprocess.run(
            ["node", "-"],
            text=True,
            input="const panel=" + json.dumps(panel) + ";\n" + HARNESS,
            check=True,
            timeout=10,
        )
