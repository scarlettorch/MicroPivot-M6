#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Persistent HP60C + MicroPivot-M6 USB Host application and local dashboard."""
import os
import sys
if os.environ.get('PYTHONNOUSERSITE') != '1':
    env = os.environ.copy(); env['PYTHONNOUSERSITE'] = '1'
    os.execve(sys.executable, [sys.executable, *sys.argv], env)

import argparse
import copy
from functools import wraps
import json
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse
import numpy as np

from m6_serial import M6Link, finite_vector, home_blocker, plan_blocker, j6_blocker, J6_EDGE_DEG
from desk_protocol import home_from_joint_config
from m6_geometry import base_target, checked_transform
from vision_telemetry import atomic_json

HERE = Path(__file__).resolve().parent


def process_tree(pid):
    """Record only this viewer's descendants, with start ticks to avoid PID reuse."""
    pending = [pid]; found = {pid}; descendants = {}
    children_api = False
    while pending:
        parent = pending.pop()
        for task in Path(f'/proc/{parent}/task').glob('[0-9]*'):
            try:
                children = (task / 'children').read_text().split()
                children_api = True
            except OSError:
                continue
            for child in children:
                try:
                    child = int(child)
                    if child in found:
                        continue
                    fields = Path(f'/proc/{child}/stat').read_text().rsplit(')', 1)[1].split()
                    if int(fields[1]) == parent:
                        found.add(child); descendants[child] = fields[19]; pending.append(child)
                except (OSError, ValueError, IndexError):
                    continue
    if children_api:
        return descendants
    # Some RK kernels omit CONFIG_PROC_CHILDREN. This compatibility path is
    # deliberately throttled by the supervisor during ordinary operation.
    rows = {}
    for entry in Path('/proc').glob('[0-9]*'):
        try:
            fields = (entry / 'stat').read_text().rsplit(')', 1)[1].split()
            rows[int(entry.name)] = (int(fields[1]), fields[19])
        except (OSError, ValueError, IndexError):
            continue
    found = {pid}
    while True:
        added = {p for p, (parent, _) in rows.items() if parent in found and p not in found}
        if not added:
            return descendants
        found.update(added); descendants.update({p: rows[p][1] for p in added})


def reap_leftovers(descendants):
    for sig in (signal.SIGTERM, signal.SIGKILL):
        for pid, start in descendants.items():
            try:
                fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
                if fields[19] == start and fields[0] != 'Z':
                    os.kill(pid, sig)
            except (OSError, IndexError):
                pass
        if descendants and sig == signal.SIGTERM:
            time.sleep(.15)


def camera_present():
    for device in Path('/sys/bus/usb/devices').glob('*'):
        try:
            if ((device / 'idVendor').read_text().strip() == '3482'
                    and (device / 'idProduct').read_text().strip() == '6723'):
                authorized = device / 'authorized'
                if not authorized.exists() or authorized.read_text().strip() == '1':
                    return True
        except OSError:
            pass
    return False


def inset_home(cfg):
    """Separate, explicitly selected wrist target. Never write MCU Home."""
    q = home_from_joint_config(cfg)
    lo, hi = cfg['limits_deg'][5]
    if hi-lo <= 4 or not lo <= q[5] <= hi:
        return None
    if min(q[5]-lo, hi-q[5]) > J6_EDGE_DEG:
        return None
    q[5] = lo+2.0 if q[5]-lo < hi-q[5] else hi-2.0
    tlo, thi = cfg['target_limits_deg'][5]
    return q if tlo <= q[5] <= thi else None


def wrist_status(robot):
    cfg = robot.get('joint_config')
    if not robot.get('connected') or not cfg:
        return {}
    try:
        candidate = inset_home(cfg)
    except ValueError:
        candidate = None
    return dict(inset_deg=candidate, warning=j6_blocker(robot))


def manual_operation(method):
    """Only one foreground planner or executor can own the MCU plan slot."""
    @wraps(method)
    def guarded(self, *args, **kwargs):
        if not self.plan_lock.acquire(blocking=False):
            raise ValueError('正在处理另一份规划或执行请求，请等待完成。')
        try:
            if self.follow_enabled:
                raise ValueError('请先停止自动跟随。')
            if method.__name__ != 'execute':
                self.last_target = None
            return method(self, *args, **kwargs)
        finally:
            self.plan_lock.release()
    return guarded


class Application:
    def __init__(self, config, directory, vision_factory=subprocess.Popen, camera_probe=camera_present):
        self.config = config; self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.vision_directory = self.directory / 'vision'; self.vision_directory.mkdir(exist_ok=True)
        self.stop_event = threading.Event(); self.lock = threading.Lock()
        self.link = M6Link(config['serial'])
        self.camera_probe, self.vision_factory = camera_probe, vision_factory
        self.process = self.log_file = None; self.next_retry = 0.; self.started = 0.
        self.children = {}
        self.next_child_scan = 0.; self.camera_available = False
        self.last_error = None; self.last_target = None; self._last_status = None
        # History is display-only. Never reconstruct a live session or plan from disk.
        self.prior_failure = None
        try:
            previous = json.loads((self.directory/'last_execution.json').read_text())
            task = previous.get('task') or {}
            if task.get('status') == 'FAILED':
                self.prior_failure = task
        except (OSError, ValueError, AttributeError):
            pass
        self.offline_lock = threading.Lock()
        self.plan_lock = threading.Lock()
        self.vision_cache = {}
        self.auto_history = []
        self.auto_last_key = None
        self.auto_last_sent = 0.0
        self.auto_inflight = False
        self.manual_plan_until = 0.
        self.auto_status = dict(enabled=bool(config.get('auto_preview', {}).get('enabled', False)),
                                state='waiting', sent=0)
        self.follow_lock = threading.Lock()
        self.follow_enabled = False
        self.follow_label = None
        self.follow_thread = None
        follow_cfg=config.get('follow', {})
        self.follow_status = dict(enabled=False, state='disabled', sent=0,
                                  clearance_mm=float(follow_cfg.get('clearance_mm',50.0)),
                                  max_speed_mm_s=float(follow_cfg.get('max_speed_mm_s',20.0)))

    def vision(self):
        try:
            value = json.loads((self.vision_directory / 'vision.json').read_text())
            age = time.monotonic() - value['captured_at_monotonic']
            if age < 0 or age > self.config.get('vision_max_age_s', 3.):
                return dict(chips=[], reason='waiting for fresh chip detections', stale=True)
            return dict(value, age_s=age, stale=False)
        except (OSError, ValueError, KeyError, TypeError):
            return dict(chips=[], reason='waiting for camera frames', stale=True)

    def robot_target(self, chip, robot, *, allow_rough=False):
        if not robot.get('connected') or robot.get('state') is None:
            raise ValueError('M6 not connected; no current flange pose')
        if time.monotonic() - robot['state_at'] > self.config.get('robot_max_age_s', 3.):
            raise ValueError('M6 state expired')
        state = robot['state']
        if any(abs(v) > .05 for v in state['velocity_rad_s']):
            raise ValueError('robot must be stationary; v9 has no synchronized capture timestamps')
        return base_target(chip['camera_xyz_mm'], state, self.config['calibration'],
                           quality=chip['quality'], allow_rough=allow_rough)

    def snapshot(self):
        robot = self.link.snapshot(); vision = self.vision()
        process = self.process
        if not vision['stale']:
            with self.lock:
                key = (vision['session'], vision['sequence'])
                self.vision_cache[key] = copy.deepcopy(vision)
                self.vision_cache = {k: v for k, v in self.vision_cache.items()
                    if time.monotonic() - v['captured_at_monotonic'] <= self.config.get('vision_max_age_s', 3.)}
        try:
            checked_transform(self.config['calibration'].get('T_flange_camera_mm'))
            calibration = dict(configured=True, camera_to_end_distance_mm=self.config['calibration'].get('camera_to_end_distance_mm'),
                               reason='hand-eye transform configured; physical accuracy not verified')
        except ValueError as error:
            calibration = dict(configured=False, camera_to_end_distance_mm=self.config['calibration'].get('camera_to_end_distance_mm'), reason=str(error))
        for chip in vision.get('chips', []):
            try:
                chip['robot_target'] = self.robot_target(chip, robot)
            except (ValueError, TypeError, KeyError) as error:
                chip['robot_target'] = None; chip['target_reason'] = str(error)
        info = robot.get('info') or {}
        last = self.last_target
        return dict(camera_present=self.camera_available,
            vision_running=process is not None and process.poll() is None,
            vision=vision, robot=robot, home_blocker=home_blocker(robot),
            wrist=wrist_status(robot), prior_failure=self.prior_failure,
            calibration=calibration, last_error=self.last_error,
            last_target=last, execution_gate=self.execution_gate(robot, last),
            motion=copy.deepcopy(self.config.get('motion', {})),
            follow=copy.deepcopy(self.follow_status),
            actuation=bool(info.get('actuation', False)), midas=False, efficienttam=False,
            auto_preview=copy.deepcopy(self.auto_status))

    def execution_gate(self, robot, last):
        plan = (last or {}).get('reply') or {}
        gate = dict(plan_id=plan.get('plan_id'), robot_generation=(last or {}).get('robot_generation'),
                    remaining_ms=0, reason='')
        hw = robot.get('state') or {}
        if type(plan.get('expires_ms')) is int and type(hw.get('at_ms')) is int:
            gate['remaining_ms'] = max(0, plan['expires_ms'] - hw['at_ms'])
        if not self.config.get('motion', {}).get('execution_enabled', False):
            gate['reason'] = '当前配置未启用执行。'
        elif self.follow_enabled:
            gate['reason'] = '自动跟随正在使用机械臂。'
        elif not robot.get('connected') or not hw:
            gate['reason'] = '等待有效的机械臂状态。'
        elif (robot.get('execution') or {}).get('status') == 'UNKNOWN':
            gate['reason'] = '上次执行结果未知，请先查询任务。'
        elif hw.get('desk_inhibit') or hw.get('fault'):
            gate['reason'] = home_blocker(robot)
        elif not last or last.get('automatic') or last.get('operation') not in ('plan-line','plan-movej') or not gate['plan_id']:
            gate['reason'] = '请先手动规划 Home 或目标位姿。'
        elif last.get('consumed'):
            status = (robot.get('execution') or {}).get('status')
            if status in ('FAILED','CANCELLED','REJECTED'):
                gate['reason'] = '任务失败或取消，旧规划不能重发。'
            elif status == 'DONE':
                gate['reason'] = '任务已结束，下一次运动请重新规划。'
            else:
                gate['reason'] = '本次规划已提交，不能重复执行。'
        elif last.get('rough_preview'):
            gate['reason'] = '粗估坐标仅供预演。'
        elif gate['robot_generation'] != robot.get('generation'):
            gate['reason'] = '机械臂已重新连接，请重新规划。'
        else:
            gate['reason'] = plan_blocker(robot, plan)
        return gate

    def _automatic_preview(self, state):
        if not self.plan_lock.acquire(blocking=False):
            return
        try:
            self._automatic_preview_locked(state)
        finally:
            self.plan_lock.release()

    def _automatic_preview_locked(self, state):
        """Send one stable, calibrated chip target to the planning API.

        Automatic vision remains planning-only. Actual motion requires an
        explicit ``/api/execute`` request for the latest line plan.
        """
        cfg = self.config.get('auto_preview', {})
        if not cfg.get('enabled', False):
            self.auto_status.update(enabled=False, state='disabled'); return
        if self.auto_inflight:
            return
        if (time.monotonic() < self.manual_plan_until or self.follow_enabled
                or (state['robot'].get('execution') or {}).get('status') in
                   ('ENABLING','SUBMITTING','RUNNING','ACCEPTED','UNKNOWN')):
            self.auto_status.update(state='manual_or_execution_pending'); return
        vision, robot = state['vision'], state['robot']
        if vision.get('stale'):
            self.auto_history.clear(); self.auto_status.update(state='waiting_fresh_vision'); return
        if not robot.get('connected'):
            self.auto_history.clear(); self.auto_status.update(state='waiting_m6'); return
        if not state['calibration'].get('configured'):
            self.auto_history.clear(); self.auto_status.update(state='waiting_handeye'); return
        labels = set(cfg.get('classes', ['chip1', 'chip2']))
        allowed = set(cfg.get('qualities', ['rgb_pose', 'rgb_tracked']))
        minimum = float(cfg.get('min_confidence', .9))
        candidates = [c for c in vision.get('chips', [])
                      if c.get('label') in labels and c.get('confidence', 0) > minimum
                      and c.get('camera_xyz_mm') is not None and c.get('quality') in allowed
                      and c.get('robot_target') is not None]
        if not candidates:
            self.auto_history.clear(); self.auto_status.update(state='no_qualified_chip'); return
        candidates.sort(key=lambda c: c['confidence'], reverse=True)
        if len(candidates) > 1 and candidates[0]['confidence'] - candidates[1]['confidence'] < .05:
            self.auto_history.clear(); self.auto_status.update(state='ambiguous_chips'); return
        chip = candidates[0]; key = (vision.get('session'), chip['id'], chip['label'])
        if self.auto_history and self.auto_history[-1][0] != key:
            self.auto_history.clear()
        point = np.asarray(chip['camera_xyz_mm'], float)
        tolerance = float(cfg.get('position_tolerance_mm', 8.))
        if self.auto_history and np.linalg.norm(point - self.auto_history[-1][2]) > tolerance:
            self.auto_history.clear()
        self.auto_history.append((key, vision.get('sequence'), point))
        limit = max(2, int(cfg.get('stability_frames', 3)))
        self.auto_history = self.auto_history[-limit:]
        if len(self.auto_history) < limit:
            self.auto_status.update(state='stabilizing', observed=len(self.auto_history), required=limit); return
        if max(np.linalg.norm(point - item[2]) for item in self.auto_history) > tolerance:
            self.auto_history.clear(); self.auto_status.update(state='unstable'); return
        target = chip['robot_target']; pose = target['pose_mm_deg']
        operation = cfg.get('operation', 'plan-line')
        now = time.monotonic(); cooldown = float(cfg.get('cooldown_seconds', 2.))
        pose_key = (key, tuple(round(float(v), 2) for v in pose), robot.get('generation'))
        if pose_key == self.auto_last_key and now - self.auto_last_sent < cooldown:
            self.auto_status.update(state='cooldown'); return
        self.auto_inflight = True
        try:
            future = self.link.preview(operation, pose, expected_generation=robot.get('generation'))
            reply = future.result(timeout=float(cfg.get('timeout_seconds', 8.)))
            if time.monotonic() < self.manual_plan_until:
                return
            self.auto_last_key, self.auto_last_sent = pose_key, now
            self.auto_status.update(state='sent', sent=self.auto_status.get('sent', 0) + 1,
                                    label=chip['label'], sequence=vision.get('sequence'),
                                    operation=operation, quality=chip['quality'])
            self.last_target = dict(target=target, operation=operation, reply=reply,
                                    robot_generation=robot.get('generation'),
                                    automatic=True, wall_time=time.time(),
                                    vision_sequence=vision.get('sequence'))
            atomic_json(self.directory / 'last_auto_preview.json', self.last_target)
        except Exception as error:
            self.last_error = f'auto M6 preview failed: {error}'
            self.auto_status.update(state='error', reason=str(error))
        finally:
            self.auto_inflight = False

    @manual_operation
    def command(self, request):
        self.manual_plan_until = time.monotonic()+30.
        op = request.get('operation')
        if op not in ('solutions', 'plan-line'):
            raise ValueError('only inverse kinematics or line preview is supported')
        generation = None
        if 'chip_id' in request:
            latest = self.vision()
            if (latest['stale'] or not self.camera_probe()
                    or request.get('vision_session') != latest.get('session')):
                raise ValueError('vision target expired or camera reconnected; select again')
            with self.lock:
                vision = copy.deepcopy(self.vision_cache.get((request.get('vision_session'), request.get('sequence'))))
            if vision is None or time.monotonic() - vision['captured_at_monotonic'] > self.config.get('vision_max_age_s', 3.):
                raise ValueError('selected vision frame expired; select again')
            robot = self.link.snapshot()
            if request.get('robot_generation') != robot['generation']:
                raise ValueError('robot reconnected; old target discarded')
            chips = [c for c in vision['chips'] if c['id'] == request['chip_id']]
            if len(chips) != 1 or chips[0]['label'] not in ('chip1', 'chip2'):
                raise ValueError('unknown chip target')
            target = self.robot_target(chips[0], robot, allow_rough=request.get('allow_rough') is True)
            generation = robot['generation']
            pose = target['pose_mm_deg']
        else:
            pose = request.get('pose_mm_deg')
            if not finite_vector(pose):
                raise ValueError('manual base-frame TCP requires six numbers')
            target = dict(pose_mm_deg=pose, frame='robot_base', source='manual', actuation=False)
            generation = self.link.snapshot().get('generation')
        future = self.link.preview(op, pose, expected_generation=generation)
        try:
            reply = future.result(timeout=8.)
        except TimeoutError:
            future.cancel(); raise
        self.manual_plan_until = time.monotonic()+30.
        self.last_target = dict(target=target, operation=op, reply=reply,
                                rough_preview='chip_id' in request and request.get('allow_rough') is True,
                                robot_generation=generation, wall_time=time.time())
        atomic_json(self.directory / 'last_preview.json', self.last_target)
        return self.last_target

    @manual_operation
    def execute(self, request):
        """Consume the exact manual PLAN reviewed by the operator."""
        last = self.last_target
        gate = self.execution_gate(self.link.snapshot(), last)
        if gate['reason']:
            raise ValueError(gate['reason'])
        plan_id, expected = gate['plan_id'], gate['robot_generation']
        if request.get('plan_id') != plan_id or request.get('robot_generation') != expected:
            raise ValueError('规划编号或连接会话不一致，请重新规划。')
        plan = last['reply']
        last['consumed'] = True
        future = self.link.execute(plan_id, expected_generation=expected)
        self.manual_plan_until = time.monotonic()+max(45.,float(plan.get('duration_s',0) or 0)+45.)
        try:
            result = future.result(timeout=max(45., float(plan.get('duration_s', 0) or 0) + 45.))
        except TimeoutError:
            future.cancel(); raise
        except Exception as error:
            execution=dict(plan_id=plan_id,robot_generation=expected,error=str(error),
                           detail=getattr(error,'detail',None),task=getattr(error,'task',None),
                           protocol_state=self.link.snapshot().get('execution'),wall_time=time.time())
            self.last_error=str(error)
            atomic_json(self.directory/'last_execution.json',execution)
            raise
        execution = dict(plan_id=plan_id, robot_generation=expected, result=result,
                         wall_time=time.time())
        self.last_target['execution'] = execution
        atomic_json(self.directory / 'last_execution.json', execution)
        return execution

    def _follow_worker(self):
        cfg=self.config.get('follow', {})
        clearance=float(cfg.get('clearance_mm',100.0)); max_speed=float(cfg.get('max_speed_mm_s',20.0))
        period=1.0/max(float(cfg.get('update_hz',1.0)),.1)
        last_point=None
        while True:
            with self.follow_lock:
                if not self.follow_enabled: break
                label=self.follow_label
            try:
                vision=self.vision(); robot=self.link.snapshot()
                if vision.get('stale') or not robot.get('connected'):
                    self.follow_status.update(state='waiting_vision' if vision.get('stale') else 'waiting_m6'); time.sleep(period); continue
                state=robot.get('state') or {}
                if home_blocker(robot):
                    self.follow_status.update(state='waiting_safety'); time.sleep(period); continue
                candidates=[c for c in vision.get('chips',[]) if c.get('label')==label and c.get('confidence',0)>.9
                            and c.get('camera_xyz_mm') is not None and c.get('quality') in ('tof','rgb_pose','rgb_tracked')]
                if not candidates:
                    self.follow_status.update(state='waiting_target'); time.sleep(period); continue
                chip=max(candidates,key=lambda c:c['confidence']); point=np.asarray(chip['camera_xyz_mm'],float)
                norm=float(np.linalg.norm(point));
                if norm <= clearance+1: raise ValueError('chip distance too close for follow clearance')
                desired_camera=(point-point/norm*clearance).tolist()
                adjusted=dict(chip,camera_xyz_mm=desired_camera)
                target=self.robot_target(adjusted,robot)
                xyz=np.asarray(target['pose_mm_deg'][:3],float)
                previous_point=last_point
                if previous_point is not None and np.linalg.norm(xyz-previous_point)<float(cfg.get('min_update_mm',8.)):
                    self.follow_status.update(state='holding',label=label); time.sleep(period); continue
                last_point=xyz
                delta=0.0 if previous_point is None else float(np.linalg.norm(xyz-previous_point))
                duration=max(2.0,min(20.0,delta/max_speed if delta else 2.0))
                pose=target['pose_mm_deg']; future=self.link.preview('plan-line',{'xyz_mm':pose[:3],'rpy_deg':pose[3:],'duration_s':duration},expected_generation=robot.get('generation'))
                plan=future.result(timeout=15.)
                if plan.get('preview_only') is True: raise ValueError('follow plan is preview_only')
                exec_future=self.link.execute(plan['plan_id'],expected_generation=robot.get('generation'))
                exec_future.result(timeout=max(45.,duration+45.))
                self.follow_status.update(state='following',label=label,sent=self.follow_status.get('sent',0)+1,
                                          target=target['pose_mm_deg'],clearance_mm=clearance,max_speed_mm_s=max_speed)
            except Exception as error:
                self.follow_status.update(state='error',reason=str(error),detail=getattr(error,'detail',None))
                # A failed or unconfirmed task must not be retried by the next
                # follow iteration. Resume requires an explicit operator action.
                with self.follow_lock:
                    self.follow_enabled=False
                self.follow_status.update(enabled=False)
                return
                time.sleep(period)
        self.follow_status.update(enabled=False,state='disabled')

    def set_follow(self, request):
        enabled=bool(request.get('enabled',False)); label=request.get('label','chip1')
        if enabled and not self.config.get('motion', {}).get('execution_enabled', False):
            raise PermissionError('motion execution is disabled')
        if label not in ('chip1','chip2'): raise ValueError('follow label must be chip1 or chip2')
        with self.follow_lock:
            self.follow_label=label; self.follow_enabled=enabled
            self.follow_status.update(enabled=enabled,label=label,state='starting' if enabled else 'disabled')
            if enabled and (self.follow_thread is None or not self.follow_thread.is_alive()):
                self.follow_thread=threading.Thread(target=self._follow_worker,name='M6-follow',daemon=True); self.follow_thread.start()
        return self.follow_status

    def offline_home(self, *, inset=False):
        """Use the last fresh snapshot; no USB commands or live plan changes."""
        if type(inset) is not bool:
            raise ValueError('inset_j6 must be a boolean')
        robot = self.link.snapshot()
        hw = robot.get('state') or {}
        cfg = robot.get('joint_config')
        if (not robot.get('connected') or not cfg or not finite_vector(hw.get('q_deg'))
                or time.monotonic()-robot.get('state_at', 0) > 3):
            raise ValueError('没有新鲜的关节角或 Home 配置，请等主控连接恢复。')
        target = inset_home(cfg) if inset else home_from_joint_config(cfg)
        if target is None:
            raise ValueError('当前配置没有 J6 内收候选。')
        result = dict(offline=True, preview_only=True, actuation=False,
                      start_deg=hw['q_deg'], target_deg=target, at_ms=hw.get('at_ms'),
                      robot_generation=robot['generation'], model='r23')
        if hw.get('tool_type') != 'bare' or hw.get('zone_rev') != 1:
            return dict(result, error='工具或工位与离线模型不匹配，仅显示角度。')
        data = dict(station=robot['info']['desk_data'].get('station'), config=cfg,
                    start_deg=hw['q_deg'], target_deg=target,
                    duration_s=max(8., float(self.config.get('home_duration_s', 8.))))
        if not self.offline_lock.acquire(blocking=False):
            raise ValueError('另一个离线预演正在计算。')
        try:
            check = subprocess.run([sys.executable, str(HERE/'m6_offline_home.py')],
                                   input=json.dumps(data), text=True, capture_output=True,
                                   timeout=4, check=True)
            report = json.loads(check.stdout)
            if 'geometry' in report:
                result['geometry'] = report['geometry']
            else:
                result['error'] = report.get('error', '离线模型未返回结果')
        except (OSError, subprocess.SubprocessError, ValueError):
            result['error'] = '离线模型不可用，仅显示角度。'
        finally:
            self.offline_lock.release()
        return result

    @manual_operation
    def home_preview(self, *, inset=False):
        if type(inset) is not bool:
            raise ValueError('inset_j6 must be a boolean')
        self.manual_plan_until = time.monotonic()+30.
        robot = self.link.snapshot()
        if not robot.get('connected'):
            raise ConnectionError('M6 not connected')
        reason = home_blocker(robot)
        if reason:
            raise ValueError(reason)
        info=robot.get('info') or {};caps=info.get('desk_data') or {}
        source=self.config.get('home_source','auto')
        if source not in ('auto','mcu','configured'):
            raise ValueError('home_source must be auto, mcu or configured')
        if 'GET_JOINT_CONFIG' in caps.get('ops',[]):
            cfg=self.link.joint_config(expected_generation=robot.get('generation')).result(timeout=10.)
            q=home_from_joint_config(cfg)
            source='MCU Flash GET_JOINT_CONFIG'
            if inset:
                q = inset_home(cfg)
                if q is None:
                    raise ValueError('当前 Home 无适用的 J6 内收候选，请重新读取关节配置。')
                source='近 Home（J6 距限位 2°，未写入 Flash）'
        elif inset:
            raise ValueError('内收预演需要 MCU 实时关节配置。')
        elif source=='mcu' or (info.get('desk_rev') or 0)>=20:
            raise ValueError('this MCU must advertise GET_JOINT_CONFIG; local legacy home is not used')
        else:
            q = self.config.get('home_q_deg')
            if not finite_vector(q):
                raise ValueError('home_q_deg is not configured for legacy firmware')
            source='configured legacy home'
        duration = max(8.,float(self.config.get('home_duration_s', 8.0)))
        future = self.link.preview('plan-movej', {'q_deg': q, 'duration_s': duration},
                                   expected_generation=robot.get('generation'))
        try:
            reply = future.result(timeout=12.)
        except TimeoutError:
            future.cancel(); raise
        self.manual_plan_until = time.monotonic()+30.
        if inset and (not finite_vector(reply.get('end_deg')) or
                      max(abs(a-b) for a,b in zip(q,reply['end_deg'])) > .001):
            raise ValueError('主控规划终点与内收候选不一致，已丢弃。')
        self.last_target = dict(target=dict(q_deg=q, frame='robot_joints', source=source),
                                operation='plan-movej', reply=reply,
                                robot_generation=robot.get('generation'), wall_time=time.time())
        atomic_json(self.directory / 'last_preview.json', self.last_target)
        return self.last_target

    def joint_configuration(self):
        robot=self.link.snapshot()
        if not robot.get('connected'):
            raise ConnectionError('M6 not connected')
        return self.link.joint_config(expected_generation=robot.get('generation')).result(timeout=10.)

    def reconcile_execution(self):
        result=self.link.reconcile_execution().result(timeout=10.)
        atomic_json(self.directory/'last_execution_reconciliation.json',
                    dict(task=result,wall_time=time.time()))
        return result

    def reachability(self, request):
        pose = request.get('pose_mm_deg')
        if not finite_vector(pose):
            raise ValueError('reachability requires six pose values in base frame')
        robot = self.link.snapshot()
        if not robot.get('connected'):
            raise ConnectionError('M6 not connected')
        reason = home_blocker(robot)
        if reason:
            raise ValueError(reason)
        future = self.link.reachability(
            pose,
            policy=request.get('policy', 'BEST_EFFORT'),
            position_tolerance_mm=request.get('position_tolerance_mm', 0),
            orientation_tolerance_deg=request.get('orientation_tolerance_deg', 0),
            max_candidates=request.get('max_candidates', 3),
            expected_generation=robot.get('generation'))
        try:
            return future.result(timeout=12.)
        except TimeoutError:
            future.cancel(); raise

    @manual_operation
    def clear_fault(self):
        robot = self.link.snapshot()
        if not robot.get('connected'):
            raise ConnectionError('M6 not connected')
        future = self.link.clear_fault(expected_generation=robot.get('generation'))
        try:
            return future.result(timeout=15.)
        except TimeoutError:
            future.cancel(); raise

    def stop_vision(self):
        if self.process is not None:
            running = self.process.poll() is None
            descendants = dict(self.children)
            if running:
                descendants.update(process_tree(self.process.pid))
                self.process.send_signal(signal.SIGTERM)
                try:
                    self.process.wait(timeout=10.)
                except subprocess.TimeoutExpired:
                    self.process.kill(); self.process.wait(timeout=2.)
            reap_leftovers(descendants)
            self.process = None
            self.children = {}
        if self.log_file is not None:
            self.log_file.close(); self.log_file = None
        for name in ('vision.json', 'rgb.jpg', 'depth.jpg'):
            try:
                (self.vision_directory / name).unlink()
            except FileNotFoundError:
                pass

    def tick(self):
        now = time.monotonic(); present = self.camera_probe()
        self.camera_available = present
        if self.process is not None:
            if self.process.poll() is None and (now - self.started < 5 or now >= self.next_child_scan):
                self.children.update(process_tree(self.process.pid))
                self.next_child_scan = now + 5.
            if not present or self.process.poll() is not None:
                self.stop_vision(); self.next_retry = now + self.config.get('camera_retry_seconds', 3.)
            else:
                image = self.vision_directory / 'rgb.jpg'
                age = time.time() - image.stat().st_mtime if image.exists() else now - self.started
                if age > 20.:
                    self.last_error = 'camera frame timeout; restarting capture'
                    self.stop_vision(); self.next_retry = now + self.config.get('camera_retry_seconds', 3.)
        if present and self.process is None and now >= self.next_retry and not self.stop_event.is_set():
            self.log_file = (self.directory / 'viewer.log').open('ab', buffering=0)
            command = [sys.executable, str(HERE / 'hp60c_live_view.py'), '--headless', 'on',
                       '--telemetry-dir', str(self.vision_directory),
                       *self.config.get('viewer_args', [])]
            self.process = self.vision_factory(command, cwd=HERE, stdout=self.log_file,
                                               stderr=subprocess.STDOUT, start_new_session=True)
            self.started = now
        state = self.snapshot()
        self._automatic_preview(state)
        state['auto_preview'] = copy.deepcopy(self.auto_status)
        atomic_json(self.directory / 'status.json', state)
        key = (state['camera_present'], state['vision_running'], state['robot']['connected'], state['robot']['reason'])
        if key != self._last_status:
            print(json.dumps(dict(camera=key[0], vision=key[1], m6=key[2], reason=key[3]), ensure_ascii=False), flush=True)
            self._last_status = key

    def close(self):
        self.stop_event.set(); self.stop_vision(); self.link.close()


def handler_for(app):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def send(self, status, data, mime='application/json; charset=utf-8'):
            body = data if isinstance(data, bytes) else json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(status); self.send_header('Content-Type', mime)
            self.send_header('Cache-Control', 'no-store'); self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            path = urlparse(self.path).path
            if path == '/api/status':
                self.send(200, app.snapshot())
            elif path == '/':
                self.send(200, (HERE / 'web/m6_dashboard.html').read_bytes(), 'text/html; charset=utf-8')
            elif path in ('/rgb.jpg', '/depth.jpg'):
                image = app.vision_directory / path[1:]
                try:
                    if not app.camera_available or time.time() - image.stat().st_mtime > 5:
                        raise FileNotFoundError
                    self.send(200, image.read_bytes(), 'image/jpeg')
                except OSError:
                    self.send(404, dict(error='waiting for camera'))
            else:
                self.send(404, dict(error='not found'))

        def do_POST(self):
            path = urlparse(self.path).path
            if path not in ('/api/preview', '/api/offline_home', '/api/execute', '/api/reachability', '/api/clear_fault', '/api/home_preview', '/api/follow', '/api/joint_config', '/api/reconcile_execution'):
                self.send(404, dict(error='not found')); return
            origin = self.headers.get('Origin')
            if origin and urlparse(origin).netloc != self.headers.get('Host'):
                self.send(403, dict(error='origin mismatch')); return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 8192:
                    raise ValueError('invalid request length')
                request = json.loads(self.rfile.read(length))
                if not isinstance(request, dict):
                    raise ValueError('request must be an object')
                if path == '/api/clear_fault':
                    result = app.clear_fault()
                elif path == '/api/follow':
                    result = app.set_follow(request)
                elif path == '/api/offline_home':
                    result = app.offline_home(inset=request.get('inset_j6', False))
                elif path == '/api/home_preview':
                    result = app.home_preview(inset=request.get('inset_j6', False))
                elif path == '/api/joint_config':
                    result = app.joint_configuration()
                elif path == '/api/reconcile_execution':
                    result = app.reconcile_execution()
                elif path == '/api/execute':
                    result = app.execute(request)
                elif path == '/api/reachability':
                    result = app.reachability(request)
                else:
                    result = app.command(request)
                self.send(200, dict(ok=True, result=result))
            except Exception as error:
                body=dict(ok=False,error=str(error))
                for field in ('code','detail','task'):
                    value=getattr(error,field,None)
                    if value is not None: body[field]=value
                self.send(400,body)
    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=str(HERE / 'config/m6_app.json'))
    parser.add_argument('--state-dir', default=str(HERE / '.work/m6_state'))
    args = parser.parse_args()
    config = json.loads(Path(args.config).read_text())
    app = Application(config, args.state_dir)
    def stop(*_): app.stop_event.set()
    signal.signal(signal.SIGINT, stop); signal.signal(signal.SIGTERM, stop)
    server = ThreadingHTTPServer((config['web']['host'], config['web']['port']), handler_for(app))
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, daemon=True); thread.start(); app.link.start()
    protocol = config.get('serial', {}).get('protocol', 'v9')
    print(f"HP60C/M6 ready: http://{config['web']['host']}:{config['web']['port']}; protocol={protocol}; explicit execution enabled", flush=True)
    try:
        while not app.stop_event.is_set():
            try:
                app.tick()
            except Exception as error:
                app.last_error = str(error); print('waiting/retrying:', error, flush=True)
            app.stop_event.wait(.5)
    finally:
        server.shutdown(); server.server_close(); app.close(); thread.join(timeout=2.)


if __name__ == '__main__':
    main()
