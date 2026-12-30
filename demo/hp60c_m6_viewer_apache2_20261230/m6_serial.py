# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""MicroPivot-M6 USB v9 client. USB Host CDC ACM, ASCII requests, JSON replies.

    No motion, unlock, tool-write or arbitrary command interface is exposed.
"""
from concurrent.futures import Future
import copy
import fcntl
import json
import math
import os
from pathlib import Path
import queue
import select
import secrets
import struct
import termios
import threading
import time


class ProtocolError(Exception):
    pass


class Rejected(ProtocolError):
    pass


class TaskExecutionError(ProtocolError):
    def __init__(self, task):
        self.task = copy.deepcopy(task)
        self.code = task.get('error') or task.get('status', 'task_failed')
        self.detail = task.get('detail')
        super().__init__(f'M6 task {task.get("status")}: {self.code}; detail={self.detail}')


def finite_vector(value, count=6):
    return (isinstance(value, list) and len(value) == count
            and all(type(x) in (int, float) and math.isfinite(x) for x in value))


def feedback_blocker(robot):
    """Validate desk feedback. PE2 is optional in the vendor's desktop build."""
    hw = robot.get('state') or {}
    if not robot.get('connected') or not hw:
        return '没有有效的六轴反馈。' + str(robot.get('reason', ''))
    if time.monotonic() - robot.get('state_at', 0) > 3:
        return '六轴反馈已过期，请等待重新连接。'
    if hw.get('desk_inhibit') is True:
        return '主控已禁止运动（desk_inhibit）。请先确认机械臂有可靠支撑并排查停机原因，勿直接重试。'
    if hw.get('desk_inhibit') is not False or hw.get('aux_latched') is not False or hw.get('aux') != 0:
        return '面板禁止、辅助停止异常、锁存或状态不完整。'
    info = robot.get('info') or {}
    # See MCUMain/firmware/README.md and desk_run.py: an omitted PE2
    # reports disabled, never open, input_error or ack_required.
    if hw.get('aux_state') == 'disabled':
        if info.get('desk_rev') not in (23, 25) or info.get('profile') != 'desk-posvel':
            return '当前固件的辅助输入配置无法确认。'
    elif hw.get('aux_state') != 'closed':
        return f"辅助停止输入异常：{hw.get('aux_state')}。"
    if (hw.get('fault') == 'watchdog' or hw.get('stop_state') == 'watchdog_mismatch'
            or hw.get('watchdog_ok_mask') != 63 or hw.get('timeout_ticks') != [2000]*6):
        return (f"驱动看门狗未就绪，六轴读数 {hw.get('timeout_ticks')}，"
                f"每轴应为 2000（100 ms），掩码 {hw.get('watchdog_ok_mask')}/63。")
    if hw.get('fault') or hw.get('mode') == 'FAULT':
        return f"主控故障：{hw.get('fault') or 'FAULT'}。"
    if not finite_vector(hw.get('q_deg')) or not finite_vector(hw.get('velocity_rad_s')):
        return '没有完整的六轴角度和速度反馈。'
    if hw.get('enabled') is False:
        if hw.get('drive_state') != [0]*6:
            return '六轴失能反馈不一致。'
    elif hw.get('enabled') is not True or hw.get('drive_state') != [1]*6 or hw.get('phase') != 5:
        return '当前未处于六轴失能或到位保持状态。'
    if any(abs(v) > .05 for v in hw['velocity_rad_s']):
        return '关节仍在运动，请等待停稳。'
    return ''


def home_blocker(robot):
    """Shared preflight before planning and before requesting ENABLE."""
    if (robot.get('execution') or {}).get('status') in (
            'UNKNOWN', 'ENABLING', 'SUBMITTING', 'ACCEPTED', 'RUNNING', 'SETTLING'):
        return '上次任务仍在执行或结果未确认。'
    reason = feedback_blocker(robot)
    if reason:
        return reason
    hw = robot['state']
    if hw.get('task_id'):
        return '主控仍有活动任务。'
    if hw['enabled'] is False:
        if hw.get('locked') is not True or hw.get('mode') not in ('readonly','LOCKED'):
            return '等待主控回到锁定待机状态。'
        if hw.get('stop_state') != 'observed_still' or hw.get('quiet_ms', 0) < 3000:
            return f"等待六轴连续停稳 3 秒，当前 {hw.get('quiet_ms', 0)} ms。"
    elif hw.get('mode') != 'READY' or hw.get('locked') is not False:
        return '等待主控进入到位保持状态。'
    return ''


# The measured J6 oscillated across its upper limit after a real trip.
# This is a host execution check, not a change to MCU target_limits_deg.
J6_EDGE_DEG = 0.1


def j6_blocker(robot, plan=None):
    cfg = robot.get('joint_config') or {}
    if not cfg:
        return ''
    lo, hi = cfg['limits_deg'][5]
    current = (robot.get('state') or {}).get('q_deg')
    if not finite_vector(current):
        return '缺少 J6 实时角度。'
    for source, q in [('当前',current), ('规划起点',(plan or {}).get('start_deg')),
                      ('规划终点',(plan or {}).get('end_deg'))]:
        if q is not None and min(q[5]-lo, hi-q[5]) <= J6_EDGE_DEG:
            return (f'{source} J6 为 {q[5]:.5f}°，接近或超出限位 [{lo}, {hi}]°。'
                    '上位机阻止执行距边界不超过 0.1° 的起点或终点。')
    return ''


def plan_blocker(robot, plan, *, armed=False):
    """Use the MCU clock, never the board wall clock, for plan expiry."""
    reason = feedback_blocker(robot) if armed else home_blocker(robot)
    if reason:
        return reason
    hw = robot['state']
    if armed and (hw.get('mode') != 'READY' or hw.get('locked') is not False or hw.get('task_id')):
        return '申请执行许可后主控未就绪。'
    if (robot.get('info') or {}).get('actuation') is not True:
        return '主控没有声明运动能力。'
    if plan.get('preview_only') is not False:
        return '主控未返回可执行规划（preview_only 必须为 false）。'
    if hw.get('tool_type') != 'bare':
        return '当前版本只支持裸座执行。'
    if any(hw.get(k) is None or plan.get(k) != hw[k] for k in ('tool_rev', 'zone_rev')):
        return '工具或工位版本已变更，请重新规划。'
    if type(plan.get('expires_ms')) is not int or type(hw.get('at_ms')) is not int:
        return '缺少主控规划时限。'
    if plan['expires_ms'] <= hw['at_ms']:
        return '规划已过期，请重新规划。'
    if not finite_vector(plan.get('start_deg')) or not finite_vector(plan.get('end_deg')):
        return '规划起点或终点数据不完整。'
    reason = j6_blocker(robot, plan)
    if reason:
        return reason
    if max(abs(a-b) for a,b in zip(plan['start_deg'],hw['q_deg'])) > .1:
        return '关节位置与规划起点相差超过 0.1°，请重新规划。'
    return ''


def parse_reply(line):
    def pairs(items):
        out = {}
        for key, value in items:
            if key in out:
                raise ProtocolError('duplicate JSON field')
            out[key] = value
        return out
    def invalid(_):
        raise ProtocolError('non-finite JSON number')
    try:
        value = json.loads(line, object_pairs_hook=pairs, parse_constant=invalid)
    except (ValueError, UnicodeError) as error:
        raise ProtocolError('invalid JSON response') from error
    if not isinstance(value, dict) or type(value.get('ok')) is not bool:
        raise ProtocolError('missing boolean ok')
    if not value['ok']:
        if not isinstance(value.get('error'), str):
            raise ProtocolError('invalid error response')
        raise Rejected(value['error'])
    if value.get('source') != 'can_readonly':
        raise ProtocolError('unexpected M6 response source')
    return value


def validate_info(reply):
    if type(reply.get('api')) is not int or reply['api'] != 9 or reply.get('actuation') is not False:
        raise ProtocolError('requires M6 v9, actuation=false')
    if reply.get('bus_error') != 0:
        raise ProtocolError('M6 CAN bus error')
    return reply


def validate_state(reply):
    if reply.get('mode') != 'readonly' or not finite_vector(reply.get('tcp')) or not finite_vector(reply.get('q_deg')):
        raise ProtocolError('invalid M6 state/tcp')
    tool = reply.get('tool')
    if not isinstance(tool, dict) or not finite_vector(tool.get('tcp')):
        raise ProtocolError('invalid tool offset')
    if tool['tcp'][2] < 0 or math.sqrt(sum(v*v for v in tool['tcp'][:3])) > 80.0001:
        raise ProtocolError('tool offset outside v9 range')
    if (not finite_vector(reply.get('velocity_rad_s')) or not finite_vector(reply.get('drive_state'))
            or any(type(v) is not int for v in reply['drive_state'])):
        raise ProtocolError('invalid drive/velocity state')
    return reply


def discover_ports(vid='2fe3', pid='000d', sys_tty='/sys/class/tty', dev_root='/dev', interface=''):
    found = []
    for tty in sorted(Path(sys_tty).glob('tty*')):
        if not tty.name.startswith(('ttyACM', 'ttyUSB')):
            continue
        device = (tty / 'device').resolve()
        if interface and interface not in str(device) and not (interface == 'if02' and ':1.2' in str(device)):
            continue
        for parent in (device, *device.parents):
            try:
                if ((parent / 'idVendor').read_text().strip().lower() == vid.lower()
                        and (parent / 'idProduct').read_text().strip().lower() == pid.lower()):
                    found.append(str(Path(dev_root) / tty.name)); break
            except OSError:
                continue
    return found


class SerialRPC:
    def __init__(self, path, timeout=3., test_pty=False):
        self.path, self.timeout, self.fd = path, timeout, None
        self.test_pty = test_pty
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            attrs = termios.tcgetattr(self.fd)
            attrs[0] = attrs[1] = attrs[3] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[4] = attrs[5] = termios.B115200
            attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
            try:
                fcntl.ioctl(self.fd, termios.TIOCMBIS, struct.pack('I', termios.TIOCM_DTR))
            except OSError:
                if not test_pty:
                    raise
            self.buffer = bytearray()
        except BaseException:
            self.close(); raise

    def close(self):
        if self.fd is not None:
            try:
                fcntl.ioctl(self.fd, termios.TIOCNXCL)
            except OSError:
                pass
            os.close(self.fd); self.fd = None

    def request(self, operation, pose=None):
        if operation not in ('info', 'state', 'tool-info', 'solutions', 'plan-line'):
            raise ValueError('operation not supported by this read-only v9 client')
        line = 'm6 ' + operation
        if operation in ('solutions', 'plan-line'):
            if (not finite_vector(pose) or any(abs(x) > 10000 for x in pose[:3])
                    or any(abs(x) > 360 for x in pose[3:])):
                raise ValueError('target requires XYZ mm + fixed-XYZ RPY degrees')
            line += ' ' + ' '.join(format(x, '.9g') for x in pose)
        payload = line.encode('ascii') + b'\r'
        if len(payload) > 255:
            raise ValueError('v9 request too long')
        if self.buffer.strip():
            raise ProtocolError('unexpected late serial data; reconnect required')
        self.buffer.clear()
        deadline = time.monotonic() + min(1., self.timeout)
        while payload:
            if not select.select([], [self.fd], [], max(0, deadline - time.monotonic()))[1]:
                raise TimeoutError('serial write timeout; no automatic resend')
            count = os.write(self.fd, payload); payload = payload[count:]
        deadline = time.monotonic() + self.timeout
        empty = 0
        while True:
            if b'\n' in self.buffer:
                raw, _, tail = self.buffer.partition(b'\n'); self.buffer = bytearray(tail)
                raw = raw.rstrip(b'\r')
                if len(raw) > 1024:
                    raise ProtocolError('response line too long')
                if not raw:
                    empty += 1
                    if empty > 2:
                        raise ProtocolError('too many leading empty lines')
                    continue
                reply = parse_reply(raw)
                if operation == 'info':
                    validate_info(reply)
                    if reply.get('simulator') and not self.test_pty:
                        raise ProtocolError('simulator is only allowed in explicit PTY tests')
                elif operation == 'state':
                    validate_state(reply)
                elif operation == 'tool-info':
                    if not isinstance(reply.get('tool'), dict) or not finite_vector(reply['tool'].get('tcp')):
                        raise ProtocolError('invalid tool-info')
                elif reply.get('actuation') is not False or not finite_vector(reply.get('start_deg')):
                    raise ProtocolError('invalid preview response')
                elif operation == 'solutions':
                    solutions = reply.get('solutions_deg')
                    if not isinstance(solutions, list) or not 1 <= len(solutions) <= 8 or not all(finite_vector(q) for q in solutions):
                        raise ProtocolError('invalid IK candidates')
                elif not all(finite_vector(reply.get(k)) for k in ('end_deg', 'start_tcp', 'end_tcp')):
                    raise ProtocolError('invalid line preview')
                return reply
            if len(self.buffer) > 1024:
                raise ProtocolError('response line too long')
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([self.fd], [], [], max(0, left))[0]:
                raise TimeoutError('serial response timeout; old state invalidated')
            chunk = os.read(self.fd, 1025)
            if not chunk:
                raise ConnectionError('serial device disconnected')
            self.buffer.extend(chunk)


class M6Link:
    def __init__(self, config, port_finder=discover_ports, rpc_factory=SerialRPC):
        self.config, self.finder, self.factory = config, port_finder, rpc_factory
        self.stop_event = threading.Event(); self.lock = threading.Lock()
        self.queue = queue.Queue(maxsize=8)
        self.protocol = config.get('protocol', 'v9')
        self.desk_error = None
        self.status = dict(connected=False, protocol=self.protocol,
                           reason='waiting for M6 USB CDC ACM', state=None, generation=secrets.randbits(40))
        self.thread = threading.Thread(target=self._run, name='M6-v9', daemon=True)
        if config.get('protocol') == 'desk-v1' and rpc_factory is SerialRPC:
            from desk_protocol import DeskSerialRPC, DeskProtocolError
            self.desk_error = DeskProtocolError
            host = config.get('host_id', '0x11223344')
            if isinstance(host, str): host = int(host, 0)
            self.factory = lambda path: DeskSerialRPC(path, host_id=host)

    def start(self):
        self.thread.start(); return self

    def snapshot(self):
        with self.lock:
            return copy.deepcopy(self.status)

    def _set(self, **values):
        with self.lock:
            self.status.update(values)

    def preview(self, operation, pose, expected_generation=None):
        state = self.snapshot()
        if not state['connected']:
            raise ConnectionError('M6 not connected; target not queued')
        hw = state.get('state') or {}
        if self.protocol == 'desk-v1':
            reason = home_blocker(state)
            if reason:
                raise ConnectionError(reason)
        elif hw.get('fault') or hw.get('desk_inhibit') or (
                'aux_state' in hw and hw.get('aux_state') != 'closed'):
            raise ConnectionError(
                f'M6 motion inhibited: fault={hw.get("fault")}, '
                f'aux_state={hw.get("aux_state")}, desk_inhibit={hw.get("desk_inhibit")}')
        if operation not in ('solutions', 'plan-line', 'plan-movej'):
            raise ValueError('unsupported preview operation')
        values = (pose.get('q_deg') if operation == 'plan-movej' else
                  (pose.get('xyz_mm', []) + pose.get('rpy_deg', []) if operation == 'plan-line' and isinstance(pose, dict) else pose))
        if (not finite_vector(values) or any(abs(v) > (360 if operation == 'plan-movej' else 10000)
                                             for v in values)):
            raise ValueError('target outside v9 pose format/range')
        if expected_generation is not None and state['generation'] != expected_generation:
            raise ConnectionError('robot reconnected while preparing target')
        future = Future()
        self.queue.put_nowait((future, operation, pose, state['generation'], time.monotonic() + 2.))
        return future

    def execute(self, plan_id, expected_generation=None):
        """Enable and consume one previously returned desk-v1 PLAN.

        Execution is deliberately a separate, explicit call.  The v9 client
        never exposes this operation, and desk-v1 still lets the device reject
        it when aux-stop, fault, lock, or other safety conditions are active.
        """
        if self.protocol != 'desk-v1':
            raise ValueError('motion execution requires desk-v1 protocol')
        state = self.snapshot()
        if not state['connected']:
            raise ConnectionError('M6 not connected; target not queued')
        if (state.get('execution') or {}).get('status')=='UNKNOWN':
            raise ProtocolError('previous execution is unknown; reconcile it before any new motion')
        if expected_generation is not None and state['generation'] != expected_generation:
            raise ConnectionError('robot reconnected; old plan discarded')
        if not isinstance(plan_id, str) or not plan_id or len(plan_id) > 64:
            raise ValueError('invalid plan_id')
        future = Future()
        self.queue.put_nowait((future, 'execute', plan_id, state['generation'], time.monotonic() + 8.))
        return future

    def reachability(self, pose, *, policy='BEST_EFFORT', position_tolerance_mm=0,
                     orientation_tolerance_deg=0, max_candidates=3,
                     expected_generation=None):
        if self.protocol != 'desk-v1':
            raise ValueError('REACHABILITY requires desk-v1 protocol')
        if not finite_vector(pose):
            raise ValueError('reachability target requires six numbers')
        if policy not in ('STRICT', 'KEEP_POSITION', 'KEEP_ORIENTATION', 'BEST_EFFORT'):
            raise ValueError('invalid reachability policy')
        state = self.snapshot()
        if not state['connected']:
            raise ConnectionError('M6 not connected; reachability not queued')
        if expected_generation is not None and state['generation'] != expected_generation:
            raise ConnectionError('robot reconnected; old target discarded')
        current = state.get('state') or {}
        args = dict(xyz_mm=pose[:3], rpy_deg=pose[3:],
                    tool_rev=current.get('tool_rev', 1), zone_rev=current.get('zone_rev', 1),
                    policy=policy, position_tolerance_mm=float(position_tolerance_mm),
                    orientation_tolerance_deg=float(orientation_tolerance_deg),
                    max_candidates=int(max_candidates))
        future = Future()
        self.queue.put_nowait((future, 'reachability', args, state['generation'], time.monotonic() + 8.))
        return future

    def clear_fault(self, expected_generation=None):
        if self.protocol != 'desk-v1':
            raise ValueError('CLEAR_FAULT requires desk-v1 protocol')
        state = self.snapshot()
        if not state['connected']:
            raise ConnectionError('M6 not connected')
        if expected_generation is not None and state['generation'] != expected_generation:
            raise ConnectionError('robot reconnected; clear request discarded')
        future = Future()
        self.queue.put_nowait((future, 'clear-fault', None, state['generation'], time.monotonic() + 8.))
        return future

    def joint_config(self, expected_generation=None):
        state = self.snapshot()
        if self.protocol != 'desk-v1' or not state.get('connected'):
            raise ConnectionError('MCU joint configuration requires a desk-v1 connection')
        if expected_generation is not None and state['generation'] != expected_generation:
            raise ConnectionError('robot reconnected; old home request discarded')
        future = Future()
        self.queue.put_nowait((future, 'joint-config', None, state['generation'], time.monotonic()+8.))
        return future

    def reconcile_execution(self):
        state=self.snapshot();record=state.get('execution') or {}
        if not state.get('connected') or not record.get('execute_id'):
            raise ConnectionError('no connected session and execution ID to reconcile')
        if state['generation']!=record.get('robot_generation'):
            raise ProtocolError('original session was lost; old task cannot be confirmed in a new session')
        future=Future()
        self.queue.put_nowait((future,'reconcile-task',record['execute_id'],state['generation'],time.monotonic()+8.))
        return future

    @staticmethod
    def _validate_task(record, task):
        # The controller records plan_id as task_id. Never use a reply for
        # another command (even one in the same USB session) to release a gate.
        if (task.get('execute_id') != record['execute_id'] or
                task.get('task_id') != record.get('plan_id') or
                task.get('task_id') != record.get('task_id', record.get('plan_id'))):
            raise ProtocolError('TASK identity does not match original EXECUTE')

    def _execute_task(self, rpc, plan_id, generation):
        """One execution only; persist accepted IDs and the r23 terminal detail."""
        plan = getattr(rpc, 'last_plan', None) or {}
        duration = float(plan.get('duration_s', 0) or 0)
        caps = rpc.hello_data or {}
        lease = float(caps.get('lease_ms', 2000))/1000.
        period = min(.25, float(caps.get('heartbeat_ms', 250))/1000.)
        if lease <= 0 or period <= 0 or lease < period*3:
            raise ProtocolError('invalid MCU heartbeat/lease timing')
        previous_timeout = rpc.timeout
        # Keep the serial request loop bounded below the lease. A delayed
        # ordinary 3-second query must not starve the 2-second permission.
        rpc.timeout = min(previous_timeout, .4, lease/4.)
        record = dict(status='ENABLING', plan_id=plan_id, robot_generation=generation,
                      session=getattr(rpc,'session',None), at=time.time())
        self._set(execution=copy.deepcopy(record))
        submitted = False
        try:
            enable = rpc.request('enable')
            if enable.get('mode') != 'READY' or enable.get('locked') is not False:
                raise ProtocolError(f'M6 ENABLE did not return READY: {enable}')
            rpc.request('heartbeat')
            state = rpc.request('state')
            self._set(state=state,state_at=time.monotonic())
            reason = plan_blocker(self.snapshot(), plan, armed=True)
            if reason:
                raise ProtocolError(reason)
            rpc.request('heartbeat')
            record.update(status='SUBMITTING',execute_id=getattr(rpc,'req_id',0)+1)
            self._set(execution=copy.deepcopy(record))
            submitted = True
            accepted = rpc.request('execute',plan_id)
            record.update(execute_id=getattr(rpc,'req_id',None),task_id=accepted.get('task_id'),status='RUNNING')
            self._set(execution=copy.deepcopy(record))
            task_id=record['task_id']
            if task_id != plan_id: raise ProtocolError('M6 EXECUTE task_id mismatch')
            deadline=time.monotonic()+max(duration,float(accepted.get('duration_s',0) or 0))+40.
            next_heartbeat=time.monotonic()
            while time.monotonic()<deadline:
                if self.stop_event.is_set():
                    raise ConnectionError('application is stopping; task completion is unknown')
                query = task_id
                if time.monotonic()>=next_heartbeat:
                    try:
                        rpc.request('heartbeat')
                    except Exception as exc:
                        # update_task() can clear client.ready just before a
                        # heartbeat. Both DONE and FAILED then return "locked".
                        # Only query history. Never renew or repeat the move.
                        if (not self.desk_error or not isinstance(exc,self.desk_error)
                                or exc.code!='locked'):
                            raise
                        query = dict(execute_id=record['execute_id'])
                    next_heartbeat=time.monotonic()+period
                task=rpc.request('task',query)
                self._validate_task(record, task)
                if isinstance(query,dict) and task.get('status') not in ('DONE','FAILED','CANCELLED'):
                    raise self.desk_error('locked without terminal TASK',code='locked')
                record.update(status=task.get('status'),task=copy.deepcopy(task),at=time.time())
                self._set(execution=copy.deepcopy(record))
                if task.get('status') in ('FAILED','CANCELLED'):
                    raise TaskExecutionError(task)
                if task.get('status')=='DONE':
                    state=rpc.request('state')
                    self._set(state=state,state_at=time.monotonic())
                    return dict(ok=True,source='hardware',enable=enable,accepted=accepted,
                                task=task,execute_id=record['execute_id'])
                if task.get('status') not in ('ACCEPTED','RUNNING','SETTLING'):
                    raise ProtocolError(f'M6 unexpected task status: {task}')
                self.stop_event.wait(.06)
            raise TimeoutError(f'M6 task {task_id} did not complete')
        except Exception as error:
            if not isinstance(error,TaskExecutionError):
                known_rejection=(self.desk_error is not None and isinstance(error,self.desk_error)
                                 and bool(error.code) and record['status']=='SUBMITTING')
                record.update(status='UNKNOWN' if submitted and not known_rejection else 'REJECTED',
                              error=str(error),at=time.time())
                self._set(execution=copy.deepcopy(record))
            raise
        finally:
            rpc.timeout=previous_timeout

    def _fail_pending(self, reason):
        while True:
            try:
                future, *_ = self.queue.get_nowait()
                if not future.done():
                    future.set_exception(ConnectionError(reason))
            except queue.Empty:
                return

    def _run(self):
        while not self.stop_event.is_set():
            rpc = None
            if self.config.get('device'):
                ports = [self.config['device']]
            else:
                try:
                    ports = self.finder(self.config.get('vid', '2fe3'), self.config.get('pid', '000d'),
                                        interface=self.config.get('interface', ''))
                except TypeError:  # compatibility with injected test/legacy finders
                    ports = self.finder(self.config.get('vid', '2fe3'), self.config.get('pid', '000d'))
            if not ports:
                self._set(connected=False, reason='M6 USB not present; waiting', state=None)
                self.stop_event.wait(1.); continue
            for path in ports:
                try:
                    rpc = self.factory(path)
                    info = rpc.request('info')
                    rpc.request('tool-info')
                    caps = (info.get('desk_data') or {}).get('ops', [])
                    if self.protocol == 'desk-v1' and 'GET_ZONE' in caps:
                        rpc.request('zone-info')
                    joint_config = (rpc.request('joint-config') if 'GET_JOINT_CONFIG' in caps else None)
                    state = rpc.request('state')
                    generation = self.snapshot()['generation'] + 1
                    connected_reason = ((f'M6 desk-v1 r{info.get("desk_rev")} connected on {path}')
                                       if self.protocol == 'desk-v1'
                                       else 'M6 v9 read-only connected')
                    self._set(connected=True, port=path, info=info, state=state, reason=connected_reason,
                              state_at=time.monotonic(), generation=generation,
                              joint_config=joint_config, joint_config_at=time.monotonic())
                    while not self.stop_event.is_set():
                        try:
                            poll=self.config.get('poll_seconds',1.)
                            if self.protocol=='desk-v1' and state.get('enabled') is False:
                                poll=min(poll,.2)
                            future, op, pose, gen, deadline = self.queue.get(timeout=poll)
                        except queue.Empty:
                            state = rpc.request('state')
                            self._set(state=state, state_at=time.monotonic()); continue
                        if future.cancelled():
                            continue
                        if gen != generation or time.monotonic() > deadline:
                            future.set_exception(TimeoutError('target expired; no delayed replay')); continue
                        if not future.set_running_or_notify_cancel():
                            continue
                        try:
                            state = rpc.request('state')
                            self._set(state=state, state_at=time.monotonic())
                            if op in ('plan-movej', 'plan-line', 'solutions', 'reachability') and self.protocol == 'desk-v1':
                                reason = home_blocker(self.snapshot())
                                if reason:
                                    future.set_exception(ProtocolError(reason))
                                    continue
                                reply = rpc.request(op, pose)
                            elif op == 'execute':
                                plan = getattr(rpc, 'last_plan', None) or {}
                                reason = plan_blocker(self.snapshot(), plan)
                                if plan.get('plan_id') != pose or reason:
                                    future.set_exception(ProtocolError(reason or '规划已被替换或使用。'))
                                    continue
                                # One attempt per plan, even if a reply is lost.
                                try:
                                    reply = self._execute_task(rpc, pose, generation)
                                finally:
                                    rpc.last_plan = None
                            elif op=='reconcile-task':
                                record=self.snapshot().get('execution') or {}
                                if (record.get('session')!=rpc.session
                                        or record.get('robot_generation')!=generation):
                                    raise ProtocolError('original task session was lost')
                                reply=rpc.request('task',dict(execute_id=pose))
                                self._validate_task(record,reply)
                                terminal=reply.get('status') in ('DONE','FAILED','CANCELLED')
                                record.update(task=reply,at=time.time(),status=reply.get('status') if terminal else 'UNKNOWN')
                                if terminal:
                                    record.pop('error',None)
                                self._set(execution=copy.deepcopy(record))
                            else:
                                reply = rpc.request(op, pose)
                            if op=='joint-config':
                                self._set(joint_config=reply,joint_config_at=time.monotonic())
                            future.set_result(reply)
                            self._set(last_preview=dict(operation=op, target=pose, reply=reply, at=time.time()))
                        except BaseException as error:
                            if not future.done(): future.set_exception(error)
                            # A rejected PLAN/IK/REACHABILITY is a normal
                            # application response; keep the CDC session
                            # alive so the operator can submit another target.
                            if self.desk_error is not None and isinstance(error, self.desk_error):
                                continue
                            if isinstance(error,TaskExecutionError):
                                continue
                            if (op=='execute' and isinstance(error,TimeoutError)
                                    and (self.snapshot().get('execution') or {}).get('status')=='UNKNOWN'):
                                # Keep the original session for explicit TASK
                                # reconciliation by execute_id. Do not HELLO
                                # away its history or repeat EXECUTE.
                                continue
                            raise
                    break
                # desk-v1 has its own protocol exception class.  Keep the
                # reconnect loop alive for either v9 or desk-v1 failures.
                except Exception as error:
                    self._set(connected=False, state=None, reason=str(error), port=path)
                    self._fail_pending('serial session lost; old target discarded')
                finally:
                    if rpc is not None:
                        rpc.close(); rpc = None
            self.stop_event.wait(1.)
        self._set(connected=False, state=None, reason='stopped')
        self._fail_pending('application stopped')

    def close(self):
        self.stop_event.set(); self.thread.join(timeout=8.)
