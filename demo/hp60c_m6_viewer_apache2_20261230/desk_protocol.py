# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""MicroPivot-M6 desk-posvel USB DATA-frame client (mcu_comm v2)."""
import json, math, os, re, select, struct, termios, fcntl, time, zlib

PREFIX=struct.Struct('>H'); HEADER=struct.Struct('>2sBBBBHHHIIII'); HEADER_SIZE=32
COMMAND=0x4D36; MAX_PAYLOAD=1024; BROADCAST=0xFFFFFFFF

class DeskProtocolError(Exception):
    def __init__(self, message, *, code=None, detail=None):
        super().__init__(message)
        self.code=code
        self.detail=detail


def joint_config_data(value):
    """Validate the MCU reply without narrowing its closed target intervals."""
    def numbers(row, count):
        return (isinstance(row, list) and len(row) == count
                and all(type(x) in (int, float) and math.isfinite(x) for x in row))
    if not isinstance(value, dict) or not numbers(value.get('home_deg'), 6):
        raise DeskProtocolError('invalid MCU home angles')
    for key in ('home_valid', 'limit_valid'):
        row = value.get(key)
        if not isinstance(row, list) or len(row) != 6 or any(type(x) is not bool for x in row):
            raise DeskProtocolError(f'invalid MCU {key}')
    for key in ('limits_deg', 'target_limits_deg'):
        rows = value.get(key)
        if not isinstance(rows, list) or len(rows) != 6 or not all(numbers(r, 2) for r in rows):
            raise DeskProtocolError(f'invalid MCU {key}')
    # low > high is a valid report of an empty target interval, not a reason
    # to reconnect or silently substitute model/default bounds.
    return value


def home_from_joint_config(value):
    value = joint_config_data(value)
    if not all(value['home_valid']):
        raise ValueError('MCU Flash home is incomplete/invalid; read and save six valid home angles first')
    for axis, (q, limits) in enumerate(zip(value['home_deg'], value['target_limits_deg']), 1):
        if not limits[0] <= q <= limits[1]:
            raise ValueError(f'MCU home J{axis} outside target limits {limits}')
    return list(value['home_deg'])

def _json_bytes(value):
    return json.dumps(value,ensure_ascii=False,separators=(',',':'),allow_nan=False).encode('utf-8')

def pack_frame(payload, source, destination, seq, timestamp, *, master=True, kind=1,
               command=COMMAND, device_type=0):
    body=_json_bytes(payload) if isinstance(payload,dict) else bytes(payload)
    if len(body)>MAX_PAYLOAD: raise DeskProtocolError('desk payload exceeds 1024 bytes')
    header=HEADER.pack(b'MC',2,kind,1 if master else 0,HEADER_SIZE,len(body),command,
                       device_type,source,destination,seq,timestamp)
    return PREFIX.pack(HEADER_SIZE+len(body))+header+struct.pack('>I',zlib.crc32(header+body))+body

def unpack_frame(packet):
    if len(packet)<2+HEADER_SIZE: raise DeskProtocolError('short desk frame')
    length=PREFIX.unpack_from(packet)[0]
    if length!=len(packet)-2 or length<HEADER_SIZE: raise DeskProtocolError('desk length mismatch')
    frame=packet[2:]; magic,version,kind,flags,hlen,n,command,dtype,src,dst,seq,stamp=HEADER.unpack_from(frame)
    if magic!=b'MC' or version!=2 or hlen!=HEADER_SIZE or n!=length-HEADER_SIZE: raise DeskProtocolError('invalid desk header')
    if zlib.crc32(frame[:28]+frame[32:]) != struct.unpack_from('>I',frame,28)[0]: raise DeskProtocolError('desk CRC mismatch')
    payload=frame[32:]
    if kind==1 and command==COMMAND:
        try: payload=json.loads(payload.decode('utf-8'))
        except (ValueError,UnicodeError) as exc: raise DeskProtocolError('invalid desk JSON') from exc
    return dict(kind=kind,flags=flags,master=bool(flags&1),device_type=dtype,source=src,destination=dst,
                sequence=seq,timestamp_ms=stamp,command=command,payload=payload)

class DeskSerialRPC:
    """Native desk-posvel client; normalized replies match M6Link's existing API."""
    def __init__(self,path,timeout=3.,host_id=0x11223344):
        self.path=path; self.timeout=timeout; self.host_id=host_id; self.fd=None; self.seq=0; self.req_id=0
        self.device_id=None; self.session=None; self.hello_data=None; self.desk_rev=None
        self.tool=None; self.tool_rev=1; self.zone_rev=1; self.last_plan=None
        self._rx=bytearray()
        try:
            self._open(); self._enumerate()
        except BaseException:
            self.close()
            raise

    def _open(self):
        self.fd=os.open(self.path,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
        if not self.path.startswith('/dev/pts/'):
            try: fcntl.flock(self.fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except OSError: self.close(); raise
            try: fcntl.ioctl(self.fd,termios.TIOCEXCL)
            except OSError: pass
        a=termios.tcgetattr(self.fd);a[0]=a[1]=a[3]=0;a[2]=termios.CS8|termios.CREAD|termios.CLOCAL;a[4]=a[5]=termios.B115200;a[6][termios.VMIN]=a[6][termios.VTIME]=0;termios.tcsetattr(self.fd,termios.TCSANOW,a);termios.tcflush(self.fd,termios.TCIOFLUSH)
        try: fcntl.ioctl(self.fd,termios.TIOCMBIS,struct.pack('I',termios.TIOCM_DTR))
        except OSError: pass

    def close(self):
        if self.fd is not None:
            if not self.path.startswith('/dev/pts/'):
                try: fcntl.ioctl(self.fd,termios.TIOCNXCL)
                except OSError: pass
            try: os.close(self.fd)
            except OSError: pass
            self.fd=None

    def _write(self,data):
        end=time.monotonic()+1
        while data:
            if not select.select([], [self.fd], [], max(0,end-time.monotonic()))[1]: raise TimeoutError('desk write timeout')
            n=os.write(self.fd,data);data=data[n:]

    def _read_exact(self,n,deadline):
        out=bytearray()
        while len(out)<n:
            left=deadline-time.monotonic()
            if left<=0 or not select.select([self.fd],[],[],left)[0]: raise TimeoutError('desk response timeout')
            chunk=os.read(self.fd,n-len(out))
            if not chunk: raise ConnectionError('desk CDC disconnected')
            out.extend(chunk)
        return bytes(out)

    def _read_frame(self,deadline):
        # CDC is a byte stream.  A reconnect can leave shell/status bytes in
        # the endpoint, so resynchronise on a valid length prefix and MCv2
        # magic instead of terminating the M6 worker on one stray byte.
        while True:
            while len(self._rx) < 2:
                self._rx.extend(self._read_exact(2-len(self._rx), deadline))
            length=PREFIX.unpack_from(self._rx)[0]
            if length < HEADER_SIZE or length > HEADER_SIZE + MAX_PAYLOAD:
                del self._rx[0]
                continue
            total=2+length
            while len(self._rx) < total:
                self._rx.extend(self._read_exact(total-len(self._rx), deadline))
            packet=bytes(self._rx[:total])
            if packet[2:4] != b'MC' or packet[4] != 2 or packet[5] not in (1,2,3,4,5):
                del self._rx[0]
                continue
            try:
                frame=unpack_frame(packet)
            except DeskProtocolError:
                del self._rx[0]
                continue
            del self._rx[:total]
            return frame

    def _send(self,payload,destination,kind=1):
        self.seq=(self.seq+1)&0xFFFFFFFF
        self._write(pack_frame(payload,self.host_id,destination,self.seq,0,kind=kind,
                               command=COMMAND if kind == 1 else 0))

    def _enumerate(self):
        self._send(b'',BROADCAST,kind=3); deadline=time.monotonic()+self.timeout
        while time.monotonic()<deadline:
            frame=self._read_frame(deadline)
            if (frame['kind']==4 and frame['device_type']==2 and frame['destination']==self.host_id
                    and not frame['master'] and frame['command']==0
                    and frame['source'] not in (0, BROADCAST, self.host_id)):
                self.device_id=frame['source']; return
        raise DeskProtocolError('M6 desk enumeration timeout')

    def _json_request(self,op,args=None,allow_no_session=False):
        if op != 'HELLO' and (not self.hello_data or op not in self.hello_data.get('ops', [])):
            raise DeskProtocolError(f'MCU did not advertise {op}', code='unsupported')
        if self.req_id >= 0xFFFFFFFF:
            raise DeskProtocolError('request ID exhausted; reconnect with a new session')
        self.req_id+=1;req={'v':1,'id':self.req_id,'op':op,'args':args or {}}
        if self.session and not (allow_no_session and op=='HELLO'): req['session']=self.session
        self._send(req,self.device_id);deadline=time.monotonic()+self.timeout
        while True:
            frame=self._read_frame(deadline)
            if (frame['kind']!=1 or frame['source']!=self.device_id or frame['destination']!=self.host_id
                    or frame['master'] or frame['device_type']!=2 or frame['command']!=COMMAND): continue
            reply=frame['payload']
            if (not isinstance(reply,dict) or type(reply.get('id')) is not int
                    or reply.get('v')!=1 or reply.get('id')!=self.req_id or reply.get('op')!=op): continue
            if op != 'HELLO' and reply.get('session') != self.session:
                if reply.get('session') is None and reply.get('error') == 'session':
                    raise ConnectionError('MCU session lost; unconfirmed execution result is unknown')
                continue
            if reply.get('ok') is False:
                code=reply.get('error','desk request failed')
                detail=reply.get('detail')
                message=code if detail is None else f'{code}: {detail}'
                raise DeskProtocolError(message, code=code, detail=detail)
            if reply.get('ok') is not True or not isinstance(reply.get('data'),dict):
                raise DeskProtocolError(f'invalid {op} response')
            if op=='HELLO':
                data=reply['data'];session=reply.get('session')
                if (not isinstance(session,str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,64}',session)
                        or data.get('device')!='MicroPivot-M6' or data.get('profile')!='desk-posvel'
                        or data.get('axes')!=6 or data.get('tool_contract')!='descriptor-v1'
                        or data.get('source')!='hardware' or not isinstance(data.get('ops'),list)
                        or not {'STATE','GET_TOOL'}.issubset(data['ops'])
                        or type(data.get('max_payload')) is not int or not 0<data['max_payload']<=MAX_PAYLOAD):
                    raise DeskProtocolError('MCU desk identity/capabilities mismatch')
                self.session=session;self.hello_data=data
                self.tool_rev=data.get('tool_rev',1);self.zone_rev=data.get('zone_rev',1)
            return reply

    def request(self,operation,pose=None):
        if operation=='info':
            r=self._json_request('HELLO',{},allow_no_session=True);d=r['data'];self.desk_rev=d.get('desk_rev')
            return dict(ok=True,source=d.get('source','hardware'),api=13,actuation=d.get('actuation',False),firmware=d.get('profile'),profile=d.get('profile'),desk_rev=self.desk_rev,desk_data=d)
        if operation=='tool-info':
            r=self._json_request('GET_TOOL');d=r['data'];self.tool=d.get('tool');self.tool_rev=d.get('tool_rev',1);return dict(ok=True,source='hardware',tool=self.tool,tool_rev=self.tool_rev)
        if operation=='zone-info':
            d=self._json_request('GET_ZONE')['data'];self.zone_rev=d['zone_rev']
            return dict(ok=True,source='hardware',**d)
        if operation=='joint-config':
            d=joint_config_data(self._json_request('GET_JOINT_CONFIG')['data'])
            return dict(ok=True,source='hardware',**d)
        if operation in ('set-home','set-joint-limit','clear-joint-limit'):
            if not isinstance(pose,dict): raise ValueError('joint configuration requires arguments')
            if operation=='set-home':
                q=pose.get('q_deg')
                if (set(pose)!={'q_deg'} or not isinstance(q,list) or len(q)!=6
                        or not all(type(v) in (int,float) and math.isfinite(v) for v in q)):
                    raise ValueError('SET_HOME requires six finite angles')
            else:
                axis=pose.get('axis')
                if type(axis) is not int or not 1<=axis<=6: raise ValueError('axis must be an integer 1..6')
                if operation=='set-joint-limit':
                    lo,hi=pose.get('min_deg'),pose.get('max_deg')
                    if (set(pose)!={'axis','min_deg','max_deg'}
                            or not all(type(v) in (int,float) and math.isfinite(v) for v in (lo,hi)) or lo>=hi):
                        raise ValueError('joint limit requires finite min_deg < max_deg')
                elif set(pose)!={'axis'}: raise ValueError('CLEAR_JOINT_LIMIT requires axis only')
            d=joint_config_data(self._json_request(operation.replace('-','_').upper(),pose)['data'])
            self.last_plan=None
            return dict(ok=True,source='hardware',**d)
        if operation=='state':
            r=self._json_request('STATE')
            d=dict(r['data'])
            if self.tool is None or d.get('tool_rev',self.tool_rev)!=self.tool_rev:
                self.request('tool-info')
                if d.get('tool_rev')!=self.tool_rev: raise DeskProtocolError('tool changed during STATE read')
            self.zone_rev=d.get('zone_rev',self.zone_rev)
            # Do not pass mode twice: STATE already includes it in desk-v1.
            d['raw_mode']=d.get('mode')
            d['mode']='readonly' if d.get('mode')=='LOCKED' else d.get('mode')
            d.setdefault('tool', self.tool or {'id':0,'tcp':[0,0,0,0,0,0]})
            return dict(ok=True,source='hardware',**d)
        if operation=='solutions':
            if not isinstance(pose,list) or len(pose)!=6: raise ValueError('desk target requires 6 numbers')
            r=self._json_request('IK',{'xyz_mm':pose[:3],'rpy_deg':pose[3:],'tool_rev':self.tool_rev})
            d=dict(r['data'])
            d.setdefault('actuation', False)
            return dict(ok=True,source='hardware',**d)
        if operation=='plan-line':
            self._require_kind('MOVEP')
            if isinstance(pose,dict):
                xyz=pose.get('xyz_mm'); rpy=pose.get('rpy_deg'); duration=pose.get('duration_s')
            else:
                xyz=pose[:3] if isinstance(pose,list) else None; rpy=pose[3:] if isinstance(pose,list) else None; duration=None
            if not isinstance(xyz,list) or len(xyz)!=3 or not isinstance(rpy,list) or len(rpy)!=3: raise ValueError('desk target requires XYZ + RPY')
            args={'kind':'MOVEP','xyz_mm':xyz,'rpy_deg':rpy,'tool_rev':self.tool_rev,'zone_rev':self.zone_rev}
            if duration is not None: args['duration_s']=float(duration)
            r=self._json_request('PLAN',args)
            d=dict(r['data'])
            self.last_plan=d
            d.setdefault('actuation', False)
            return dict(ok=True,source='hardware',**d)
        if operation=='plan-movej':
            self._require_kind('MOVEJ')
            if isinstance(pose,dict):
                q=pose.get('q_deg'); duration=pose.get('duration_s')
            else:
                q=pose; duration=None
            if not isinstance(q,list) or len(q)!=6: raise ValueError('desk MOVEJ requires 6 joint angles')
            args={'kind':'MOVEJ','q_deg':q,'tool_rev':self.tool_rev,'zone_rev':self.zone_rev}
            if duration is not None: args['duration_s']=float(duration)
            r=self._json_request('PLAN',args)
            d=dict(r['data']); self.last_plan=d; d.setdefault('actuation',False)
            return dict(ok=True,source='hardware',**d)
        if operation=='reachability':
            if not isinstance(pose,dict): raise ValueError('desk reachability requires argument object')
            args=dict(pose)
            r=self._json_request('REACHABILITY',args)
            d=dict(r.get('data') or {})
            return dict(ok=True,source='hardware',**d)
        if operation=='enable':
            r=self._json_request('ENABLE')
            d=dict(r.get('data') or {})
            return dict(ok=True,source='hardware',**d)
        if operation=='heartbeat':
            r=self._json_request('HEARTBEAT')
            d=dict(r.get('data') or {})
            return dict(ok=True,source='hardware',**d)
        if operation in ('clear-fault','stop','estop','disable'):
            r=self._json_request(operation.replace('-','_').upper())
            d=dict(r.get('data') or {})
            return dict(ok=True,source='hardware',**d)
        if operation=='execute':
            if not isinstance(pose,str) or not re.fullmatch(r'[A-Za-z0-9_.:-]{1,64}',pose):
                raise ValueError('invalid desk plan_id')
            r=self._json_request('EXECUTE',{'plan_id':pose})
            d=dict(r.get('data') or {})
            return dict(ok=True,source='hardware',**d)
        if operation=='task':
            if isinstance(pose,dict):
                args=dict(pose)
            elif isinstance(pose,str) and re.fullmatch(r'[A-Za-z0-9_.:-]{1,64}',pose):
                args={'task_id':pose}
            else:
                raise ValueError('invalid desk task query')
            r=self._json_request('TASK',args)
            d=dict(r.get('data') or {})
            return dict(ok=True,source='hardware',**d)
        raise ValueError('unsupported desk operation')

    def _require_kind(self,kind):
        if not self.hello_data or kind not in self.hello_data.get('kinds',[]):
            raise DeskProtocolError(f'MCU did not advertise PLAN {kind}',code='unsupported')
