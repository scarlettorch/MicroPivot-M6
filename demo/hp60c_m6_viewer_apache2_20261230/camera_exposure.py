# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Optional RGB UVC exposure controls, applied and read back before SDK open.

No USB access or additional Python packages when parameters are omitted. Uses
standard Camera Terminal controls, never the proprietary ToF illumination knob.
"""
import argparse
import ctypes as C
import ctypes.util
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile


EXPOSURE_TIMEOUT_SECONDS=8.


class ExposureError(RuntimeError):
    pass


def exposure_ms(value):
    try:
        value=float(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError('exposure must be milliseconds') from error
    if (not math.isfinite(value) or not .1<=value<=429496729.5
            or abs(value*10-round(value*10))>1e-6):
        raise argparse.ArgumentTypeError('exposure must be positive milliseconds in 0.1 ms steps')
    return value


def add_exposure_arguments(parser):
    parser.add_argument('--exposure-ms','--rgb-exposure-ms','--exposure',dest='exposure_ms',
                        type=exposure_ms,metavar='MS',
                        help='RGB manual exposure in milliseconds (0.1 ms steps); disables auto exposure')
    parser.add_argument('--auto-exposure',choices=('on','off'),default=None,
                        help='explicit RGB UVC auto/manual mode; omitted keeps camera state')
    parser.add_argument('--exposure-required',choices=('on','off'),default='off',
                        help='stop startup if requested RGB exposure fails (default: off, warn and continue)')


def validate_exposure_arguments(parser,args):
    if args.exposure_ms is not None and args.auto_exposure=='on':
        parser.error('--exposure-ms conflicts with --auto-exposure on')
    if args.exposure_required=='on' and not exposure_requested(args):
        parser.error('--exposure-required on needs --exposure-ms or --auto-exposure')
    if getattr(args,'backend','sdk')!='sdk' and exposure_requested(args):
        parser.error('RGB exposure options currently require --backend sdk')
    return args


def exposure_requested(args):
    return getattr(args,'exposure_ms',None) is not None or getattr(args,'auto_exposure',None) is not None


def camera_terminal(config):
    """Find the advertised exposure-capable UVC Camera Terminal, no fixed IDs."""
    terminals=[];interface=None;offset=0
    while offset<len(config):
        length=config[offset]
        if length<2 or offset+length>len(config):
            raise ExposureError('invalid USB configuration descriptor')
        d=config[offset:offset+length]
        if d[1]==4:
            interface=d[2] if length>=9 and d[5:7]==bytes([14,1]) else None
        elif d[1]==0x24 and interface is not None and length>=15 and d[2]==2:
            size=d[14]
            if length>=15+size and int.from_bytes(d[4:6],'little')==0x0201:
                controls=int.from_bytes(d[15:15+size],'little')
                if controls&0x0a==0x0a:terminals.append((interface,d[3]))
        offset+=length
    if len(terminals)!=1:
        raise ExposureError('camera does not advertise one RGB UVC auto/absolute exposure terminal')
    return terminals[0]


class UsbControl:
    """One unique HP60C; release temporary claims before the SDK opens it."""
    def __init__(self):
        self.context=C.c_void_p();self.handle=C.c_void_p();self.claimed=False
        self.devices=C.POINTER(C.c_void_p)()
        try:
            print('RGB exposure step: load libusb',file=sys.stderr,flush=True)
            name=ctypes.util.find_library('usb-1.0')
            if not name:raise ExposureError('libusb-1.0 is missing; install libusb-1.0-0')
            self.usb=C.CDLL(name)
            signatures={
                'init':([C.POINTER(C.c_void_p)],C.c_int),
                'exit':([C.c_void_p],None),
                'get_device_list':([C.c_void_p,C.POINTER(C.POINTER(C.c_void_p))],C.c_ssize_t),
                'free_device_list':([C.POINTER(C.c_void_p),C.c_int],None),
                'get_device_descriptor':([C.c_void_p,C.c_void_p],C.c_int),
                'get_bus_number':([C.c_void_p],C.c_uint8),
                'get_device_address':([C.c_void_p],C.c_uint8),
                'open':([C.c_void_p,C.POINTER(C.c_void_p)],C.c_int),
                'close':([C.c_void_p],None),
                'set_auto_detach_kernel_driver':([C.c_void_p,C.c_int],C.c_int),
                'claim_interface':([C.c_void_p,C.c_int],C.c_int),
                'release_interface':([C.c_void_p,C.c_int],C.c_int),
                'control_transfer':([C.c_void_p,C.c_uint8,C.c_uint8,C.c_uint16,C.c_uint16,
                                     C.c_void_p,C.c_uint16,C.c_uint],C.c_int),
                'error_name':([C.c_int],C.c_char_p),
            }
            for name,(arguments,result) in signatures.items():
                function=getattr(self.usb,'libusb_'+name);function.argtypes=arguments;function.restype=result
            print('RGB exposure step: initialize/enumerate USB',file=sys.stderr,flush=True)
            self.check(self.usb.libusb_init(C.byref(self.context)),'USB init')
            count=self.usb.libusb_get_device_list(self.context,C.byref(self.devices))
            self.check(count,'enumerate USB cameras');matches=[]
            for i in range(count):
                descriptor=(C.c_ubyte*18)()
                if self.usb.libusb_get_device_descriptor(self.devices[i],descriptor)==0:
                    if bytes(descriptor)[8:12]==b'\x82\x34\x23\x67':matches.append(self.devices[i])
            if len(matches)!=1:
                raise ExposureError(f'expected one HP60C (3482:6723), found {len(matches)}; connect one camera')
            device=matches[0]
            bus=self.usb.libusb_get_bus_number(device);address=self.usb.libusb_get_device_address(device)
            self.address=f'{bus:03d}:{address:03d}'
            print(f'RGB exposure step: open USB {self.address}',file=sys.stderr,flush=True)
            self.check(self.usb.libusb_open(device,C.byref(self.handle)),'open HP60C USB (check USB permissions)')
            # Linux caches descriptors in sysfs. Reading the cached copy avoids
            # extra firmware requests and works while uvcvideo is detached.
            print('RGB exposure step: read descriptor cache',file=sys.stderr,flush=True)
            config=None
            for path in Path('/sys/bus/usb/devices').iterdir():
                try:
                    if int((path/'busnum').read_text())==bus and int((path/'devnum').read_text())==address:
                        config=(path/'descriptors').read_bytes();break
                except (OSError,ValueError):continue
            if config is None:raise ExposureError('cannot read HP60C USB descriptors from Linux sysfs')
            self.interface,self.terminal=camera_terminal(config)
            print('RGB exposure step: claim interface',file=sys.stderr,flush=True)
            self.check(self.usb.libusb_set_auto_detach_kernel_driver(self.handle,1),'temporary USB driver detach')
            self.check(self.usb.libusb_claim_interface(self.handle,self.interface),'claim exposure interface (close other camera apps)')
            self.claimed=True
        except Exception:
            self.close()
            raise

    def check(self,value,operation):
        if value<0:
            name=self.usb.libusb_error_name(value).decode()
            raise ExposureError(f'{operation}: {name} ({value})')
        return value

    def transfer(self,direction,request,value,index,size,payload=None):
        if not 0<size<=65535:raise ExposureError('invalid USB control size')
        buffer=(C.c_ubyte*size)()
        if payload is not None:buffer[:]=payload
        result=self.usb.libusb_control_transfer(self.handle,direction,request,value,index,buffer,size,700)
        self.check(result,f'UVC control selector={value>>8} request=0x{request:02x}')
        if result!=size:raise ExposureError(f'short UVC control response: {result}/{size}')
        return bytes(buffer)

    def get(self,selector,size,request=0x81):
        return int.from_bytes(self.transfer(0xa1,request,selector<<8,
                                           self.terminal<<8|self.interface,size),'little')

    def set(self,selector,size,value):
        self.transfer(0x21,1,selector<<8,self.terminal<<8|self.interface,size,value.to_bytes(size,'little'))

    def close(self):
        if self.handle:
            print('RGB exposure step: release/close USB',file=sys.stderr,flush=True)
            if self.claimed:self.usb.libusb_release_interface(self.handle,self.interface)
            self.usb.libusb_close(self.handle);self.handle=C.c_void_p()
        if self.devices:
            self.usb.libusb_free_device_list(self.devices,1);self.devices=C.POINTER(C.c_void_p)()
        if self.context:
            self.usb.libusb_exit(self.context);self.context=C.c_void_p()


def configure_controls(usb,milliseconds,automatic):
    """Validate before writes, require readback; best-effort rollback on failure."""
    old_mode=usb.get(2,1)
    old_time=usb.get(4,4)
    supported=usb.get(2,1,0x84)
    target=None if milliseconds is None else round(milliseconds*10)
    if automatic=='on':
        mode=8 if supported&8 else 2 if supported&2 else None
    else:
        # UVC shutter-priority (4) also fixes exposure time, while allowing
        # automatic iris. Some HP60C firmware advertises 2|4, not full manual 1.
        mode=1 if supported&1 else 4 if supported&4 else None
    if mode is None:
        raise ExposureError(f'requested UVC exposure mode is not supported by firmware '
                            f'(mode bitmap=0x{supported:02x}, current mode={old_mode}, '
                            f'current exposure={old_time/10:g} ms)')
    if target is not None:
        minimum=usb.get(4,4,0x82);maximum=usb.get(4,4,0x83);step=usb.get(4,4,0x84)
        if minimum<1 or maximum<minimum or step<1:
            raise ExposureError('invalid/unsupported exposure range reported by firmware')
        if not minimum<=target<=maximum or (target-minimum)%step:
            raise ExposureError(f'exposure {milliseconds:g} ms outside camera range/step: '
                                f'{minimum/10:g}..{maximum/10:g} ms, step {step/10:g} ms')
    changed=False
    try:
        changed=True
        usb.set(2,1,mode)
        if target is not None:usb.set(4,4,target)
        actual_mode=usb.get(2,1);actual_time=usb.get(4,4)
        if actual_mode!=mode or (target is not None and actual_time!=target):
            raise ExposureError(f'exposure readback mismatch: mode={actual_mode}, time={actual_time/10:g} ms')
        return actual_mode,actual_time/10
    except Exception as error:
        if changed:
            try:
                fixed_mode=1 if supported&1 else 4 if supported&4 else None
                if fixed_mode is not None:usb.set(2,1,fixed_mode);usb.set(4,4,old_time)
                usb.set(2,1,old_mode)
            except Exception as rollback:
                raise ExposureError(f'{error}; restoring previous controls also failed: {rollback}') from error
        raise


def _configure_rgb_exposure_in_process(args):
    """Only called in the disposable worker, never in the viewer process."""
    usb=None
    try:
        usb=UsbControl()
        print('RGB exposure step: read/set/verify controls',file=sys.stderr,flush=True)
        mode,value=configure_controls(usb,getattr(args,'exposure_ms',None),getattr(args,'auto_exposure',None))
        mode_name={1:'manual',2:'auto',4:'shutter priority / fixed exposure time',8:'aperture priority / auto exposure time'}
        print(f'RGB UVC exposure readback before SDK open: USB {usb.address}, '
              f'mode={mode} ({mode_name.get(mode,"unknown")}), exposure={value:g} ms',
              file=sys.stderr,flush=True)
    except (OSError,ExposureError) as error:
        raise ExposureError(f'RGB exposure was not confirmed: {error}') from error
    finally:
        if usb is not None:usb.close()


def _run_exposure_worker(args,timeout=EXPOSURE_TIMEOUT_SECONDS):
    # A USB open/claim/release can block beyond control_transfer's timeout.
    # Use a file instead of PIPE+communicate: after SIGKILL a kernel-blocked
    # child may still hold its pipe open, and must not freeze the parent.
    directory=Path(__file__).resolve().parent/'.work/exposure'
    directory.mkdir(parents=True,exist_ok=True)
    command=[sys.executable,str(Path(__file__).resolve())]
    if getattr(args,'exposure_ms',None) is not None:
        command+=['--exposure-ms',str(args.exposure_ms)]
    if getattr(args,'auto_exposure',None) is not None:
        command+=['--auto-exposure',args.auto_exposure]
    environment=os.environ.copy();environment['PYTHONNOUSERSITE']='1'
    with tempfile.NamedTemporaryFile(mode='w+b',prefix='attempt_',suffix='.log',
                                     dir=directory,delete=False) as log:
        process=subprocess.Popen(command,stdout=log,stderr=log,env=environment,start_new_session=True)
        try:
            status=process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            try:os.killpg(process.pid,signal.SIGKILL)
            except ProcessLookupError:pass
            try:process.wait(timeout=.25)
            except subprocess.TimeoutExpired:pass
            raise ExposureError(f'exposure worker exceeded {timeout:g}s; see {log.name}') from None
    text=Path(log.name).read_text(errors='replace')
    if text:print(text[-16384:],file=sys.stderr,end='' if text.endswith('\n') else '\n',flush=True)
    if status!=0:
        raise ExposureError(f'exposure worker failed (exit {status}); see {log.name}')
    return log.name


def configure_rgb_exposure(args):
    if not exposure_requested(args):return
    args.exposure_status='unconfirmed'
    print(f'RGB exposure: checking requested controls (maximum {EXPOSURE_TIMEOUT_SECONDS:g}s)',
          file=sys.stderr,flush=True)
    try:
        args.exposure_log=_run_exposure_worker(args)
        args.exposure_status='readback before SDK open'
    except (OSError,ExposureError) as error:
        if getattr(args,'exposure_required','off')=='on':
            raise ExposureError(f'RGB exposure required but not confirmed; camera startup stopped: {error}') from error
        print(f'WARNING: requested RGB exposure NOT confirmed; continuing camera startup. {error}',
              file=sys.stderr,flush=True)


def _worker_main():
    parser=argparse.ArgumentParser(description='Isolated HP60C RGB exposure control worker')
    add_exposure_arguments(parser)
    args=validate_exposure_arguments(parser,parser.parse_args())
    if not exposure_requested(args):parser.error('an exposure control must be requested')
    try:_configure_rgb_exposure_in_process(args)
    except (ExposureError,OSError) as error:
        print(str(error),file=sys.stderr,flush=True)
        return 1
    return 0


if __name__=='__main__':
    raise SystemExit(_worker_main())
