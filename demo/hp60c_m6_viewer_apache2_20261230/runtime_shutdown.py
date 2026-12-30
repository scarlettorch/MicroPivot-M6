# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Own capture/worker lifetimes and handle terminal cancellation in one place."""
from contextlib import contextmanager
import os
import select
import signal
import subprocess
import sys
import time


class WorkerSignals:
    """Defer cancellation across native libraries that catch BaseException.

    Raising KeyboardInterrupt inside RKNN Lite gets swallowed and logged as an
    inference failure. Raise it after the native call has returned instead.
    """
    def __init__(self):
        self.requested=False
        self.depth=0
        self.previous={}

    def __enter__(self):
        for sig in (signal.SIGINT,signal.SIGTERM):
            self.previous[sig]=signal.signal(sig,self.request_stop)
        return self

    def request_stop(self,*_):
        self.requested=True
        if not self.depth:
            raise KeyboardInterrupt

    @contextmanager
    def defer(self):
        self.depth+=1
        try:
            yield
        finally:
            self.depth-=1
            if self.requested and not self.depth:
                raise KeyboardInterrupt

    def __exit__(self,*_):
        for sig,handler in self.previous.items():
            signal.signal(sig,handler)


def stop_capture(process, pipe, timeout=5.):
    """Drain callback output while the SDK stops, then reap and close the pipe.

    Waiting without draining can leave the SDK callback blocked in write(),
    preventing its StopStream/CloseCamera cleanup from completing.
    """
    forced = False
    try:
        if process.poll() is None:
            process.terminate()
        fd = None
        if pipe is not None and not pipe.closed:
            fd = pipe.fileno()
            os.set_blocking(fd, False)
        deadline = time.monotonic()+timeout
        while process.poll() is None and time.monotonic() < deadline:
            if fd is not None:
                if select.select([fd], [], [], .05)[0]:
                    if not os.read(fd, 262144):
                        fd = None
            else:
                try:
                    process.wait(timeout=.05)
                except subprocess.TimeoutExpired:
                    pass
        if process.poll() is None:
            forced = True
            process.kill()
        process.wait(timeout=2)
    finally:
        if process.poll() is None:
            process.kill()
            process.wait(timeout=2)
        if pipe is not None:
            pipe.close()
    return forced


class ViewerSession:
    def __init__(self, close_windows):
        self.workers = []
        self.process = self.pipe = None
        self.close_windows = close_windows
        self.stopping = False
        self.acquiring = False
        self.previous_handlers = {}

    def __enter__(self):
        for sig in (signal.SIGINT, signal.SIGTERM):
            self.previous_handlers[sig] = signal.signal(sig, self.request_stop)
        return self

    def request_stop(self, *_):
        if self.stopping:
            return
        self.stopping = True
        for worker in self.workers:
            worker.closing.set()
        # Do not interrupt Popen between creating and registering a resource.
        if not self.acquiring:
            raise KeyboardInterrupt

    @contextmanager
    def acquisition(self):
        self.acquiring = True
        try:
            yield
        finally:
            self.acquiring = False
            if self.stopping and sys.exc_info()[0] is None:
                raise KeyboardInterrupt

    def start_worker(self, factory, *args, **kwargs):
        with self.acquisition():
            worker = factory(*args, **kwargs)
            self.workers.append(worker)
        return worker

    def start_capture(self, factory, *args):
        with self.acquisition():
            self.process, self.pipe = factory(*args)
        return self.process, self.pipe

    def __exit__(self, exc_type, exc, traceback):
        interrupted = exc_type is KeyboardInterrupt
        self.stopping = True
        # Repeated Ctrl+C must not interrupt resource cleanup.
        for sig in self.previous_handlers:
            signal.signal(sig, signal.SIG_IGN)
        failures = []
        try:
            for worker in self.workers:
                worker.closing.set()
            if interrupted:
                print('收到退出请求，正在停止相机并回收子进程……', flush=True)
            if self.process is not None:
                try:
                    if stop_capture(self.process, self.pipe):
                        print('相机采集进程未及时退出，已强制回收；设备句柄由系统释放。', file=sys.stderr, flush=True)
                except Exception as error:
                    failures.append(error)
            for worker in self.workers:
                try:
                    worker.close()
                except Exception as error:
                    failures.append(error)
            try:
                self.close_windows()
            except Exception as error:
                failures.append(error)
            if failures:
                for error in failures:
                    print(f'退出清理失败：{error}', file=sys.stderr, flush=True)
                if exc_type is None or interrupted:
                    raise RuntimeError('退出清理未完成') from failures[0]
            elif self.process is not None:
                print('相机采集进程已退出，子进程已回收，程序已退出。', flush=True)
        finally:
            for sig, handler in self.previous_handlers.items():
                signal.signal(sig, handler)
        # Genuine runtime failures keep their traceback; cancellation is normal.
        return interrupted
