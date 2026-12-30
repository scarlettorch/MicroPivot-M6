# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Real subprocess cleanup and main-viewer cancellation without a camera/GUI."""
from contextlib import ExitStack, redirect_stdout
import io
import os
import signal
import subprocess
import sys
import time
import unittest
from unittest.mock import patch

import hp60c_live_view as viewer
from runtime_shutdown import ViewerSession, WorkerSignals, stop_capture


def child(source='import time; time.sleep(30)'):
    return subprocess.Popen([sys.executable, '-u', '-c', source],
                            stdout=subprocess.PIPE, start_new_session=True)


class ShutdownTests(unittest.TestCase):
    def test_worker_cancel_is_raised_outside_native_broad_exception_handler(self):
        events=[]
        old=signal.getsignal(signal.SIGTERM)
        with self.assertRaises(KeyboardInterrupt):
            with WorkerSignals() as stop:
                with stop.defer():
                    try:
                        os.kill(os.getpid(),signal.SIGTERM)
                        os.kill(os.getpid(),signal.SIGINT)
                        events.append('native completed')
                    except BaseException:
                        events.append('native swallowed cancellation')
        self.assertEqual(events,['native completed'])
        self.assertIs(signal.getsignal(signal.SIGTERM),old)

    def test_idle_worker_cancel_interrupts_blocking_read(self):
        source='''import sys
from runtime_shutdown import WorkerSignals
try:
 with WorkerSignals():
  print('READY',flush=True)
  sys.stdin.buffer.read(1)
except KeyboardInterrupt:
 print('CLOSED',flush=True)
'''
        proc=subprocess.Popen([sys.executable,'-u','-c',source],stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE,stderr=subprocess.PIPE)
        try:
            self.assertEqual(proc.stdout.readline(),b'READY\n')
            proc.terminate()
            out,err=proc.communicate(timeout=3)
            self.assertEqual(proc.returncode,0)
            self.assertEqual(out,b'CLOSED\n')
            self.assertEqual(err,b'')
        finally:
            if proc.poll() is None:proc.kill();proc.communicate()

    def test_worker_real_native_error_is_not_hidden(self):
        with self.assertRaisesRegex(RuntimeError,'native error'):
            with WorkerSignals() as stop:
                with stop.defer():raise RuntimeError('native error')

    def test_stop_drains_full_sdk_pipe_and_reaps_process(self):
        # StopStream may wait for a callback that is blocked writing its frame.
        source = '''import os,signal,time
stopped=False
def stop(*_):
 global stopped
 stopped=True
signal.signal(signal.SIGTERM,stop)
os.write(1,b'R')
while not stopped:
 os.write(1,b'x'*65536)
os.write(1,b'final_callback'*65536)
'''
        proc = child(source)
        try:
            self.assertEqual(proc.stdout.read(1), b'R')
            self.assertFalse(stop_capture(proc, proc.stdout, timeout=2))
            self.assertEqual(proc.returncode, 0)
            self.assertTrue(proc.stdout.closed)
        finally:
            if proc.poll() is None: proc.kill(); proc.wait()

    def test_unresponsive_child_is_killed_and_reaped(self):
        proc = child("import signal,time; signal.signal(signal.SIGTERM,signal.SIG_IGN); print('R'); time.sleep(30)")
        try:
            self.assertEqual(proc.stdout.readline(), b'R\n')
            self.assertTrue(stop_capture(proc, proc.stdout, timeout=.1))
            self.assertEqual(proc.returncode, -signal.SIGKILL)
        finally:
            if proc.poll() is None: proc.kill(); proc.wait()

    def test_signal_during_resource_acquisition_still_registers_cleanup(self):
        previous = signal.getsignal(signal.SIGINT)
        processes = []
        def create():
            proc = child(); processes.append(proc)
            os.kill(os.getpid(), signal.SIGINT)
            return proc, proc.stdout
        output = io.StringIO()
        with redirect_stdout(output):
            with ViewerSession(lambda: None) as session:
                session.start_capture(create)
                self.fail('deferred interrupt should leave the resource scope')
        self.assertIsNotNone(processes[0].poll())
        self.assertTrue(processes[0].stdout.closed)
        self.assertIs(signal.getsignal(signal.SIGINT), previous)
        self.assertIn('程序已退出', output.getvalue())

    def run_main(self, mode):
        processes = []
        def open_capture(_):
            proc = child(); processes.append(proc)
            return proc, proc.stdout
        def packets(_):
            if mode == 'fault':
                raise RuntimeError('intentional processing failure')
            yield (1, 16, 16, bytes(16*16*3))
        def key(_):
            if mode == 'sigint': os.kill(os.getpid(), signal.SIGINT)
            if mode == 'sigterm': os.kill(os.getpid(), signal.SIGTERM)
            return ord('q')
        output = io.StringIO()
        with ExitStack() as stack:
            stack.enter_context(patch.object(sys, 'argv', ['viewer', '--yolo-rgb', 'off',
                '--rgb-distance', 'off', '--size-filter', 'off']))
            args = viewer.parse_args()
            stack.enter_context(patch.object(viewer, 'parse_args', return_value=args))
            real_isfile = viewer.os.path.isfile
            stack.enter_context(patch.object(viewer.os.path, 'isfile',
                side_effect=lambda path: path in (args.bridge, args.config) or real_isfile(path)))
            stack.enter_context(patch.object(viewer, 'start_sdk', side_effect=open_capture))
            stack.enter_context(patch.object(viewer, 'sdk_stream', side_effect=packets))
            for name in ('namedWindow','imshow','destroyAllWindows'):
                stack.enter_context(patch.object(viewer.cv2, name))
            stack.enter_context(patch.object(viewer.cv2,'waitKey',side_effect=key))
            stack.enter_context(redirect_stdout(output))
            try:
                viewer.main()
            finally:
                for proc in processes:
                    self.assertIsNotNone(proc.poll())
                    self.assertTrue(proc.stdout.closed)
        return output.getvalue()

    def test_ctrl_c_does_not_escape_main(self):
        self.assertIn('程序已退出', self.run_main('sigint'))

    def test_sigterm_does_not_escape_main(self):
        self.assertIn('程序已退出', self.run_main('sigterm'))

    def test_q_quit_also_cleans_up(self):
        self.assertIn('程序已退出', self.run_main('q'))

    def test_real_fault_is_not_hidden_and_still_cleans_up(self):
        with self.assertRaisesRegex(RuntimeError, 'intentional processing failure'):
            self.run_main('fault')


if __name__ == '__main__':
    unittest.main()
