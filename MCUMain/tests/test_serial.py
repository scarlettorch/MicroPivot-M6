"""Linux-only end-to-end tests of the virtual CDC port."""

import contextlib
import io
import threading
import time
import unittest

from dashboard import serial_bridge
from m6 import Twin, USB


class TestSerial(unittest.TestCase):
    def test_serial_twin(self):
        arm = Twin()
        lock = threading.Lock()
        done = threading.Event()
        thread = threading.Thread(target=serial_bridge, args=(arm, lock, done), daemon=True)
        self.addCleanup(thread.join, 1)
        self.addCleanup(done.set)
        with contextlib.redirect_stdout(io.StringIO()) as stream:
            thread.start()
            for _ in range(100):
                if "\n" in stream.getvalue():
                    break
                time.sleep(0.01)
        device = stream.getvalue().split()[-1]
        usb = USB(device)
        with usb.port:
            self.assertEqual(usb.command("state")["source"], "mujoco")
            self.assertEqual(usb.command("tool 80")["tool_mm"], 80)
            self.assertTrue(usb.command("movej 10 -10 10 0 -10 0")["ok"])
            self.assertEqual(usb.command("tool 0")["error"], "busy")
            with lock:
                for _ in range(500):
                    arm.tick()
            status = usb.command("state")
            self.assertEqual(status["mode"], "idle")
            self.assertAlmostEqual(status["q_deg"][1], -10, places=3)
            self.assertAlmostEqual(status["tcp"][2], arm.data.site("tcp").xpos[2] * 1000, places=3)
