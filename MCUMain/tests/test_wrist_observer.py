"""Exercise the read-only HTTP routes against a disposable panel snapshot."""

import http.client
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import wrist_observer as observer


class WristObserverTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = ThreadingHTTPServer(("127.0.0.1", 0), observer.Handler)
        thread = threading.Thread(
            target=cls.server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True
        )
        thread.start()
        cls.addClassCleanup(cls.server.server_close)
        cls.addClassCleanup(thread.join, 1)
        cls.addClassCleanup(cls.server.shutdown)

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "wrist-live.json"
        fake = patch.object(observer, "LIVE", self.path)
        fake.start()
        self.addCleanup(fake.stop)
        self.frame = dict(ms=10, xout_deg=.005, target_deg=.06, torque_nm=.012)
        self.trial = dict(schema=1, timestamp=time.time(), trial="jog", active=True,
                          phase="active", samples=[self.frame], result=None)

    def request(self, url, method="GET", **headers):
        client = http.client.HTTPConnection(*self.server.server_address, timeout=2)
        try:
            client.request(method, url, headers=headers)
            response = client.getresponse()
            return response.status, response.headers, response.read()
        finally:
            client.close()

    def test_waiting_then_live_sample_then_result(self):
        self.assertEqual(self.request("/api/live")[0], 204)
        for item in (
            dict(self.trial, samples=[], phase="idle", active=False, trial="hold"),
            self.trial,
            dict(self.trial, active=False, phase="fault",
                 result=dict(reason="response_unresolved", disabled=True, peak_deg=.005)),
        ):
            raw = json.dumps(item, indent=2).encode()
            self.path.write_bytes(raw)
            status, headers, body = self.request("/api/live")
            self.assertEqual(status, 200)
            self.assertEqual(body, raw)
            self.assertEqual(headers["Cache-Control"], "no-store")
            self.assertNotIn("Access-Control-Allow-Origin", headers)

    def test_bad_data_never_presents_archive_as_live(self):
        for raw in [b"{", b" " * observer.LIMIT] + [
            json.dumps(dict(self.trial, **extra)).encode() for extra in (
                dict(trial="fake"), dict(source="archive"), dict(source="mujoco"), dict(schema=True),
                dict(timestamp=False), dict(timestamp=float("nan")), dict(active=1),
                dict(samples=[dict(self.frame, xout_deg=None)]),
                dict(samples=[dict(self.frame, torque_nm=float("inf"))]),
                dict(samples=[self.frame, dict(self.frame, ms=5)]),
                dict(result=dict(reason="complete")),
                dict(active=False, result=dict(disabled="False")),
            )
        ]:
            with self.subTest(raw=raw[:100]):
                self.path.write_bytes(raw)
                self.assertEqual(self.request("/api/live")[0], 503)

    def test_archive_is_separate_and_keeps_real_values(self):
        status, _, raw = self.request("/api/trial")
        self.assertEqual(status, 200)
        data = json.loads(raw)
        self.assertEqual(data["source"], "archive")
        self.assertFalse(data["active"])
        self.assertEqual(data["result"]["reason"], "response_unresolved")
        self.assertEqual(len(data["samples"]), 160)
        self.assertAlmostEqual(data["samples"][78]["ms"], 390.462)
        self.assertAlmostEqual(data["samples"][78]["xout_deg"], .01549106)
        self.assertAlmostEqual(data["samples"][78]["target_deg"], .13222697)
        self.assertEqual(self.request("/api/live")[0], 204)

    def test_only_local_read_routes(self):
        status, headers, html = self.request("/")
        self.assertEqual(status, 200)
        self.assertIn("frame-ancestors 'none'", headers["Content-Security-Policy"])
        self.assertIn(b'mode(false);', html)
        self.assertEqual(self.request("/api/live", Host="unknown.example")[0], 403)
        self.assertEqual(self.request("/api/live", Origin="http://unknown.example")[0], 403)
        for url in ("/api/execute", "/api/trial?cmd=enable", "/../README.md"):
            self.assertEqual(self.request(url)[0], 404)
        for method in ("POST", "PUT", "DELETE"):
            self.assertEqual(self.request("/api/live", method)[0], 501)
