"""Offline tests for the hardware protocol-v1 desk adapter."""

from unittest import TestCase

from protocol_v1_bridge import DeskProtocolBridge, ProtocolBridgeError


class ProtocolBridgeTests(TestCase):
    def test_hello_advertises_ascii_bridge_and_capabilities(self):
        bridge = DeskProtocolBridge()
        reply = bridge.handle({"v": 1, "id": 1, "op": "HELLO", "args": {}})
        self.assertTrue(reply["ok"])
        self.assertEqual(reply["data"]["profile"], "m6-desk-ascii-bridge")
        self.assertFalse(reply["data"]["native_binary"])
        self.assertIn("AXIS", reply["data"]["ops"])
        self.assertIn("EXECUTE", reply["data"]["ops"])
        self.assertTrue(reply["session"])

    def test_config_queries_do_not_open_usb(self):
        bridge = DeskProtocolBridge()
        session = bridge.session
        tool = bridge.handle({
            "v": 1, "id": 2, "op": "GET_TOOL", "session": session, "args": {}
        })
        zone = bridge.handle({
            "v": 1, "id": 3, "op": "GET_ZONE", "session": session, "args": {}
        })
        self.assertTrue(tool["ok"])
        self.assertEqual(tool["data"]["tool_rev"], 1)
        self.assertTrue(zone["ok"])
        self.assertEqual(zone["data"]["zone_rev"], 1)
        self.assertIsNone(bridge.usb)

    def test_schema_and_session_errors_are_explicit(self):
        bridge = DeskProtocolBridge()
        bad = bridge.handle({"v": 1, "id": 4, "op": "STATE", "session": "wrong", "args": {}})
        self.assertFalse(bad["ok"])
        self.assertEqual(bad["error"], "session")
        malformed = bridge.handle({"v": 1, "id": 5, "op": "STATE", "args": {}})
        self.assertFalse(malformed["ok"])
        self.assertEqual(malformed["error"], "arguments")

    def test_unsupported_linear_motion_is_reported(self):
        bridge = DeskProtocolBridge()
        with self.assertRaises(ProtocolBridgeError) as raised:
            bridge.request("MOVEL", {}, session=bridge.session)
        self.assertEqual(raised.exception.code, "unsupported")

