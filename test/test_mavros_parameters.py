#!/usr/bin/env python3
"""Exercise parameter ownership without ROS, PX4 or a network interface."""
from contextlib import redirect_stderr
import importlib.util
import io
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("private_launcher", ROOT / "scripts/start_mavros.py")
launcher = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launcher)
NS = "/uav1/mavros"


class PrivateParameters(unittest.TestCase):
    def test_documents_merge_per_leaf_in_input_order(self):
        data = [{"conn": {"heartbeat": 3, "timesync": 1}, "blacklist": ["a", "b"]},
                {"_ns": "conn", "heartbeat": 4, "nested/active": False},
                {"_ns": NS + "/conn/nested/", "rate": 20.0},
                {"conn/timesync": 0, "blacklist": [], "unused": {}, "gcs_url": ""}]
        tree = launcher.parameter_tree(NS, data)
        self.assertEqual(tree, {"conn": {"heartbeat": 4, "timesync": 0,
                                        "nested": {"active": False, "rate": 20.0}},
                                "gcs_url": "", "blacklist": []})
        self.assertEqual(data[0]["conn"]["heartbeat"], 3)

    def test_scalar_overrides_and_empty_document(self):
        self.assertEqual(launcher.parameter_tree(NS, [{"a": 1}, {"a/b": 2}]), {"a": {"b": 2}})
        self.assertEqual(launcher.parameter_tree(NS, [{"a/b": 2}, {"a": 1}]), {"a": 1})
        self.assertEqual(launcher.parameter_tree(NS, [{"_ns": NS}, {}]), {})

    def test_private_ownership_and_serialization_checked_before_io(self):
        for bad in ({"_ns": "/uav10/mavros"}, {"_ns": "/"},
                    {"_ns": "./other", "x": 1}, {"_ns": 5}, {"nested": {"/use_sim_time": True}},
                    {"/uav2/mavros/foo": 1}, {"~foo": True}, {"a": {3: "x"}},
                    {"a//b": 0}, {"foo": None}, {"x": 2**40}):
            with self.subTest(document=bad), self.assertRaises(SystemExit):
                launcher.parameter_tree(NS, [bad])

    def master(self):
        peer = Mock()
        peer.setParam.return_value = [1, "ok", 0]
        peer.getPid.return_value = [1, "pid", 88]
        peer.getParam.return_value = [1, "run_id", "run-A"]
        return peer

    def test_one_write_no_delete_and_idempotent_recovery(self):
        peer = self.master()
        data = {"plugin_blacklist": ["log_transfer"], "target_system_id": 1}
        self.assertEqual(launcher.configure_master(peer, (88, ""), NS, data), (88, "run-A"))
        peer.setParam.assert_called_once_with("/mavros_launcher", NS, data)
        peer.deleteParam.assert_not_called()

    def test_executable_failure_is_terminal_and_does_not_retry_the_master(self):
        for error, code in ((PermissionError("denied"), 126),
                            (FileNotFoundError("missing"), 127),
                            (OSError("exec format"), 126)):
            peer = self.master()
            stderr = io.StringIO()
            with self.subTest(error=error), redirect_stderr(stderr), \
                    patch.object(launcher.signal, "signal"), \
                    patch.dict(launcher.os.environ, ROS_MASTER_URI="http://127.0.0.1:1",
                               XGC_ROS_USE_SIM_TIME="true"), \
                    patch.object(launcher.xmlrpc.client, "ServerProxy", return_value=peer), \
                    patch.object(launcher.subprocess, "Popen", side_effect=error) as spawn, \
                    patch.object(launcher.threading.Event, "wait", side_effect=AssertionError("retry")):
                peer.__exit__ = Mock()
                self.assertEqual(launcher.main(["/invalid/mavros", "uav1", "mavros", "", "0"]), code)
                spawn.assert_called_once()
                peer.setParam.assert_called_once()
                self.assertIn("Cannot start MAVROS executable '/invalid/mavros'", stderr.getvalue())
                self.assertIn(str(error), stderr.getvalue())
                self.assertNotIn("ROS master unavailable", stderr.getvalue())
                peer.__exit__.assert_called_once()

    def test_master_must_accept_and_keep_owning_the_binding(self):
        for field, value in (("setParam", [0, "rejected", 0]), ("getPid", [1, "pid", 99]),
                             ("getParam", [1, "run_id", "run-B"])):
            peer = self.master()
            getattr(peer, field).return_value = value
            with self.subTest(field=field), self.assertRaises(RuntimeError):
                launcher.configure_master(peer, (88, "run-A"), NS, {"mode": "v1"})
            peer.deleteParam.assert_not_called()


if __name__ == "__main__":
    unittest.main()
