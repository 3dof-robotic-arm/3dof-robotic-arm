#!/usr/bin/env python3
"""
Stage 9 unit tests. No ROS or Gazebo needed: rospy and the message modules
are replaced by small fakes.

    python3 -m unittest discover -s tests -v
"""
import io
import os
import sys
import threading
import types
import unittest
from contextlib import redirect_stdout
from unittest import mock


class ROSException(Exception):
    pass


class ServiceException(Exception):
    pass


class ROSInterruptException(ROSException, KeyboardInterrupt):
    pass


def _fake_modules():
    rospy = types.ModuleType("rospy")
    rospy.ROSException = ROSException
    rospy.ServiceException = ServiceException
    rospy.ROSInterruptException = ROSInterruptException
    mods = {"rospy": rospy, "arm_3dof_pkg": types.ModuleType("arm_3dof_pkg")}
    msg = types.ModuleType("arm_3dof_pkg.msg")
    msg.ArmStatus = object
    srv = types.ModuleType("arm_3dof_pkg.srv")
    srv.MoveToPose = object
    mods.update({"arm_3dof_pkg.msg": msg, "arm_3dof_pkg.srv": srv})
    return mods


sys.path.insert(0, os.path.join(
    os.path.dirname(__file__),
    os.pardir,
    "arm_3dof_pkg",
    "scripts"
))
with mock.patch.dict(sys.modules, _fake_modules()):
    import user_commander_node as node

POSES = {"home": [0, 0, 0], "pick": [0, 1.2, 0.8], "place": [-0.8, 1.0, 0.5]}


def reply(success, message):
    return types.SimpleNamespace(success=success, message=message)


class CommanderTest(unittest.TestCase):

    def setUp(self):
        self.params = {"/poses": POSES}
        self.calls = []
        self.server = lambda name: reply(True, "reached " + name)
        rospy = node.rospy                       # the fake installed above
        rospy.get_param = lambda key, default=None: self.params.get(key, default)
        rospy.Subscriber = lambda *a, **k: None
        rospy.ServiceProxy = lambda *a: self._call
        rospy.wait_for_service = lambda *a, **k: None
        rospy.is_shutdown = lambda: False
        rospy.logwarn = lambda *a: None
        rospy.init_node = lambda *a, **k: None
        rospy.myargv = lambda argv: argv
        self.out = io.StringIO()
        redirect = redirect_stdout(self.out)
        redirect.__enter__()
        self.addCleanup(redirect.__exit__, None, None, None)

    def _call(self, name):
        self.calls.append(name)
        return self.server(name)

    def _raise(self, error):
        def server(name):
            raise error
        self.server = server

    # ------------------------------------------------------------- results
    def test_success_and_name_is_normalised(self):
        self.assertEqual(node.UserCommander().send("  PICK "), (True, "reached pick"))
        self.assertEqual(self.calls, ["pick"])

    def test_refusal_from_controller_is_passed_through(self):
        self.server = lambda name: reply(False, "unknown pose 'x'")
        self.assertEqual(node.UserCommander().send("x"), (False, "unknown pose 'x'"))

    def test_empty_name_never_calls_the_service(self):
        for name in ("", "   ", None):
            self.assertFalse(node.UserCommander().send(name)[0])
        self.assertEqual(self.calls, [])

    # ---------------------------------------------------------- exceptions
    def test_service_not_available(self):
        def wait(*a, **k):
            raise ROSException("timeout")
        node.rospy.wait_for_service = wait
        success, message = node.UserCommander().send("home")
        self.assertFalse(success)
        self.assertIn("not available", message)
        self.assertEqual(self.calls, [])

    def test_service_exception(self):
        self._raise(ServiceException("connection lost"))
        success, message = node.UserCommander().send("home")
        self.assertFalse(success)
        self.assertIn("connection lost", message)

    def test_unexpected_exception(self):
        self._raise(ValueError("boom"))
        success, message = node.UserCommander().send("home")
        self.assertFalse(success)
        self.assertIn("ValueError", message)

    def test_hanging_service_times_out(self):
        release = threading.Event()
        self.addCleanup(release.set)
        self.server = lambda name: release.wait()
        self.params["~call_timeout"] = 0.3
        success, message = node.UserCommander().send("home")
        self.assertFalse(success)
        self.assertIn("no reply", message)

    def test_shutdown_during_a_move_interrupts(self):
        release = threading.Event()
        self.addCleanup(release.set)
        self.server = lambda name: release.wait()
        node.rospy.is_shutdown = lambda: True
        with self.assertRaises(ROSInterruptException):
            node.UserCommander().send("home")

    def test_ctrl_c_exits_cleanly(self):
        with mock.patch("builtins.input", side_effect=KeyboardInterrupt):
            self.assertEqual(node.main(["node"]), 130)

    # --------------------------------------------------------------- modes
    def test_sequence_stops_at_first_failure(self):
        self.server = lambda name: reply(name != "pick", "")
        self.assertEqual(node.main(["node", "home", "pick", "place"]), 1)
        self.assertEqual(self.calls, ["home", "pick"])

    def test_interactive_commands_and_end_of_input(self):
        lines = ["", "list", "status", "help", "pick", EOFError()]
        with mock.patch("builtins.input", side_effect=lines):
            self.assertEqual(node.main(["node"]), 0)
        self.assertEqual(self.calls, ["pick"])
        self.assertIn("home, pick, place", self.out.getvalue())
        self.assertIn("no /arm_status received yet", self.out.getvalue())

    def test_unreadable_pose_list(self):
        def get_param(key, default=None):
            if key == "/poses":
                raise ROSException("master unreachable")
            return default
        node.rospy.get_param = get_param
        self.assertEqual(node.UserCommander().available_poses(), [])

    def test_status_without_feedback(self):
        commander = node.UserCommander()
        nan = float("nan")
        commander._on_status(types.SimpleNamespace(j1=nan, j2=nan, j3=nan, state="NO_FEEDBACK"))
        self.assertIn("no joint feedback", commander.status_text())


if __name__ == "__main__":
    unittest.main()
