#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Stage 9 - User Commander  (user_commander_node.py)

Service client for /move_to_pose (served by arm_controller_node, Stage 8).

Usage (the controller and Gazebo must already be running):
  rosrun arm_3dof_pkg user_commander_node.py               # interactive prompt
  rosrun arm_3dof_pkg user_commander_node.py pick place    # run poses in order, then exit
  rosrun arm_3dof_pkg user_commander_node.py --test        # test against the live system

Run it with rosrun in its own terminal: roslaunch gives a node no keyboard input.

Private params:
  ~service_name   (default /move_to_pose)
  ~poses_param    (default /poses)
  ~wait_timeout   seconds to wait for the service to appear   (default 10)
  ~call_timeout   seconds to wait for a move to finish        (default 60)
Both timeouts are WALL-CLOCK, so they still work if Gazebo is paused.
"""

import math
import sys
import threading
import time

import rospy

# Package name is not final in the team (guide: robotic_arm, old launch: arm_3dof_pkg)
try:
    from robotic_arm.msg import ArmStatus
    from robotic_arm.srv import MoveToPose
except ImportError:
    from arm_3dof_pkg.msg import ArmStatus
    from arm_3dof_pkg.srv import MoveToPose

HELP = """Commands:
  <pose name>   move the arm (e.g. home, pick, place)
  list          show the available poses
  status        show the last /arm_status
  help          show this text
  quit          exit"""


class UserCommander(object):

    def __init__(self):
        self.service_name = rospy.get_param("~service_name", "/move_to_pose")
        self.poses_param = rospy.get_param("~poses_param", "/poses")
        self.wait_timeout = float(rospy.get_param("~wait_timeout", 10.0))
        self.call_timeout = float(rospy.get_param("~call_timeout", 60.0))
        self._status = None
        self._client = rospy.ServiceProxy(self.service_name, MoveToPose)
        rospy.Subscriber("/arm_status", ArmStatus, self._on_status, queue_size=1)

    # ------------------------------------------------------------------ info
    def _on_status(self, msg):
        self._status = msg

    def state(self):
        return None if self._status is None else self._status.state

    def status_text(self):
        s = self._status
        if s is None:
            return "no /arm_status received yet (is arm_controller_node running?)"
        if any(math.isnan(v) for v in (s.j1, s.j2, s.j3)):
            return "state=%s (no joint feedback)" % s.state
        return "state=%s  j1=%.3f  j2=%.3f  j3=%.3f rad" % (s.state, s.j1, s.j2, s.j3)

    def available_poses(self):
        """Pose names from the Parameter Server; [] if they cannot be read."""
        try:
            raw = rospy.get_param(self.poses_param, {})
        except Exception as ex:
            rospy.logwarn("cannot read %s: %s", self.poses_param, ex)
            return []
        if isinstance(raw, dict) and isinstance(raw.get("poses"), dict):
            raw = raw["poses"]
        return sorted(raw) if isinstance(raw, dict) else []

    # --------------------------------------------------------------- calling
    def send(self, pose_name):
        """
        Ask the controller to move. Returns (success, message).
        Every failure comes back as (False, reason); only Ctrl+C / ROS
        shutdown raises, so the caller can exit.
        """
        name = (pose_name or "").strip().lower()
        if not name:
            return False, "pose name is empty"

        try:
            rospy.wait_for_service(self.service_name, timeout=self.wait_timeout)
        except rospy.ROSInterruptException:      # subclass of ROSException: keep first
            raise
        except rospy.ROSException:
            return False, ("service %s not available after %.0f s (is arm_controller_node "
                           "running?)" % (self.service_name, self.wait_timeout))

        # ServiceProxy calls have no timeout, so call from a helper thread.
        outcome = {}
        done = threading.Event()

        def call():
            try:
                outcome["response"] = self._client(name)
            except Exception as ex:
                outcome["error"] = ex
            finally:
                done.set()

        worker = threading.Thread(target=call)
        worker.daemon = True
        worker.start()

        deadline = time.time() + self.call_timeout
        while not done.wait(0.1):
            if rospy.is_shutdown():
                raise rospy.ROSInterruptException("shutdown while waiting for a move")
            if time.time() > deadline:
                return False, ("no reply after %.0f s (is Gazebo paused or frozen?). The "
                               "controller may still be busy with this move."
                               % self.call_timeout)

        error = outcome.get("error")
        if isinstance(error, rospy.ROSInterruptException):
            raise error
        if isinstance(error, rospy.ServiceException):
            return False, "service call failed: %s" % error
        if error is not None:
            return False, "unexpected %s: %s" % (type(error).__name__, error)

        response = outcome["response"]
        return bool(response.success), response.message

    def move(self, pose_name):
        """send() + print the result."""
        print("-> moving to '%s' ..." % pose_name.strip())
        success, message = self.send(pose_name)
        print("%s %s" % ("[OK]  " if success else "[FAIL]", message))
        return success

    # ----------------------------------------------------------------- modes
    def interactive(self):
        print(HELP)
        print("Available poses: %s" % (", ".join(self.available_poses()) or "(unknown)"))
        while not rospy.is_shutdown():
            try:
                line = input("arm> ").strip()
            except EOFError:                     # Ctrl+D or no keyboard attached
                print()
                return 0
            cmd = line.lower()
            if not cmd:
                continue
            if cmd in ("quit", "exit", "q"):
                return 0
            if cmd == "help":
                print(HELP)
            elif cmd == "list":
                print(", ".join(self.available_poses()) or "no poses loaded on %s" % self.poses_param)
            elif cmd == "status":
                print(self.status_text())
            else:
                self.move(line)
        return 0

    def run_sequence(self, names):
        """Run poses in order; stop at the first failure."""
        for name in names:
            if not self.move(name):
                return 1
        return 0

    def _busy_check(self):
        """A second request during a move must be refused."""
        first = []
        worker = threading.Thread(target=lambda: first.append(self.send("pick")))
        worker.daemon = True
        worker.start()
        deadline = time.time() + 5.0
        while self.state() != "MOVING" and time.time() < deadline and not first:
            time.sleep(0.02)
        if self.state() != "MOVING":
            worker.join(self.call_timeout)
            return False, "never saw state MOVING (first move: %s)" % (first or "no reply")
        success, message = self.send("home")
        worker.join(self.call_timeout)
        return (not success and "busy" in message), message

    def self_test(self):
        """Acceptance test against the running controller. Returns 0 if all pass."""
        def expect_reached(name):
            return lambda: self.send(name)

        def expect_refused(name, text):
            def check():
                success, message = self.send(name)
                return (not success and text in message), message
            return check

        cases = [
            ("reach home", expect_reached("home")),
            ("reach pick", expect_reached("pick")),
            ("reach place", expect_reached("place")),
            ("return home", expect_reached("home")),
            ("unknown pose is refused", expect_refused("no_such_pose", "unknown pose")),
            ("empty name is refused", expect_refused("   ", "empty")),
            ("second request while moving is refused", self._busy_check),
            ("arm recovers: home again", expect_reached("home")),
        ]
        failed = 0
        for title, check in cases:
            passed, message = check()
            failed += 0 if passed else 1
            print("%s  %-40s %s" % ("PASS" if passed else "FAIL", title, message))
        print("%d/%d passed" % (len(cases) - failed, len(cases)))
        return 1 if failed else 0


def main(argv=None):
    rospy.init_node("user_commander", anonymous=True)
    args = rospy.myargv(argv=sys.argv if argv is None else argv)[1:]
    try:
        commander = UserCommander()
        if args == ["--test"]:
            return commander.self_test()
        if args and args[0].startswith("-"):
            print("usage: user_commander_node.py [--test | pose ...]")
            return 2
        if args:
            return commander.run_sequence(args)
        return commander.interactive()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        print("\ninterrupted")
        return 130


if __name__ == "__main__":
    sys.exit(main())
