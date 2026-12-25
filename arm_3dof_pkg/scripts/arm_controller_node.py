#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Stage 8 - Main Controller Node  (arm_controller_node.py)

What this node does
-------------------
  /move_to_pose (service)  -->  validate pose  -->  control loop (Fuzzy + gravity FF)
        ^                                                |
        |                                                v
  returns success/message     <--  reached? / timeout / feedback lost
                                   publishes torque to  jointN_effort_controller/command
                                   publishes state to   /arm_status

It does NOT contain fuzzy maths (Stage 6) and does NOT start Gazebo (Stage 10).
It glues together: Stage 3 (command topics), Stage 4 (msg/srv/poses),
Stage 5/6 (fuzzy config + compute_joint_effort), Stage 7 (joint feedback).

Run:  rosrun robotic_arm arm_controller_node.py
"""

import math
import os
import sys
import threading

import rospy
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState

# make "import fuzzy_controller" work no matter how the node is started
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from fuzzy_controller import compute_joint_effort, validate_config  # Stage 6

# Package name is not final in the team (guide: robotic_arm, old launch: arm_3dof_pkg)
try:
    from robotic_arm.msg import ArmStatus
    from robotic_arm.srv import MoveToPose, MoveToPoseResponse
except ImportError:
    from arm_3dof_pkg.msg import ArmStatus
    from arm_3dof_pkg.srv import MoveToPose, MoveToPoseResponse

# ---- states published in /arm_status.state --------------------------------
IDLE = "IDLE"                  # holding the position, no request running
MOVING = "MOVING"              # a /move_to_pose request is being executed
REACHED = "REACHED"            # last request finished OK, still holding target
TIMEOUT = "TIMEOUT"            # last request timed out, holding where it stopped
NO_FEEDBACK = "NO_FEEDBACK"    # joint_states missing/stale -> zero torque (fail-safe)

G = 9.81


# ===========================================================================
# Joint feedback (follows the Stage 7 contract: by joint NAME, rad & rad/s,
# stale detection). If Stage 7 delivers a class with the same 3 methods,
# it can replace this one without touching the rest of the node.
# ===========================================================================
class JointFeedbackReader(object):
    def __init__(self, joint_names, topic, stale_timeout):
        self.joint_names = list(joint_names)
        self.stale_timeout = stale_timeout
        self._pos = {}
        self._vel = {}
        self._last_rx = None
        self._lock = threading.Lock()
        rospy.Subscriber(topic, JointState, self._cb, queue_size=1)

    def _cb(self, msg):
        with self._lock:
            for i, name in enumerate(msg.name):            # map by NAME, not by index
                if name in self.joint_names:
                    if i < len(msg.position):
                        self._pos[name] = msg.position[i]
                    self._vel[name] = msg.velocity[i] if i < len(msg.velocity) else 0.0
            self._last_rx = rospy.get_time()

    def is_fresh(self):
        with self._lock:
            if self._last_rx is None:
                return False
            if any(j not in self._pos for j in self.joint_names):
                return False
            return (rospy.get_time() - self._last_rx) <= self.stale_timeout

    def positions(self):
        with self._lock:
            return [self._pos[j] for j in self.joint_names]

    def velocities(self):
        with self._lock:
            return [self._vel.get(j, 0.0) for j in self.joint_names]


# ===========================================================================
# Main node
# ===========================================================================
class ArmController(object):

    def __init__(self):
        P = rospy.get_param
        self.joint_names = P("~joint_names", ["joint1", "joint2", "joint3"])
        ctrl_ns = P("~controller_ns", "/arm_3dof").rstrip("/")
        js_topic = P("~joint_states_topic", ctrl_ns + "/joint_states")
        self.poses_param = P("~poses_param", "/poses")
        self.move_timeout = P("~move_timeout", 20.0)          # sim seconds
        self.stale_timeout = P("~stale_timeout", 0.5)         # sim seconds
        self.settle_time = P("~settle_time", 0.5)             # must stay at target
        self.vel_tol = P("~velocity_tolerance", 1.0)         # rad/s
        self.status_rate = P("~status_rate", 10.0)            # Hz

        # --- Stage 5/6: fuzzy configuration (loaded by the launch file) ---
        self.cfg = rospy.get_param(P("~fuzzy_param", "/fuzzy"))
        validate_config(self.cfg)
        ctl = self.cfg["controller"]
        self.rate_hz = P("~control_rate", ctl["update_rate_hz"])   # Hz (default: from fuzzy config)
        # "reached" is judged a bit looser than the fuzzy dead-band (0.03 rad): friction can
        # leave the joint resting right at the dead-band edge, so 0.03 exactly is too tight.
        self.pos_tol = P("~reach_tolerance", max(0.05, ctl["position_tolerance_rad"]))

        # --- gravity feed-forward: numbers copied from arm_3dof.xacro ---
        self.use_gravity = P("~gravity_compensation", True)
        self.m2 = P("~mass_link2", 2.0)
        self.m3 = P("~mass_link3", 1.2)
        self.m_ee = P("~mass_end_effector", 0.2)
        self.l2 = P("~length_link2", 0.40)
        self.l3 = P("~length_link3", 0.35)
        self.ee_com = P("~end_effector_com_z", 0.08)          # 0.05 (joint) + 0.03 (com)

        # --- Stage 3: command publishers / Stage 7: feedback ---
        self.pubs = {}
        for j in self.joint_names:
            topic = "%s/%s_effort_controller/command" % (ctrl_ns, j)
            self.pubs[j] = rospy.Publisher(topic, Float64, queue_size=1)
        self.status_pub = rospy.Publisher("/arm_status", ArmStatus, queue_size=1)
        self.fb = JointFeedbackReader(self.joint_names, js_topic, self.stale_timeout)

        # --- shared state (service thread <-> control loop) ---
        self._lock = threading.RLock()
        self._state = IDLE
        self._target = None            # list[float] or None (None = hold current)
        self._target_tol = [self.pos_tol] * 3
        self._move_start = 0.0
        self._settle_since = None
        self._result = None            # (success, message)
        self._done = threading.Event()
        self._last_status_pub = 0.0

        rospy.Service(P("~service_name", "/move_to_pose"), MoveToPose, self.handle_move)
        rospy.on_shutdown(self._zero_efforts)
        rospy.loginfo("arm_controller ready: rate=%.0f Hz, tol=%.3f rad, timeout=%.1f s, "
                      "gravity_ff=%s", self.rate_hz, self.pos_tol, self.move_timeout,
                      self.use_gravity)

    # ------------------------------------------------------------------ poses
    @staticmethod
    def _parse_pose(value):
        if isinstance(value, dict) and "target" in value:
            value = value["target"]

        """Accepts [a,b,c]  or  {joint1:a, joint2:b, joint3:c}  or  {j1:..}."""
        if isinstance(value, (list, tuple)) and len(value) == 3:
            return [float(v) for v in value]
        if isinstance(value, dict):
            for keys in (("joint1", "joint2", "joint3"), ("j1", "j2", "j3")):
                if all(k in value for k in keys):
                    return [float(value[k]) for k in keys]
        return None

    def _load_poses(self):
        raw = rospy.get_param(self.poses_param, {})
        if isinstance(raw, dict) and isinstance(raw.get("poses"), dict):
            raw = raw["poses"]                       # poses.yaml loaded with extra level
        return raw if isinstance(raw, dict) else {}

    def _check_limits(self, target):
        for j, t in zip(self.joint_names, target):
            lo = self.cfg["joints"][j]["lower_limit_rad"]
            hi = self.cfg["joints"][j]["upper_limit_rad"]
            if not (lo - 1e-9 <= t <= hi + 1e-9):
                return "%s target %.3f rad is outside [%.3f, %.3f]" % (j, t, lo, hi)
        return None

    # --------------------------------------------------------------- service
    def handle_move(self, req):
        def fail(msg):
            rospy.logwarn("move_to_pose refused: %s", msg)
            return MoveToPoseResponse(success=False, message=msg)

        name = req.pose_name.strip()
        if not name:
            return fail("pose_name is empty")
        poses = self._load_poses()
        if name not in poses:
            return fail("unknown pose '%s'. Available: %s" % (name, sorted(poses.keys())))
        target = self._parse_pose(poses[name])
        pose = poses[name]

        tolerance = (
            pose.get("tolerance", [self.pos_tol] * 3)
            if isinstance(pose, dict)
            else [self.pos_tol] * 3
        )

        if not isinstance(tolerance, (list, tuple)) or len(tolerance) != 3:
            return fail("Invalid pose tolerance")

        try:
            tolerance = [float(t) for t in tolerance]
        except (ValueError, TypeError):
            return fail("Invalid pose tolerance")

        if any(not math.isfinite(t) or t <= 0 for t in tolerance):
            return fail("Invalid pose tolerance")
        if target is None:
            return fail("pose '%s' in poses.yaml must have 3 numbers (joint1..joint3)" % name)
        err = self._check_limits(target)
        if err:
            return fail("pose '%s': %s" % (name, err))
        if not self.fb.is_fresh():
            return fail("no fresh joint_states feedback (is Gazebo / joint_state_controller running?)")
        if any(p.get_num_connections() == 0 for p in self.pubs.values()):
            return fail("effort controllers are not running yet (no subscriber on command topics)")

        with self._lock:
            if self._state == MOVING:
                return fail("busy: another move is still running")
            self._target = target
            self._target_tol = tolerance
            self._state = MOVING
            self._move_start = rospy.get_time()
            self._settle_since = None
            self._result = None
            self._done.clear()
        rospy.loginfo("move_to_pose: '%s' -> %s", name, ["%.3f" % t for t in target])

        while not self._done.wait(0.05):             # control loop finishes the request
            if rospy.is_shutdown():
                return MoveToPoseResponse(success=False, message="node shutting down")
        success, message = self._result
        return MoveToPoseResponse(success=success, message=message)

    def _finish(self, success, message, new_state):
        """Called by the control loop (lock held)."""
        self._result = (success, message)
        self._state = new_state
        self._settle_since = None
        self._done.set()
        (rospy.loginfo if success else rospy.logwarn)("move finished: %s", message)

    # ---------------------------------------------------------- gravity model
    def gravity_torques(self, q2, q3):
        """
        Torque the motors must supply to hold the arm still (N*m).
        Both joint2/joint3 rotate about Y; z-axis of a link tips to +x for q>0.
        U = g*[ m2*(l2/2)cos q2 + m3*(l2 cos q2 + (l3/2)cos(q2+q3))
                + m_ee*(l2 cos q2 + (l3+0.08)cos(q2+q3)) ]   ->   tau = dU/dq
        joint1 (axis Z) needs none.
        """
        a = self.m2 * self.l2 / 2.0 + self.m3 * self.l2 + self.m_ee * self.l2
        b = self.m3 * self.l3 / 2.0 + self.m_ee * (self.l3 + self.ee_com)
        t3 = -G * b * math.sin(q2 + q3)
        t2 = -G * a * math.sin(q2) + t3
        return [0.0, t2, t3]

    # ------------------------------------------------------------ control step
    def _publish_efforts(self, efforts):
        for j, e in zip(self.joint_names, efforts):
            self.pubs[j].publish(Float64(e))

    def _zero_efforts(self):
        try:
            self._publish_efforts([0.0] * len(self.joint_names))
        except Exception:
            pass

    def _control_step(self):
        now = rospy.get_time()

        if not self.fb.is_fresh():                   # fail-safe: never act on old data
            with self._lock:
                if self._state == MOVING:
                    self._finish(False, "feedback lost (joint_states stale) - move aborted",
                                 NO_FEEDBACK)
                elif self._state != NO_FEEDBACK:
                    rospy.logwarn("joint_states feedback lost")
                    self._state = NO_FEEDBACK
                self._target = None
            self._zero_efforts()
            nan = float("nan")
            self.status_pub.publish(ArmStatus(j1=nan, j2=nan, j3=nan, state=NO_FEEDBACK))
            return

        q = self.fb.positions()
        v = self.fb.velocities()

        with self._lock:
            if self._state == NO_FEEDBACK:           # feedback is back
                rospy.loginfo("joint_states feedback restored")
                self._state = IDLE
            if self._target is None:                 # startup / after failure: hold here
                self._target = list(q)
            target = list(self._target)
            tolerance = list(self._target_tol)
            state = self._state

        # --- Fuzzy per joint + gravity feed-forward ---
        dt = 1.0 / self.rate_hz
        gff = self.gravity_torques(q[1], q[2]) if self.use_gravity else [0.0] * 3
        if not hasattr(self, "_hybrid_modes"):
            self._hybrid_modes = ["FUZZY"] * 3
            self._hybrid_blend = [0.0] * 3

        kp = [8.0, 10.0, 5.0]
        kd = [1.5, 2.0, 1.0]

        efforts = []

        for i, j in enumerate(self.joint_names):
            err = target[i] - q[i]

            # Hysteresis
            if abs(err) <= 0.20:
                self._hybrid_modes[i] = "PD"
            elif abs(err) >= 0.30:
                self._hybrid_modes[i] = "FUZZY"

            # Original fuzzy controller
            fuzzy_effort, _ = compute_joint_effort(
                self.cfg, j, target[i], q[i],
                err + v[i] * dt, dt
            )

            # PD settling controller
            pd_effort = kp[i] * err - kd[i] * v[i]

            # Smooth transition between controllers
            desired = 1.0 if self._hybrid_modes[i] == "PD" else 0.0

            blend = self._hybrid_blend[i]
            step = dt / 0.2

            blend += max(-step, min(step, desired - blend))
            self._hybrid_blend[i] = blend

            effort = (
                (1.0 - blend) * fuzzy_effort
                + blend * pd_effort
            )

            # Gravity compensation and effort limits
            lim = self.cfg["joints"][j]["effort_limit"]
            e = max(-lim, min(lim, effort + gff[i]))

            efforts.append(e if math.isfinite(e) else 0.0)

        self._publish_efforts(efforts)

        # --- progress of the running request ---
        if state == MOVING:
            rospy.loginfo_throttle(
                1.0,
                "DEBUG | Errors: %s | Velocities: %s",
                [round(abs(target[i] - q[i]), 4) for i in range(len(q))],
                [round(abs(x), 4) for x in v]
            )
            at_goal = all(abs(target[i] - q[i]) <= tolerance[i] and abs(v[i]) < self.vel_tol
                          for i in range(len(q)))
            with self._lock:
                if at_goal:
                    if self._settle_since is None:
                        self._settle_since = now
                    elif now - self._settle_since >= self.settle_time:
                        self._finish(True, "reached target (within tolerance %s, stable %.1f s)"
                                     % (tolerance, self.settle_time), REACHED)
                else:
                    self._settle_since = None
                    if now - self._move_start > self.move_timeout:
                        worst = max(abs(target[i] - q[i]) for i in range(len(q)))
                        self._target = list(q)       # stop pushing, hold where we are
                        self._finish(False, "timeout after %.1f s (largest error %.3f rad)"
                                     % (self.move_timeout, worst), TIMEOUT)

        # --- /arm_status ---
        if now - self._last_status_pub >= 1.0 / self.status_rate or now < self._last_status_pub:
            self._last_status_pub = now
            with self._lock:
                st = self._state
            self.status_pub.publish(ArmStatus(j1=q[0], j2=q[1], j3=q[2], state=st))

    def run(self):
        while rospy.Time.now().is_zero() and not rospy.is_shutdown():
            rospy.sleep(0.05)                        # wait for /clock (use_sim_time)
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            try:
                self._control_step()
            except Exception as ex:                  # never kill the loop silently
                rospy.logerr_throttle(2.0, "control step failed: %s", ex)
                self._zero_efforts()
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("arm_controller")
    ArmController().run()
