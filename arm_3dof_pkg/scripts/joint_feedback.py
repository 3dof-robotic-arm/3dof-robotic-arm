#!/usr/bin/env python3
"""Stage 07: Real Joint Feedback module for 3-DOF Robotic Arm (Option B)."""

import threading
import time
import rospy
from sensor_msgs.msg import JointState


class JointFeedback:
    """Subscribes to sensor_msgs/JointState, matches joints by name,
    validates data freshness, computes tracking error and error rate,
    and checks arrival across all joints with position/velocity tolerances
    and hold duration.

    Behavior when feedback is missing or stale (no fresh data for all joints
    within `stale_timeout` seconds):
    - `has_feedback()` returns `False`.
    - `age_sec()` returns `None` if no message ever arrived, or elapsed seconds
      since the last valid update.
    - `get_positions()`, `get_velocities()`, and `get_efforts()` return `None`.
    - `get_state()` returns `(None, None, False)`.
    - `compute_errors()` returns `(None, None)`.
    - `is_reached()` resets hold timing and returns `False`.
    """

    DEFAULT_JOINTS = ("joint1", "joint2", "joint3")
    DEFAULT_TOPIC = "/arm_3dof/joint_states"

    def __init__(
        self,
        joint_names=None,
        topic=None,
        pos_tolerance=0.03,
        vel_tolerance=0.05,
        hold_duration=0.3,
        stale_timeout=0.2,
        use_rospy_time=True,
        queue_size=10,
    ):
        self._lock = threading.Lock()
        self._use_rospy_time = bool(use_rospy_time)

        resolved_joints = (
            list(joint_names) if joint_names is not None else list(self.DEFAULT_JOINTS)
        )
        if not resolved_joints:
            raise ValueError("joint_names must not be empty")

        self.joint_names = resolved_joints
        self.topic = str(topic) if topic is not None else self.DEFAULT_TOPIC
        self.pos_tolerance = float(pos_tolerance)
        self.vel_tolerance = float(vel_tolerance)
        self.hold_duration = float(hold_duration)
        self.stale_timeout = float(stale_timeout)

        self._positions = {name: None for name in self.joint_names}
        self._velocities = {name: None for name in self.joint_names}
        self._efforts = {name: 0.0 for name in self.joint_names}
        self._last_rx_time = None
        self._last_msg_stamp = None
        self._prev_errors = None
        self._prev_error_time = None
        self._stable_since = None

        self._sub = None
        if self._use_rospy_time:
            self._sub = rospy.Subscriber(
                self.topic, JointState, self._joint_state_cb, queue_size=int(queue_size)
            )

    def _now_sec(self) -> float:
        if self._use_rospy_time:
            now = rospy.Time.now().to_sec()
            if now <= 0.0:
                return time.monotonic()
            return now
        return time.monotonic()

    def _joint_state_cb(self, msg: JointState):
        """Match each joint strictly by name rather than message index order."""
        now_sec = self._now_sec()
        name_to_idx = {name: idx for idx, name in enumerate(msg.name)}

        with self._lock:
            updated = False
            for jname in self.joint_names:
                idx = name_to_idx.get(jname)
                if idx is None or idx >= len(msg.position):
                    continue

                self._positions[jname] = float(msg.position[idx])
                self._velocities[jname] = (
                    float(msg.velocity[idx]) if idx < len(msg.velocity) else 0.0
                )
                self._efforts[jname] = (
                    float(msg.effort[idx]) if idx < len(msg.effort) else 0.0
                )
                updated = True

            if updated:
                self._last_rx_time = now_sec
                if msg.header and msg.header.stamp and msg.header.stamp.to_sec() > 0.0:
                    self._last_msg_stamp = msg.header.stamp.to_sec()
                else:
                    self._last_msg_stamp = now_sec

    def update_from_values(
        self, positions_map, velocities_map=None, efforts_map=None, timestamp_sec=None
    ):
        """Inject joint state values directly (for unit/acceptance tests without Gazebo)."""
        now_sec = float(timestamp_sec) if timestamp_sec is not None else self._now_sec()
        with self._lock:
            updated = False
            for jname in self.joint_names:
                if jname in positions_map and positions_map[jname] is not None:
                    self._positions[jname] = float(positions_map[jname])
                    self._velocities[jname] = (
                        float(velocities_map[jname])
                        if velocities_map
                        and jname in velocities_map
                        and velocities_map[jname] is not None
                        else 0.0
                    )
                    self._efforts[jname] = (
                        float(efforts_map[jname])
                        if efforts_map
                        and jname in efforts_map
                        and efforts_map[jname] is not None
                        else 0.0
                    )
                    updated = True

            if updated:
                self._last_rx_time = now_sec
                self._last_msg_stamp = now_sec

    def _has_feedback_unlocked(self, now_sec: float) -> bool:
        if self._last_rx_time is None:
            return False
        if any(
            self._positions[name] is None or self._velocities[name] is None
            for name in self.joint_names
        ):
            return False
        return (now_sec - self._last_rx_time) <= self.stale_timeout

    def has_feedback(self) -> bool:
        """Return True only when all tracked joints have fresh, non-stale data."""
        now_sec = self._now_sec()
        with self._lock:
            return self._has_feedback_unlocked(now_sec)

    def age_sec(self):
        """Return seconds elapsed since last valid update, or None if never received."""
        now_sec = self._now_sec()
        with self._lock:
            if self._last_rx_time is None:
                return None
            return max(0.0, now_sec - self._last_rx_time)

    def get_positions(self, as_dict=False):
        """Return joint positions in rad in `joint_names` order, or None if unavailable/stale."""
        now_sec = self._now_sec()
        with self._lock:
            if not self._has_feedback_unlocked(now_sec):
                return None
            if as_dict:
                return {name: self._positions[name] for name in self.joint_names}
            return [self._positions[name] for name in self.joint_names]

    def get_velocities(self, as_dict=False):
        """Return joint velocities in rad/s in `joint_names` order, or None if unavailable/stale."""
        now_sec = self._now_sec()
        with self._lock:
            if not self._has_feedback_unlocked(now_sec):
                return None
            if as_dict:
                return {name: self._velocities[name] for name in self.joint_names}
            return [self._velocities[name] for name in self.joint_names]

    def get_efforts(self, as_dict=False):
        """Return joint efforts in `joint_names` order, or None if unavailable/stale."""
        now_sec = self._now_sec()
        with self._lock:
            if not self._has_feedback_unlocked(now_sec):
                return None
            if as_dict:
                return {name: self._efforts[name] for name in self.joint_names}
            return [self._efforts[name] for name in self.joint_names]

    def get_state(self):
        """Return `(positions, velocities, is_valid)`.
        When invalid (missing or stale), returns `(None, None, False)`.
        """
        now_sec = self._now_sec()
        with self._lock:
            valid = self._has_feedback_unlocked(now_sec)
            if not valid:
                return None, None, False
            pos = [self._positions[name] for name in self.joint_names]
            vel = [self._velocities[name] for name in self.joint_names]
            return pos, vel, True

    def reset_target_tracking(self):
        """Reset error history and hold timer when switching targets."""
        with self._lock:
            self._prev_errors = None
            self._prev_error_time = None
            self._stable_since = None

    def _normalize_targets(self, target_positions):
        if isinstance(target_positions, dict):
            missing = [name for name in self.joint_names if name not in target_positions]
            if missing:
                raise KeyError("Missing target positions for joints: %s" % missing)
            return [float(target_positions[name]) for name in self.joint_names]

        if len(target_positions) != len(self.joint_names):
            raise ValueError(
                "target_positions length (%d) must match joint_names (%d)"
                % (len(target_positions), len(self.joint_names))
            )
        return [float(val) for val in target_positions]

    def compute_errors(self, target_positions, mode="neg_vel", dt=None):
        """Compute `(errors, error_rates)` in `joint_names` order.
        - `error = target - actual` (rad)
        - `mode='neg_vel'`: `error_rate = -velocity` (rad/s) for static targets
        - `mode='de_dt'`: `error_rate = (error - prev_error) / dt` (rad/s)
        Returns `(None, None)` when feedback is missing or stale.
        """
        targets = self._normalize_targets(target_positions)
        now_sec = self._now_sec()

        with self._lock:
            if not self._has_feedback_unlocked(now_sec):
                return None, None

            errors = []
            error_rates = []

            for idx, name in enumerate(self.joint_names):
                err = targets[idx] - self._positions[name]
                errors.append(err)

                if mode == "de_dt":
                    if (
                        self._prev_errors is not None
                        and len(self._prev_errors) == len(self.joint_names)
                    ):
                        calc_dt = float(dt) if dt is not None else None
                        if calc_dt is None and self._prev_error_time is not None:
                            calc_dt = now_sec - self._prev_error_time
                        if calc_dt is not None and calc_dt > 1e-6:
                            err_rate = (err - self._prev_errors[idx]) / calc_dt
                        else:
                            err_rate = -self._velocities[name]
                    else:
                        err_rate = -self._velocities[name]
                elif mode == "neg_vel":
                    err_rate = -self._velocities[name]
                else:
                    raise ValueError("Unsupported error rate mode: %s" % mode)

                error_rates.append(err_rate)

            self._prev_errors = list(errors)
            self._prev_error_time = now_sec
            return errors, error_rates

    def is_reached(self, target_positions) -> bool:
        """Return True only when:
        1) Feedback is fresh and present for all joints,
        2) Every joint has `|error| <= pos_tolerance` and `|velocity| <= vel_tolerance`,
        3) Condition holds continuously for at least `hold_duration` seconds.
        """
        targets = self._normalize_targets(target_positions)
        now_sec = self._now_sec()

        with self._lock:
            if not self._has_feedback_unlocked(now_sec):
                self._stable_since = None
                return False

            for name, target in zip(self.joint_names, targets):
                err = target - self._positions[name]
                if abs(err) > self.pos_tolerance:
                    self._stable_since = None
                    return False
                if abs(self._velocities[name]) > self.vel_tolerance:
                    self._stable_since = None
                    return False

            if self._stable_since is None:
                self._stable_since = now_sec
                return False

            return (now_sec - self._stable_since) >= self.hold_duration


def _run_standalone_monitor():
    rospy.init_node("joint_feedback_monitor", anonymous=True)
    fb = JointFeedback()
    rate = rospy.Rate(20)
    rospy.loginfo(
        "JointFeedback active | topic=%s | joints=%s | pos_tol=%.4f | vel_tol=%.4f | hold=%.2fs | stale=%.2fs",
        fb.topic,
        fb.joint_names,
        fb.pos_tolerance,
        fb.vel_tolerance,
        fb.hold_duration,
        fb.stale_timeout,
    )

    while not rospy.is_shutdown():
        pos, vel, valid = fb.get_state()
        if valid:
            rospy.loginfo_throttle(
                1.0,
                "Feedback OK | pos=%s rad | vel=%s rad/s",
                [round(p, 3) for p in pos],
                [round(v, 3) for v in vel],
            )
        else:
            rospy.logwarn_throttle(
                2.0,
                "No valid feedback on %s (age=%s)",
                fb.topic,
                fb.age_sec(),
            )
        rate.sleep()


if __name__ == "__main__":
    try:
        _run_standalone_monitor()
    except rospy.ROSInterruptException:
        pass
