#!/usr/bin/env python3
"""Slow absolute goto for the soft-gated view-arm follower (teleop companion)."""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path
from typing import Any, Optional, Sequence

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import JointState
from skye_robot_driver.srv import SetMotionRates
from std_msgs.msg import String

from skye_follower_align.align_logic import AlignPhase, AlignSession, DOF
from skye_follower_align.view_waypoints import (
    ViewWaypointsError,
    gated_view_side,
    load_view_waypoints,
    pose_rad,
)

DEFAULT_SIGNS = [1.0] * DOF


def joint_positions(msg: JointState, count: int = DOF) -> Optional[list[float]]:
    if len(msg.position) < count:
        return None
    return [float(v) for v in msg.position[:count]]


class ViewWaypointNode(Node):
    def __init__(self) -> None:
        super().__init__("view_waypoint")

        self.declare_parameter("robot_profile", "thor")
        self.declare_parameter("waypoints_file", "")
        self.declare_parameter("vel_ratio", 8)
        self.declare_parameter("acc_ratio", 8)
        self.declare_parameter("restore_left_vel_ratio", 30)
        self.declare_parameter("restore_left_acc_ratio", 30)
        self.declare_parameter("restore_right_vel_ratio", 30)
        self.declare_parameter("restore_right_acc_ratio", 30)
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("big_freshness_s", 0.5)
        self.declare_parameter("left_joint_signs", DEFAULT_SIGNS)
        self.declare_parameter("right_joint_signs", DEFAULT_SIGNS)

        profile = str(self.get_parameter("robot_profile").value).strip().lower()
        if profile not in ("thor", "orin"):
            raise RuntimeError(f"robot_profile must be thor|orin (got {profile!r})")
        self._profile = profile

        wp_path = str(self.get_parameter("waypoints_file").value).strip()
        if not wp_path:
            share = Path(get_package_share_directory("skye_follower_align"))
            wp_path = str(share / "config" / "view_waypoints.yaml")
        self._cfg = load_view_waypoints(wp_path)

        self._vel = int(self.get_parameter("vel_ratio").value) or int(
            self._cfg["vel_ratio"]
        )
        self._acc = int(self.get_parameter("acc_ratio").value) or int(
            self._cfg["acc_ratio"]
        )
        self._restore_rates = (
            int(self.get_parameter("restore_left_vel_ratio").value),
            int(self.get_parameter("restore_left_acc_ratio").value),
            int(self.get_parameter("restore_right_vel_ratio").value),
            int(self.get_parameter("restore_right_acc_ratio").value),
        )
        self._big_freshness_s = float(self.get_parameter("big_freshness_s").value)
        self._left_signs = [
            float(v) for v in self.get_parameter("left_joint_signs").value
        ]
        self._right_signs = [
            float(v) for v in self.get_parameter("right_joint_signs").value
        ]

        threshold = float(self._cfg["threshold_rad"])
        hold_frames = int(self._cfg["hold_frames"])
        timeout_s = float(self._cfg["timeout_s"])
        self._session = AlignSession(threshold, hold_frames, timeout_s)

        self._left_gate_on = True
        self._right_gate_on = True
        self._target: Optional[list[float]] = None
        self._active_side: Optional[str] = None
        self._active_point: Optional[str] = None
        self._active_signs: list[float] = list(DEFAULT_SIGNS)
        self._streaming = False
        self._status_payload: dict[str, Any] = {
            "state": "IDLE",
            "side": None,
            "point": None,
        }

        self._big_left: Optional[list[float]] = None
        self._big_right: Optional[list[float]] = None
        self._big_at: Optional[float] = None

        cmd_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        gate_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._left_cmd_pub = self.create_publisher(
            JointState, "/gento/left_joint_control_abs", cmd_qos
        )
        self._right_cmd_pub = self.create_publisher(
            JointState, "/gento/right_joint_control_abs", cmd_qos
        )
        self._status_pub = self.create_publisher(
            String, "/view_waypoint/status", status_qos
        )

        self.create_subscription(
            String, "/mode/view_goto", self._goto_callback, 10
        )
        self.create_subscription(
            String, "/mode/view_goto_cancel", self._cancel_callback, 10
        )
        self.create_subscription(
            JointState, "/gento/joint_states", self._big_callback, state_qos
        )
        self.create_subscription(
            String,
            "/mode/left/leader_gate",
            lambda msg: self._gate_callback("left", msg),
            gate_qos,
        )
        self.create_subscription(
            String,
            "/mode/right/leader_gate",
            lambda msg: self._gate_callback("right", msg),
            gate_qos,
        )

        service_cb_group = ReentrantCallbackGroup()
        self._rates_client = self.create_client(
            SetMotionRates,
            "/gento/set_motion_rates",
            callback_group=service_cb_group,
        )

        rate_hz = max(1.0, float(self.get_parameter("rate_hz").value))
        self.create_timer(1.0 / rate_hz, self._timer_callback)
        # Keep /view_waypoint/status fresh for Operator UI playbook health.
        self.create_timer(1.0, self._heartbeat_status)
        self._publish_status("IDLE", force=True)
        self.get_logger().info(
            f"view_waypoint ready profile={self._profile} file={self._cfg['path']}"
        )

    def _heartbeat_status(self) -> None:
        self._publish_status(
            self._status_payload.get("state") or "IDLE",
            side=self._status_payload.get("side"),
            point=self._status_payload.get("point"),
            force=True,
        )

    def _gate_callback(self, side: str, msg: String) -> None:
        on = msg.data.strip().lower() != "off"
        if side == "left":
            self._left_gate_on = on
        else:
            self._right_gate_on = on

    def _big_callback(self, msg: JointState) -> None:
        if len(msg.position) < DOF * 2:
            return
        self._big_left = [float(v) for v in msg.position[:DOF]]
        self._big_right = [float(v) for v in msg.position[DOF : DOF * 2]]
        self._big_at = time.monotonic()

    def _publish_status(
        self,
        state: str,
        *,
        side: Optional[str] = None,
        point: Optional[str] = None,
        force: bool = False,
    ) -> None:
        payload = {
            "state": state,
            "side": side if side is not None else self._active_side,
            "point": point if point is not None else self._active_point,
        }
        changed = payload != self._status_payload
        if not force and not changed:
            return
        self._status_payload = payload
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self._status_pub.publish(msg)
        if changed:
            self.get_logger().info(f"view_waypoint status: {msg.data}")

    def _goto_callback(self, msg: String) -> None:
        point_id = msg.data.strip()
        if not point_id:
            self._reject("empty point id")
            return

        view_side = gated_view_side(self._left_gate_on, self._right_gate_on)
        if view_side is None:
            self._reject("need exactly one soft-gated leader arm")
            return

        try:
            target = pose_rad(self._cfg, self._profile, view_side, point_id)
        except ViewWaypointsError as exc:
            self._reject(str(exc))
            return

        if self._streaming:
            self._stop_motion(restore_rates=True, status=None)

        signs = self._left_signs if view_side == "left" else self._right_signs
        left_vel = self._vel if view_side == "left" else self._restore_rates[0]
        left_acc = self._acc if view_side == "left" else self._restore_rates[1]
        right_vel = self._vel if view_side == "right" else self._restore_rates[2]
        right_acc = self._acc if view_side == "right" else self._restore_rates[3]
        if not self._call_set_motion_rates(left_vel, left_acc, right_vel, right_acc):
            self._reject("failed to set motion rates")
            return

        if not self._session.start():
            self._reject("session busy")
            if not self._call_set_motion_rates(*self._restore_rates):
                self.get_logger().error("failed to restore rates after busy reject")
            return

        self._target = target
        self._active_side = view_side
        self._active_point = point_id
        self._active_signs = signs
        self._streaming = True
        self._publish_status("MOVING", side=view_side, point=point_id)

    def _cancel_callback(self, msg: String) -> None:
        data = msg.data.strip().lower()
        if data and data not in ("view_goto_cancel", "cancel", "1", "true"):
            return
        if self._streaming or self._session.phase == AlignPhase.ALIGNING:
            self._stop_motion(restore_rates=True, status="IDLE")
        else:
            self._publish_status("IDLE", side=None, point=None)

    def _reject(self, reason: str) -> None:
        self.get_logger().warn(f"view_goto rejected: {reason}")
        self._publish_status("REJECTED")

    def _timer_callback(self) -> None:
        if not self._streaming or self._session.phase != AlignPhase.ALIGNING:
            return
        if self._target is None or self._active_side is None:
            return

        if self._big_left is None or self._big_right is None:
            return
        if not self._is_fresh(self._big_at, self._big_freshness_s):
            # Still advance timeout via on_tick with last sample when available.
            pass

        measured = self._big_left if self._active_side == "left" else self._big_right
        pub = (
            self._left_cmd_pub
            if self._active_side == "left"
            else self._right_cmd_pub
        )
        if self._is_fresh(self._big_at, self._big_freshness_s):
            self._publish_abs(pub, self._target)

        phase = self._session.on_tick(self._target, measured, self._active_signs)
        if phase == AlignPhase.ALIGNED:
            self._stop_motion(restore_rates=True, status="ARRIVED")
        elif phase == AlignPhase.TIMEOUT_WARN:
            self._stop_motion(restore_rates=True, status="TIMEOUT")

    def _stop_motion(self, *, restore_rates: bool, status: Optional[str]) -> None:
        self._streaming = False
        self._session.cancel()
        self._target = None
        if restore_rates and not self._call_set_motion_rates(*self._restore_rates):
            self.get_logger().error("failed to restore motion rates")
        if status is not None:
            self._publish_status(status)
        self._active_side = None
        self._active_point = None

    def _publish_abs(self, publisher, positions: Sequence[float]) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position = list(positions)
        publisher.publish(msg)

    def _is_fresh(self, received_at: Optional[float], max_age_s: float) -> bool:
        if received_at is None:
            return False
        return (time.monotonic() - received_at) < max_age_s

    @staticmethod
    def _wait_future(future, timeout_sec: float) -> bool:
        done = threading.Event()

        def _on_done(_fut) -> None:
            done.set()

        future.add_done_callback(_on_done)
        if future.done():
            return True
        return done.wait(timeout=timeout_sec)

    def _call_set_motion_rates(
        self, left_vel: int, left_acc: int, right_vel: int, right_acc: int
    ) -> bool:
        if not self._rates_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("set_motion_rates service unavailable")
            return False
        request = SetMotionRates.Request()
        request.left_vel_ratio = int(left_vel)
        request.left_acc_ratio = int(left_acc)
        request.right_vel_ratio = int(right_vel)
        request.right_acc_ratio = int(right_acc)
        future = self._rates_client.call_async(request)
        if not self._wait_future(future, 5.0):
            self.get_logger().error("set_motion_rates call timed out")
            return False
        response = future.result()
        if response is None or not response.success:
            message = response.message if response else "no response"
            self.get_logger().error(f"set_motion_rates failed: {message}")
            return False
        return True

    def _shutdown_cleanup(self) -> None:
        if not self._streaming and self._session.phase != AlignPhase.ALIGNING:
            return
        self.get_logger().warn("shutdown during view_goto; restoring rates")
        self._streaming = False
        self._session.cancel()
        if not self._call_set_motion_rates(*self._restore_rates):
            self.get_logger().error("failed to restore motion rates on shutdown")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ViewWaypointNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._shutdown_cleanup()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
