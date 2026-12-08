"""ROS2 subscriptions, health probes, and whitelisted command dispatch."""

from __future__ import annotations

import json
import os
import subprocess
import threading
import time
from pathlib import Path
from typing import TYPE_CHECKING, Any, Callable

from skye_operator_ui.commands import validate_op
from skye_operator_ui.leader_arms import LeaderArmGate
from skye_operator_ui.sync_progress_parse import parse_sync_progress_message
from skye_operator_ui.session_state import UiMode

if TYPE_CHECKING:
    from rclpy.node import Node

FRESHNESS_S = 1.0
ALIGN_FRESHNESS_S = 2.0
VIEW_WAYPOINT_FRESHNESS_S = 2.0
TRIGGER_TIMEOUT_S = 2.0
TRIGGER_POLL_S = 0.01
LEADER_GATE_TIMEOUT_S = 15.0
DEFAULT_MARVIN_CONTAINER = "skye_marvin_m6"

_STRING_OPS: dict[str, tuple[str, str]] = {
    "switch_sync": ("/mode/switch_sync", "switch_sync"),
    "switch_teleop": ("/mode/switch_teleop", "switch_teleop"),
    "switch_stop": ("/mode/switch_stop", "switch_stop"),
    "align_cancel": ("/mode/align_cancel", "align_cancel"),
    "view_goto_cancel": ("/mode/view_goto_cancel", "view_goto_cancel"),
    "takeover": ("/skye/intervention_cmd", "takeover"),
    "enter_teleop": ("/skye/intervention_cmd", "enter_teleop"),
    "return": ("/skye/intervention_cmd", "return"),
}

_TRIGGER_OPS: dict[str, str] = {
    "emergency_stop": "/gento/emergency_stop",
    "hold_current": "/gento/hold_current",
    "stop_motion": "/gento/stop_motion",
}

# Soft-gate: publish on the operator_ui ROS node (same domain as teleop).
# Do not shell out to ros2 topic pub — missing-node + wrong DOMAIN used to
# flip UI bookkeeping while the live FACTR node never saw /mode/*/leader_gate.
_LEADER_GATE_OPS: dict[str, tuple[str, str, str]] = {
    "leader_left_off": ("left", "/mode/left/leader_gate", "off"),
    "leader_left_on": ("left", "/mode/left/leader_gate", "on"),
    "leader_right_off": ("right", "/mode/right/leader_gate", "off"),
    "leader_right_on": ("right", "/mode/right/leader_gate", "on"),
}
_LEADER_GATE_PUBLISH_REPEATS = 5
# /mode/*/leader_gate is state, not a one-shot command: view_waypoint
# subscribes with TRANSIENT_LOCAL, so the publisher must offer it too.
_LATCHED_STRING_TOPICS = frozenset(
    {"/mode/left/leader_gate", "/mode/right/leader_gate"}
)

_RECORDER_SERVICES: dict[UiMode, dict[str, str]] = {
    UiMode.teleop_record: {
        "recorder_start": "/skye/data_recorder/start",
        "recorder_stop": "/skye/data_recorder/stop",
    },
    UiMode.dagger: {
        "recorder_start": "/skye/recorder/start",
        "recorder_stop": "/skye/recorder/stop",
    },
}


def dispatch_plan(
    op: str,
    ui_mode: UiMode | None,
    *,
    align_payload: str | None = None,
    view_point: str | None = None,
) -> tuple[str, str, str] | None:
    """Pure dispatch mapping: (kind, target, payload). kind is string|trigger|leader_gate."""
    if op == "align_start":
        return ("string", "/mode/align_follower", align_payload or "align_follower")
    if op == "view_goto":
        point = (view_point or "").strip()
        if not point:
            return None
        return ("string", "/mode/view_goto", point)
    if op in _LEADER_GATE_OPS:
        side, topic, action = _LEADER_GATE_OPS[op]
        # target carries "side|topic" so dispatch can update bookkeeping + publish.
        return ("leader_gate", f"{side}|{topic}", action)
    if op in _STRING_OPS:
        topic, payload = _STRING_OPS[op]
        return ("string", topic, payload)
    if op in _TRIGGER_OPS:
        return ("trigger", _TRIGGER_OPS[op], "")
    if ui_mode is not None and op in _RECORDER_SERVICES.get(ui_mode, {}):
        return ("trigger", _RECORDER_SERVICES[ui_mode][op], "")
    return None


def run_leader_arm_gate(
    repo_root: str,
    side: str,
    action: str,
    *,
    container: str,
    timeout_s: float = LEADER_GATE_TIMEOUT_S,
    image: str | None = None,
    robot_profile: str | None = None,
) -> tuple[bool, str]:
    script = Path(repo_root) / "scripts" / "leader_arm_gate.sh"
    env = os.environ.copy()
    if robot_profile:
        env["ROBOT_PROFILE"] = robot_profile
    elif "ROBOT_PROFILE" not in env:
        env["ROBOT_PROFILE"] = "thor"
    try:
        result = subprocess.run(
            [str(script), side, action],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            env=env,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return False, f"小臂开关超时（{timeout_s}s）"
    except FileNotFoundError:
        return False, f"找不到小臂开关脚本: {script}"
    if result.returncode != 0:
        detail = (result.stderr or result.stdout or "leader_arm_gate failed").strip()
        return False, detail
    return True, ""


class RosBridge:
    """Composable ROS bridge: subscribe to state, dispatch whitelisted ops."""

    def __init__(
        self,
        node: Node,
        *,
        repo_root: str = "",
        cfg: dict[str, Any] | None = None,
        leader_gate: LeaderArmGate | None = None,
        script_runner: Callable[..., tuple[bool, str]] = run_leader_arm_gate,
    ) -> None:
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Int16MultiArray, String

        try:
            from skye_hitl_dagger.msg import ControlMode
        except ImportError:
            ControlMode = None  # type: ignore[misc, assignment]

        self._node = node
        self._ui_mode: UiMode | None = None
        self._robot_profile: str | None = None
        self._cb_group = ReentrantCallbackGroup()
        self._repo_root = repo_root
        self._leader_gate = leader_gate or LeaderArmGate()
        teardown_cfg = (cfg or {}).get("teardown") or {}
        self._leader_gate_container = str(
            teardown_cfg.get("marvin_container_name", DEFAULT_MARVIN_CONTAINER)
        )
        self._leader_gate_image = str(
            teardown_cfg.get("marvin_image") or "marvin-m6-ros2:e5a9d8fd"
        )
        self._leader_gate_timeout_s = LEADER_GATE_TIMEOUT_S
        self._script_runner = script_runner
        self._dispatch_lock = threading.Lock()

        self._joint_states_stamp: float | None = None
        self._align_stamp: float | None = None
        self._control_mode_stamp: float | None = None
        self._teleop_state: str | None = None
        self._align_status: str | None = None
        self._view_waypoint_status: dict[str, Any] | None = None
        self._view_waypoint_stamp: float | None = None
        self._hitl_mode: str | None = None
        self._hitl_source: str | None = None
        self._left_joints: list[float] = []
        self._right_joints: list[float] = []
        self._left_gripper: float | None = None
        self._right_gripper: float | None = None
        self._robot_state: list[int] | None = None
        self._recording_active = False
        self._sync_progress: dict[str, Any] = {"left": None, "right": None}

        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        teleop_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        progress_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        node.create_subscription(
            JointState,
            "/gento/joint_states",
            self._joint_states_callback,
            state_qos,
            callback_group=self._cb_group,
        )
        node.create_subscription(
            Int16MultiArray,
            "/gento/robot_state",
            self._robot_state_callback,
            state_qos,
            callback_group=self._cb_group,
        )
        node.create_subscription(
            JointState,
            "/left_gripper/state",
            lambda msg: self._gripper_callback(msg, "left"),
            state_qos,
            callback_group=self._cb_group,
        )
        node.create_subscription(
            JointState,
            "/right_gripper/state",
            lambda msg: self._gripper_callback(msg, "right"),
            state_qos,
            callback_group=self._cb_group,
        )
        node.create_subscription(
            String,
            "/teleop/state",
            self._teleop_state_callback,
            teleop_qos,
            callback_group=self._cb_group,
        )
        node.create_subscription(
            String,
            "/align/status",
            self._align_status_callback,
            teleop_qos,
            callback_group=self._cb_group,
        )
        node.create_subscription(
            String,
            "/view_waypoint/status",
            self._view_waypoint_status_callback,
            teleop_qos,
            callback_group=self._cb_group,
        )
        for side in ("left", "right"):
            node.create_subscription(
                String,
                f"/leader_arm/{side}/sync_progress",
                self._sync_progress_callback,
                progress_qos,
                callback_group=self._cb_group,
            )
        if ControlMode is not None:
            node.create_subscription(
                ControlMode,
                "/skye/control_mode",
                self._control_mode_callback,
                state_qos,
                callback_group=self._cb_group,
            )

        self._string_publishers: dict[str, Any] = {}
        self._trigger_clients: dict[str, Any] = {}

    def set_session_mode(self, mode: UiMode | None) -> None:
        self._ui_mode = mode
        if mode is None:
            self._robot_profile = None
            self.clear_session_cache()

    def set_session_profile(self, profile: str | None) -> None:
        self._robot_profile = profile

    def clear_session_cache(self) -> None:
        """Drop latched session state so a stopped session shows no stale values."""
        self._teleop_state = None
        self._align_status = None
        self._view_waypoint_status = None
        self._view_waypoint_stamp = None
        self._hitl_mode = None
        self._hitl_source = None
        self._align_stamp = None
        self._control_mode_stamp = None
        self._recording_active = False
        self._sync_progress = {"left": None, "right": None}

    def recording_active(self) -> bool:
        return self._recording_active

    def stop_recorder_if_active(self) -> tuple[bool, str]:
        """Best-effort recorder stop; safe to call during teardown or degrade."""
        if not self._recording_active:
            return True, ""
        try:
            return self.dispatch("recorder_stop")
        except Exception as exc:  # noqa: BLE001 - teardown must never raise
            return False, str(exc)

    def available(self) -> bool:
        import rclpy

        return self._node is not None and rclpy.ok()

    def mailbox(self) -> dict[str, Any]:
        return {
            "teleop_state": self._teleop_state,
            "align_status": self._align_status,
            "view_waypoint_status": getattr(self, "_view_waypoint_status", None),
            "hitl_mode": self._hitl_mode,
            "hitl_source": self._hitl_source,
            "left_joints": list(self._left_joints),
            "right_joints": list(self._right_joints),
            "left_gripper": self._left_gripper,
            "right_gripper": self._right_gripper,
            "robot_state": list(self._robot_state) if self._robot_state is not None else None,
            "health": self._health_map(),
            "recording_active": self._recording_active,
            "leader_arms": self._leader_gate.snapshot(),
            "sync_progress_left": self._sync_progress.get("left"),
            "sync_progress_right": self._sync_progress.get("right"),
            "robot_profile": getattr(self, "_robot_profile", None),
        }

    def health(self, key: str) -> bool:
        if key == "driver":
            return self._is_fresh(self._joint_states_stamp, FRESHNESS_S)
        if key == "align":
            return self._align_status is not None and self._is_fresh(
                self._align_stamp, ALIGN_FRESHNESS_S
            )
        if key == "view_waypoint":
            status = getattr(self, "_view_waypoint_status", None)
            stamp = getattr(self, "_view_waypoint_stamp", None)
            return status is not None and self._is_fresh(
                stamp, VIEW_WAYPOINT_FRESHNESS_S
            )
        if key == "arbiter":
            return self._is_fresh(self._control_mode_stamp, FRESHNESS_S)
        if key in ("teleop", "marvin"):
            return (
                self._teleop_state is not None
                and self._is_fresh(self._joint_states_stamp, FRESHNESS_S)
            )
        if key == "recorder":
            return self._service_ready(self._recorder_service_name())
        if key == "policy":
            return self._is_fresh(self._control_mode_stamp, FRESHNESS_S)
        return False

    def dispatch(self, op: str, *, point: str | None = None) -> tuple[bool, str]:
        if not validate_op(op):
            return False, "未知命令，已拒绝"

        if not self._dispatch_lock.acquire(blocking=False):
            return False, "命令正在执行，请稍候"
        try:
            align_payload = None
            if op == "align_start":
                align_payload = self._leader_gate.align_payload()
                if align_payload is None:
                    return False, "两侧小臂已关闭，无法对齐"
            if op == "view_goto" and not (point or "").strip():
                return False, "缺少视野点位名称（point）"

            plan = dispatch_plan(
                op,
                self._ui_mode,
                align_payload=align_payload,
                view_point=point,
            )
            if plan is None:
                return False, "命令当前不可用"

            kind, target, payload = plan
            if kind == "string":
                # Lock only when teleop actually enters SYNCING/SYNCED/TELEOP
                # (see note_teleop_state). Locking on mere switch_sync publish
                # froze 关左/右臂 after a failed preflight while left kept syncing.
                return self._publish_string(target, payload)
            if kind == "trigger":
                return self._call_trigger(target, op)
            if kind == "leader_gate":
                if self._leader_gate.snapshot().get("locked"):
                    return False, "已锁定，无法开关小臂"
                side, topic = target.split("|", 1)
                ok, reason = self._publish_leader_gate(topic, payload)
                if not ok:
                    return ok, reason
                if not self._leader_gate.set_enabled(side, payload == "on"):
                    return False, "已锁定，无法开关小臂"
                return True, ""
            return False, "内部错误：未知派发类型"
        finally:
            self._dispatch_lock.release()

    def _health_map(self) -> dict[str, bool]:
        return {
            "driver": self.health("driver"),
            "align": self.health("align"),
            "view_waypoint": self.health("view_waypoint"),
            "arbiter": self.health("arbiter"),
            "teleop": self.health("teleop"),
            "marvin": self.health("marvin"),
            "recorder": self.health("recorder"),
            "policy": self.health("policy"),
        }

    def _recorder_service_name(self) -> str | None:
        if self._ui_mode is None:
            return None
        services = _RECORDER_SERVICES.get(self._ui_mode)
        if not services:
            return None
        return services["recorder_start"]

    def _is_fresh(self, stamp: float | None, max_age_s: float) -> bool:
        if stamp is None:
            return False
        return (time.monotonic() - stamp) <= max_age_s

    def _touch_stamp(self, msg: Any) -> float:
        stamp = time.monotonic()
        header = getattr(msg, "header", None)
        if header is not None and hasattr(header, "stamp"):
            ros_stamp = header.stamp
            if hasattr(ros_stamp, "sec"):
                if ros_stamp.sec or ros_stamp.nanosec:
                    return time.monotonic()
        return stamp

    def _joint_states_callback(self, msg: Any) -> None:
        self._joint_states_stamp = self._touch_stamp(msg)
        positions = list(msg.position)
        if len(positions) >= 14:
            self._left_joints = positions[:7]
            self._right_joints = positions[7:14]
        elif len(positions) >= 7:
            self._left_joints = positions[:7]

    def _robot_state_callback(self, msg: Any) -> None:
        self._robot_state = list(msg.data)

    def _gripper_callback(self, msg: Any, side: str) -> None:
        if msg.position:
            if side == "left":
                self._left_gripper = float(msg.position[0])
            else:
                self._right_gripper = float(msg.position[0])

    def _teleop_state_callback(self, msg: Any) -> None:
        raw = msg.data if isinstance(msg.data, str) else str(msg.data)
        state = raw.strip()
        self._teleop_state = state or None
        self._leader_gate.note_teleop_state(self._teleop_state)

    def _align_status_callback(self, msg: Any) -> None:
        self._align_status = msg.data
        self._align_stamp = time.monotonic()

    def _view_waypoint_status_callback(self, msg: Any) -> None:
        raw = msg.data if isinstance(msg.data, str) else str(msg.data)
        try:
            payload = json.loads(raw)
        except (TypeError, ValueError, json.JSONDecodeError):
            payload = {"state": raw.strip() or None, "side": None, "point": None}
        if not isinstance(payload, dict):
            payload = {"state": str(payload), "side": None, "point": None}
        self._view_waypoint_status = {
            "state": payload.get("state"),
            "side": payload.get("side"),
            "point": payload.get("point"),
        }
        self._view_waypoint_stamp = time.monotonic()

    def _sync_progress_callback(self, msg: Any) -> None:
        self._ingest_sync_progress(msg.data)

    def _ingest_sync_progress(self, data: str) -> None:
        try:
            payload = json.loads(data)
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        if not isinstance(payload, dict):
            return
        parsed = parse_sync_progress_message(payload)
        side = parsed.get("side")
        if side not in ("left", "right"):
            return
        self._sync_progress[side] = parsed

    def _control_mode_callback(self, msg: Any) -> None:
        self._control_mode_stamp = self._touch_stamp(msg)
        self._hitl_mode = msg.mode
        self._hitl_source = msg.source

    def _get_string_publisher(self, topic: str) -> Any:
        if topic not in self._string_publishers:
            from rclpy.qos import (
                DurabilityPolicy,
                HistoryPolicy,
                QoSProfile,
                ReliabilityPolicy,
            )
            from std_msgs.msg import String

            # VOLATILE matches skye_factr_teleop event_qos(); latched topics
            # additionally satisfy TRANSIENT_LOCAL subscribers (view_waypoint)
            # while staying compatible with the VOLATILE FACTR subscriber.
            durability = (
                DurabilityPolicy.TRANSIENT_LOCAL
                if topic in _LATCHED_STRING_TOPICS
                else DurabilityPolicy.VOLATILE
            )
            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=durability,
            )
            self._string_publishers[topic] = self._node.create_publisher(
                String, topic, qos
            )
        return self._string_publishers[topic]

    def _publish_leader_gate(self, topic: str, data: str) -> tuple[bool, str]:
        """Repeat VOLATILE pubs so the live FACTR node is likely to see one."""
        from std_msgs.msg import String

        pub = self._get_string_publisher(topic)
        msg = String()
        msg.data = data
        for _ in range(_LEADER_GATE_PUBLISH_REPEATS):
            pub.publish(msg)
            time.sleep(0.02)
        return True, ""

    def _get_trigger_client(self, service: str) -> Any:
        if service not in self._trigger_clients:
            from std_srvs.srv import Trigger

            self._trigger_clients[service] = self._node.create_client(
                Trigger, service, callback_group=self._cb_group
            )
        return self._trigger_clients[service]

    def _publish_string(self, topic: str, data: str) -> tuple[bool, str]:
        from std_msgs.msg import String

        pub = self._get_string_publisher(topic)
        msg = String()
        msg.data = data
        pub.publish(msg)
        return True, ""

    def _call_trigger(self, service: str, op: str) -> tuple[bool, str]:
        client = self._get_trigger_client(service)
        if not client.service_is_ready():
            if not client.wait_for_service(timeout_sec=0.5):
                return False, f"服务不可用：{service}"

        from std_srvs.srv import Trigger

        # The node is owned by a MultiThreadedExecutor spinning in its own thread;
        # spinning it here would steal callbacks from that executor, so just poll.
        future = client.call_async(Trigger.Request())
        if not self._await_future(future, TRIGGER_TIMEOUT_S):
            future.cancel()
            return False, f"服务调用超时：{service}"

        result = future.result()
        if result is None:
            return False, f"服务调用失败：{service}"
        if not result.success:
            message = result.message or "服务返回失败"
            return False, message

        if op in ("recorder_start", "recorder_stop"):
            self._recording_active = op == "recorder_start"
        return True, result.message or ""

    @staticmethod
    def _await_future(future: Any, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while not future.done():
            if time.monotonic() >= deadline:
                return False
            time.sleep(TRIGGER_POLL_S)
        return True

    def _service_ready(self, service: str | None) -> bool:
        if not service:
            return False
        client = self._get_trigger_client(service)
        return client.service_is_ready()
