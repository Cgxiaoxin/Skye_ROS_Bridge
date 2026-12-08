"""RosBridge unit tests that do not need a live ROS graph."""

import subprocess
import threading
import time
from types import SimpleNamespace

from skye_operator_ui.leader_arms import LeaderArmGate
from skye_operator_ui.ros_bridge import RosBridge, run_leader_arm_gate
from skye_operator_ui.session_state import UiMode


class FakeFuture:
    def __init__(self, done_after: float) -> None:
        self._ready_at = time.monotonic() + done_after
        self.cancelled = False

    def done(self) -> bool:
        return time.monotonic() >= self._ready_at

    def cancel(self) -> None:
        self.cancelled = True


def _bare_bridge() -> RosBridge:
    bridge = object.__new__(RosBridge)
    bridge._ui_mode = None
    bridge._teleop_state = "TELEOP"
    bridge._align_status = "ALIGNED"
    bridge._hitl_mode = "HUMAN"
    bridge._hitl_source = "operator"
    bridge._align_stamp = time.monotonic()
    bridge._control_mode_stamp = time.monotonic()
    bridge._recording_active = True
    bridge._leader_gate = LeaderArmGate()
    bridge._repo_root = "/repo"
    bridge._leader_gate_container = "skye_marvin_m6"
    bridge._leader_gate_image = "marvin-m6-ros2:e5a9d8fd"
    bridge._leader_gate_timeout_s = 15.0
    bridge._robot_profile = None
    bridge._script_runner = lambda *args, **kwargs: (True, "")
    bridge._dispatch_lock = threading.Lock()
    bridge._sync_progress = {"left": None, "right": None}
    return bridge


def test_run_leader_arm_gate_invokes_script_with_robot_profile(monkeypatch):
    calls = []

    def fake_run(argv, **kwargs):
        calls.append((argv, kwargs))
        return subprocess.CompletedProcess(argv, 0, stdout="", stderr="")

    monkeypatch.setattr(subprocess, "run", fake_run)

    ok, reason = run_leader_arm_gate(
        "/repo",
        "left",
        "off",
        container="marvin",
        timeout_s=3.0,
        robot_profile="orin",
    )

    assert ok is True
    assert reason == ""
    argv, kwargs = calls[0]
    assert argv == ["/repo/scripts/leader_arm_gate.sh", "left", "off"]
    assert kwargs["timeout"] == 3.0
    assert kwargs["env"]["ROBOT_PROFILE"] == "orin"


def test_run_leader_arm_gate_sets_robot_profile(monkeypatch):
    captured = []

    def fake_run(argv, **kwargs):
        captured.append(kwargs.get("env", {}))
        return subprocess.CompletedProcess(argv, 0, stdout="", stderr="")

    monkeypatch.setattr(subprocess, "run", fake_run)

    run_leader_arm_gate(
        "/repo",
        "right",
        "on",
        container="unused",
        robot_profile="thor",
    )

    assert captured[0]["ROBOT_PROFILE"] == "thor"


def test_run_leader_arm_gate_returns_error_message(monkeypatch):
    monkeypatch.setattr(
        subprocess,
        "run",
        lambda *args, **kwargs: subprocess.CompletedProcess(
            args[0], 2, stdout="out", stderr="bad"
        ),
    )

    ok, reason = run_leader_arm_gate(
        "/repo",
        "right",
        "on",
        container="marvin",
    )

    assert ok is False
    assert reason == "bad"


def test_run_leader_arm_gate_timeout_returns_false(monkeypatch):
    def fake_run(*args, **kwargs):
        raise subprocess.TimeoutExpired(cmd=args[0], timeout=kwargs["timeout"])

    monkeypatch.setattr(subprocess, "run", fake_run)

    ok, reason = run_leader_arm_gate(
        "/repo",
        "left",
        "on",
        container="marvin",
        timeout_s=1.5,
    )

    assert ok is False
    assert "超时" in reason


def test_run_leader_arm_gate_missing_script_returns_false(monkeypatch):
    def fake_run(*args, **kwargs):
        raise FileNotFoundError(2, "No such file or directory", args[0][0])

    monkeypatch.setattr(subprocess, "run", fake_run)

    ok, reason = run_leader_arm_gate(
        "/repo",
        "right",
        "off",
        container="marvin",
    )

    assert ok is False
    assert "找不到" in reason


def test_await_future_returns_true_when_future_completes():
    future = FakeFuture(done_after=0.02)
    assert RosBridge._await_future(future, 1.0) is True


def test_await_future_times_out():
    future = FakeFuture(done_after=10.0)
    start = time.monotonic()
    assert RosBridge._await_future(future, 0.05) is False
    assert time.monotonic() - start < 1.0


def test_ingest_sync_progress_parses_and_stores():
    import json

    bridge = _bare_bridge()
    payload = {
        "side": "right",
        "text": "[right] HOLD_SETTLING：6/8 轴当前达标\n[right] J1: |position error|=0.2 rad > 0.16 rad",
        "outcome": "active",
        "stamp_s": 42.0,
    }
    bridge._ingest_sync_progress(json.dumps(payload, ensure_ascii=False))
    assert bridge._sync_progress["right"]["within"] == 6
    assert bridge._sync_progress["right"]["side"] == "right"


def test_clear_session_cache_drops_sync_progress():
    bridge = _bare_bridge()
    bridge._sync_progress = {"left": {"side": "left"}, "right": {"side": "right"}}
    bridge.clear_session_cache()
    assert bridge._sync_progress == {"left": None, "right": None}


def test_clear_session_cache_resets_latched_state():
    bridge = _bare_bridge()
    bridge.clear_session_cache()

    assert bridge._teleop_state is None
    assert bridge._align_status is None
    assert bridge._hitl_mode is None
    assert bridge._hitl_source is None
    assert bridge._align_stamp is None
    assert bridge._control_mode_stamp is None
    assert bridge._recording_active is False


def test_set_session_mode_none_clears_cache():
    bridge = _bare_bridge()
    bridge.set_session_profile("thor")
    bridge.set_session_mode(None)
    assert bridge._teleop_state is None
    assert bridge._recording_active is False
    assert bridge._robot_profile is None


def test_stop_recorder_if_active_noop_when_not_recording():
    bridge = _bare_bridge()
    bridge._recording_active = False
    calls = []
    bridge.dispatch = lambda op: calls.append(op) or (True, "")

    assert bridge.stop_recorder_if_active() == (True, "")
    assert calls == []


def test_stop_recorder_if_active_dispatches_stop():
    bridge = _bare_bridge()
    calls = []
    bridge.dispatch = lambda op: (calls.append(op), (True, ""))[1]

    ok, _ = bridge.stop_recorder_if_active()
    assert ok is True
    assert calls == ["recorder_stop"]


def test_stop_recorder_if_active_swallows_errors():
    bridge = _bare_bridge()

    def boom(op):
        raise RuntimeError("no service")

    bridge.dispatch = boom
    ok, reason = bridge.stop_recorder_if_active()
    assert ok is False
    assert "no service" in reason


def test_dispatch_leader_gate_publishes_and_updates_bookkeeping():
    bridge = _bare_bridge()
    bridge._ui_mode = UiMode.teleop_record
    published = []

    def publish_gate(topic, data):
        published.append((topic, data))
        return True, ""

    bridge._publish_leader_gate = publish_gate

    ok, reason = bridge.dispatch("leader_left_off")

    assert ok is True
    assert reason == ""
    assert published == [("/mode/left/leader_gate", "off")]
    assert bridge._leader_gate.snapshot()["left_enabled"] is False


def test_dispatch_leader_gate_failure_does_not_flip_gate():
    bridge = _bare_bridge()
    bridge._ui_mode = UiMode.teleop_record
    bridge._publish_leader_gate = lambda *args, **kwargs: (False, "gate publish failed")

    ok, reason = bridge.dispatch("leader_right_off")

    assert ok is False
    assert reason == "gate publish failed"
    assert bridge._leader_gate.snapshot()["right_enabled"] is True


def test_dispatch_rejects_nested_command_while_gate_in_flight():
    bridge = _bare_bridge()
    bridge._ui_mode = UiMode.teleop_record
    nested_result = None

    def publish_gate(topic, data):
        nonlocal nested_result
        nested_result = bridge.dispatch("switch_stop")
        return True, ""

    bridge._publish_leader_gate = publish_gate

    ok, reason = bridge.dispatch("leader_left_off")

    assert ok is True
    assert reason == ""
    assert nested_result == (False, "命令正在执行，请稍候")


def test_dispatch_align_start_uses_gate_payload_and_rejects_none():
    bridge = _bare_bridge()
    bridge._ui_mode = UiMode.teleop_record
    published = []
    bridge._publish_string = lambda topic, data: published.append((topic, data)) or (True, "")

    bridge._leader_gate.set_enabled("right", False)
    assert bridge.dispatch("align_start") == (True, "")
    assert published == [("/mode/align_follower", "align_follower_left")]

    bridge._leader_gate.set_enabled("left", False)
    ok, reason = bridge.dispatch("align_start")
    assert ok is False
    assert "两侧小臂已关闭" in reason
    assert published == [("/mode/align_follower", "align_follower_left")]


def test_dispatch_view_goto_requires_point_and_publishes():
    from skye_operator_ui.ros_bridge import dispatch_plan

    assert dispatch_plan("view_goto", UiMode.teleop_record) is None
    assert dispatch_plan(
        "view_goto", UiMode.teleop_record, view_point="point2"
    ) == ("string", "/mode/view_goto", "point2")

    bridge = _bare_bridge()
    bridge._ui_mode = UiMode.teleop_record
    published = []
    bridge._publish_string = lambda topic, data: published.append((topic, data)) or (
        True,
        "",
    )
    ok, reason = bridge.dispatch("view_goto")
    assert ok is False
    assert "point" in reason
    assert bridge.dispatch("view_goto", point="point1") == (True, "")
    assert published == [("/mode/view_goto", "point1")]


def test_dispatch_switch_sync_does_not_lock_until_teleop_state():
    bridge = _bare_bridge()
    bridge._ui_mode = UiMode.teleop_record
    bridge._publish_string = lambda topic, data: (True, "")

    assert bridge.dispatch("switch_sync") == (True, "")
    # Failed preflight leaves IDLE — operator must still be able to 关左臂.
    assert bridge._leader_gate.snapshot()["locked"] is False

    bridge._teleop_state_callback(SimpleNamespace(data="SYNCED"))
    assert bridge._leader_gate.snapshot()["locked"] is True


def test_health_teleop_requires_joints_and_state():
    bridge = object.__new__(RosBridge)
    bridge._joint_states_stamp = None
    bridge._teleop_state = None
    assert bridge.health("teleop") is False
    bridge._teleop_state = "IDLE"
    assert bridge.health("teleop") is False
    bridge._joint_states_stamp = time.monotonic()
    assert bridge.health("teleop") is True
    assert bridge.health("marvin") is True


def test_health_map_exposes_teleop_and_marvin_alias():
    bridge = _bare_bridge()
    bridge._joint_states_stamp = time.monotonic()
    health = bridge._health_map()
    assert "teleop" in health
    assert health["teleop"] is True
    assert health["marvin"] == health["teleop"]
