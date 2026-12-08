class FakeBridge:
    def mailbox(self):
        return {
            "teleop_state": "SYNCED",
            "align_status": "IDLE",
            "hitl_mode": None,
            "hitl_source": None,
            "left_joints": [0.0] * 7,
            "right_joints": [0.0] * 7,
            "left_gripper": 0.0,
            "right_gripper": 0.0,
            "health": {"driver": True},
            "recording_active": False,
        }


def test_snapshot_contains_hint_and_session(monkeypatch):
    from skye_operator_ui.snapshot import SnapshotBuilder
    from skye_operator_ui.session_state import SessionLogic, UiMode

    logic = SessionLogic()
    logic.begin_start("thor", UiMode.teleop_record)
    logic.precheck_ok()
    logic.mark_ready()

    class FakeSup:
        def snapshot_fields(self):
            return {
                "state": logic.state().name,
                "profile": "thor",
                "mode": "teleop_record",
                "step": None,
            }

    FakeSup.logic = logic

    snap = SnapshotBuilder().build(FakeSup(), FakeBridge(), pending_op=None)
    assert snap["session"]["profile"] == "thor"
    assert "next_hint" in snap
    assert snap["teleop"]["state"] == "SYNCED"
    assert snap["sync_coach"]["visible"] is False


def test_snapshot_includes_sync_coach_when_syncing():
    from skye_operator_ui.snapshot import SnapshotBuilder
    from skye_operator_ui.session_state import SessionLogic, UiMode

    logic = SessionLogic()
    logic.begin_start("orin", UiMode.teleop_record)
    logic.precheck_ok()
    logic.mark_ready()

    class FakeSup:
        cfg = {}

        def snapshot_fields(self):
            return {
                "state": logic.state().name,
                "profile": "orin",
                "mode": "teleop_record",
                "step": None,
            }

    class Bridge:
        def mailbox(self):
            return {
                "teleop_state": "TELEOP_SYNCING",
                "align_status": None,
                "hitl_mode": None,
                "hitl_source": None,
                "left_joints": [],
                "right_joints": [],
                "left_gripper": None,
                "right_gripper": None,
                "health": {},
                "recording_active": False,
                "leader_arms": {
                    "left_enabled": True,
                    "right_enabled": True,
                    "locked": False,
                },
                "sync_progress_left": {
                    "side": "left",
                    "mode": "HOLD_SETTLING",
                    "within": 8,
                    "total": 8,
                    "blockers": [],
                    "settling": {"current_s": 0.1, "need_s": 0.25},
                    "outcome": "active",
                    "stamp_s": __import__("time").time(),
                    "raw_text": "",
                    "parse_ok": True,
                },
                "sync_progress_right": None,
            }

    FakeSup.logic = logic
    snap = SnapshotBuilder().build(FakeSup(), Bridge(), pending_op=None)
    assert snap["sync_coach"]["visible"] is True
    assert snap["sync_coach"]["left"]["within"] == 8


def test_snapshot_exposes_leader_arms_and_feature_flag():
    from skye_operator_ui.snapshot import SnapshotBuilder
    from skye_operator_ui.session_state import SessionLogic, UiMode

    logic = SessionLogic()
    logic.begin_start("thor", UiMode.teleop_record)
    logic.precheck_ok()
    logic.mark_ready()

    class FakeSup:
        cfg = {"features": {"leader_arm_gate": False}}

        def snapshot_fields(self):
            return {
                "state": logic.state().name,
                "profile": "thor",
                "mode": "teleop_record",
                "step": None,
            }

    class BridgeWithGate(FakeBridge):
        def mailbox(self):
            data = super().mailbox()
            data["leader_arms"] = {
                "left_enabled": False,
                "right_enabled": True,
                "locked": True,
            }
            return data

    FakeSup.logic = logic
    snap = SnapshotBuilder().build(FakeSup(), BridgeWithGate(), pending_op=None)

    assert snap["leader_arms"] == {
        "left_enabled": False,
        "right_enabled": True,
        "locked": True,
    }
    assert snap["features"]["leader_arm_gate"] is False


def test_snapshot_defaults_leader_gate_on_when_missing_from_mailbox_and_cfg():
    from pathlib import Path

    from skye_operator_ui.snapshot import SnapshotBuilder
    from skye_operator_ui.session_state import SessionLogic, UiMode

    logic = SessionLogic()
    logic.begin_start("thor", UiMode.teleop_record)
    logic.precheck_ok()
    logic.mark_ready()

    class FakeSup:
        cfg = {}
        repo_root = str(Path(__file__).resolve().parents[4])

        def snapshot_fields(self):
            return {
                "state": logic.state().name,
                "profile": "thor",
                "mode": "teleop_record",
                "step": None,
            }

    FakeSup.logic = logic
    snap = SnapshotBuilder().build(FakeSup(), FakeBridge(), pending_op=None)

    assert snap["leader_arms"] == {
        "left_enabled": True,
        "right_enabled": True,
        "locked": False,
    }
    assert snap["features"]["leader_arm_gate"] is True
    assert "view_waypoints" in snap
    assert snap["view_waypoints"]["side"] is None
    assert snap["view_waypoints"]["points"] == []


def test_snapshot_view_waypoints_lists_points_for_gated_side():
    from pathlib import Path

    from skye_operator_ui.snapshot import SnapshotBuilder
    from skye_operator_ui.session_state import SessionLogic, UiMode

    logic = SessionLogic()
    logic.begin_start("thor", UiMode.teleop_record)
    logic.precheck_ok()
    logic.mark_ready()

    class Bridge:
        def mailbox(self):
            data = FakeBridge().mailbox()
            data["leader_arms"] = {
                "left_enabled": False,
                "right_enabled": True,
                "locked": True,
            }
            data["view_waypoint_status"] = {
                "state": "IDLE",
                "side": None,
                "point": None,
            }
            return data

    class FakeSup:
        cfg = {}
        repo_root = str(Path(__file__).resolve().parents[4])

        def snapshot_fields(self):
            return {
                "state": logic.state().name,
                "profile": "thor",
                "mode": "teleop_record",
                "step": None,
            }

    FakeSup.logic = logic
    snap = SnapshotBuilder().build(FakeSup(), Bridge(), pending_op=None)
    assert snap["view_waypoints"]["side"] == "left"
    assert snap["view_waypoints"]["points"] == ["point1", "point2", "point3"]


def test_dispatch_plan_mode_and_recorder_routing():
    from skye_operator_ui.ros_bridge import dispatch_plan
    from skye_operator_ui.session_state import UiMode

    assert dispatch_plan("switch_sync", UiMode.teleop_record) == (
        "string",
        "/mode/switch_sync",
        "switch_sync",
    )
    assert dispatch_plan("recorder_start", UiMode.teleop_record) == (
        "trigger",
        "/skye/data_recorder/start",
        "",
    )
    assert dispatch_plan("recorder_start", UiMode.dagger) == (
        "trigger",
        "/skye/recorder/start",
        "",
    )
    assert dispatch_plan("joint_control", UiMode.teleop_record) is None


def test_dispatch_plan_align_right():
    from skye_operator_ui.ros_bridge import dispatch_plan
    from skye_operator_ui.session_state import UiMode

    plan = dispatch_plan(
        "align_start", UiMode.teleop_record, align_payload="align_follower_right"
    )
    assert plan == ("string", "/mode/align_follower", "align_follower_right")


def test_dispatch_plan_leader_gate():
    from skye_operator_ui.ros_bridge import dispatch_plan
    from skye_operator_ui.session_state import UiMode

    assert dispatch_plan("leader_left_off", UiMode.teleop_record) == (
        "leader_gate",
        "left|/mode/left/leader_gate",
        "off",
    )


def test_robot_state_cached_in_mailbox():
    from skye_operator_ui.leader_arms import LeaderArmGate
    from skye_operator_ui.ros_bridge import RosBridge

    bridge = object.__new__(RosBridge)
    bridge._teleop_state = None
    bridge._align_status = None
    bridge._hitl_mode = None
    bridge._hitl_source = None
    bridge._left_joints = []
    bridge._right_joints = []
    bridge._left_gripper = None
    bridge._right_gripper = None
    bridge._robot_state = None
    bridge._recording_active = False
    bridge._joint_states_stamp = None
    bridge._align_stamp = None
    bridge._control_mode_stamp = None
    bridge._ui_mode = None
    bridge._leader_gate = LeaderArmGate()
    bridge._sync_progress = {"left": None, "right": None}

    class FakeMsg:
        data = [1, 2]

    bridge._robot_state_callback(FakeMsg())
    assert bridge.mailbox()["robot_state"] == [1, 2]
