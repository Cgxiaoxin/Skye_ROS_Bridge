from skye_operator_ui.commands import ALLOWED_OPS, command_allowed, validate_op
from skye_operator_ui.session_state import SessionLogic, SessionState, UiMode


def test_allowed_ops_exact_set():
    assert ALLOWED_OPS == frozenset(
        {
            "switch_sync",
            "switch_teleop",
            "switch_stop",
            "align_start",
            "align_cancel",
            "view_goto",
            "view_goto_cancel",
            "recorder_start",
            "recorder_stop",
            "takeover",
            "enter_teleop",
            "return",
            "emergency_stop",
            "hold_current",
            "stop_motion",
            "leader_left_off",
            "leader_left_on",
            "leader_right_off",
            "leader_right_on",
        }
    )


def test_unknown_op_rejected():
    assert not validate_op("joint_control")
    assert validate_op("emergency_stop")


def test_return_only_in_human():
    s = SessionLogic()
    s.begin_start("thor", UiMode.dagger)
    s.precheck_ok()
    s.mark_ready()
    ok, _ = command_allowed(
        op="return",
        session=s,
        teleop_state=None,
        hitl_mode="AUTONOMOUS",
        align_status=None,
    )
    assert not ok
    ok, _ = command_allowed(
        op="return",
        session=s,
        teleop_state=None,
        hitl_mode="HUMAN",
        align_status=None,
    )
    assert ok


def test_enter_teleop_requires_handover_synced():
    s = SessionLogic()
    s.begin_start("thor", UiMode.dagger)
    s.precheck_ok()
    s.mark_ready()
    ok, _ = command_allowed(
        op="takeover",
        session=s,
        teleop_state=None,
        hitl_mode="HUMAN",
        align_status=None,
    )
    assert not ok
    ok, _ = command_allowed(
        op="takeover",
        session=s,
        teleop_state=None,
        hitl_mode="AUTONOMOUS",
        align_status=None,
    )
    assert ok
    ok, _ = command_allowed(
        op="enter_teleop",
        session=s,
        teleop_state="SYNCED",
        hitl_mode="AUTONOMOUS",
        align_status=None,
    )
    assert not ok
    ok, _ = command_allowed(
        op="enter_teleop",
        session=s,
        teleop_state="TELEOP_SYNCING",
        hitl_mode="HANDOVER_SYNC",
        align_status=None,
    )
    assert not ok
    ok, _ = command_allowed(
        op="enter_teleop",
        session=s,
        teleop_state="SYNCED",
        hitl_mode="HANDOVER_SYNC",
        align_status=None,
    )
    assert ok


def test_return_allowed_during_handover_sync():
    s = SessionLogic()
    s.begin_start("thor", UiMode.dagger)
    s.precheck_ok()
    s.mark_ready()
    ok, _ = command_allowed(
        op="return",
        session=s,
        teleop_state="SYNCED",
        hitl_mode="HANDOVER_SYNC",
        align_status=None,
    )
    assert ok


def test_emergency_stop_allowed_even_in_idle():
    s = SessionLogic()
    ok, reason = command_allowed(
        op="emergency_stop",
        session=s,
        teleop_state=None,
        hitl_mode=None,
        align_status=None,
    )
    assert ok
    assert reason == ""
    s.begin_start("thor", UiMode.teleop_record)
    ok, reason = command_allowed(
        op="emergency_stop",
        session=s,
        teleop_state=None,
        hitl_mode=None,
        align_status=None,
    )
    assert ok
    assert reason == ""


def test_switch_teleop_requires_synced_only():
    s = SessionLogic()
    s.begin_start("thor", UiMode.teleop_record)
    s.precheck_ok()
    s.mark_ready()
    ok, reason = command_allowed(
        op="switch_teleop",
        session=s,
        teleop_state="IDLE",
        hitl_mode=None,
        align_status="IDLE",
    )
    assert not ok
    assert "SYNCED" in reason
    ok, _ = command_allowed(
        op="switch_teleop",
        session=s,
        teleop_state="SYNCED",
        hitl_mode=None,
        align_status="IDLE",
    )
    assert ok
    ok, _ = command_allowed(
        op="switch_teleop",
        session=s,
        teleop_state="IDLE",
        hitl_mode=None,
        align_status="ALIGNED",
    )
    assert not ok


def test_teleop_ops_rejected_in_dagger_mode():
    s = SessionLogic()
    s.begin_start("thor", UiMode.dagger)
    s.precheck_ok()
    s.mark_ready()
    ok, _ = command_allowed(
        op="switch_sync",
        session=s,
        teleop_state="SYNCED",
        hitl_mode="AUTONOMOUS",
        align_status=None,
    )
    assert not ok


def test_commands_rejected_before_ready():
    s = SessionLogic()
    s.begin_start("thor", UiMode.teleop_record)
    ok, _ = command_allowed(
        op="switch_sync",
        session=s,
        teleop_state="SYNCED",
        hitl_mode=None,
        align_status=None,
    )
    assert not ok
    assert s.state() == SessionState.PRECHECK


def test_recorder_start_rejected_in_degraded_recorder_stop_allowed():
    s = SessionLogic()
    s.begin_start("thor", UiMode.teleop_record)
    s.precheck_ok()
    s.mark_ready()
    s.mark_degraded()
    assert s.state() == SessionState.DEGRADED

    ok, reason = command_allowed(
        op="recorder_start",
        session=s,
        teleop_state="TELEOP",
        hitl_mode=None,
        align_status="ALIGNED",
    )
    assert not ok
    assert reason == "系统降级，禁止新开录制"

    ok, reason = command_allowed(
        op="recorder_stop",
        session=s,
        teleop_state="TELEOP",
        hitl_mode=None,
        align_status="ALIGNED",
    )
    assert ok
    assert reason == ""


def test_switch_sync_blocked_when_both_leaders_off():
    session = SessionLogic()
    session.begin_start("thor", UiMode.teleop_record)
    session.precheck_ok()
    session.mark_ready()
    allowed, reason = command_allowed(
        op="switch_sync",
        session=session,
        teleop_state="IDLE",
        hitl_mode=None,
        align_status=None,
        leader_arms={"left_enabled": False, "right_enabled": False, "locked": False},
        leader_arm_gate_enabled=True,
    )
    assert not allowed
    assert "两侧" in reason or "关闭" in reason


def test_leader_off_blocked_when_locked():
    session = SessionLogic()
    session.begin_start("thor", UiMode.teleop_record)
    session.precheck_ok()
    session.mark_ready()
    allowed, _ = command_allowed(
        op="leader_left_off",
        session=session,
        teleop_state="SYNCED",
        hitl_mode=None,
        align_status=None,
        leader_arms={"left_enabled": True, "right_enabled": True, "locked": True},
        leader_arm_gate_enabled=True,
    )
    assert not allowed


def test_view_goto_requires_teleop_and_single_gated_arm():
    session = SessionLogic()
    session.begin_start("thor", UiMode.teleop_record)
    session.precheck_ok()
    session.mark_ready()
    denied, reason = command_allowed(
        op="view_goto",
        session=session,
        teleop_state="SYNCED",
        hitl_mode=None,
        align_status=None,
        leader_arms={"left_enabled": False, "right_enabled": True, "locked": True},
    )
    assert not denied
    assert "TELEOP" in reason

    denied2, _ = command_allowed(
        op="view_goto",
        session=session,
        teleop_state="TELEOP",
        hitl_mode=None,
        align_status=None,
        leader_arms={"left_enabled": True, "right_enabled": True, "locked": True},
    )
    assert not denied2

    ok, reason_ok = command_allowed(
        op="view_goto",
        session=session,
        teleop_state="TELEOP",
        hitl_mode=None,
        align_status=None,
        leader_arms={"left_enabled": False, "right_enabled": True, "locked": True},
    )
    assert ok
    assert reason_ok == ""
