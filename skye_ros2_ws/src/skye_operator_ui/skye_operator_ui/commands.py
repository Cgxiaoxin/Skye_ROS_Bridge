"""Command whitelist and session-aware permission checks."""

from __future__ import annotations

from skye_operator_ui.session_state import SessionLogic, SessionState, UiMode

ALLOWED_OPS: frozenset[str] = frozenset(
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

_LEADER_GATE_OPS = frozenset(
    {
        "leader_left_off",
        "leader_left_on",
        "leader_right_off",
        "leader_right_on",
    }
)

_TELEOP_OPS = frozenset(
    {
        "switch_sync",
        "switch_teleop",
        "switch_stop",
        "align_start",
        "align_cancel",
        "view_goto",
        "view_goto_cancel",
        "leader_left_off",
        "leader_left_on",
        "leader_right_off",
        "leader_right_on",
    }
)

_DAGGER_OPS = frozenset({"takeover", "enter_teleop", "return"})

_COMMON_OPS = frozenset(
    {
        "recorder_start",
        "recorder_stop",
        "hold_current",
        "stop_motion",
    }
)

_OPERATIONAL_STATES = frozenset(
    {SessionState.READY, SessionState.RUNNING, SessionState.DEGRADED}
)


def validate_op(op: str) -> bool:
    return op in ALLOWED_OPS


def _operational(session: SessionLogic) -> bool:
    return session.state() in _OPERATIONAL_STATES


def command_allowed(
    *,
    op: str,
    session: SessionLogic,
    teleop_state: str | None,
    hitl_mode: str | None,
    align_status: str | None,
    leader_arms: dict[str, bool] | None = None,
    leader_arm_gate_enabled: bool = True,
) -> tuple[bool, str]:
    if not validate_op(op):
        return False, "未知命令，已拒绝"

    state = session.state()

    if op == "emergency_stop":
        return True, ""

    if not _operational(session):
        if state == SessionState.STOPPING:
            return False, "会话正在结束，请稍候"
        if state == SessionState.FAILED:
            return False, "会话启动失败，请重试或结束会话"
        return False, "会话尚未就绪，请等待启动完成"

    mode = session.mode()
    if mode is None:
        return False, "会话模式未知"

    if op in _LEADER_GATE_OPS:
        if not leader_arm_gate_enabled:
            return False, "单臂开关未启用"
        if mode != UiMode.teleop_record:
            return False, "当前为 DAgger 模式，无法开关小臂"
        arms = leader_arms or {}
        if arms.get("locked"):
            return False, "已进入同步/遥操，无法开关小臂"
        return True, ""

    if op in _TELEOP_OPS:
        if mode != UiMode.teleop_record:
            return False, "当前为 DAgger 模式，无法执行遥操命令"
    elif op in _DAGGER_OPS:
        if mode != UiMode.dagger:
            return False, "当前为遥操数采模式，无法执行接管/交还"

    if op == "return":
        if hitl_mode not in ("HUMAN", "HANDOVER_SYNC"):
            return False, "仅在同步或人工控制时可交还"
        return True, ""

    if op == "takeover":
        if hitl_mode != "AUTONOMOUS":
            return False, "仅在自主模式（AUTONOMOUS）时可同步接管"
        return True, ""

    if op == "enter_teleop":
        if hitl_mode != "HANDOVER_SYNC":
            return False, "请先点击「同步」进入接管对齐"
        if teleop_state != "SYNCED":
            return False, "请等待小臂同步完成（SYNCED）后再进入遥操"
        return True, ""

    if op == "switch_teleop":
        if teleop_state != "SYNCED":
            return False, "请先完成小臂同步（SYNCED）"
        return True, ""

    if op == "align_start":
        arms = leader_arms or {}
        if leader_arm_gate_enabled and not (
            arms.get("left_enabled", True) or arms.get("right_enabled", True)
        ):
            return False, "两侧小臂已关闭，无法对齐"
        if align_status == "ALIGNING":
            return False, "对齐正在进行中"
        if teleop_state != "SYNCED":
            return False, "请先完成小臂同步（SYNCED）"
        return True, ""

    if op == "align_cancel":
        if align_status != "ALIGNING":
            return False, "当前未在对齐中"
        return True, ""

    if op == "view_goto":
        if mode != UiMode.teleop_record:
            return False, "当前为 DAgger 模式，无法切换视野点位"
        if teleop_state != "TELEOP":
            return False, "请先开启遥操（TELEOP）后再切换视野点位"
        arms = leader_arms or {}
        left_on = arms.get("left_enabled", True) is not False
        right_on = arms.get("right_enabled", True) is not False
        if left_on == right_on:
            return False, "请先仅关闭一侧小臂（视野侧），再切换点位"
        return True, ""

    if op == "view_goto_cancel":
        if mode != UiMode.teleop_record:
            return False, "当前为 DAgger 模式，无法取消视野点位"
        return True, ""

    if op == "switch_sync":
        arms = leader_arms or {}
        if leader_arm_gate_enabled and not (
            arms.get("left_enabled", True) or arms.get("right_enabled", True)
        ):
            return False, "两侧小臂已关闭，无法同步"
        if teleop_state in ("TELEOP_SYNCING", "SYNCED", "TELEOP"):
            return False, "遥操状态不允许再次同步"
        return True, ""

    if op == "recorder_start" and state == SessionState.DEGRADED:
        return False, "系统降级，禁止新开录制"

    if op in _COMMON_OPS or op in _TELEOP_OPS or op in _DAGGER_OPS:
        return True, ""

    return False, "命令当前不可用"
