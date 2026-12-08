"""Operator-UI helpers for view-arm waypoint config (no ROS dependency)."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any


def waypoints_yaml_path(repo_root: str) -> Path:
    return (
        Path(repo_root)
        / "skye_ros2_ws"
        / "src"
        / "skye_follower_align"
        / "config"
        / "view_waypoints.yaml"
    )


def gated_view_side(left_enabled: bool, right_enabled: bool) -> str | None:
    if (not left_enabled) and right_enabled:
        return "left"
    if left_enabled and (not right_enabled):
        return "right"
    return None


def list_points_for(
    repo_root: str, profile: str, side: str
) -> list[str]:
    path = waypoints_yaml_path(repo_root)
    if not path.is_file():
        return []
    try:
        import yaml
    except ImportError:
        return []
    raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    profiles = raw.get("profiles") or {}
    sides = profiles.get(str(profile).strip().lower()) or {}
    points = sides.get(str(side).strip().lower()) or {}
    if not isinstance(points, dict):
        return []

    def sort_key(name: str) -> tuple[int, str]:
        if name.startswith("point") and name[5:].isdigit():
            return (0, f"{int(name[5:]):04d}")
        return (1, name)

    return sorted((str(k) for k in points.keys()), key=sort_key)


def snapshot_view_waypoints(
    *,
    repo_root: str,
    profile: str | None,
    leader_arms: dict[str, Any] | None,
    status: dict[str, Any] | None,
) -> dict[str, Any]:
    arms = leader_arms or {}
    left_on = arms.get("left_enabled", True) is not False
    right_on = arms.get("right_enabled", True) is not False
    side = gated_view_side(left_on, right_on)
    points: list[str] = []
    if profile and side and repo_root:
        points = list_points_for(repo_root, profile, side)
    return {
        "side": side,
        "points": points,
        "status": status,
    }
