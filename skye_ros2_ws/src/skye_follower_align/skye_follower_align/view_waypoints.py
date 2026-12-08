"""Load view-arm waypoint YAML (deg) and convert to rad command targets."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

DOF = 7
VALID_PROFILES = frozenset({"thor", "orin"})
VALID_SIDES = frozenset({"left", "right"})


class ViewWaypointsError(ValueError):
    """Invalid waypoint configuration."""


def _require_mapping(value: Any, label: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ViewWaypointsError(f"{label} must be a mapping")
    return value


def _parse_pose_deg(raw: Any, label: str) -> list[float]:
    if not isinstance(raw, (list, tuple)) or len(raw) != DOF:
        raise ViewWaypointsError(f"{label} must be a list of {DOF} degrees")
    try:
        return [float(v) for v in raw]
    except (TypeError, ValueError) as exc:
        raise ViewWaypointsError(f"{label} has non-numeric joints") from exc


def deg_to_rad(pose_deg: list[float]) -> list[float]:
    return [math.radians(v) for v in pose_deg]


def load_view_waypoints(path: str | Path) -> dict[str, Any]:
    """Return normalized config dict.

    Shape::
        {
          "vel_ratio": 8,
          "acc_ratio": 8,
          "threshold_rad": 0.05,
          "hold_frames": 5,
          "timeout_s": 30.0,
          "profiles": {
            "thor": {"left": {"point1": [deg…]}, "right": {...}},
            "orin": {...},
          },
        }
    """
    try:
        import yaml
    except ImportError as exc:  # pragma: no cover
        raise ViewWaypointsError("PyYAML required to load view_waypoints") from exc

    file_path = Path(path)
    if not file_path.is_file():
        raise ViewWaypointsError(f"waypoints file not found: {file_path}")

    raw = yaml.safe_load(file_path.read_text(encoding="utf-8"))
    root = _require_mapping(raw, "root")
    profiles_in = _require_mapping(root.get("profiles"), "profiles")

    profiles: dict[str, dict[str, dict[str, list[float]]]] = {}
    for profile, sides_raw in profiles_in.items():
        key = str(profile).strip().lower()
        if key not in VALID_PROFILES:
            raise ViewWaypointsError(f"unknown profile: {profile}")
        sides_map = _require_mapping(sides_raw, f"profiles.{key}")
        sides_out: dict[str, dict[str, list[float]]] = {}
        for side, points_raw in sides_map.items():
            side_key = str(side).strip().lower()
            if side_key not in VALID_SIDES:
                raise ViewWaypointsError(f"unknown side under {key}: {side}")
            points_map = _require_mapping(points_raw, f"profiles.{key}.{side_key}")
            points_out: dict[str, list[float]] = {}
            for point_id, pose in points_map.items():
                pid = str(point_id).strip()
                if not pid:
                    raise ViewWaypointsError(f"empty point id under {key}.{side_key}")
                points_out[pid] = _parse_pose_deg(
                    pose, f"profiles.{key}.{side_key}.{pid}"
                )
            if not points_out:
                raise ViewWaypointsError(f"no points under {key}.{side_key}")
            sides_out[side_key] = points_out
        for required in VALID_SIDES:
            if required not in sides_out:
                raise ViewWaypointsError(f"profiles.{key} missing side: {required}")
        profiles[key] = sides_out

    for required in VALID_PROFILES:
        if required not in profiles:
            raise ViewWaypointsError(f"profiles missing: {required}")

    return {
        "vel_ratio": int(root.get("vel_ratio", 8)),
        "acc_ratio": int(root.get("acc_ratio", 8)),
        "threshold_rad": float(root.get("threshold_rad", 0.05)),
        "hold_frames": int(root.get("hold_frames", 5)),
        "timeout_s": float(root.get("timeout_s", 30.0)),
        "profiles": profiles,
        "path": str(file_path.resolve()),
    }


def list_point_ids(cfg: dict[str, Any], profile: str, side: str) -> list[str]:
    key = profile.strip().lower()
    side_key = side.strip().lower()
    points = cfg["profiles"][key][side_key]
    # Stable order: point1, point2, … then any extras alphabetically.
    def sort_key(name: str) -> tuple[int, str]:
        if name.startswith("point") and name[5:].isdigit():
            return (0, f"{int(name[5:]):04d}")
        return (1, name)

    return sorted(points.keys(), key=sort_key)


def pose_rad(
    cfg: dict[str, Any], profile: str, side: str, point_id: str
) -> list[float]:
    key = profile.strip().lower()
    side_key = side.strip().lower()
    pid = str(point_id).strip()
    try:
        pose_deg = cfg["profiles"][key][side_key][pid]
    except KeyError as exc:
        raise ViewWaypointsError(
            f"unknown waypoint {key}/{side_key}/{pid}"
        ) from exc
    return deg_to_rad(pose_deg)


def gated_view_side(left_enabled: bool, right_enabled: bool) -> str | None:
    """Return the single soft-gated side ('left'|'right'), else None."""
    if (not left_enabled) and right_enabled:
        return "left"
    if left_enabled and (not right_enabled):
        return "right"
    return None
