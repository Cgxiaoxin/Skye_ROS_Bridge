import math
from pathlib import Path

import pytest

from skye_follower_align.view_waypoints import (
    ViewWaypointsError,
    deg_to_rad,
    gated_view_side,
    list_point_ids,
    load_view_waypoints,
    pose_rad,
)

CFG = Path(__file__).resolve().parents[1] / "config" / "view_waypoints.yaml"


def test_load_packaged_yaml():
    cfg = load_view_waypoints(CFG)
    assert cfg["vel_ratio"] == 8
    assert cfg["acc_ratio"] == 8
    assert "thor" in cfg["profiles"] and "orin" in cfg["profiles"]
    assert list_point_ids(cfg, "thor", "left") == ["point1", "point2", "point3"]


def test_deg_to_rad_and_pose():
    cfg = load_view_waypoints(CFG)
    cfg["profiles"]["thor"]["left"]["point1"] = [180.0, 0, 0, 0, 0, 0, 0]
    rad = pose_rad(cfg, "thor", "left", "point1")
    assert rad[0] == pytest.approx(math.pi)
    assert deg_to_rad([90.0] * 7)[0] == pytest.approx(math.pi / 2)


def test_gated_view_side():
    assert gated_view_side(False, True) == "left"
    assert gated_view_side(True, False) == "right"
    assert gated_view_side(True, True) is None
    assert gated_view_side(False, False) is None


def test_unknown_point_raises():
    cfg = load_view_waypoints(CFG)
    with pytest.raises(ViewWaypointsError):
        pose_rad(cfg, "thor", "left", "point99")
