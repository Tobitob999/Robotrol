"""Test forward kinematics for EB300 and Moveo profiles."""

import pytest

from robotrol.kinematics.dh_model import DHModel
from robotrol.kinematics.fk import fk6_forward_mm


ZERO_JOINTS = {"A": 0.0, "X": 0.0, "Y": 0.0, "Z": 0.0, "B": 0.0, "C": 0.0}


class TestEB300FK:
    """Forward kinematics for EB300 at MPos=0."""

    def test_tcp_at_zero(self, eb300_profile):
        dh = DHModel.from_profile(eb300_profile)
        joints = dh.apply_post_transform(ZERO_JOINTS)
        x, y, z, *_ = fk6_forward_mm(dh.geom, joints, dh_model=dh)

        assert abs(x - 179.0) < 1.0, f"EB300 X={x}, expected ~179"
        assert abs(y - 0.0) < 1.0, f"EB300 Y={y}, expected ~0"
        assert abs(z - 860.0) < 1.0, f"EB300 Z={z}, expected ~860"


class TestMoveoFK:
    """Forward kinematics for Moveo at MPos=0."""

    def test_tcp_at_zero(self, moveo_profile):
        dh = DHModel.from_profile(moveo_profile)
        joints = dh.apply_post_transform(ZERO_JOINTS)
        x, y, z, *_ = fk6_forward_mm(dh.geom, joints, dh_model=dh)

        assert abs(x - 0.0) < 1.0, f"Moveo X={x}, expected ~0"
        assert abs(y - 0.0) < 1.0, f"Moveo Y={y}, expected ~0"
        assert abs(z - 920.0) < 1.0, f"Moveo Z={z}, expected ~920"


class TestPAROL6FK:
    """Forward kinematics for PAROL6 (Source Robotics DH), without the tool = flange."""

    def _fk(self, profile, **overrides):
        model = {k: v for k, v in profile["dh_model"].items() if k != "tool"}
        dh = DHModel.from_profile({"dh_model": model})
        joints = dict(ZERO_JOINTS)
        joints.update(overrides)
        return fk6_forward_mm(dh.geom, dh.apply_post_transform(joints), dh_model=dh)

    def test_tcp_at_zero(self, parol6_profile):
        # L-pose: 23.42 + 176.35 + 62.8 forward, 110.5 + 180 + 43.5 up
        x, y, z, *_ = self._fk(parol6_profile)
        assert abs(x - 262.57) < 0.1, f"PAROL6 X={x}, expected ~262.57"
        assert abs(y - 0.0) < 0.1, f"PAROL6 Y={y}, expected ~0"
        assert abs(z - 334.0) < 0.1, f"PAROL6 Z={z}, expected ~334"

    def test_pose2_tool_points_down(self, parol6_profile):
        x, y, z, roll, pitch, _yaw, _tilt = self._fk(parol6_profile, X=30.0, Z=-60.0)
        assert abs(x - 287.9) < 0.5 and abs(y) < 0.1 and abs(z - 153.1) < 0.5
        assert abs(abs(roll) - 180.0) < 0.1 and abs(pitch) < 0.1

    def test_profile_safety_fields(self, parol6_profile):
        assert parol6_profile["features"]["has_endstops"] is True
        assert parol6_profile["dh_model"]["joint_order"] == ["A", "X", "Y", "B", "Z", "C"]
        man = parol6_profile["manual_limits"]["axes"]
        end = parol6_profile["endstops"]["axes"]
        for ax in "AXYZBC":
            assert end[ax]["min"] <= man[ax]["min"] < man[ax]["max"] <= end[ax]["max"]


class TestTool:
    """Optional flange -> TCP transform (PAROL6 pneumatic gripper, vertical mount)."""

    TOOL = {"xyz_mm": [55.0, 0.0, 1.2], "rpy_deg": [0.0, 90.0, 0.0]}

    def _dh(self, profile, tool=None):
        model = dict(profile["dh_model"])
        model.pop("tool", None)
        if tool is not None:
            model["tool"] = tool
        return DHModel.from_profile({"dh_model": model})

    def test_gripper_points_down_at_zero(self, parol6_profile):
        dh = DHModel.from_profile(parol6_profile)  # tool as shipped in the profile
        x, y, z, roll, pitch, _yaw, _tilt = fk6_forward_mm(
            dh.geom, dh.apply_post_transform(dict(ZERO_JOINTS)), dh_model=dh)
        # flange (262.57, 0, 334) + 1.2 forward, 55 down
        assert abs(x - 263.77) < 0.1 and abs(y) < 0.1 and abs(z - 279.0) < 0.1
        assert abs(abs(roll) - 180.0) < 0.1 and abs(pitch) < 0.1

    def test_panel_fk_matches_display_fk(self, parol6_profile):
        import math
        import types

        import pytest
        pytest.importorskip("tkinter")
        from robotrol.gui.tabs.kinematics import TcpKinematicsPanel, _rpy_to_R

        dh = self._dh(parol6_profile, self.TOOL)
        p = TcpKinematicsPanel.__new__(TcpKinematicsPanel)
        p.app = types.SimpleNamespace(dh=dh)
        pose = {"A": 10.0, "X": 20.0, "Y": -15.0, "B": 30.0, "Z": 40.0, "C": 5.0}
        pos, R = p._task_from_joints_ssot([pose[ax] for ax in p._dh_axes()])
        x, y, z, roll, pitch, yaw, _ = fk6_forward_mm(
            dh.geom, dh.apply_post_transform(pose), dh_model=dh)
        assert math.dist(pos, (x, y, z)) < 1e-6
        R2 = _rpy_to_R(roll, pitch, yaw)
        assert all(abs(R[i][j] - R2[i][j]) < 1e-6 for i in range(3) for j in range(3))

    def test_no_tool_means_flange(self, parol6_profile):
        assert self._dh(parol6_profile).tool_matrix is None
