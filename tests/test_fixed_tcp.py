"""Fixed TCP offset <-> world conversion."""
import math

import pytest


class _Var:
    def __init__(self, v):
        self.v = v

    def get(self):
        return self.v


@pytest.fixture
def tab():
    pytest.importorskip("tkinter")
    from robotrol.gui.tabs.fixed_tcp import FixedTcpTab

    t = FixedTcpTab.__new__(FixedTcpTab)  # no Tk root needed
    t.fixed_tcp_enabled = _Var(False)  # use the RPY of the passed tcp dict
    return t


TILTED = {"Roll_deg": 170.0, "Pitch_deg": 35.0, "Yaw_deg": 20.0}


def test_tool_mode_stick_z_moves_along_tool_axis(tab):
    from robotrol.gui.tabs.fixed_tcp import _rpy_to_R

    tab.fixed_tcp_mode = _Var("tool")
    R = _rpy_to_R(170.0, 35.0, 20.0)
    d = tab._offset_to_world(0.0, 0.0, -10.0, TILTED)  # stick up = offset z negative
    assert math.dist(d, [10.0 * R[i][2] for i in range(3)]) < 1e-9


@pytest.mark.parametrize("mode", ["world", "point", "tool"])
def test_world_to_offset_is_inverse(tab, mode):
    tab.fixed_tcp_mode = _Var(mode)
    off = (3.0, -5.0, 7.0)
    assert math.dist(tab.world_to_offset(*tab._offset_to_world(*off, TILTED), TILTED), off) < 1e-9


@pytest.mark.parametrize("mode", ["world", "point"])
def test_world_mode_z_is_flipped_only(tab, mode):
    tab.fixed_tcp_mode = _Var(mode)
    assert tab._offset_to_world(1.0, 2.0, -3.0, TILTED) == (1.0, 2.0, 3.0)


def _orient_tab(tab, enabled, mode="tool", frame="tool"):
    from types import SimpleNamespace

    q = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    calls, taken = [], []
    kin = SimpleNamespace(
        jog_tool_orient=lambda t, y, r, f, frame="tool": calls.append((t, y, r, f, frame)) or q)
    tab.app = SimpleNamespace(kinematics_tabs=kin, log=lambda m: None)
    tab.fixed_tcp_enabled = _Var(enabled)
    tab.fixed_tcp_mode = _Var(mode)
    tab.fixed_tcp_orient_frame = _Var(frame)
    tab._take_over_joints = lambda k, joints: taken.append(joints)
    return q, calls, taken


@pytest.mark.parametrize("enabled", [True, False])
def test_tool_axis_jog_takes_over_fixed_pose(tab, enabled):
    """With Fixed TCP on, the turned orientation becomes the fixed one
    (otherwise the next stick step would turn it back)."""
    q, calls, taken = _orient_tab(tab, enabled)
    tab.jog_tool_axis(0.5, 2.0)
    assert calls == [(0.0, 0.0, 0.5, 2.0, "tool")]
    assert taken == ([q] if enabled else [])


def test_point_mode_allows_only_rotate(tab):
    _q, calls, _taken = _orient_tab(tab, True, mode="point")
    tab.jog_tool_orient(1.0, -1.0, 0.5)
    assert calls == [(0.0, 0.0, 0.5, 1.0, "tool")]


def test_world_frame_tilt(tab):
    _q, calls, _taken = _orient_tab(tab, True, frame="world")
    tab.jog_tool_orient(1.0, 0.0, 0.5)
    assert calls == [(1.0, 0.0, 0.0, 1.0, "world")]   # world tilt first, rotate waits
