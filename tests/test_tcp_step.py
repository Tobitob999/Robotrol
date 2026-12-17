"""Gamepad TCP steps: no +-180 flip, no motion backlog, no singularity jumps."""
import json
import os
import re
from types import SimpleNamespace

import pytest

from robotrol.config.constants import AXES
from robotrol.kinematics.dh_model import DHModel

PROFILES = os.path.join(os.path.dirname(__file__), "..", "profiles")


class _Client:
    def __init__(self):
        self.lines = []

    def send_line(self, line):
        self.lines.append(line)


def _panel(profile="PAROL6", connected=True, **pose):
    pytest.importorskip("tkinter")
    from robotrol.gui.tabs.kinematics import TcpKinematicsPanel

    with open(os.path.join(PROFILES, profile + ".json"), encoding="utf-8") as fh:
        dh = DHModel.from_profile(json.load(fh))
    p = TcpKinematicsPanel.__new__(TcpKinematicsPanel)  # no Tk root needed
    p.client = _Client()
    p.rot_weight_mm = 100.0
    p.logs = []
    p.app = SimpleNamespace(
        dh=dh, machine_state="Idle", log=p.logs.append,
        axis_positions={ax: float(pose.get(ax, 0.0)) for ax in AXES},
        mpos={}, serial=SimpleNamespace(ser=object() if connected else None),
    )
    return p


def _follow(p):
    """The simulated robot arrives at the last commanded pose."""
    for ax, v in re.findall(r"([AXYZBC])(-?[\d.]+)", p.client.lines[-1][6:]):
        p.app.axis_positions[ax] = float(v)


def _joints(line):
    return [float(v) for _a, v in re.findall(r"([AXYZBC])(-?[\d.]+)", line[6:])]


def _step(p, pos, rpy, feed=3000):
    return p.step_tcp_pose(*pos, *rpy, feed=feed)


def _pose(p):
    from robotrol.gui.tabs.fixed_tcp import _rpy_from_R

    pos, R = p._task_from_joints_ssot(p._get_current_joint_list())
    return pos, _rpy_from_R(R)


@pytest.mark.parametrize("c", [172.0, -172.0, 179.9, -179.9])
@pytest.mark.parametrize("direction", [1, -1])
def test_c_near_180_does_not_flip(c, direction):
    p = _panel(X=10, Y=10, Z=20, C=c)
    pos, rpy = _pose(p)
    last = p._get_current_joint_list()
    for k in range(1, 30):
        if _step(p, (pos[0], pos[1] + direction * 2.0 * k, pos[2]), rpy):
            q = _joints(p.client.lines[-1])
            assert max(abs(a - b) for a, b in zip(q, last)) <= 10.0
            last = q
            _follow(p)


def test_c_moves_on_from_172():
    p = _panel(X=10, Y=10, Z=20, C=172)
    pos, rpy = _pose(p)
    assert _step(p, (pos[0], pos[1] + 2.0, pos[2]), rpy)
    assert 172.0 < _joints(p.client.lines[-1])[5] < 176.0


def test_backlog_is_limited_and_resumes():
    p = _panel(Z=30)
    pos, rpy = _pose(p)
    n = sum(_step(p, (pos[0], pos[1] + 2.0 * k, pos[2]), rpy) for k in range(1, 60))
    sent = len(p.client.lines)
    assert n == sent and 3 < sent < 50  # robot never moved: sending stops
    _follow(p)
    assert _step(p, (pos[0], pos[1] + 2.0 * (sent + 1), pos[2]), rpy)


def test_steps_chain_from_target_not_from_lagging_position():
    p = _panel(Z=30)
    pos, rpy = _pose(p)
    for k in range(1, 6):
        assert _step(p, (pos[0], pos[1] + 2.0 * k, pos[2]), rpy)
    c = [_joints(g)[5] for g in p.client.lines]
    assert c == sorted(c) or c == sorted(c, reverse=True)  # one direction only


def test_waits_for_foreign_motion():
    p = _panel(Z=30)
    pos, rpy = _pose(p)
    p.app.machine_state = "Run"
    assert not _step(p, pos, rpy)
    p.app.machine_state = "Idle"
    assert _step(p, pos, rpy)


def test_c_jog_is_clamped_and_absolute():
    p = _panel(Z=30, C=179.8)
    q = p.step_joint_c(5.0, 3000)
    assert q[5] == 180.0 and p.client.lines[-1].startswith("G90 G1 ")
    assert p.step_joint_c(5.0, 3000) is None


def test_offline_keeps_display_in_sync():
    p = _panel(connected=False, Z=30)
    pos, rpy = _pose(p)
    assert _step(p, (pos[0], pos[1] + 2.0, pos[2]), rpy)
    assert p.app.axis_positions["A"] != 0.0


def _var(v):
    s = SimpleNamespace(v=v)
    s.get = lambda: s.v
    s.set = lambda x: setattr(s, "v", x)
    return s


def _tab(p, mode="tool"):
    from robotrol.gui.tabs.fixed_tcp import FixedTcpTab

    t = FixedTcpTab.__new__(FixedTcpTab)
    t.app = p.app
    p.app.kinematics_tabs = SimpleNamespace(
        step_tcp_pose=p.step_tcp_pose, step_joint_c=p.step_joint_c,
        dh_axes=p._dh_axes, tcp_of_joints=p._task_from_joints_ssot,
    )
    pos, rpy = _pose(p)
    p.app.get_current_tcp_mm = lambda: {}
    for n, v in dict(
        enabled=True, gamepad_mode=True, gp_invert_x=False, gp_invert_y=False,
        gp_invert_z=False, max_dist=300.0, dx=0.0, dy=0.0, dz=0.0, gp_max_iters=15,
        mode=mode, roll=rpy[0], pitch=rpy[1], yaw=rpy[2],
    ).items():
        setattr(t, "fixed_tcp_" + n, _var(v))
    t.fixed_tcp_origin_x, t.fixed_tcp_origin_y, t.fixed_tcp_origin_z = pos
    t._gp_tcp_busy = t._preview_hold = False
    t._gp_tcp_prev_rpy = None
    t._schedule_preview = t._update_plane_markers = lambda: None
    return t


def test_offset_does_not_run_ahead_of_a_stalled_robot():
    p = _panel(Z=30)
    t = _tab(p, "world")
    for _ in range(100):
        t.move_fixed_tcp_gamepad(0.0, 2.0, 0.0, 3000)
    assert t.fixed_tcp_dy.get() == pytest.approx(2.0 * len(p.client.lines))
    assert len(p.client.lines) < 50


def test_c_jog_is_not_undone_by_next_stick_step():
    p = _panel(Z=30)
    t = _tab(p)
    for _ in range(10):
        t.jog_fixed_c_gamepad(0.5, 3000)
    assert _joints(p.client.lines[-1])[5] == pytest.approx(5.0)
    t.move_fixed_tcp_gamepad(0.5, 0.0, 0.0, 3000)
    assert _joints(p.client.lines[-1])[5] == pytest.approx(5.0, abs=1.5)


def test_singularity_jump_is_not_sent():
    p = _panel()  # Z=0
    t = _tab(p, "world")
    last = p._get_current_joint_list()
    for _ in range(40):
        n = len(p.client.lines)
        t.move_fixed_tcp_gamepad(0.0, 2.0, 0.0, 3000)
        if len(p.client.lines) > n:
            q = _joints(p.client.lines[-1])
            assert max(abs(a - b) for a, b in zip(q, last)) <= 10.0
            last = q
            _follow(p)
    assert any("singularity" in m for m in p.logs)
    # the other way stays possible
    n = len(p.client.lines)
    t.move_fixed_tcp_gamepad(0.0, -2.0, 0.0, 3000)
    assert len(p.client.lines) == n + 1


def test_stale_fixed_pose_is_reported():
    p = _panel(Z=30)
    t = _tab(p, "world")
    p.app.axis_positions["A"] = 40.0  # moved without fixing the TCP again
    t.move_fixed_tcp_gamepad(0.0, 1.0, 0.0, 3000)
    assert not p.client.lines and "Fix from current TCP" in p.logs[-1]
