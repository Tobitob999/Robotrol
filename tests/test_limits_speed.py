"""Profile limits for TCP moves, the one speed slider, ACK counting."""
import json
import os

import pytest

from robotrol.config.limits import parse_axis_limits
from robotrol.gui.speed import slider_feed, speed_ratio, with_feed
from robotrol.serial.client import SerialClient
from tests.test_tcp_step import PROFILES, _follow, _joints, _panel, _pose, _step, _tab, _var


def _limited(**pose):
    p = _panel(**pose)
    with open(os.path.join(PROFILES, "PAROL6.json"), encoding="utf-8") as fh:
        p.app.axis_limits = parse_axis_limits(json.load(fh)["endstops"])
    p.app.endstop_limits_enabled = True
    return p


def test_parse_nested_flat_and_invalid():
    nested = {"version": 1, "axes": {"X": {"min": -55, "max": 57}, "Y": {"min": "x"}}}
    assert parse_axis_limits(nested)["X"] == (-55.0, 57.0)
    assert parse_axis_limits(nested)["Y"] == (-180.0, 180.0)
    assert parse_axis_limits({"X": {"min": 5, "max": -5}})["X"] == (-5.0, 5.0)
    assert parse_axis_limits(None)["A"] == (-180.0, 180.0)


def test_tcp_move_beyond_profile_limit_is_blocked():
    p = _limited(A=90, Z=30)
    far = _panel(A=120, Z=30)          # A limit is 97
    pos, rpy = _pose(far)
    assert not p.move_tcp_pose(*pos, *rpy, feed=3000)
    assert not p.client.lines and "blocked" in p.logs[-1]
    assert not p.preview_tcp_gcode(*pos, *rpy, feed=3000)["ok"]
    assert p._plan_linear_from(p._get_current_joint_list(), pos, _R(rpy), 3000.0) is None


def _R(rpy):
    from robotrol.gui.tabs.kinematics import _rpy_to_R
    return _rpy_to_R(*rpy)


def test_start_outside_limits_may_only_move_inwards():
    homed = dict(A=134.65, Z=60)       # A after homing, limit 97
    for a, allowed in ((125.0, True), (140.0, False)):
        p = _limited(**homed)
        pos, rpy = _pose(_panel(A=a, Z=60))
        res = p._plan_linear_from(p._get_current_joint_list(), pos, _R(rpy), 3000.0)
        assert (res is not None) is allowed
        if allowed:
            angles = [_joints(g)[0] for g in res[0]]
            assert angles == sorted(angles, reverse=True) and angles[0] > 130.0


def test_gamepad_steps_stop_at_profile_limit():
    p = _limited(A=94, Z=30)
    t = _tab(p, "world")
    for _ in range(60):
        n = len(p.client.lines)
        t.move_fixed_tcp_gamepad(-2.0, 0.0, 0.0, 3000)
        t.move_fixed_tcp_gamepad(0.0, 2.0, 0.0, 3000)
        if len(p.client.lines) > n:
            _follow(p)
    assert all(_joints(g)[0] <= 97.0 for g in p.client.lines)


def _tcp(p):
    (x, y, z), (roll, pitch, yaw) = _pose(p)
    return dict(X_mm=x, Y_mm=y, Z_mm=z, Roll_deg=roll, Pitch_deg=pitch, Yaw_deg=yaw)


def _speed_tab(slider, max_feed=15000.0):
    p = _panel(X=10, Y=10, Z=40)
    t = _tab(p, "world")
    p.app.speed_val, p.app.max_feed = _var(slider), _var(max_feed)
    p.app.kinematics_tabs.step_start_joints = p.step_start_joints
    p.app.kinematics_tabs.step_is_chained = p.step_is_chained
    p.app.get_current_tcp_mm = lambda: _tcp(p)
    t._update_fixed_gcode_preview = lambda: None
    t._send_vis_fixed_frame = lambda *a: None
    t.fixed_tcp_gp_xy_step, t.fixed_tcp_gp_z_step = _var(2.0), _var(1.0)
    t.fixed_tcp_gp_period_ms = _var(10)
    t._gp_last_call = t._gp_last_step = -10.0
    return p, t


@pytest.mark.parametrize("slider,period", [(250, 10), (500, 10), (500, 40), (1000, 10)])
def test_tcp_speed_follows_slider_not_period(monkeypatch, slider, period):
    import robotrol.gui.tabs.fixed_tcp as mod

    now = [100.0]
    monkeypatch.setattr(mod.time, "monotonic", lambda: now[0])
    p, t = _speed_tab(slider)
    t.fixed_tcp_gp_period_ms.set(period)
    ticks = int(400 / period)
    for _ in range(ticks):
        t.jog_fixed_tcp_gamepad(0.0, 1.0, 0.0)
        if p.client.lines:
            _follow(p)
        now[0] += period / 1000.0
    assert t.fixed_tcp_dy.get() == pytest.approx(80.0 * slider / 500 * 0.4, rel=0.05)


def test_slider_zero_does_not_move():
    p, t = _speed_tab(0)
    t.jog_fixed_tcp_gamepad(0.0, 1.0, 0.0)
    assert not p.client.lines


def test_unanswered_lines_pause_the_gamepad():
    p = _panel(Z=30)
    pos, rpy = _pose(p)
    p.app.serial.pending_lines = 4
    assert not _step(p, pos, rpy)
    p.app.serial.pending_lines = 1
    p.app.axis_positions["A"] = 0.5
    assert _step(p, pos, rpy)


def test_lost_reply_does_not_block_for_good(monkeypatch):
    import robotrol.gui.tabs.kinematics as mod

    now = [100.0]
    monkeypatch.setattr(mod.time, "monotonic", lambda: now[0])
    p = _panel(Z=30)
    p.app.serial.pending_lines = 9
    assert p.step_start_joints() is None
    now[0] += 1.5
    assert p.step_start_joints() is not None


def test_slider_feed_and_f_word():
    from types import SimpleNamespace
    app = SimpleNamespace(speed_val=_var(500.0), max_feed=_var(15000.0))
    assert slider_feed(app) == 7500.0 and speed_ratio(app) == 1.0
    app.max_feed.set(6000.0)
    assert slider_feed(app) == 3000.0
    assert with_feed("G1 X0 Y0", 3000) == "G1 X0 Y0 F3000"
    assert with_feed("G1 X45 F6000", 1500) == "G1 X45 F1500"


def test_status_query_is_not_counted_and_has_no_newline():
    class Port:
        sent = b""

        def write(self, data):
            self.sent += data

    c = SerialClient()
    c.ser = Port()
    c.send_line("?")
    assert c.ser.sent == b"?" and c.pending_lines == 0
    c.send_line("G1 X1 F100")
    assert c.ser.sent.endswith(b"F100\n") and c.pending_lines == 1
    c._count_reply("ok")
    c._count_reply("ok")
    assert c.pending_lines == 0


@pytest.mark.parametrize("mode", ["world", "tool", "point"])
def test_gamepad_continues_after_another_motion(monkeypatch, mode):
    """Kinematics > Execute moves the robot away from the fixed pose."""
    import robotrol.gui.tabs.fixed_tcp as mod
    import robotrol.gui.tabs.kinematics as kmod

    now = [100.0]
    monkeypatch.setattr(mod.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(kmod.time, "monotonic", lambda: now[0])
    p, t = _speed_tab(500)
    for n, v in dict(point_dx=0.0, point_dy=0.0, point_dz=100.0).items():
        setattr(t, "fixed_tcp_" + n, _var(v))
    t.fixed_tcp_point = None
    t.fixed_tcp_mode.set(mode)
    t.jog_fixed_tcp_gamepad(0.0, 1.0, 0.0)
    _follow(p)
    n = len(p.client.lines)
    assert n == 1

    now[0] += 5.0
    p.app.axis_positions.update(A=15.0, X=25.0)     # > 30 mm away
    before = p._get_current_joint_list()
    for _ in range(5):
        t.jog_fixed_tcp_gamepad(0.0, 1.0, 0.0)
        now[0] += 0.01
    assert len(p.client.lines) == n + 5
    first = _joints(p.client.lines[n])
    assert max(abs(a - b) for a, b in zip(first, before)) < 2.0     # no jump back
