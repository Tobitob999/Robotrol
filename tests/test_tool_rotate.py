"""Tool rotate +-90 deg about the TCP vector: TCP and tool axis stay fixed."""
import json
import math
import os
import re
from types import SimpleNamespace

import pytest

from robotrol.config.constants import AXES
from robotrol.kinematics.dh_model import DHModel

PROFILES = os.path.join(os.path.dirname(__file__), "..", "profiles")
POSE = {"A": 10.0, "X": 15.0, "Y": 25.0, "B": 20.0, "Z": 30.0, "C": 0.0}
# PAROL6: the gripper sits 55 mm off the C axis, so the flange circles around the
# tool axis; a compact pose (gripper tilted down) keeps that circle in reach.
POSES = {"PAROL6": {"A": 10.0, "X": -10.0, "Y": 10.0, "B": 10.0, "Z": -50.0, "C": 0.0}}


def _panel(profile, pose=POSE):
    pytest.importorskip("tkinter")
    from robotrol.gui.tabs.kinematics import TcpKinematicsPanel

    with open(os.path.join(PROFILES, profile + ".json"), encoding="utf-8") as fh:
        dh = DHModel.from_profile(json.load(fh))
    p = TcpKinematicsPanel.__new__(TcpKinematicsPanel)  # no Tk root needed
    p.rot_weight_mm = 100.0
    p.logs = []
    p.feed = SimpleNamespace(get=lambda: 3000.0)
    p.streamed = []
    p.app = SimpleNamespace(
        dh=dh, machine_state="Idle", log=p.logs.append,
        axis_positions={ax: float(pose.get(ax, 0.0)) for ax in AXES},
        mpos={}, queue=SimpleNamespace(busy=False, stream=None),
    )
    p.stream_motion = lambda lines, q_end, wait=None: p.streamed.extend(lines) or True
    return p


def _joints(p, line):
    vals = dict(re.findall(r"([AXYZBC])(-?[\d.]+)", line[6:]))
    return [float(vals[ax]) for ax in p._dh_axes()]


def _profiles():
    return sorted(f[:-5] for f in os.listdir(PROFILES) if f.endswith(".json"))


@pytest.mark.parametrize("profile", _profiles())
@pytest.mark.parametrize("delta", [90.0, -90.0])
def test_rotate_about_tool_axis(profile, delta):
    p = _panel(profile, POSES.get(profile, POSE))
    q0 = p._get_current_joint_list()
    p0, R0 = p._task_from_joints_ssot(q0)
    assert p.rotate_tool_axis(delta), p.logs
    assert p.streamed
    for line in p.streamed:  # the TCP stays in place during the whole rotation
        pos, R = p._task_from_joints_ssot(_joints(p, line))
        assert math.dist(pos, p0) < 0.5
        assert math.dist([R[i][2] for i in range(3)], [R0[i][2] for i in range(3)]) < 0.01
    _pos, R1 = p._task_from_joints_ssot(_joints(p, p.streamed[-1]))
    s = math.copysign(1.0, delta)
    for i in range(3):  # x' = s*y, y' = -s*x (R0 * Rz(+-90))
        assert R1[i][0] == pytest.approx(s * R0[i][1], abs=0.01)
        assert R1[i][1] == pytest.approx(-s * R0[i][0], abs=0.01)


@pytest.mark.parametrize("profile", ["EB300", "Moveo", "EB15_red"])
def test_tool_on_c_axis_turns_only_c(profile):
    p = _panel(profile)
    q0 = p._get_current_joint_list()
    assert p.rotate_tool_axis(90.0)
    q1 = _joints(p, p.streamed[-1])
    i = p._dh_axes().index("C")
    assert abs(abs(q1[i] - q0[i]) - 90.0) < 0.5
    assert all(abs(a - b) < 0.5 for k, (a, b) in enumerate(zip(q0, q1)) if k != i)


def test_busy_queue_blocks():
    p = _panel("PAROL6")
    p.app.queue.busy = True
    assert not p.rotate_tool_axis(90.0)
    assert not p.streamed


def test_out_of_reach_sends_nothing():
    """Arm almost stretched: the offset gripper cannot turn in place -> refused."""
    p = _panel("PAROL6", {"A": 0.0, "X": -30.0, "Y": 30.0, "B": 0.0, "Z": -30.0, "C": 0.0})
    assert not p.rotate_tool_axis(90.0)
    assert not p.streamed
    assert any("not possible" in m for m in p.logs)


# ── Stepless rotation (hold button / right stick) ────────────────────────────

class _Client:
    def __init__(self):
        self.lines = []

    def send_line(self, line):
        self.lines.append(line)


def _stepper(profile):
    p = _panel(profile, POSES.get(profile, POSE))
    p.client = _Client()
    p.app.serial = SimpleNamespace(ser=None)   # offline: the display follows each step
    p.app.speed_val = SimpleNamespace(get=lambda: 500.0)
    p.app.max_feed = SimpleNamespace(get=lambda: 15000.0)
    return p


@pytest.mark.parametrize("profile", ["PAROL6", "EB300", "Moveo"])
@pytest.mark.parametrize("step", [1.5, -1.5])
def test_stepwise_rotation_does_not_drift(profile, step):
    p = _stepper(profile)
    p0, R0 = p._task_from_joints_ssot(p._get_current_joint_list())
    for _ in range(60):                     # 60 x 1.5 = 90 deg
        assert p.step_tool_axis(step, duration=0.05) is not None, p.logs
    p1, R1 = p._task_from_joints_ssot(p._get_current_joint_list())
    assert math.dist(p1, p0) < 0.1
    s = math.copysign(1.0, step)
    for i in range(3):
        assert R1[i][2] == pytest.approx(R0[i][2], abs=0.005)
        assert R1[i][0] == pytest.approx(s * R0[i][1], abs=0.01)


def test_jog_speed_follows_time(monkeypatch):
    from robotrol.gui.tabs import kinematics as kmod

    p = _stepper("EB300")
    clock = [100.0]
    monkeypatch.setattr(kmod.time, "monotonic", lambda: clock[0])
    i = p._dh_axes().index("C")
    c0 = p._get_current_joint_list()[i]
    for _ in range(50):                     # 1 s held at full deflection
        clock[0] += 0.02
        p.jog_tool_axis(1.0)
    turned = p._get_current_joint_list()[i] - c0
    assert abs(turned) == pytest.approx(p.TOOL_ROT_SPEED, rel=0.05)
    p.jog_tool_axis(0.0)                    # inside the dead band: nothing sent
    clock[0] += 0.02
    n = len(p.client.lines)
    p.jog_tool_axis(0.001)
    assert len(p.client.lines) == n


# ── Tilt / yaw about the TCP ─────────────────────────────────────────────────

def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]


def _mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


@pytest.mark.parametrize("profile", ["PAROL6", "EB300", "Moveo", "EB15_red"])
@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_tilt_yaw_about_tool_axes(profile, axis, sign):
    p = _stepper(profile)
    if profile != "PAROL6":     # wrist well bent: tilting both ways stays clear of B/Z = 0
        p.app.axis_positions.update({"Y": 60.0, "B": 50.0, "Z": 50.0})
    p0, R0 = p._task_from_joints_ssot(p._get_current_joint_list())
    d = [0.0, 0.0, 0.0]
    d[axis] = sign * 1.0
    for _ in range(15):                     # 15 x 1 = 15 deg
        assert p.step_tool_orient(d, duration=0.05) is not None, p.logs
    p1, R1 = p._task_from_joints_ssot(p._get_current_joint_list())
    assert math.dist(p1, p0) < 0.1
    rot = (_rx if axis == 0 else _ry)(math.radians(15.0 * sign))
    expect = _mul(R0, rot)
    assert max(abs(R1[i][j] - expect[i][j]) for i in range(3) for j in range(3)) < 0.005


@pytest.mark.parametrize("profile", ["EB300", "EB15_red"])   # EB15: mirror_x
@pytest.mark.parametrize("axis", [0, 1])
def test_world_frame_turns_about_world_axes(profile, axis):
    """Seen in world coordinates, the tool axis turns about world x / y."""
    p = _stepper(profile)
    p.app.axis_positions.update({"Y": 60.0, "B": 50.0, "Z": 50.0})
    mirror = bool(p.app.dh.post_transform.get("mirror_x"))

    def z_world():
        _p, R = p._task_from_joints_ssot(p._get_current_joint_list())
        return [(-1.0 if mirror else 1.0) * R[0][2], R[1][2], R[2][2]]

    p0, _R0 = p._task_from_joints_ssot(p._get_current_joint_list())
    z0 = z_world()
    d = [0.0, 0.0, 0.0]
    d[axis] = 1.0
    for _ in range(15):
        assert p.step_tool_orient(d, duration=0.05, frame="world") is not None, p.logs
    p1, _R1 = p._task_from_joints_ssot(p._get_current_joint_list())
    assert math.dist(p1, p0) < 0.1
    rot = (_rx if axis == 0 else _ry)(math.radians(15.0))
    expect = [sum(rot[i][k] * z0[k] for k in range(3)) for i in range(3)]
    assert math.dist(z_world(), expect) < 0.005


def test_drift_near_singularity_does_not_add_up():
    """Near the wrist singularity each step leaves a small IK residual; the
    target must stay the original TCP, not the last reached pose."""
    p = _stepper("EB300")
    p.app.axis_positions.update({"B": 12.0})
    p0, _R0 = p._task_from_joints_ssot(p._get_current_joint_list())
    for _ in range(40):
        if p.step_tool_orient([0.0, 1.0, 0.0], duration=0.05) is None:
            break
        pk, _ = p._task_from_joints_ssot(p._get_current_joint_list())
        assert math.dist(pk, p0) <= 1.0
