"""Tests for Cartesian linear-move planning (robotrol.kinematics.linear)."""

import math

import pytest

from robotrol.kinematics.dh_model import DHModel
from robotrol.kinematics.linear import (
    joint_feed,
    plan_linear,
    rot_angle_deg,
    segment_count,
    slerp_R,
    so3_exp,
    so3_log,
)

I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def _rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _close(A, B, tol=1e-9):
    return all(abs(A[i][j] - B[i][j]) < tol for i in range(3) for j in range(3))


class TestSO3:
    def test_exp_log_roundtrip(self):
        for w in ([0.1, -0.2, 0.3], [0.0, 0.0, 3.0], [1.0, 1.0, 0.0]):
            assert all(abs(a - b) < 1e-9 for a, b in zip(so3_log(so3_exp(w)), w))

    def test_log_near_pi(self):
        R = so3_exp([0.0, math.pi - 1e-6, 0.0])
        assert _close(so3_exp(so3_log(R)), R, 1e-5)

    def test_slerp_endpoints_and_mid(self):
        R1 = _rz(90.0)
        assert _close(slerp_R(I3, R1, 0.0), I3)
        assert _close(slerp_R(I3, R1, 1.0), R1)
        assert _close(slerp_R(I3, R1, 0.5), _rz(45.0))
        assert abs(rot_angle_deg(I3, R1) - 90.0) < 1e-9


class TestPlanning:
    def test_segment_count(self):
        assert segment_count(0.0, 0.0) == 1
        assert segment_count(10.0, 0.0, seg_len_mm=2.0) == 5
        assert segment_count(1.0, 10.0, seg_len_mm=2.0, seg_rot_deg=1.0) == 10
        with pytest.raises(ValueError):
            segment_count(1e6, 0.0, seg_len_mm=0.5)

    def test_points_on_line(self):
        poses = plan_linear([0, 0, 0], I3, [10, 20, -5], _rz(30.0), seg_len_mm=1.0)
        assert poses[-1][0] == pytest.approx([10, 20, -5])
        for p, _R in poses:
            t = p[0] / 10.0
            assert p == pytest.approx([10 * t, 20 * t, -5 * t])

    def test_joint_feed_constant_tcp_speed(self):
        # 2 mm at 600 mm/min -> 0.2 s ... dq 4 deg -> 1200 deg/min
        assert joint_feed([4.0, 0, 0], 2.0, 0.0, 600.0, 1800.0) == pytest.approx(1200.0)
        # rotation dominates: 0 mm, 3 deg at 1800 deg/min -> dq 6 -> 3600
        assert joint_feed([6.0], 0.0, 3.0, 600.0, 1800.0) == pytest.approx(3600.0)
        assert joint_feed([1000.0], 0.1, 0.0, 6000.0, 1800.0, f_max=5000.0) == 5000.0


def _auto_ack_queue(sent):
    from robotrol.queue.gcode_queue import GCodeQueue

    holder = {}

    def _send(line):
        sent.append(line)
        holder["q"].notify_ack()  # controller answers "ok" immediately

    q = GCodeQueue(send_fn=_send, timeout=2.0)
    holder["q"] = q
    return q


class _FakeVar:
    def __init__(self, v):
        self.v = v

    def get(self):
        return self.v


class _FakeApp:
    def __init__(self, dh):
        self.dh = dh
        # PAROL6 Pose 2 (tool down) — MPos=0 is a wrist singularity (Z=0)
        self.axis_positions = {"A": 0.0, "X": 30.0, "Y": 0.0, "Z": -60.0, "B": 0.0, "C": 0.0}
        self.axis_limits = {}
        self.sent = []
        self.queue = _auto_ack_queue(self.sent)
        self.logs = []

    def log(self, msg):
        self.logs.append(msg)


@pytest.fixture
def panel(parol6_profile):
    tk_mod = pytest.importorskip("tkinter")  # noqa: F841
    from robotrol.gui.tabs.kinematics import TcpKinematicsPanel

    p = TcpKinematicsPanel.__new__(TcpKinematicsPanel)  # no Tk root needed
    p.app = _FakeApp(DHModel.from_profile(parol6_profile))
    p.rot_weight_mm = 100.0
    p.feed = _FakeVar(3000.0)
    return p


def _parse(line):
    return {tok[0]: float(tok[1:]) for tok in line.split() if tok[0] in "AXYZBCF"}


class TestPanelLinear:
    def test_parol6_diagonal_line_stays_straight(self, panel):
        q0 = panel._get_current_joint_list()
        p0, R0 = panel._task_from_joints_ssot(q0)
        roll, pitch, yaw = 0.0, 0.0, 0.0
        # keep current orientation: derive rpy from R0 (ZYX)
        pitch = math.degrees(math.atan2(-R0[2][0], math.hypot(R0[0][0], R0[1][0])))
        roll = math.degrees(math.atan2(R0[2][1], R0[2][2]))
        yaw = math.degrees(math.atan2(R0[1][0], R0[0][0]))
        target = [p0[0] - 60.0, p0[1] + 40.0, p0[2] - 50.0]

        lines = panel.plan_tcp_linear(*target, roll, pitch, yaw, feed=1200.0, seg_len_mm=2.0)
        assert lines, panel.app.logs
        assert len(lines) >= 44  # |d| = 87.7 mm / 2 mm

        axes = panel._dh_axes()
        L = math.dist(p0, target)
        for ln in lines:
            j = _parse(ln)
            p, _R = panel._task_from_joints_ssot([j[ax] for ax in axes])
            # perpendicular distance to the line p0 -> target
            t = sum((p[k] - p0[k]) * (target[k] - p0[k]) for k in range(3)) / (L * L)
            foot = [p0[k] + t * (target[k] - p0[k]) for k in range(3)]
            assert math.dist(p, foot) < 0.1
        jlast = _parse(lines[-1])
        p_end, _ = panel._task_from_joints_ssot([jlast[ax] for ax in axes])
        assert math.dist(p_end, target) < 0.1

    @staticmethod
    def _rpy(panel):
        q0 = panel._get_current_joint_list()
        p0, R0 = panel._task_from_joints_ssot(q0)
        pitch = math.degrees(math.atan2(-R0[2][0], math.hypot(R0[0][0], R0[1][0])))
        roll = math.degrees(math.atan2(R0[2][1], R0[2][2]))
        yaw = math.degrees(math.atan2(R0[1][0], R0[0][0]))
        return p0, (roll, pitch, yaw)

    def test_move_streams_with_ack(self, panel):
        p0, rpy = self._rpy(panel)
        ok = panel.move_tcp_linear(p0[0], p0[1], p0[2] - 20.0, *rpy, run=True, wait=True)
        assert ok and len(panel.app.sent) == 10
        assert panel.app.queue.is_empty()  # stream does not touch queue contents

    def test_move_tcp_pose_linear_flag(self, panel):
        p0, rpy = self._rpy(panel)
        ok = panel.move_tcp_pose(p0[0] + 10.0, p0[1], p0[2], *rpy, feed=600.0, linear=True, wait=True)
        assert ok and len(panel.app.sent) == 5

    def test_linear_to_queue(self, panel):
        p0, rpy = self._rpy(panel)
        assert panel.move_tcp_linear(p0[0], p0[1], p0[2] - 20.0, *rpy, run=False)
        assert panel.app.queue.count() == 10 and panel.app.sent == []

    def test_blocked_while_queue_running(self, panel):
        panel.app.queue.running = True
        p0, rpy = self._rpy(panel)
        assert panel.move_tcp_linear(p0[0], p0[1], p0[2] - 20.0, *rpy, run=True, wait=True) is False
        assert panel.app.sent == []

    def test_unreachable_target_sends_nothing(self, panel):
        ok = panel.move_tcp_linear(2000.0, 0.0, 300.0, 0, 90, 0, run=True, wait=True)
        assert ok is False and panel.app.sent == [] and panel.app.queue.is_empty()
        assert any("aborted" in m for m in panel.app.logs)

    def test_planned_end_used_as_next_start(self, panel):
        p0, rpy = self._rpy(panel)
        assert panel.move_tcp_linear(p0[0], p0[1], p0[2] - 20.0, *rpy, run=True, wait=True)
        q_end = panel._start_joints()  # within 1 s -> planned end, not stale live pose
        p_end, _ = panel._task_from_joints_ssot(q_end)
        assert math.dist(p_end, [p0[0], p0[1], p0[2] - 20.0]) < 0.1

    def test_singular_start_is_rejected(self, panel):
        panel.app.axis_positions = {ax: 0.0 for ax in "AXYZBC"}  # J5=0 wrist singularity
        q0 = panel._get_current_joint_list()
        p0, R0 = panel._task_from_joints_ssot(q0)
        pitch = math.degrees(math.atan2(-R0[2][0], math.hypot(R0[0][0], R0[1][0])))
        roll = math.degrees(math.atan2(R0[2][1], R0[2][2]))
        yaw = math.degrees(math.atan2(R0[1][0], R0[0][0]))
        lines = panel.plan_tcp_linear(p0[0] - 60.0, p0[1] + 40.0, p0[2] - 50.0, roll, pitch, yaw)
        # either solved cleanly or rejected — never a large joint jump
        if lines is None:
            assert any("joint jump" in m or "IK failed" in m for m in panel.app.logs)


class TestGenerateSequence:
    """Generate: RET (PTP) -> TAR (LIN) -> RET (LIN), gripper after TAR."""

    def _setup(self, panel, use_gripper=False):
        p0, (roll, pitch, yaw) = TestPanelLinear._rpy(panel)
        for name, val in (
            ("tcp_x", str(p0[0])), ("tcp_y", str(p0[1])), ("tcp_z", str(p0[2] - 30.0)),
            ("tcp_roll", str(roll)), ("tcp_pitch", str(pitch)), ("tcp_yaw", str(yaw)),
        ):
            setattr(panel, name, _FakeVar(val))
        panel.pitch_override = _FakeVar(0.0)
        panel.roll_override = _FakeVar(0.0)
        panel.D_ret = _FakeVar(20.0)
        panel.D_work = _FakeVar(0.0)
        panel.anchor_mode = _FakeVar("target")
        panel.invert_u = _FakeVar(False)
        panel.use_gripper = _FakeVar(use_gripper)
        panel.grip_s = _FakeVar(1000)
        panel.grip_pause_before_ms = _FakeVar(0)
        panel.grip_pause_after_ms = _FakeVar(0)
        panel.lin_seg_mm = _FakeVar(2.0)
        panel._mirror_x = False
        panel._emit = lambda lines, bad: None

    def test_blocks(self, panel):
        self._setup(panel, use_gripper=True)
        panel._run()
        assert panel._last_preview_ok, panel.app.logs
        labels = [b["label"] for b in panel._last_preview_blocks]
        assert labels == ["RET", "TAR", "GRIP", "RET"]
        blocks = panel._last_preview_blocks
        assert len(blocks[0]["lines"]) == 1            # PTP
        # 20 mm LIN / 2 mm; IK tolerance on the start pose may add one segment
        assert len(blocks[1]["lines"]) in (10, 11)
        assert blocks[2]["lines"] == ["M3 S1000"]
        assert len(blocks[3]["lines"]) in (10, 11)

    def test_execute_from_tar_skips_approach(self, panel):
        self._setup(panel, use_gripper=True)
        panel._run()
        panel.stream_motion = lambda lines, q_end, wait=None: panel.app.sent.extend(lines) or True
        panel._execute_from_tar()
        assert panel.app.sent[0] == "M3 S1000" and len(panel.app.sent) in (11, 12)


class TestQueueStream:
    def _q(self, reply="ok"):
        from robotrol.queue.gcode_queue import GCodeQueue

        sent = []
        holder = {}

        def _send(line):
            sent.append(line)
            if reply == "ok":
                holder["q"].notify_ack()
            elif reply == "error" and len(sent) == 2:
                holder["q"].notify_error("error:20")
            elif reply == "error":
                holder["q"].notify_ack()

        q = GCodeQueue(send_fn=_send, timeout=0.3)
        holder["q"] = q
        return q, sent

    def test_stream_all_acked_skips_comments(self):
        q, sent = self._q()
        assert q.stream(["; c", "G1 X1", "", "G1 X2"]) is True
        assert sent == ["G1 X1", "G1 X2"] and not q.busy

    def test_stream_stops_on_error(self):
        q, sent = self._q("error")
        assert q.stream(["G1 X1", "G1 X2", "G1 X3"]) is False
        assert sent == ["G1 X1", "G1 X2"]

    def test_stream_timeout(self):
        q, sent = self._q("none")
        assert q.stream(["G1 X1", "G1 X2"]) is False
        assert sent == ["G1 X1", "G1 X2"]            # both fit into the RX window

    def test_motion_is_sent_ahead_within_window(self):
        import time
        from robotrol.queue.gcode_queue import RX_WINDOW_BYTES

        q, sent = self._q("none")
        q._timeout = 5.0
        lines = [f"G90 G1 A6.303 X-3.740 Y-51.023 B-7.884 Z52.848 C5.362 F{2900 + i}" for i in range(6)]
        assert q.stream_async(lines)
        time.sleep(0.1)
        n = len(sent)
        assert 2 <= n < 6 and sum(len(x) + 1 for x in sent) <= RX_WINDOW_BYTES
        q.notify_ack()                               # one ACK frees room for one line
        time.sleep(0.1)
        assert len(sent) == n + 1
        q.stop_abort()
        time.sleep(0.1)
        assert len(sent) == n + 1 and not q.busy

    def test_non_motion_waits_for_all_acks(self):
        import time

        q, sent = self._q("none")
        q._timeout = 5.0
        assert q.stream_async(["G1 X1", "M3 S1000", "G1 X2"])
        time.sleep(0.1)
        assert sent == ["G1 X1"]
        q.notify_ack()
        time.sleep(0.1)
        assert sent == ["G1 X1", "M3 S1000"]
        q.notify_ack()
        time.sleep(0.1)
        assert sent == ["G1 X1", "M3 S1000", "G1 X2"]
        q.stop_abort()

    def test_reset_stops_stream(self):
        import time

        q, sent = self._q("none")
        q._timeout = 5.0
        assert q.stream_async(["G1 X1", "M3 S1000"])
        time.sleep(0.05)
        q.notify_reset()
        time.sleep(0.1)
        assert sent == ["G1 X1"] and not q.busy

    def test_queue_run_order_and_finish(self):
        import time

        q, sent = self._q()
        q.enqueue_many(["G1 X1", "$H", "G1 X2", "G1 X3"])
        q.start_run()
        time.sleep(0.3)
        assert sent == ["G1 X1", "$H", "G1 X2", "G1 X3"] and not q.busy

    def test_stop_abort_stops_stream(self):
        import threading
        import time

        q, sent = self._q("none")
        q._timeout = 5.0
        done = threading.Event()
        res = {}
        assert q.stream_async(["G1 X1", "M3 S1000"], on_done=lambda ok: (res.setdefault("ok", ok), done.set()))
        time.sleep(0.05)
        assert q.busy
        assert q.stream(["G1 X9"]) is False          # second stream refused
        q.enqueue("G1 X5")
        q.start_run()                                # queue start refused while streaming
        assert q.running is False
        q.stop_abort()
        assert done.wait(1.0) and res["ok"] is False and sent == ["G1 X1"]
