"""Kinematics tab -- TCP/World coordinate IK controls + DH table.

Extracted from monolith lines 1057-1076 + tcp_world_kinematics_frame.py.
The backend IK solver lives in ``robotrol.kinematics.ik``, DH model loading in
``robotrol.kinematics.dh_model``, and FK in ``robotrol.kinematics.fk``.
This module contains **only** the GUI layer.
"""

from __future__ import annotations

import json
import logging
import math
import os
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox
from typing import Any, Dict, List, Optional, Tuple

from robotrol.gui.speed import link_feed_to_slider, speed_ratio

logger = logging.getLogger(__name__)

# Joint axis naming convention (Moveo / 6-DOF)
AXES: List[str] = ["A", "X", "Y", "B", "Z", "C"]


# ---------------------------------------------------------------------------
#  Helpers
# ---------------------------------------------------------------------------

def _fmt(val: object, digits: int = 4) -> str:
    try:
        return f"{float(val):.{digits}f}"
    except (TypeError, ValueError):
        return "0." + "0" * digits


def _wrap180(a: float) -> float:
    return ((a + 180.0) % 360.0) - 180.0


def _rpy_to_R(roll_deg: float, pitch_deg: float, yaw_deg: float) -> List[List[float]]:
    """ZYX rotation matrix from Euler angles (degrees)."""
    yr = math.radians(yaw_deg)
    pr = math.radians(pitch_deg)
    rr = math.radians(roll_deg)
    cy, sy = math.cos(yr), math.sin(yr)
    cp, sp = math.cos(pr), math.sin(pr)
    cr, sr = math.cos(rr), math.sin(rr)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


# ---------------------------------------------------------------------------
#  TcpKinematicsPanel -- the main body of the Kinematics tab
# ---------------------------------------------------------------------------

class TcpKinematicsPanel(ttk.Frame):
    """TCP pose input mask, IK solve, DH parameter table, and G-code preview.

    This is the refactored equivalent of the monolith's ``TcpKinematicsFrame``.
    Heavy math is delegated to ``robotrol.kinematics.*`` modules.
    """

    def __init__(self, master: ttk.Widget, app: Any, client: Any):
        super().__init__(master)
        self.app = app
        self.client = client

        # Geometry from app (must contain L1..L4)
        self.geom: Dict[str, float] = getattr(app, "GEOM_DH", {
            "L1": 240.0, "L2": 230.0, "L3": 250.0, "L4": 180.0,
        })
        self._mirror_x = False
        self._last_tcp_joints: Optional[List[float]] = None

        # Scale orientation error (rad) to mm for DLS balancing
        self.rot_weight_mm = 100.0

        # --- IK solver ---
        try:
            from robotrol.kinematics.ik import IK6
            self.ik = IK6(self.geom)
        except ImportError:
            logger.warning("robotrol.kinematics.ik not available -- IK disabled")
            self.ik = None

        # --- DH model helpers ---
        try:
            from robotrol.kinematics.dh_model import DHModel
            self._dh_model_cls = DHModel
        except ImportError:
            self._dh_model_cls = None

        # --- tkinter variables ---
        self.D_ret = tk.DoubleVar(value=20.0)
        self.D_work = tk.DoubleVar(value=0.0)   # 0 = no WORK waypoint
        self.feed = tk.DoubleVar(value=3000.0)
        self.pitch_override = tk.DoubleVar(value=0.0)
        self.roll_override = tk.DoubleVar(value=0.0)
        self.anchor_mode = tk.StringVar(value="target")  # mask IS the target (v7.3 default)
        self.invert_u = tk.BooleanVar(value=False)
        self.lin_seg_mm = tk.DoubleVar(value=2.0)  # Linear move segment length

        # Gripper
        self.use_gripper = tk.BooleanVar(value=False)
        self.grip_s = tk.IntVar(value=1000)
        self.grip_pause_before_ms = tk.IntVar(value=0)
        self.grip_pause_after_ms = tk.IntVar(value=0)

        # TCP pose inputs
        self.tcp_x = tk.StringVar(value="0.00")
        self.tcp_y = tk.StringVar(value="0.00")
        self.tcp_z = tk.StringVar(value="0.00")
        self.tcp_roll = tk.StringVar(value="0.00")
        self.tcp_pitch = tk.StringVar(value="0.00")
        self.tcp_yaw = tk.StringVar(value="0.00")

        self.dh_vars: List[Tuple[tk.StringVar, tk.StringVar, tk.StringVar, tk.StringVar]] = []

        self._build_ui()
        link_feed_to_slider(app, self.feed)

    # ==================================================================
    #  DH model interaction
    # ==================================================================

    def _get_dh_defaults(self) -> List[Tuple[float, float, float, float]]:
        """Return DH rows (alpha, a, d, theta_off) in deg/mm."""
        dh = getattr(self.app, "dh", None)
        if dh is not None:
            try:
                rows = dh.dh_rows
                if len(rows) == 6:
                    return [
                        (r["alpha_deg"], r["a_mm"], r["d_mm"], r["theta_offset_deg"])
                        for r in rows
                    ]
            except (AttributeError, KeyError):
                pass

        # Fallback from geometry
        L1 = float(self.geom.get("L1", 240.0))
        L2 = float(self.geom.get("L2", 230.0))
        L3 = float(self.geom.get("L3", 250.0))
        L4 = float(self.geom.get("L4", 180.0))
        return [
            (90.0,  0.0, L1, 0.0),
            (0.0,   L2,  0.0, 90.0),
            (-90.0, 0.0, 0.0, -90.0),
            (90.0,  0.0, L3, 0.0),
            (-90.0, 0.0, 0.0, 0.0),
            (0.0,   0.0, L4, 0.0),
        ]

    def _read_dh_table(self) -> List[Dict[str, Any]]:
        """Read DH table from UI entries (values in deg/mm)."""
        table: List[Dict[str, Any]] = []
        for i, (v_alpha, v_a, v_d, v_t) in enumerate(self.dh_vars):
            def _f(var: tk.StringVar) -> float:
                try:
                    return float(var.get().replace(",", "."))
                except (ValueError, tk.TclError):
                    return 0.0

            axis = AXES[i] if i < len(AXES) else f"j{i+1}"
            table.append({
                "axis": axis,
                "alpha": _f(v_alpha),
                "a": _f(v_a),
                "d": _f(v_d),
                "theta_offset": _f(v_t),
            })
        return table

    def refresh_dh_table(self) -> None:
        """Refresh DH table entries from the current model / geometry."""
        if not self.dh_vars:
            return
        try:
            if hasattr(self.app, "GEOM_DH"):
                self.geom = self.app.GEOM_DH
        except AttributeError:
            pass
        dh_defaults = self._get_dh_defaults()
        for i, (alpha, a, d, theta_off) in enumerate(dh_defaults):
            if i >= len(self.dh_vars):
                break
            v_alpha, v_a, v_d, v_t = self.dh_vars[i]
            v_alpha.set(f"{alpha:.3f}")
            v_a.set(f"{a:.3f}")
            v_d.set(f"{d:.3f}")
            v_t.set(f"{theta_off:.3f}")

    # ==================================================================
    #  Joint helpers
    # ==================================================================

    def _get_current_joint_list(self) -> List[float]:
        """Return current machine positions in dh_rows order (profile-specific).

        Must use _dh_axes() order, not the hardcoded AXES list.
        For EB300: dh_rows = [A,X,Y,Z,B,C] but AXES = [A,X,Y,B,Z,C] — B/Z swapped!
        Passing AXES-ordered joints to _task_from_joints_ssot corrupts FK for EB300.
        """
        src = getattr(self.app, "axis_positions", {}) or {}
        joints: List[float] = []
        for ax in self._dh_axes():
            try:
                joints.append(float(src.get(ax, 0.0)))
            except (TypeError, ValueError):
                joints.append(0.0)
        return joints

    def _limits(self) -> Dict[str, Tuple[float, float]]:
        """Gather joint limits from app / DH model."""
        lims: Dict[str, Tuple[float, float]] = {}
        exec_limits = getattr(self.app, "axis_limits", {}) or {}
        use_exec = bool(
            getattr(self.app, "endstop_limits_enabled", False) and exec_limits
        )
        if use_exec:
            exec_eff = getattr(self.app, "_effective_axis_limits", None)
            if callable(exec_eff):
                for ax in AXES:
                    try:
                        lims[ax] = exec_eff(ax)
                    except (TypeError, ValueError, KeyError):
                        pass
            else:
                for ax in AXES:
                    if ax in exec_limits:
                        try:
                            lo, hi = exec_limits[ax]
                            lims[ax] = (float(lo), float(hi))
                        except (TypeError, ValueError):
                            pass

        for ax in AXES:
            if ax not in lims:
                lims[ax] = exec_limits.get(ax, (-180.0, 180.0))
        return lims

    def _limits_from(
        self, q_start: List[float], lims: Optional[Dict[str, Tuple[float, float]]] = None,
    ) -> Dict[str, Tuple[float, float]]:
        """Limits for a move starting at q_start.

        An axis that stands outside its limits (e.g. right after homing) may
        move back towards the allowed range, but not further out.
        """
        out = dict(lims if lims is not None else self._limits())
        for ax, v in zip(self._dh_axes(), q_start):
            lo, hi = out.get(ax, (-360.0, 360.0))
            out[ax] = (min(lo, v), max(hi, v))
        return out

    def _limit_reached(
        self, joints: Dict[str, float], lims: Dict[str, Tuple[float, float]],
        pos_err: float, rot_err_deg: float,
    ) -> List[str]:
        """Axes whose limit keeps the solver from reaching the target ([] = fine)."""
        if pos_err <= 1.0 and rot_err_deg <= 5.0:
            return []
        out = []
        for ax, v in joints.items():
            lo, hi = lims.get(ax, (-360.0, 360.0))
            if v <= lo + 1e-6 or v >= hi - 1e-6:
                out.append(ax)
        return out

    def _check_limits(
        self, joints: Dict[str, float], lims: Dict[str, Tuple[float, float]]
    ) -> bool:
        for ax, val in joints.items():
            lo, hi = lims.get(ax, (-999.0, 999.0))
            if not (lo <= val <= hi):
                return False
        return True

    # ==================================================================
    #  Pose helpers
    # ==================================================================

    def pose_to_mask_only(self) -> bool:
        """Copy current TCP pose from app into the input mask."""
        tcp_getter = getattr(self.app, "get_current_tcp_mm", None)
        if not callable(tcp_getter):
            return False
        try:
            tcp = tcp_getter()
        except (AttributeError, TypeError):
            tcp = None
        if not tcp:
            return False

        self.tcp_x.set(_fmt(tcp.get("X_mm", 0.0)))
        self.tcp_y.set(_fmt(tcp.get("Y_mm", 0.0)))
        self.tcp_z.set(_fmt(tcp.get("Z_mm", 0.0)))
        self.tcp_roll.set(_fmt(tcp.get("Roll_deg", 0.0)))
        self.tcp_pitch.set(_fmt(tcp.get("Pitch_deg", tcp.get("Tilt_deg", 0.0))))
        self.tcp_yaw.set(_fmt(tcp.get("Yaw_deg", 0.0)))
        return True

    def set_mask_from_current_pose(self) -> None:
        """Alias used by gamepad proxies."""
        self.pose_to_mask_only()

    def update_geom(self, geom: Dict[str, float]) -> None:
        """Reinitialize IK, mirror_x and refresh DH table after profile change."""
        if not geom:
            return
        self.geom = dict(geom)
        # Sync mirror_x so _task_from_joints fallback stays consistent with ssot
        dh = getattr(self.app, "dh", None)
        if dh is not None:
            try:
                self._mirror_x = bool(dh.post_transform.get("mirror_x", False))
            except Exception:
                pass
        try:
            from robotrol.kinematics.ik import IK6
            self.ik = IK6(self.geom)
        except (ImportError, KeyError) as exc:
            logger.warning("IK reinit failed after geom update: %s", exc)
            self.ik = None
        self.refresh_dh_table()

    # ==================================================================
    #  IK solve helpers
    # ==================================================================

    @staticmethod
    def _dh_transform(
        theta_deg: float, alpha_deg: float, a: float, d: float
    ) -> List[List[float]]:
        th = math.radians(theta_deg)
        al = math.radians(alpha_deg)
        ct, st = math.cos(th), math.sin(th)
        ca, sa = math.cos(al), math.sin(al)
        return [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ]

    @staticmethod
    def _mat_mul(a: List[List[float]], b: List[List[float]]) -> List[List[float]]:
        out = [[0.0] * 4 for _ in range(4)]
        for i in range(4):
            for j in range(4):
                out[i][j] = sum(a[i][k] * b[k][j] for k in range(4))
        return out

    def _task_from_joints(self, joints: List[float]) -> Tuple[List[float], List[List[float]]]:
        """FK from joint angles using current DH table UI values."""
        dh = self._read_dh_table()
        T: List[List[float]] = [
            [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1],
        ]
        for i, row in enumerate(dh):
            if i >= len(joints):
                break
            th = joints[i] + row["theta_offset"]
            Ti = self._dh_transform(th, row["alpha"], row["a"], row["d"])
            T = self._mat_mul(T, Ti)
        x, y, z = T[0][3], T[1][3], T[2][3]
        if self._mirror_x:
            x = -x
        R = [T[r][:3] for r in range(3)]
        return [x, y, z], R

    # ==================================================================
    #  Generate (IK solve for retreat -> target -> retreat sequence)
    # ==================================================================

    def _run(self) -> None:
        """Generate G-code preview.

        Mask is always the TARGET position (v7.3 semantics).
        Sequence:
          anchor="target"|"zero" : RET = target - u*D_ret
          anchor="retreat"       : RET = mask, TAR = mask + u*D_ret
          D_work > 0             : inserts WORK = target + u*D_work between TAR waypoints
        """
        try:
            x = float(self.tcp_x.get())
            y = float(self.tcp_y.get())
            z = float(self.tcp_z.get())
            pitch = float(self.tcp_pitch.get()) + self.pitch_override.get()
            roll = float(self.tcp_roll.get()) + self.roll_override.get()
        except (ValueError, tk.TclError) as exc:
            messagebox.showwarning("Input", f"Invalid pose value: {exc}")
            return

        d_ret = self.D_ret.get()
        d_work = self.D_work.get()
        feed = self.feed.get()
        yaw = float(self.tcp_yaw.get()) if self.tcp_yaw.get() else 0.0

        # Tool axis direction (z-column of rotation matrix) — world frame
        R = _rpy_to_R(roll, pitch, yaw)
        # For mirror_x robots R is DH-frame; world-frame z-col negates the x component
        if self._mirror_x:
            u = [-R[0][2], R[1][2], R[2][2]]
        else:
            u = [R[0][2], R[1][2], R[2][2]]
        norm = math.sqrt(sum(c * c for c in u))
        u = [c / norm for c in u] if norm > 1e-9 else [0.0, 0.0, 1.0]
        if self.invert_u.get():
            u = [-c for c in u]

        # Target and retreat from anchor_mode
        anchor = self.anchor_mode.get()
        if anchor == "retreat":
            retreat = [x, y, z]
            target = [x + u[0] * d_ret, y + u[1] * d_ret, z + u[2] * d_ret]
        else:
            # "target" or "zero": mask IS the target (v7.3 default)
            target = [x, y, z]
            retreat = [x - u[0] * d_ret, y - u[1] * d_ret, z - u[2] * d_ret]

        # Build waypoint list — base is always RET → TAR → RET (v7.3)
        if d_work > 1e-6:
            work = [target[i] + u[i] * d_work for i in range(3)]
            waypoints = [
                ("RET",  retreat),
                ("TAR",  target),
                ("WORK", work),
                ("TAR",  target),
                ("RET",  retreat),
            ]
        else:
            waypoints = [
                ("RET", retreat),
                ("TAR", target),
                ("RET", retreat),
            ]

        # DLS IK — profile-agnostic, post-transform aware.
        # Full 6D (rot_weight=100) so orientation is held constant across waypoints.
        # Position-only (rot_weight=0) left B/C joints free to drift, causing
        # arc-shaped Cartesian paths between joint-space G1 moves.
        dh_axes = self._dh_axes()
        target_R = _rpy_to_R(roll, pitch, yaw)
        q_init = self._start_joints()  # warm-start from current / planned pose

        # Blocks: first waypoint = PTP (single joint move from wherever the
        # robot is), all following waypoints = LIN (Cartesian straight line).
        blocks: List[Dict[str, Any]] = []
        plan_ok = True
        seg_kw = self._linear_kwargs()
        saved_rot_weight = self.rot_weight_mm
        self.rot_weight_mm = 100.0  # full 6D: keep orientation constant
        try:
            for idx, (label, pos) in enumerate(waypoints):
                if not plan_ok:
                    blocks.append({"label": label, "comment": f"; {label} -- skipped", "lines": [], "bad": True})
                    continue
                if idx == 0:
                    try:
                        lims = self._limits_from(q_init)
                        q, converged, pos_err, _re = self._solve_ik_iterative(
                            [pos[0], pos[1], pos[2]], target_R, q_init,
                            max_iters=120, pos_tol=0.1, rot_tol_deg=180.0,
                        )
                    except (ValueError, ZeroDivisionError) as exc:
                        blocks.append({"label": label, "comment": f"; {label} -- IK FAILED: {exc}", "lines": [], "bad": True})
                        plan_ok = False
                        continue
                    result = {ax: q[i] for i, ax in enumerate(dh_axes) if i < len(q)}
                    q_init = list(q)
                    ok = self._check_limits(result, lims)
                    stuck = self._limit_reached(result, lims, pos_err, 0.0)
                    if stuck:
                        ok = False
                        self._klog(f"Generate: joint limit reached ({', '.join(stuck)}).")
                    conv_tag = "" if converged else f"  [warn: err={pos_err:.1f}mm]"
                    gcode = "G90 G1 " + " ".join(
                        f"{ax}{result[ax]:.3f}" for ax in dh_axes if ax in result
                    ) + f" F{feed:.0f}"
                    blocks.append({"label": label, "comment": f"; {label} (PTP){conv_tag}", "lines": [gcode], "bad": not ok})
                    if not ok:
                        plan_ok = False
                else:
                    res = self._plan_linear_from(
                        q_init, [pos[0], pos[1], pos[2]], target_R, float(feed), **seg_kw,
                    )
                    if res is None:
                        blocks.append({"label": label, "comment": f"; {label} -- LIN FAILED (see log)", "lines": [], "bad": True})
                        plan_ok = False
                        continue
                    seg_lines, q_init = res
                    blocks.append({
                        "label": label,
                        "comment": f"; {label} (LIN, {len(seg_lines)} seg)",
                        "lines": seg_lines, "bad": False,
                    })
        finally:
            self.rot_weight_mm = saved_rot_weight

        # Gripper commands after the first TAR block
        if self.use_gripper.get():
            pause_before = self.grip_pause_before_ms.get()
            pause_after = self.grip_pause_after_ms.get()
            grip_val = self.grip_s.get()
            grip_lines = []
            if pause_before > 0:
                grip_lines.append(f"G4 P{pause_before / 1000.0:.3f}")
            grip_lines.append(f"M3 S{grip_val}")
            if pause_after > 0:
                grip_lines.append(f"G4 P{pause_after / 1000.0:.3f}")
            for bi, blk in enumerate(blocks):
                if blk["label"] == "TAR":
                    blocks.insert(bi + 1, {"label": "GRIP", "comment": "; GRIP", "lines": grip_lines, "bad": False})
                    break

        lines: List[str] = []
        bad_mask: List[bool] = []
        for blk in blocks:
            lines.append(blk["comment"])
            bad_mask.append(bool(blk["bad"]))
            for ln in blk["lines"]:
                lines.append(ln)
                bad_mask.append(bool(blk["bad"]))

        self._emit(lines, bad_mask)
        self._last_preview_lines = lines
        self._last_preview_blocks = blocks
        self._last_preview_ok = plan_ok
        self._last_preview_q_end = list(q_init) if plan_ok else None
        if not plan_ok:
            self._klog("Generate: path planning failed — execution blocked (see preview/log).")

    def _emit(self, lines: List[str], bad_mask: List[bool]) -> None:
        """Write G-code preview into the text widget with limit highlighting."""
        self.txt.configure(state="normal")
        self.txt.delete("1.0", tk.END)

        lims = self._limits()
        for i, ln in enumerate(lines):
            if not ln.strip():
                self.txt.insert(tk.END, "\n", "plain")
                continue

            is_bad = bad_mask[i] if i < len(bad_mask) else False
            parts = ln.split(" ")
            for part in parts:
                tag = "plain"
                for ax in AXES:
                    if part.startswith(ax) and len(part) > 1:
                        try:
                            val = float(part[len(ax):])
                            lo, hi = lims.get(ax, (-999, 999))
                            if lo <= val <= hi:
                                tag = "ok"
                            else:
                                tag = "bad_val"
                        except ValueError:
                            pass
                        break
                if is_bad and tag == "plain":
                    tag = "bad_val"
                self.txt.insert(tk.END, part + " ", tag)
            self.txt.insert(tk.END, "\n")

        self.txt.configure(state="disabled")

    def _execute_direct(self) -> None:
        """Send the last generated preview to the controller (ACK flow control)."""
        lines = getattr(self, "_last_preview_lines", None)
        if not lines:
            messagebox.showinfo("Execute", "No preview generated yet. Click 'Generate' first.")
            return
        if not getattr(self, "_last_preview_ok", True):
            messagebox.showwarning("Execute", "Path planning failed — see preview/log. Nothing sent.")
            return
        self.stream_motion(lines, getattr(self, "_last_preview_q_end", None))

    def _execute_from_tar(self) -> None:
        """Send sequence starting after the first TAR block (robot is already at TAR).

        Used when the robot is already at the target (e.g. gamepad solve_and_execute).
        The RET approach and the LIN move into TAR are skipped; gripper action and
        all following blocks are sent.
        """
        blocks = getattr(self, "_last_preview_blocks", None)
        if not blocks:
            return
        if not getattr(self, "_last_preview_ok", True):
            self._klog("Execute from TAR: path planning failed — nothing sent.")
            return
        start = 0
        for i, blk in enumerate(blocks):
            if blk.get("label") == "TAR":
                start = i + 1
                break
        lines: List[str] = []
        for blk in blocks[start:]:
            lines.extend(blk.get("lines", []))
        if lines:
            self.stream_motion(lines, getattr(self, "_last_preview_q_end", None))

    def _send_preview_to_cli(self) -> None:
        """Log preview to the app's CLI/log area."""
        lines = getattr(self, "_last_preview_lines", None)
        if not lines:
            return
        app_log = getattr(self.app, "log", None)
        if callable(app_log):
            for ln in lines:
                app_log(ln)

    def _send_preview_to_queue(self) -> None:
        """Push preview G-code into the app's command queue (if available)."""
        lines = getattr(self, "_last_preview_lines", None)
        if not lines:
            return
        if not getattr(self, "_last_preview_ok", True):
            self._klog("Send to Queue: path planning failed — nothing queued.")
            return
        queue_add = (
            getattr(self.app, "enqueue", None)
            or getattr(self.app, "add_to_queue", None)
        )
        if callable(queue_add):
            for ln in lines:
                stripped = ln.strip()
                if stripped and not stripped.startswith(";"):
                    queue_add(stripped)

    # ==================================================================
    #  DLS iterative IK (v7.3 parity) + move_tcp_pose / preview_tcp_gcode
    # ==================================================================

    def _dh_axes(self) -> List[str]:
        """Return joint axes in DH order from the active model (fallback to AXES)."""
        dh = getattr(self.app, "dh", None)
        if dh is not None:
            try:
                rows = dh.dh_rows
                axes = [str(r.get("axis", "")).strip().upper() for r in rows]
                axes = [a for a in axes if a]
                if axes:
                    return axes
            except Exception:
                pass
        return list(AXES)

    def _task_from_joints_ssot(
        self, joints: List[float]
    ) -> Tuple[List[float], List[List[float]]]:
        """FK using the SSOT DH model (post-transform aware) instead of UI table.

        Mirrors v7.3 ``TcpKinematicsFrame._task_from_joints`` so the iterative
        IK uses the same kinematic model as the FK display.
        """
        dh = getattr(self.app, "dh", None)
        if dh is None:
            return self._task_from_joints(joints)
        try:
            dh_rows = dh.dh_rows
        except Exception:
            return self._task_from_joints(joints)

        dh_axes = self._dh_axes()
        post = {}
        try:
            post = dh.post_transform or {}
        except Exception:
            post = {}
        offsets = post.get("sim_theta_offset_deg", {}) or {}
        scales = post.get("sim_theta_scale", {}) or {}

        T = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
        for i, ax in enumerate(dh_axes):
            row = dh_rows[i] if i < len(dh_rows) else {}
            alpha = float(row.get("alpha_deg", 0.0))
            a = float(row.get("a_mm", 0.0))
            d = float(row.get("d_mm", 0.0))
            theta_off = float(row.get("theta_offset_deg", 0.0))
            machine = float(joints[i]) if i < len(joints) else 0.0
            scale = float(scales.get(ax, 1.0))
            offset = float(offsets.get(ax, 0.0))
            model_joint = machine * scale + offset
            th = model_joint + theta_off
            Ti = self._dh_transform(th, alpha, a, d)
            T = self._mat_mul(T, Ti)

        tool = getattr(dh, "tool_matrix", None)  # flange -> TCP
        if tool is not None:
            T = self._mat_mul(T, tool)

        x, y, z = T[0][3], T[1][3], T[2][3]
        if bool(post.get("mirror_x")):
            x = -x
        R = [
            [T[0][0], T[0][1], T[0][2]],
            [T[1][0], T[1][1], T[1][2]],
            [T[2][0], T[2][1], T[2][2]],
        ]
        return [x, y, z], R

    # ── small matrix helpers ─────────────────────────────────────────

    @staticmethod
    def _transpose(mat: List[List[float]]) -> List[List[float]]:
        return [list(row) for row in zip(*mat)]

    @staticmethod
    def _mat_mul_generic(a: List[List[float]], b: List[List[float]]) -> List[List[float]]:
        rows, mid, cols = len(a), len(b), len(b[0])
        out = [[0.0] * cols for _ in range(rows)]
        for i in range(rows):
            for j in range(cols):
                out[i][j] = sum(a[i][k] * b[k][j] for k in range(mid))
        return out

    @staticmethod
    def _mat_add_diag(mat: List[List[float]], val: float) -> List[List[float]]:
        out = [row[:] for row in mat]
        for i in range(min(len(out), len(out[0]))):
            out[i][i] += val
        return out

    @staticmethod
    def _mat3_mul(a: List[List[float]], b: List[List[float]]) -> List[List[float]]:
        return [
            [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)
        ]

    @staticmethod
    def _mat3_transpose(a: List[List[float]]) -> List[List[float]]:
        return [[a[c][r] for c in range(3)] for r in range(3)]

    @staticmethod
    def _so3_log(R: List[List[float]]) -> List[float]:
        tr = R[0][0] + R[1][1] + R[2][2]
        cos_theta = max(-1.0, min(1.0, (tr - 1.0) * 0.5))
        theta = math.acos(cos_theta)
        if theta < 1e-8:
            return [0.0, 0.0, 0.0]
        if abs(math.pi - theta) < 1e-4:
            x = math.sqrt(max(0.0, (R[0][0] + 1.0) * 0.5))
            y = math.sqrt(max(0.0, (R[1][1] + 1.0) * 0.5))
            z = math.sqrt(max(0.0, (R[2][2] + 1.0) * 0.5))
            x = math.copysign(x, R[2][1] - R[1][2])
            y = math.copysign(y, R[0][2] - R[2][0])
            z = math.copysign(z, R[1][0] - R[0][1])
            return [theta * x, theta * y, theta * z]
        s = 2.0 * math.sin(theta)
        return [
            theta * (R[2][1] - R[1][2]) / s,
            theta * (R[0][2] - R[2][0]) / s,
            theta * (R[1][0] - R[0][1]) / s,
        ]

    def _pose_error(
        self,
        target_pos: List[float], target_R: List[List[float]],
        base_pos: List[float], base_R: List[List[float]],
    ) -> List[float]:
        dx = target_pos[0] - base_pos[0]
        dy = target_pos[1] - base_pos[1]
        dz = target_pos[2] - base_pos[2]
        R_err = self._mat3_mul(target_R, self._mat3_transpose(base_R))
        rot = self._so3_log(R_err)
        w = self.rot_weight_mm
        return [dx, dy, dz, w * rot[0], w * rot[1], w * rot[2]]

    @staticmethod
    def _invert_matrix(mat: List[List[float]]) -> List[List[float]]:
        n = len(mat)
        aug: List[List[float]] = []
        for i in range(n):
            row = [float(x) for x in mat[i]]
            row += [1.0 if i == j else 0.0 for j in range(n)]
            aug.append(row)
        for col in range(n):
            pivot = max(range(col, n), key=lambda r: abs(aug[r][col]))
            if abs(aug[pivot][col]) < 1e-9:
                raise ValueError("Jacobian is singular or ill-conditioned")
            if pivot != col:
                aug[col], aug[pivot] = aug[pivot], aug[col]
            piv = aug[col][col]
            for j in range(2 * n):
                aug[col][j] /= piv
            for r in range(n):
                if r == col:
                    continue
                factor = aug[r][col]
                if abs(factor) < 1e-12:
                    continue
                for j in range(2 * n):
                    aug[r][j] -= factor * aug[col][j]
        return [row[n:] for row in aug]

    @staticmethod
    def _mat_vec_mul(mat: List[List[float]], vec: List[float]) -> List[float]:
        return [sum(row[i] * vec[i] for i in range(len(vec))) for row in mat]

    # ── Jacobian + damped pseudo-inverse + iterative DLS solver ──────

    def _compute_jacobian(
        self, joints: List[float]
    ) -> Tuple[List[List[float]], List[float], List[List[float]]]:
        base_pos, base_R = self._task_from_joints_ssot(joints)
        delta = 0.1
        dof = len(joints)
        J = [[0.0] * dof for _ in range(6)]
        for j in range(dof):
            j2 = list(joints)
            j2[j] += delta
            p2, R2 = self._task_from_joints_ssot(j2)
            dp = [p2[0] - base_pos[0], p2[1] - base_pos[1], p2[2] - base_pos[2]]
            rot = self._so3_log(self._mat3_mul(R2, self._mat3_transpose(base_R)))
            w = self.rot_weight_mm
            d = [dp[0], dp[1], dp[2], w * rot[0], w * rot[1], w * rot[2]]
            for i in range(6):
                J[i][j] = d[i] / delta
        return J, base_pos, base_R

    def _damped_pinv(self, J: List[List[float]], lam: float) -> List[List[float]]:
        JT = self._transpose(J)
        JTJ = self._mat_mul_generic(JT, J)
        JTJ = self._mat_add_diag(JTJ, lam * lam)
        inv = self._invert_matrix(JTJ)
        return self._mat_mul_generic(inv, JT)

    def _solve_ik_iterative(
        self,
        target_pos: List[float], target_R: List[List[float]], q_init: List[float],
        max_iters: int = 80, pos_tol: float = 0.05, rot_tol_deg: float = 0.5,
        lims: Optional[Dict[str, Tuple[float, float]]] = None,
    ) -> Tuple[List[float], bool, float, float]:
        """DLS IK solver (machine angles, post-transform aware).

        lims: limits to use instead of the active ones.

        Returns (joints, converged, pos_err_mm, rot_err_deg).
        """
        joints = list(q_init)
        dh_axes = self._dh_axes()
        # Never shift or clamp the start angle: the motor would really turn that
        # far, and next to +-180 the target would flip to the other side.
        lims = self._limits_from(joints, lims)
        rot_tol_rad = math.radians(rot_tol_deg)
        max_step = 8.0

        def _n3(v: List[float]) -> float:
            return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])

        pos_err = 999.0
        rot_err = 999.0
        for _ in range(max_iters):
            J, base_pos, base_R = self._compute_jacobian(joints)
            d_task = self._pose_error(target_pos, target_R, base_pos, base_R)
            pos_err = _n3(d_task[:3])
            if self.rot_weight_mm > 1e-9:
                rot_err = _n3([
                    d_task[3] / self.rot_weight_mm,
                    d_task[4] / self.rot_weight_mm,
                    d_task[5] / self.rot_weight_mm,
                ])
            else:
                rot_err = _n3(d_task[3:])
            if pos_err <= pos_tol and rot_err <= rot_tol_rad:
                break
            J_inv = self._damped_pinv(J, lam=0.1)
            d_joint = self._mat_vec_mul(J_inv, d_task)
            max_abs = max((abs(v) for v in d_joint), default=0.0)
            scale = max_step / max_abs if (max_abs > max_step and max_abs > 1e-9) else 1.0
            for i in range(len(joints)):
                joints[i] += d_joint[i] * scale
                ax = dh_axes[i] if i < len(dh_axes) else None
                if ax is not None:
                    lo, hi = lims.get(ax, (-360.0, 360.0))
                    joints[i] = max(lo, min(hi, joints[i]))

        converged = pos_err <= pos_tol and rot_err <= rot_tol_rad
        return joints, converged, pos_err, math.degrees(rot_err)

    # ── public single-target API ─────────────────────────────────────

    def move_tcp_pose(
        self,
        x: float, y: float, z: float,
        roll_deg: float, pitch_deg: float, yaw_deg: float,
        feed: Optional[float] = None,
        allow_out_of_limits: bool = False,
        max_iters: Optional[int] = None,
        linear: bool = False,
        wait: Optional[bool] = None,
    ) -> bool:
        """Solve TCP target via DLS and move there.

        linear=False: single absolute G1 (joint-space interpolation, v7.3 parity).
        linear=True : Cartesian straight line (MoveL), segmented and streamed
                      with ACK flow control; limits are always enforced.
                      wait=None blocks in worker threads, runs async on the Tk thread.
        """
        if linear:
            return self.move_tcp_linear(
                x, y, z, roll_deg, pitch_deg, yaw_deg, feed=feed, run=True, wait=wait,
            )
        q_busy = self._motion_queue()
        if q_busy is not None and getattr(q_busy, "streaming", False):
            self._klog("TCP Move blocked: motion stream active.")
            return False
        try:
            joints = self._get_current_joint_list()
            target_R = _rpy_to_R(roll_deg, pitch_deg, yaw_deg)
            target_pos = [float(x), float(y), float(z)]
            _mi = max_iters if max_iters is not None else 80
            wide = {ax: (-180.0, 180.0) for ax in AXES} if allow_out_of_limits else None
            lims = self._limits_from(joints)
            q, _conv, pos_err, rot_err_deg = self._solve_ik_iterative(
                target_pos, target_R, joints,
                max_iters=_mi, pos_tol=0.05, rot_tol_deg=0.5, lims=wide,
            )
            dh_axes = self._dh_axes()
            jm = {ax: q[i] for i, ax in enumerate(dh_axes) if i < len(q)}

            log_fn = getattr(self.app, "log", None)
            if callable(log_fn) and (pos_err > 1.0 or rot_err_deg > 5.0):
                log_fn(
                    f"[IK warn] TCP Move: pos_err={pos_err:.2f}mm "
                    f"rot_err={rot_err_deg:.1f}deg target=({x:.1f},{y:.1f},{z:.1f})"
                )

            stuck = self._limit_reached(jm, lims, pos_err, rot_err_deg)
            if stuck and not allow_out_of_limits:
                if callable(log_fn):
                    log_fn(f"TCP Move blocked: joint limit reached ({', '.join(stuck)}).")
                return False
            if not self._check_limits(jm, lims):
                if not allow_out_of_limits:
                    if callable(log_fn):
                        log_fn("TCP Move blocked: joint limits exceeded.")
                    return False
                if callable(log_fn):
                    log_fn("TCP Move warning: limits exceeded (override).")

            F = float(feed) if feed is not None else float(self.feed.get())
            g = "G90 G1 " + " ".join(f"{ax}{jm[ax]:.3f}" for ax in dh_axes) + f" F{F:.0f}"
            try:
                self.client.send_line(g)
                if callable(log_fn):
                    log_fn(f"TCP Move: {g}")
            except Exception as exc:
                if callable(log_fn):
                    log_fn(f"TCP Move send failed: {exc}")
                return False

            # Update app's internal pose cache so the next IK call uses fresh state
            ax_pos = getattr(self.app, "axis_positions", None)
            mpos = getattr(self.app, "mpos", None)
            for ax, v in jm.items():
                if isinstance(ax_pos, dict):
                    ax_pos[ax] = float(v)
                if isinstance(mpos, dict):
                    mpos[ax] = float(v)
            self._last_tcp_joints = [jm[ax] for ax in dh_axes]
            return True
        except Exception as exc:
            log_fn = getattr(self.app, "log", None)
            if callable(log_fn):
                log_fn(f"TCP Move error: {exc}")
            return False

    # ── Gamepad stepping (Fixed TCP) ─────────────────────────────────

    STEP_MAX_LEAD_S = 0.6       # motion allowed to be outstanding on the controller
    STEP_LEAD_SPEED = 60.0      # deg/s, conservative joint speed for the lead estimate
    STEP_MAX_JUMP_DEG = 10.0    # largest joint change per step (as in MoveL)
    STEP_CHAIN_S = 1.0          # a step this recent is continued from its target
    STEP_MAX_PENDING = 3        # unacknowledged lines: the planner buffer is full
    STEP_FEED_MARGIN = 1.3      # lets the robot catch up with the commanded path

    def _is_connected(self) -> bool:
        return getattr(getattr(self.app, "serial", None), "ser", None) is not None

    def _pending_lines(self) -> int:
        """Unacknowledged lines.  A lost reply must not block the gamepad for good."""
        serial = getattr(self.app, "serial", None)
        n = int(getattr(serial, "pending_lines", 0) or 0)
        now = time.monotonic()
        idle = str(getattr(self.app, "machine_state", "") or "").lower().startswith("idle")
        if n != getattr(self, "_pending_seen", -1) or not idle:
            self._pending_seen, self._pending_t = n, now
        elif n and now - self._pending_t > 1.0:
            serial.pending_lines = 0
            return 0
        return n

    def _step_log(self, msg: str) -> None:
        """Log without flooding: gamepad steps repeat many times per second."""
        now = time.monotonic()
        if now - getattr(self, "_step_log_t", -10.0) >= 1.0:
            self._step_log_t = now
            self._klog(msg)

    def step_is_chained(self) -> bool:
        """True while the last step is recent: the next one continues from its target."""
        return (getattr(self, "_step_joints", None) is not None
                and time.monotonic() - getattr(self, "_step_time", -10.0) < self.STEP_CHAIN_S)

    def step_start_joints(self) -> Optional[List[float]]:
        """Joints the next gamepad step starts from, None = skip this step.

        Continues from the last commanded target, not from the live position,
        which lags behind and would make consecutive targets jump back and forth.
        None while the controller still has too much motion outstanding.
        """
        if self.is_motion_busy():
            return None
        live = self._get_current_joint_list()
        if not self._is_connected():
            return live
        if self._pending_lines() > self.STEP_MAX_PENDING:
            return None
        last = getattr(self, "_step_joints", None)
        recent = time.monotonic() - getattr(self, "_step_time", -10.0) < self.STEP_CHAIN_S
        if last is None or not recent or len(last) != len(live):
            state = str(getattr(self.app, "machine_state", "") or "").lower()
            if state.startswith(("run", "jog", "home", "homing", "hold", "alarm")):
                return None  # still moving: let it finish first
            return live
        speed = self.STEP_LEAD_SPEED
        step_feed = getattr(self, "_step_feed", 0.0) / 60.0
        if step_feed > 0.0:
            speed = min(speed, step_feed)
        lead = max((abs(a - b) for a, b in zip(last, live)), default=0.0)
        if lead / speed > self.STEP_MAX_LEAD_S:
            return None
        return list(last)

    def send_step_joints(self, q: List[float], feed: float) -> bool:
        """Send one absolute joint step and remember it as the commanded pose."""
        dh_axes = self._dh_axes()
        F = max(1.0, float(feed))
        g = "G90 G1 " + " ".join(f"{ax}{q[i]:.3f}" for i, ax in enumerate(dh_axes)) + f" F{F:.0f}"
        try:
            self.client.send_line(g)
        except Exception as exc:
            self._klog(f"TCP step send failed: {exc}")
            return False
        self._step_joints = list(q)
        self._step_time = time.monotonic()
        self._step_feed = F
        self._last_tcp_joints = list(q)
        if not self._is_connected():  # no status reports: keep the display in sync
            for cache in (getattr(self.app, "axis_positions", None), getattr(self.app, "mpos", None)):
                if isinstance(cache, dict):
                    cache.update({ax: float(q[i]) for i, ax in enumerate(dh_axes)})
        return True

    def step_tcp_pose(
        self,
        x: float, y: float, z: float,
        roll_deg: float, pitch_deg: float, yaw_deg: float,
        feed: float,
        max_iters: int = 15,
        duration: Optional[float] = None,
    ) -> bool:
        """One small gamepad TCP step.  False = nothing was sent.

        duration: time in s this step should take (sets the feed instead of
        ``feed``, which is a joint speed and says nothing about the TCP).
        """
        from robotrol.kinematics.linear import rot_angle_deg

        start = self.step_start_joints()
        if start is None:
            return False
        target_p, target_R = [float(x), float(y), float(z)], _rpy_to_R(roll_deg, pitch_deg, yaw_deg)
        p0, R0 = self._task_from_joints_ssot(start)
        if math.dist(p0, target_p) > 30.0 or rot_angle_deg(R0, target_R) > 15.0:
            self._step_log(
                "TCP step blocked: robot is no longer at the fixed pose. "
                "Press 'Fix from current TCP' (LT) first."
            )
            return False
        return self._step_to(start, target_p, target_R, feed, max_iters, duration) is not None

    def _step_to(
        self,
        start: List[float], target_p: List[float], target_R: List[List[float]],
        feed: float, max_iters: int = 15, duration: Optional[float] = None,
    ) -> Optional[List[float]]:
        """Solve and send one small step from start.  Returns the joints, None = blocked."""
        q, _conv, pos_err, rot_err = self._solve_ik_iterative(
            target_p, target_R, start, max_iters=max_iters, pos_tol=0.01, rot_tol_deg=0.05,
        )
        if pos_err > 1.0 or rot_err > 5.0:
            self._step_log(
                f"TCP step blocked: target not reachable "
                f"(pos_err={pos_err:.1f}mm rot_err={rot_err:.1f}deg, joint limit or singularity)."
            )
            return None
        jumps = [abs(a - b) for a, b in zip(q, start)]
        jump = max(jumps, default=0.0)
        if jump > self.STEP_MAX_JUMP_DEG:
            ax = self._dh_axes()[jumps.index(jump)]
            self._step_log(
                f"TCP step blocked: {ax} would jump {jump:.0f}deg (wrist singularity). "
                f"Move another direction or bend the wrist first."
            )
            return None
        if jump < 0.0005:
            return list(start)  # below the resolution of the G-code: nothing to send yet
        if duration:
            feed = min(20000.0, math.dist(q, start) / duration * 60.0 * self.STEP_FEED_MARGIN)
        return q if self.send_step_joints(q, feed) else None

    def step_joint_c(self, delta_deg: float, feed: float) -> Optional[List[float]]:
        """Turn only C by delta_deg.  Returns the new joints, None = not sent."""
        start = self.step_start_joints()
        axes = self._dh_axes()
        if start is None or "C" not in axes:
            return None
        i = axes.index("C")
        lo, hi = self._limits().get("C", (-180.0, 180.0))
        q = list(start)
        q[i] = max(min(lo, start[i]), min(max(hi, start[i]), start[i] + float(delta_deg)))
        if abs(q[i] - start[i]) < 1e-6:
            return None
        return q if self.send_step_joints(q, feed) else None

    # ── Continuous re-orientation about the TCP (hold button / stick) ──

    TOOL_ROT_SPEED = 30.0       # deg/s at full deflection and the default speed slider
    TOOL_ROT_MAX_SPEED = 120.0  # deg/s
    TOOL_ROT_MAX_STEP = 3.0     # deg per step while the controller is catching up

    def step_tool_orient(
        self, delta_deg: Tuple[float, float, float], duration: Optional[float] = None,
        feed: float = 3000.0, frame: str = "tool",
    ) -> Optional[List[float]]:
        """One small rotation about the TCP.  Returns the joints, None = not sent.

        delta_deg = rotation vector (deg) about x, y, z: tool axes (x = tilt,
        y = yaw, z = rotate about the tool axis) or, with frame="world", the
        world axes.  The TCP position stays.  Position and orientation are taken
        from the commanded target, not from the reached pose, so the small IK
        error of each step cannot add up to a drift.
        """
        from robotrol.kinematics.linear import so3_exp

        start = self.step_start_joints()
        if start is None:
            return None
        p0, R0 = self._task_from_joints_ssot(start)
        cmd = getattr(self, "_orient_cmd", None)
        # Keep the target while the chain of these steps is unbroken; checking the
        # reached pose instead would let the IK residual near a singularity add up.
        if (cmd is None or not self.step_is_chained()
                or getattr(self, "_step_joints", None) != cmd[0]):
            cmd = (None, list(p0), R0)  # new motion, or something else moved meanwhile
        w = [math.radians(float(v)) for v in delta_deg]
        if frame == "world":
            dh = getattr(self.app, "dh", None)
            post = getattr(dh, "post_transform", None) or {}
            if post.get("mirror_x"):        # R is in the DH frame: x of the world is mirrored
                w = [w[0], -w[1], -w[2]]
            target_R = self._mat3_mul(so3_exp(w), cmd[2])
        else:
            target_R = self._mat3_mul(cmd[2], so3_exp(w))
        q = self._step_to(start, cmd[1], target_R, feed, duration=duration)
        # Keyed to the commanded joints: a step below the G-code resolution is
        # not sent, and the next one adds to it.
        self._orient_cmd = (getattr(self, "_step_joints", None), cmd[1], target_R) if q is not None else None
        return q

    def step_tool_axis(
        self, delta_deg: float, duration: Optional[float] = None, feed: float = 3000.0,
    ) -> Optional[List[float]]:
        """One small step about the tool's own z axis (see step_tool_orient)."""
        return self.step_tool_orient((0.0, 0.0, delta_deg), duration=duration, feed=feed)

    def jog_tool_orient(
        self, dx: float, dy: float, dz: float, factor: float = 1.0, frame: str = "tool",
    ) -> Optional[List[float]]:
        """Called repeatedly while a button/stick is held: deflections -1..1 about
        x (tilt), y (yaw), z (rotate) give direction and share of the speed.  The
        step follows the time that really passed, so the speed does not depend on
        how often this is called."""
        k = self.TOOL_ROT_SPEED * speed_ratio(self.app) * float(factor)
        rate = [k * float(v) for v in (dx, dy, dz)]
        speed = math.sqrt(sum(v * v for v in rate))
        if speed < 0.05:
            return None
        if speed > self.TOOL_ROT_MAX_SPEED:
            rate = [v * self.TOOL_ROT_MAX_SPEED / speed for v in rate]
            speed = self.TOOL_ROT_MAX_SPEED
        now = time.monotonic()
        if now - getattr(self, "_tool_jog_call", -10.0) > 0.15:   # released in between
            self._tool_jog_step = now - 0.02
        self._tool_jog_call = now
        dt = min(now - self._tool_jog_step, 0.1, self.TOOL_ROT_MAX_STEP / speed)
        if dt <= 0.0:
            return None
        q = self.step_tool_orient([v * dt for v in rate], duration=dt, frame=frame)
        if q is not None:
            self._tool_jog_step = now   # not sent: the next step makes up for it
        return q

    def jog_tool_axis(self, deflection: float, factor: float = 1.0) -> Optional[List[float]]:
        """Rotate about the tool axis only (see jog_tool_orient)."""
        return self.jog_tool_orient(0.0, 0.0, deflection, factor)

    def preview_tcp_gcode(
        self,
        x: float, y: float, z: float,
        roll_deg: float, pitch_deg: float, yaw_deg: float,
        feed: Optional[float] = None,
    ) -> Optional[Dict[str, Any]]:
        """DLS IK preview — returns the would-be G1 line without sending."""
        try:
            joints = self._get_current_joint_list()
            target_R = _rpy_to_R(roll_deg, pitch_deg, yaw_deg)
            target_pos = [float(x), float(y), float(z)]
            q, _conv, _pe, _re = self._solve_ik_iterative(
                target_pos, target_R, joints,
                max_iters=80, pos_tol=0.05, rot_tol_deg=0.5,
            )
            dh_axes = self._dh_axes()
            jm = {ax: q[i] for i, ax in enumerate(dh_axes) if i < len(q)}
            lims = self._limits()
            eff = self._limits_from(joints, lims)
            ok = self._check_limits(jm, eff) and not self._limit_reached(jm, eff, _pe, _re)
            F = float(feed) if feed is not None else float(self.feed.get())
            g = "G90 G1 " + " ".join(f"{ax}{jm[ax]:.3f}" for ax in dh_axes) + f" F{F:.0f}"
            return {"gcode": g, "limits": lims, "ok": ok, "joints": jm}
        except Exception as exc:
            log_fn = getattr(self.app, "log", None)
            if callable(log_fn):
                log_fn(f"TCP Preview error: {exc}")
            return None

    # ── Cartesian linear move (MoveL) ────────────────────────────────

    def _klog(self, msg: str) -> None:
        log_fn = getattr(self.app, "log", None)
        if callable(log_fn):
            log_fn(msg)
        else:
            logger.info(msg)

    def _motion_queue(self) -> Any:
        q = getattr(self.app, "queue", None)
        return q if q is not None and hasattr(q, "stream") else None

    def is_motion_busy(self) -> bool:
        q = self._motion_queue()
        return bool(q is not None and getattr(q, "busy", False))

    def _start_joints(self) -> List[float]:
        """Joint start for planning: planned end of the last stream while the
        machine may still be executing it, otherwise the live position."""
        planned = getattr(self, "_last_tcp_joints", None)
        t_end = float(getattr(self, "_last_stream_end", 0.0) or 0.0)
        state = str(getattr(self.app, "machine_state", "") or "").lower()
        if planned is not None and (
            self.is_motion_busy()
            or (time.time() - t_end) < 1.0
            or (state and "idle" not in state)
        ):
            return list(planned)
        return self._get_current_joint_list()

    def _plan_linear_from(
        self,
        q_start: List[float],
        target_p: List[float],
        target_R: List[List[float]],
        tcp_feed: float,
        seg_len_mm: float = 2.0,
        seg_rot_deg: float = 1.0,
        rot_feed_deg_min: Optional[float] = None,
        max_joint_jump_deg: float = 10.0,
    ) -> Optional[Tuple[List[str], List[float]]]:
        """Plan one LIN move from joint state q_start. Returns (lines, q_end) or None."""
        from robotrol.kinematics.linear import joint_feed, plan_linear, rot_angle_deg

        if rot_feed_deg_min is None:
            rot_feed_deg_min = 0.6 * tcp_feed  # 1800 deg/min at 3000 mm/min
        q_prev = list(q_start)
        try:
            p_prev, R_prev = self._task_from_joints_ssot(q_prev)
            poses = plan_linear(p_prev, R_prev, target_p, target_R, seg_len_mm, seg_rot_deg)
        except (ValueError, TypeError) as exc:
            self._klog(f"Linear move: planning failed: {exc}")
            return None

        dh_axes = self._dh_axes()
        base_lims = self._limits()
        lines: List[str] = []
        n = len(poses)
        for i, (p, R) in enumerate(poses, start=1):
            lims = self._limits_from(q_prev, base_lims)
            q, conv, pos_err, rot_err_deg = self._solve_ik_iterative(
                p, R, q_prev, max_iters=80, pos_tol=0.05, rot_tol_deg=0.5,
            )
            if not conv and (pos_err > 0.5 or rot_err_deg > 1.0):
                at = [ax for k, ax in enumerate(dh_axes) if k < len(q)
                      and not lims[ax][0] + 1e-6 < q[k] < lims[ax][1] - 1e-6]
                if at:
                    self._klog(f"Linear move: joint limit reached ({', '.join(at)}).")
                self._klog(
                    f"Linear move aborted: IK failed at segment {i}/{n} "
                    f"(pos_err={pos_err:.2f}mm rot_err={rot_err_deg:.1f}deg) "
                    f"at ({p[0]:.1f},{p[1]:.1f},{p[2]:.1f}) — target unreachable?"
                )
                return None
            jm = {ax: q[k] for k, ax in enumerate(dh_axes) if k < len(q)}
            if not self._check_limits(jm, lims):
                bad = [
                    ax for ax, v in jm.items()
                    if not (lims.get(ax, (-999.0, 999.0))[0] <= v <= lims.get(ax, (-999.0, 999.0))[1])
                ]
                self._klog(
                    f"Linear move aborted: joint limits exceeded at segment {i}/{n} ({', '.join(bad)})."
                )
                return None
            dq = [q[k] - q_prev[k] for k in range(len(q))]
            jump = max((abs(v) for v in dq), default=0.0)
            if jump > max_joint_jump_deg:
                self._klog(
                    f"Linear move aborted: joint jump {jump:.1f}deg at segment {i}/{n} "
                    f"(singularity / configuration flip)."
                )
                return None
            F = joint_feed(
                dq, math.dist(p_prev, p), rot_angle_deg(R_prev, R),
                tcp_feed, rot_feed_deg_min,
            )
            lines.append(
                "G90 G1 " + " ".join(f"{ax}{jm[ax]:.3f}" for ax in dh_axes) + f" F{F:.0f}"
            )
            q_prev, p_prev, R_prev = q, p, R
        return lines, q_prev

    def plan_tcp_linear(
        self,
        x: float, y: float, z: float,
        roll_deg: float, pitch_deg: float, yaw_deg: float,
        feed: Optional[float] = None,
        q_start: Optional[List[float]] = None,
        **plan_kwargs: Any,
    ) -> Optional[List[str]]:
        """Plan a straight-line TCP move (from q_start or the current pose).

        Every segment is IK-solved and validated (convergence, limits, joint
        jumps) before anything is returned; None means: do not move.
        Feed is TCP speed in mm/min (per-segment joint F is computed).
        """
        res = self.plan_tcp_path(
            [(x, y, z, roll_deg, pitch_deg, yaw_deg)], feed=feed, q_start=q_start, **plan_kwargs,
        )
        return res[0] if res else None

    def plan_tcp_path(
        self,
        waypoints: List[Tuple[float, float, float, float, float, float]],
        feed: Optional[float] = None,
        q_start: Optional[List[float]] = None,
        **plan_kwargs: Any,
    ) -> Optional[Tuple[List[str], List[float]]]:
        """Plan consecutive LIN moves through (x, y, z, roll, pitch, yaw) waypoints.

        Returns (lines, q_end) or None if any segment fails.
        """
        tcp_feed = float(feed) if feed is not None else float(self.feed.get())
        q = list(q_start) if q_start is not None else self._start_joints()
        lines: List[str] = []
        for (x, y, z, r, p, yw) in waypoints:
            res = self._plan_linear_from(
                q, [float(x), float(y), float(z)], _rpy_to_R(r, p, yw), tcp_feed, **plan_kwargs,
            )
            if res is None:
                return None
            seg_lines, q = res
            lines.extend(seg_lines)
        return lines, q

    def stream_motion(
        self, lines: List[str], q_end: Optional[List[float]], wait: Optional[bool] = None,
    ) -> bool:
        """Send motion lines with ACK flow control via the G-code queue.

        wait=None: block when called from a worker thread, run in background
        when called from the Tk main thread (keeps the GUI responsive).
        """
        q = self._motion_queue()
        if q is None:
            self._klog("Motion: no G-code queue available.")
            return False
        if q.busy:
            self._klog("Motion blocked: queue/stream busy.")
            return False
        if wait is None:
            wait = threading.current_thread() is not threading.main_thread()

        def _done(ok: bool) -> None:
            self._last_stream_end = time.time()
            self._step_joints = None  # the robot is elsewhere now: no chaining
            if not ok:
                self._last_tcp_joints = None  # end pose unknown -> use live position
                self._klog("Motion stream did not complete.")

        self._last_tcp_joints = list(q_end) if q_end is not None else None
        self._last_stream_end = time.time()
        if q_end is not None:
            jm = {ax: q_end[i] for i, ax in enumerate(self._dh_axes()) if i < len(q_end)}
            ax_pos = getattr(self.app, "axis_positions", None)
            if isinstance(ax_pos, dict):
                ax_pos.update({k: float(v) for k, v in jm.items()})
        if wait:
            ok = q.stream(lines)
            _done(ok)
            return ok
        return bool(q.stream_async(lines, on_done=_done))

    def move_tcp_linear(
        self,
        x: float, y: float, z: float,
        roll_deg: float, pitch_deg: float, yaw_deg: float,
        feed: Optional[float] = None,
        run: bool = True,
        wait: Optional[bool] = None,
        **plan_kwargs: Any,
    ) -> bool:
        """Linear TCP move.  run=True: stream now (ACK flow control);
        run=False: append the segments to the G-code queue."""
        q = self._motion_queue()
        if q is None:
            self._klog("Linear move: no G-code queue available.")
            return False
        if q.busy:
            self._klog("Linear move blocked: queue/stream busy.")
            return False
        res = self.plan_tcp_path(
            [(x, y, z, roll_deg, pitch_deg, yaw_deg)], feed=feed, **plan_kwargs,
        )
        if res is None:
            return False
        lines, q_end = res
        self._klog(f"Linear move planned: {len(lines)} segment(s).")
        if not run:
            q.enqueue_many(lines)
            return True
        return self.stream_motion(lines, q_end, wait=wait)

    def rotate_tool_axis(
        self, delta_deg: float, feed: Optional[float] = None, wait: Optional[bool] = None,
    ) -> bool:
        """Turn the tool about its own approach axis (TCP z) by delta_deg.

        The TCP position and the direction of the tool axis stay fixed; only the
        tool turns about it.  Solved via IK (not just joint C), because a tool
        mounted at an angle (e.g. PAROL6 gripper) does not turn about the C axis.
        Planned as a linear move, so the TCP stays in place during the rotation.
        """
        q = self._motion_queue()
        if q is None:
            self._klog("Tool rotate: no G-code queue available.")
            return False
        if q.busy:
            self._klog("Tool rotate blocked: queue/stream busy.")
            return False
        q0 = self._start_joints()
        p, R = self._task_from_joints_ssot(q0)
        a = math.radians(float(delta_deg))
        c, s = math.cos(a), math.sin(a)
        Rz = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
        target_R = self._mat3_mul(R, Rz)  # right-multiply = about the tool's own z
        tcp_feed = float(feed) if feed is not None else float(self.feed.get())
        res = self._plan_linear_from(q0, list(p), target_R, tcp_feed)
        if res is None:
            self._klog(f"Tool rotate {delta_deg:+.0f}deg not possible (see above).")
            return False
        lines, q_end = res
        self._klog(f"Tool rotate {delta_deg:+.0f}deg about tool axis: {len(lines)} segment(s).")
        return self.stream_motion(lines, q_end, wait=wait)

    def _mask_target(self) -> Optional[Tuple[float, float, float, float, float, float]]:
        """Read the target pose from the input mask (same semantics as Generate)."""
        try:
            x = float(self.tcp_x.get())
            y = float(self.tcp_y.get())
            z = float(self.tcp_z.get())
            pitch = float(self.tcp_pitch.get()) + self.pitch_override.get()
            roll = float(self.tcp_roll.get()) + self.roll_override.get()
            yaw = float(self.tcp_yaw.get()) if self.tcp_yaw.get() else 0.0
        except (ValueError, tk.TclError) as exc:
            messagebox.showwarning("Input", f"Invalid pose value: {exc}")
            return None
        return x, y, z, roll, pitch, yaw

    def _linear_kwargs(self) -> Dict[str, float]:
        try:
            seg = float(self.lin_seg_mm.get())
        except (ValueError, tk.TclError, AttributeError):
            seg = 2.0
        return {"seg_len_mm": max(0.5, seg)}

    def _linear_execute(self) -> None:
        tgt = self._mask_target()
        if tgt is None:
            return
        self.move_tcp_linear(*tgt, run=True, **self._linear_kwargs())

    def _linear_to_queue(self) -> None:
        tgt = self._mask_target()
        if tgt is None:
            return
        self.move_tcp_linear(*tgt, run=False, **self._linear_kwargs())

    def _save_dh_to_json(self) -> None:
        """Save DH parameters from UI to JSON model file."""
        path = os.path.join(os.path.dirname(__file__), "..", "..", "model", "dh.json")
        try:
            if os.path.isfile(path):
                with open(path, "r", encoding="utf-8") as fh:
                    model = json.load(fh)
            else:
                model = {}
        except (json.JSONDecodeError, OSError):
            model = {}

        model["convention"] = "DH"
        model["units"] = {"length": "m", "angle": "rad"}
        model["joint_order"] = list(AXES)

        dh = self._read_dh_table()
        joints_out: List[Dict[str, Any]] = []
        for i, row in enumerate(dh):
            joints_out.append({
                "name": f"joint{i+1}_{row['axis']}",
                "axis": row["axis"],
                "a": float(row["a"]) / 1000.0,
                "alpha": math.radians(float(row["alpha"])),
                "d": float(row["d"]) / 1000.0,
                "theta_offset": math.radians(float(row["theta_offset"])),
                "q_min": -math.pi,
                "q_max": math.pi,
                "source_note": "Updated via kinematics tab UI.",
            })
        model["joints"] = joints_out

        # Try saving through app profile API first
        save_fn = getattr(self.app, "save_dh_model_to_profile", None)
        if callable(save_fn):
            ok, msg = save_fn(model)
            logger.info(msg)
        else:
            try:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, "w", encoding="utf-8") as fh:
                    json.dump(model, fh, indent=2, ensure_ascii=True)
                logger.info("DH parameters saved to %s", path)
            except OSError as exc:
                logger.error("Failed to save DH: %s", exc)

    def _save_settings_to_profile(self) -> None:
        """Save kinematics tab settings to app profile."""
        save_all = getattr(self.app, "save_all_kinematics_settings", None)
        if callable(save_all):
            save_all()
            return

        save_section = getattr(self.app, "set_profile_section", None)
        if callable(save_section):
            payload = {"kinematics": self.get_settings()}
            save_section("kinematics_settings", payload, save=True)

    def _load_settings_from_profile(self) -> None:
        """Load kinematics tab settings from app profile."""
        load_all = getattr(self.app, "load_all_kinematics_settings", None)
        if callable(load_all):
            load_all()
            return

        get_section = getattr(self.app, "get_profile_section", None)
        if callable(get_section):
            data = get_section("kinematics_settings", default=None)
            if isinstance(data, dict):
                kin = data.get("kinematics", data)
                self.apply_settings(kin)

    def get_settings(self) -> Dict[str, Any]:
        """Return a dict of all saveable settings."""
        return {
            "D_ret": self.D_ret.get(),
            "D_work": self.D_work.get(),
            "feed": self.feed.get(),
            "pitch_override": self.pitch_override.get(),
            "roll_override": self.roll_override.get(),
            "invert_u": self.invert_u.get(),
            "anchor_mode": self.anchor_mode.get(),
            "use_gripper": self.use_gripper.get(),
            "grip_s": self.grip_s.get(),
            "grip_pause_before_ms": self.grip_pause_before_ms.get(),
            "grip_pause_after_ms": self.grip_pause_after_ms.get(),
        }

    def apply_settings(self, data: Dict[str, Any]) -> None:
        """Restore settings from a dict."""
        if not isinstance(data, dict):
            return

        def _set(var: Any, key: str, conv: type = float) -> None:
            if key in data:
                try:
                    var.set(conv(data[key]))
                except (TypeError, ValueError, tk.TclError):
                    pass

        _set(self.D_ret, "D_ret")
        _set(self.D_work, "D_work")
        _set(self.feed, "feed")
        _set(self.pitch_override, "pitch_override")
        _set(self.roll_override, "roll_override")
        _set(self.invert_u, "invert_u", bool)
        if "anchor_mode" in data:
            self.anchor_mode.set(str(data["anchor_mode"]))
        _set(self.use_gripper, "use_gripper", bool)
        _set(self.grip_s, "grip_s", int)
        _set(self.grip_pause_before_ms, "grip_pause_before_ms", int)
        _set(self.grip_pause_after_ms, "grip_pause_after_ms", int)

    # ==================================================================
    #  UI BUILD
    # ==================================================================

    def _poll_live_tcp(self) -> None:
        """Update the live TCP label from FK every 200 ms."""
        tcp_getter = getattr(self.app, "get_current_tcp_mm", None)
        if callable(tcp_getter):
            try:
                tcp = tcp_getter()
                self._live_tcp_var.set(
                    f"Current TCP:  "
                    f"X={tcp.get('X_mm', 0.0):8.2f}  "
                    f"Y={tcp.get('Y_mm', 0.0):8.2f}  "
                    f"Z={tcp.get('Z_mm', 0.0):8.2f}  "
                    f"Roll={tcp.get('Roll_deg', 0.0):7.2f}  "
                    f"Pitch={tcp.get('Pitch_deg', 0.0):7.2f}  "
                    f"Yaw={tcp.get('Yaw_deg', 0.0):7.2f}"
                )
            except Exception:
                pass
        self.after(200, self._poll_live_tcp)

    def _build_ui(self) -> None:
        self.columnconfigure(0, weight=1)
        self.rowconfigure(2, weight=1)

        # --- Live TCP display ---
        self._live_tcp_var = tk.StringVar(value="Current TCP:  (no FK data yet)")
        live_frame = ttk.Frame(self)
        live_frame.grid(row=0, column=0, sticky="ew", padx=4, pady=(4, 0))
        ttk.Label(
            live_frame,
            textvariable=self._live_tcp_var,
            font=("Consolas", 9, "bold"),
            foreground="#0055aa",
        ).pack(side=tk.LEFT, padx=4)
        ttk.Button(
            live_frame, text="-> Maske", command=self.pose_to_mask_only,
        ).pack(side=tk.LEFT, padx=8)
        self.after(200, self._poll_live_tcp)

        # --- Top: 4-column layout ---
        top = ttk.Frame(self)
        top.grid(row=1, column=0, sticky="nsew", padx=4, pady=4)
        for c in range(4):
            top.columnconfigure(c, weight=1)

        # Column 1: TCP Pose Input
        self._build_pose_column(top)
        # Column 2: Parameters
        self._build_params_column(top)
        # Column 3: Gripper / Sequence
        self._build_gripper_column(top)
        # Column 4: DH Parameters
        self._build_dh_column(top)

        # --- Buttons (inside top frame) ---
        btn_frame = ttk.Frame(top)
        btn_frame.grid(row=1, column=0, columnspan=4, pady=6)
        ttk.Button(btn_frame, text="Generate", command=self._run).pack(
            side=tk.LEFT, padx=5,
        )
        ttk.Button(btn_frame, text="Save DH", command=self._save_dh_to_json).pack(
            side=tk.LEFT, padx=5,
        )
        ttk.Button(btn_frame, text="Send to CLI", command=self._send_preview_to_cli).pack(
            side=tk.LEFT, padx=5,
        )
        ttk.Button(btn_frame, text="Execute", command=self._execute_direct).pack(
            side=tk.LEFT, padx=5,
        )
        ttk.Button(btn_frame, text="Send to Queue", command=self._send_preview_to_queue).pack(
            side=tk.LEFT, padx=5,
        )
        ttk.Separator(btn_frame, orient="vertical").pack(
            side=tk.LEFT, fill="y", padx=8, pady=2,
        )
        ttk.Button(btn_frame, text="Linear Move", command=self._linear_execute).pack(
            side=tk.LEFT, padx=5,
        )
        ttk.Button(btn_frame, text="Linear -> Queue", command=self._linear_to_queue).pack(
            side=tk.LEFT, padx=5,
        )
        ttk.Label(btn_frame, text="Seg mm:").pack(side=tk.LEFT, padx=(5, 1))
        ttk.Spinbox(
            btn_frame, from_=0.5, to=20.0, increment=0.5, width=5,
            textvariable=self.lin_seg_mm,
        ).pack(side=tk.LEFT)
        ttk.Separator(btn_frame, orient="vertical").pack(
            side=tk.LEFT, fill="y", padx=8, pady=2,
        )
        ttk.Button(btn_frame, text="Save Settings", command=self._save_settings_to_profile).pack(
            side=tk.LEFT, padx=5,
        )
        ttk.Button(btn_frame, text="Load Settings", command=self._load_settings_from_profile).pack(
            side=tk.LEFT, padx=5,
        )

        # --- Preview ---
        preview = ttk.LabelFrame(self, text="G-code preview")
        preview.grid(row=2, column=0, sticky="nsew", padx=4, pady=4)
        preview.columnconfigure(0, weight=1)
        preview.rowconfigure(0, weight=1)

        self.txt = tk.Text(preview, height=4, wrap="none")
        self.txt.grid(row=0, column=0, sticky="nsew")
        sb = ttk.Scrollbar(preview, orient="vertical", command=self.txt.yview)
        sb.grid(row=0, column=1, sticky="ns")
        self.txt.configure(yscrollcommand=sb.set)
        self.txt.tag_configure("ok", background="#e8ffe8")
        self.txt.tag_configure("bad_val", background="#ffd0d0")
        self.txt.tag_configure("plain", background="white")

    def _build_pose_column(self, parent: ttk.Widget) -> None:
        col = ttk.LabelFrame(parent, text="TCP Pose Input (mm / deg)")
        col.grid(row=0, column=0, sticky="nsew", padx=4, pady=4)

        fields = [
            ("X [mm]", self.tcp_x),
            ("Y [mm]", self.tcp_y),
            ("Z [mm]", self.tcp_z),
            ("Roll [deg]", self.tcp_roll),
            ("Pitch [deg]", self.tcp_pitch),
            ("Yaw [deg]", self.tcp_yaw),
        ]
        for i, (label, var) in enumerate(fields):
            ttk.Label(col, text=label).grid(row=i, column=0, sticky="e", padx=4, pady=1)
            ttk.Entry(col, textvariable=var, width=10, justify="right").grid(
                row=i, column=1, sticky="w", padx=4, pady=1,
            )

        ttk.Button(
            col, text="Pose -> Maske", command=self.pose_to_mask_only,
        ).grid(row=len(fields), column=0, columnspan=2, pady=3)

    def _build_params_column(self, parent: ttk.Widget) -> None:
        col = ttk.LabelFrame(parent, text="Parameters")
        col.grid(row=0, column=1, sticky="nsew", padx=4, pady=4)

        params = [
            ("Retreat D_ret [mm]", self.D_ret),
            ("Work D_work [mm]", self.D_work),
            ("Feed [mm/min]", self.feed),
            ("Pitch override [deg]", self.pitch_override),
            ("Roll override [deg]", self.roll_override),
        ]
        for i, (label, var) in enumerate(params):
            ttk.Label(col, text=label).grid(row=i, column=0, sticky="e", padx=4, pady=2)
            ttk.Entry(col, textvariable=var, width=12, justify="right").grid(
                row=i, column=1, sticky="w", padx=4, pady=2,
            )

        ttk.Checkbutton(
            col, text="Invert tool axis", variable=self.invert_u,
        ).grid(row=len(params), column=0, columnspan=2, sticky="w", padx=4, pady=4)

        # Anchor selection
        anchor = ttk.LabelFrame(col, text="Anchor (mask is ...)")
        anchor.grid(
            row=len(params) + 1, column=0, columnspan=2,
            sticky="ew", padx=2, pady=(4, 2),
        )
        for text, value in [("Target", "target"), ("Zero", "zero"), ("Retreat", "retreat")]:
            ttk.Radiobutton(
                anchor, text=text, value=value, variable=self.anchor_mode,
            ).pack(side=tk.LEFT, padx=3)

    def _build_gripper_column(self, parent: ttk.Widget) -> None:
        col = ttk.LabelFrame(parent, text="Gripper / Sequence")
        col.grid(row=0, column=2, sticky="nsew", padx=4, pady=4)

        ttk.Checkbutton(
            col, text="Use gripper", variable=self.use_gripper,
        ).grid(row=0, column=0, columnspan=2, sticky="w", padx=4, pady=2)

        grip_fields = [
            ("S-value", self.grip_s),
            ("Pause before [ms]", self.grip_pause_before_ms),
            ("Pause after [ms]", self.grip_pause_after_ms),
        ]
        for i, (label, var) in enumerate(grip_fields, start=1):
            ttk.Label(col, text=label).grid(row=i, column=0, sticky="e", padx=4, pady=2)
            ttk.Entry(col, textvariable=var, width=10, justify="right").grid(
                row=i, column=1, sticky="w", padx=4, pady=2,
            )

    def _build_dh_column(self, parent: ttk.Widget) -> None:
        col = ttk.LabelFrame(parent, text="DH Parameters (deg / mm)")
        col.grid(row=0, column=3, sticky="nsew", padx=4, pady=4)

        headers = ["Joint", "Alpha", "A", "D", "ThetaOff"]
        for j, lbl in enumerate(headers):
            ttk.Label(col, text=lbl).grid(row=0, column=j, padx=2, pady=1)

        dh_defaults = self._get_dh_defaults()
        self.dh_vars = []
        for i, (alpha, a, d, theta_off) in enumerate(dh_defaults, start=1):
            ttk.Label(col, text=f"j{i}").grid(row=i, column=0, padx=2, pady=1)
            v_alpha = tk.StringVar(value=f"{alpha:.3f}")
            v_a = tk.StringVar(value=f"{a:.3f}")
            v_d = tk.StringVar(value=f"{d:.3f}")
            v_t = tk.StringVar(value=f"{theta_off:.3f}")
            ttk.Entry(col, textvariable=v_alpha, width=7, justify="right").grid(
                row=i, column=1, padx=1, pady=1,
            )
            ttk.Entry(col, textvariable=v_a, width=7, justify="right").grid(
                row=i, column=2, padx=1, pady=1,
            )
            ttk.Entry(col, textvariable=v_d, width=7, justify="right").grid(
                row=i, column=3, padx=1, pady=1,
            )
            ttk.Entry(col, textvariable=v_t, width=7, justify="right").grid(
                row=i, column=4, padx=1, pady=1,
            )
            self.dh_vars.append((v_alpha, v_a, v_d, v_t))


# ---------------------------------------------------------------------------
#  KinematicsTab -- the outer tab container (matches TcpWorldKinematicsTabs)
# ---------------------------------------------------------------------------

class KinematicsTab(ttk.Frame):
    """Container tab that embeds TcpKinematicsPanel and exposes proxy methods
    for gamepad/app integration.

    Matches the monolith's ``TcpWorldKinematicsTabs`` API.
    """

    def __init__(self, parent: ttk.Widget, app: Any):
        super().__init__(parent)
        self.app = app
        self.client = getattr(app, "client", None)
        self._build_ui()

    def _build_ui(self) -> None:
        self.world = TcpKinematicsPanel(self, self.app, self.client)
        self.world.pack(fill=tk.BOTH, expand=True)

    # --- Gamepad-compatible proxy methods ---

    def preview(self) -> None:
        if hasattr(self.world, "_run"):
            self.world._run()

    def preview_sequence(self) -> None:
        self.preview()

    def execute_sequence(self) -> None:
        if hasattr(self.world, "_execute_direct"):
            self.world._execute_direct()

    def queue_sequence(self) -> None:
        if hasattr(self.world, "_send_preview_to_queue"):
            self.world._send_preview_to_queue()

    def set_tcp_as_reference(self) -> Optional[bool]:
        if hasattr(self.world, "pose_to_mask_only"):
            return self.world.pose_to_mask_only()
        return None

    def use_current_tcp_as_ref(self) -> Optional[bool]:
        return self.set_tcp_as_reference()

    def solve_and_execute_sequence(self) -> None:
        self.set_tcp_as_reference()
        if hasattr(self.world, "_run"):
            self.world._run()
        # Start from TAR: robot is already at the target, no initial retreat needed
        if hasattr(self.world, "_execute_from_tar"):
            self.world._execute_from_tar()

    def pose_to_mask_and_generate(self) -> None:
        self.set_tcp_as_reference()
        if hasattr(self.world, "_run"):
            self.world._run()

    def solve_and_run_tcp_sequence(self) -> None:
        self.solve_and_execute_sequence()

    def refresh_dh_table(self) -> None:
        if hasattr(self.world, "refresh_dh_table"):
            self.world.refresh_dh_table()

    def update_geom(self, geom: Dict[str, float]) -> None:
        if hasattr(self.world, "update_geom"):
            self.world.update_geom(geom)

    # ── DLS-based single-target API (v7.3 parity) ───────────────────

    def move_tcp_pose(self, *args, **kwargs):
        if hasattr(self.world, "move_tcp_pose"):
            return self.world.move_tcp_pose(*args, **kwargs)
        return False

    def step_tcp_pose(self, *args, **kwargs):
        return self.world.step_tcp_pose(*args, **kwargs)

    def step_start_joints(self):
        return self.world.step_start_joints()

    def step_is_chained(self) -> bool:
        return self.world.step_is_chained()

    def step_joint_c(self, *args, **kwargs):
        return self.world.step_joint_c(*args, **kwargs)

    def dh_axes(self) -> List[str]:
        return self.world._dh_axes()

    def tcp_of_joints(self, joints):
        """(position mm, rotation matrix) of the TCP for joints in DH order."""
        return self.world._task_from_joints_ssot(joints)

    def move_tcp_linear(self, *args, **kwargs):
        if hasattr(self.world, "move_tcp_linear"):
            return self.world.move_tcp_linear(*args, **kwargs)
        return False

    def rotate_tool_axis(self, *args, **kwargs) -> bool:
        if hasattr(self.world, "rotate_tool_axis"):
            return self.world.rotate_tool_axis(*args, **kwargs)
        return False

    def jog_tool_axis(self, *args, **kwargs):
        return self.world.jog_tool_axis(*args, **kwargs)

    def jog_tool_orient(self, *args, **kwargs):
        return self.world.jog_tool_orient(*args, **kwargs)

    def plan_tcp_linear(self, *args, **kwargs):
        if hasattr(self.world, "plan_tcp_linear"):
            return self.world.plan_tcp_linear(*args, **kwargs)
        return None

    def plan_tcp_path(self, *args, **kwargs):
        if hasattr(self.world, "plan_tcp_path"):
            return self.world.plan_tcp_path(*args, **kwargs)
        return None

    def stream_motion(self, *args, **kwargs):
        if hasattr(self.world, "stream_motion"):
            return self.world.stream_motion(*args, **kwargs)
        return False

    def is_motion_busy(self) -> bool:
        if hasattr(self.world, "is_motion_busy"):
            return bool(self.world.is_motion_busy())
        return False

    def preview_tcp_gcode(self, *args, **kwargs):
        if hasattr(self.world, "preview_tcp_gcode"):
            return self.world.preview_tcp_gcode(*args, **kwargs)
        return None

    def get_settings(self) -> Dict[str, Any]:
        return self.world.get_settings()

    def apply_settings(self, data: Dict[str, Any]) -> None:
        self.world.apply_settings(data)
