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
import tkinter as tk
from tkinter import ttk, messagebox
from typing import Any, Dict, List, Optional, Tuple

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
        lims = self._limits()
        lines: List[str] = []
        bad_mask: List[bool] = []
        dh_axes = self._dh_axes()
        target_R = _rpy_to_R(roll, pitch, yaw)
        q_init = self._get_current_joint_list()  # warm-start from current pose

        saved_rot_weight = self.rot_weight_mm
        self.rot_weight_mm = 100.0  # full 6D: keep orientation constant
        try:
            for label, pos in waypoints:
                try:
                    q, converged, pos_err, _re = self._solve_ik_iterative(
                        [pos[0], pos[1], pos[2]], target_R, q_init,
                        max_iters=120, pos_tol=0.1, rot_tol_deg=180.0,
                    )
                    result = {ax: q[i] for i, ax in enumerate(dh_axes) if i < len(q)}
                    q_init = list(q)  # chain warm-start across waypoints
                    ok = self._check_limits(result, lims)
                    conv_tag = "" if converged else f"  [warn: err={pos_err:.1f}mm]"
                    gcode = "G90 G1 " + " ".join(
                        f"{ax}{result[ax]:.3f}" for ax in dh_axes if ax in result
                    ) + f" F{feed:.0f}"
                    lines.append(f"; {label}{conv_tag}")
                    lines.append(gcode)
                    bad_mask.append(False)
                    bad_mask.append(not ok)
                except Exception as exc:
                    lines.append(f"; {label} -- IK FAILED: {exc}")
                    bad_mask.append(True)
                    bad_mask.append(True)
        finally:
            self.rot_weight_mm = saved_rot_weight

        # Gripper commands inserted after the first TAR gcode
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
            # Index 3 = after first TAR gcode ("; TAR" at 2, gcode at 3)
            for gl in reversed(grip_lines):
                lines.insert(3, gl)
                bad_mask.insert(3, False)

        self._emit(lines, bad_mask)
        self._last_preview_lines = lines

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
        """Send the last generated preview directly to the controller."""
        lines = getattr(self, "_last_preview_lines", None)
        if not lines:
            messagebox.showinfo("Execute", "No preview generated yet. Click 'Generate' first.")
            return
        for ln in lines:
            stripped = ln.strip()
            if stripped and not stripped.startswith(";"):
                try:
                    self.client.send_line(stripped)
                except (AttributeError, OSError) as exc:
                    logger.error("Send failed: %s", exc)
                    break

    def _execute_from_tar(self) -> None:
        """Send sequence starting from first TAR waypoint, skipping initial RET approach.

        Used when the robot is already at the target (e.g. gamepad solve_and_execute).
        The initial retreat (RET) waypoint is omitted so the robot does not first move
        backward before performing the work at TAR.
        """
        lines = getattr(self, "_last_preview_lines", None)
        if not lines:
            return
        start_idx = 0
        for i, ln in enumerate(lines):
            if ln.strip().startswith("; TAR"):
                start_idx = i
                break
        for ln in lines[start_idx:]:
            stripped = ln.strip()
            if stripped and not stripped.startswith(";"):
                try:
                    self.client.send_line(stripped)
                except (AttributeError, OSError) as exc:
                    logger.error("Send failed: %s", exc)
                    break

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
    ) -> Tuple[List[float], bool, float, float]:
        """DLS IK solver (machine angles, post-transform aware).

        Returns (joints, converged, pos_err_mm, rot_err_deg).
        """
        joints = list(q_init)
        dh_axes = self._dh_axes()
        lims = self._limits()
        rot_tol_rad = math.radians(rot_tol_deg)
        max_step = 8.0

        for i, ax in enumerate(dh_axes):
            if ax in ("A", "B", "C") and i < len(joints):
                if joints[i] > 170.0:
                    joints[i] -= 360.0
                elif joints[i] < -170.0:
                    joints[i] += 360.0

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
    ) -> bool:
        """Solve TCP target via DLS and emit a single absolute G1 (v7.3 parity)."""
        try:
            joints = self._get_current_joint_list()
            target_R = _rpy_to_R(roll_deg, pitch_deg, yaw_deg)
            target_pos = [float(x), float(y), float(z)]
            _mi = max_iters if max_iters is not None else 80
            q, _conv, pos_err, rot_err_deg = self._solve_ik_iterative(
                target_pos, target_R, joints,
                max_iters=_mi, pos_tol=0.05, rot_tol_deg=0.5,
            )
            dh_axes = self._dh_axes()
            jm = {ax: q[i] for i, ax in enumerate(dh_axes) if i < len(q)}

            log_fn = getattr(self.app, "log", None)
            if callable(log_fn) and (pos_err > 1.0 or rot_err_deg > 5.0):
                log_fn(
                    f"[IK warn] TCP Move: pos_err={pos_err:.2f}mm "
                    f"rot_err={rot_err_deg:.1f}deg target=({x:.1f},{y:.1f},{z:.1f})"
                )

            if not self._check_limits(jm, self._limits()):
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
            ok = self._check_limits(jm, lims)
            F = float(feed) if feed is not None else float(self.feed.get())
            g = "G90 G1 " + " ".join(f"{ax}{jm[ax]:.3f}" for ax in dh_axes) + f" F{F:.0f}"
            return {"gcode": g, "limits": lims, "ok": ok, "joints": jm}
        except Exception as exc:
            log_fn = getattr(self.app, "log", None)
            if callable(log_fn):
                log_fn(f"TCP Preview error: {exc}")
            return None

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

    def preview_tcp_gcode(self, *args, **kwargs):
        if hasattr(self.world, "preview_tcp_gcode"):
            return self.world.preview_tcp_gcode(*args, **kwargs)
        return None

    def get_settings(self) -> Dict[str, Any]:
        return self.world.get_settings()

    def apply_settings(self, data: Dict[str, Any]) -> None:
        self.world.apply_settings(data)
