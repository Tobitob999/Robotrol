"""TCP Pose Panel — live TCP position display via forward kinematics.

Extracted from tcp_pose_module_v3.py (class TcpPosePanel, lines 242-431).
Displays X/Y/Z position in mm and Roll/Pitch/Yaw orientation in degrees,
updated periodically from current machine positions via FK computation.
"""

from __future__ import annotations

import tkinter as tk
from tkinter import ttk
from typing import Callable, Dict, Optional

from robotrol.config.constants import AXES, MOTION_EPS
from robotrol.kinematics.dh_model import DHModel
from robotrol.kinematics.fk import fk6_forward_mm


def _pose_diff(a: Dict[str, float], b: Dict[str, float]) -> float:
    """Small delta score used to suppress callback noise."""
    keys = ("X_mm", "Y_mm", "Z_mm", "Roll_deg", "Pitch_deg", "Yaw_deg")
    total = 0.0
    for k in keys:
        total += (float(a.get(k, 0.0)) - float(b.get(k, 0.0))) ** 2
    return total


class TcpPosePanel(ttk.Frame):
    """Live TCP position panel computing forward kinematics.

    Shows X/Y/Z in mm and Roll/Pitch/Yaw in degrees, refreshed
    every *poll_interval_ms* milliseconds.

    Orientation convention:
        Roll  = rotation around tool-X
        Pitch = rotation around tool-Y
        Yaw   = rotation around tool-Z (ZYX Euler from world view)

    Parameters
    ----------
    parent : tk.Widget
        Parent widget.
    app : object
        Application root.  Expected attributes:
        - ``app.dh``   — :class:`~robotrol.kinematics.dh_model.DHModel`
        - ``app.mpos`` — dict[str, float] with current machine positions
                         keyed by axis letter (A, X, Y, B, Z, C).
    poll_interval_ms : int
        Refresh interval in milliseconds (default 200).
    title : str
        LabelFrame title text.
    """

    def __init__(
        self,
        parent: tk.Widget,
        app: object,
        *,
        poll_interval_ms: int = 200,
        title: str = "TCP Pose",
    ) -> None:
        super().__init__(parent)
        self.app = app
        self._poll_interval = poll_interval_ms
        self._running = False

        # Internal position buffer
        self._axis_positions: Dict[str, float] = {ax: 0.0 for ax in AXES}

        # Current TCP pose cache (mm / deg)
        self.current_tcp_pose: Dict[str, float] = {
            "X_mm": 0.0,
            "Y_mm": 0.0,
            "Z_mm": 0.0,
            "Roll_deg": 0.0,
            "Pitch_deg": 0.0,
            "Yaw_deg": 0.0,
            "Tilt_deg": 0.0,
            "B_deg": 0.0,
        }

        # Optional callback on pose change
        self._pose_changed_cb: Optional[Callable[[Dict[str, float]], None]] = None

        # ── UI ────────────────────────────────────────────────────────
        lf = ttk.LabelFrame(self, text=title)
        lf.pack(fill=tk.BOTH, expand=True, padx=2, pady=2)

        self._tcp_var = tk.StringVar(
            value=(
                "TCP \n"
                "X=0.00 mm\n"
                "Y=0.00 mm\n"
                "Z=0.00 mm\n"
                "Roll=0.00\n"
                "Pitch=0.00\n"
                "Yaw=0.00"
            )
        )
        ttk.Label(
            lf,
            textvariable=self._tcp_var,
            font=("Consolas", 9, "bold"),
            justify="left",
        ).pack(anchor="w", padx=8, pady=6)

        # Tilt display (legacy convenience)
        self._tilt_var = tk.StringVar(value="Tilt=0.00")
        ttk.Label(
            lf,
            textvariable=self._tilt_var,
            font=("Consolas", 9),
            justify="left",
        ).pack(anchor="w", padx=8, pady=(0, 6))

        # Turn the tool about its own axis (TCP position and tool axis stay)
        rot = ttk.Frame(lf)
        rot.pack(fill=tk.X, padx=6, pady=(0, 6))
        ttk.Label(rot, text="Tool axis:").pack(side=tk.LEFT)
        ttk.Button(
            rot, text="-90°", width=6, command=lambda: self._rotate_tool(-90.0),
        ).pack(side=tk.LEFT, padx=(4, 2))
        ttk.Button(
            rot, text="+90°", width=6, command=lambda: self._rotate_tool(90.0),
        ).pack(side=tk.LEFT, padx=2)

        # Stepless: turns as long as a button is held (speed = speed slider).
        # Rotate = about the tool axis; tilt/yaw = about tool x/y (or world x/y,
        # Fixed TCP tab setting).  The TCP position stays.
        self._tool_jog_vec = (0.0, 0.0, 0.0)
        self._tool_jog_job: Optional[str] = None
        for label, k in (("Rotate:", 2), ("Tilt:", 0), ("Yaw:", 1)):
            row = ttk.Frame(lf)
            row.pack(fill=tk.X, padx=6, pady=(0, 4))
            ttk.Label(row, text=label, width=7).pack(side=tk.LEFT)
            for text, direction in (("\u25c0 -", -1.0), ("+ \u25b6", 1.0)):
                vec = tuple(direction if i == k else 0.0 for i in range(3))
                b = ttk.Button(row, text=text, width=6)
                b.pack(side=tk.LEFT, padx=(4, 2) if direction < 0 else 2)
                b.bind("<ButtonPress-1>", lambda _e, v=vec: self._tool_jog_start(v))
                b.bind("<ButtonRelease-1>", lambda _e: self._tool_jog_stop())
        ttk.Label(lf, text="(hold to turn about the TCP)", foreground="gray").pack(
            anchor="w", padx=8, pady=(0, 6))

    # ------------------------------------------------------------------
    #  Public API
    # ------------------------------------------------------------------

    def start(self) -> None:
        """Start the periodic TCP update loop."""
        if not self._running:
            self._running = True
            self.after(self._poll_interval, self._tick_tcp_update)

    def stop(self) -> None:
        """Stop the update loop."""
        self._running = False

    def on_pose_changed(self, cb: Optional[Callable[[Dict[str, float]], None]]) -> None:
        """Register an optional callback fired when the pose changes.

        The callback receives a dict with keys:
        X_mm, Y_mm, Z_mm, Roll_deg, Pitch_deg, Yaw_deg, Tilt_deg, B_deg.
        """
        self._pose_changed_cb = cb

    def get_current_tcp_mm(self) -> Dict[str, float]:
        """Return the currently displayed TCP pose (mm / deg)."""
        return dict(self.current_tcp_pose)

    def _rotate_tool(self, delta_deg: float) -> None:
        """Button: turn the tool by delta_deg about the TCP vector."""
        kin = getattr(self.app, "kinematics_tabs", None)
        fn = getattr(kin, "rotate_tool_axis", None)
        if not callable(fn):
            log_fn = getattr(self.app, "log", None)
            if callable(log_fn):
                log_fn("Tool rotate: Kinematics tab not available.")
            return
        fn(delta_deg)

    TOOL_JOG_PERIOD_MS = 20

    def _tool_jog_start(self, vec: tuple) -> None:
        self._tool_jog_vec = vec
        if self._tool_jog_job is None:
            self._tool_jog_tick()

    def _tool_jog_stop(self) -> None:
        self._tool_jog_vec = (0.0, 0.0, 0.0)
        if self._tool_jog_job is not None:
            self.after_cancel(self._tool_jog_job)
            self._tool_jog_job = None

    def _tool_jog_tick(self) -> None:
        self._tool_jog_job = None
        if not any(self._tool_jog_vec):
            return
        # Prefer the app method (Fixed TCP takes over the new orientation)
        fn = getattr(self.app, "jog_tool_orient", None)
        if not callable(fn):
            fn = getattr(getattr(self.app, "kinematics_tabs", None), "jog_tool_orient", None)
        if not callable(fn):
            self._tool_jog_vec = (0.0, 0.0, 0.0)
            return
        try:
            fn(*self._tool_jog_vec)
        finally:
            self._tool_jog_job = self.after(self.TOOL_JOG_PERIOD_MS, self._tool_jog_tick)

    def set_geom_dh(self, geom_dh: Dict[str, float]) -> None:
        """API-compat shim with v7.3 ``tcp_pose_module_v3.TcpPosePanel``.

        v2 reads ``app.dh.geom`` from the app on every tick, so the panel
        does not cache its own geometry — this is a no-op accepted for
        callers (e.g. ``RobotrolApp._on_profile_changed``) that still call
        the legacy method.
        """
        return None

    # ------------------------------------------------------------------
    #  Periodic update
    # ------------------------------------------------------------------

    def _tick_tcp_update(self) -> None:
        if not self._running:
            return
        try:
            self._sync_positions()
            self._compute_and_display()
        except Exception as exc:
            # Avoid crashing the after-loop on transient errors.
            print(f"[TcpPosePanel] TCP update error: {exc}")

        self.after(self._poll_interval, self._tick_tcp_update)

    def _sync_positions(self) -> None:
        """Pull latest machine positions from app.mpos into the local buffer."""
        mpos: Dict[str, float] = getattr(self.app, "mpos", {})
        for ax in AXES:
            new_val = float(mpos.get(ax, 0.0))
            old_val = self._axis_positions.get(ax, 0.0)
            if abs(new_val - old_val) > MOTION_EPS:
                self._axis_positions[ax] = new_val

    def _compute_and_display(self) -> None:
        """Run FK and update the label + internal pose cache."""
        dh: Optional[DHModel] = getattr(self.app, "dh", None)
        if dh is None:
            return

        # Build joint-angle dict in machine degrees
        joints_dict: Dict[str, float] = {
            ax: float(self._axis_positions.get(ax, 0.0))
            for ax in ("A", "X", "Y", "B", "Z", "C")
        }

        # Apply post-transform (offset + scale) and get list in DH-row order
        joints_list = dh.apply_post_transform(joints_dict)

        # Forward kinematics
        X, Y, Z, Roll, Pitch, Yaw, Tilt = fk6_forward_mm(
            dh.geom, joints_list, dh_model=dh
        )

        # Update label text (RPY)
        lines = [
            "TCP ",
            f"X={X:.2f} mm",
            f"Y={Y:.2f} mm",
            f"Z={Z:.2f} mm",
            f"Roll={Roll:.2f}",
            f"Pitch={Pitch:.2f}",
            f"Yaw={Yaw:.2f}",
        ]
        self._tcp_var.set("\n".join(lines))
        self._tilt_var.set(f"Tilt={Tilt:.2f}")

        # Build consistent pose dict
        pose: Dict[str, float] = {
            "X_mm": X,
            "Y_mm": Y,
            "Z_mm": Z,
            "Roll_deg": Roll,
            "Pitch_deg": Pitch,
            "Yaw_deg": Yaw,
            "Tilt_deg": Tilt,
            "B_deg": Tilt,
        }

        # Fire callback only on real change
        if _pose_diff(self.current_tcp_pose, pose) > 1e-6:
            self.current_tcp_pose = pose
            if self._pose_changed_cb is not None:
                try:
                    self._pose_changed_cb(dict(pose))
                except Exception as exc:
                    print(f"[TcpPosePanel] pose callback error: {exc}")

    # ------------------------------------------------------------------
    #  Cleanup
    # ------------------------------------------------------------------

    def destroy(self) -> None:
        self._running = False
        super().destroy()
