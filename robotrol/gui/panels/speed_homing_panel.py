"""Speed / Homing / Control column.

Mirrors the v7.3 ``spdf`` panel: speed slider with Low/Mid/High mode and
percent buttons, homing / control button grid, colour status block, six
endstop indicator circles, embedded TCP pose panel, and pose/gripper
to-queue buttons.

The panel is meant to be packed to the right of the main tab notebook
(``side="left", fill="y"``).  It stores the speed value as a
``DoubleVar`` on ``self.speed_val`` and the active max-feed mode as a
``StringVar`` on ``self.speed_mode``.

Buttons call ``app.send_now(...)`` and ``app.enqueue(...)`` (already
provided by :class:`~robotrol.gui.app.RobotrolApp`).
"""

from __future__ import annotations

import tkinter as tk
from tkinter import ttk
from typing import Dict, Tuple

from robotrol.config.constants import AXES
from robotrol.gui.speed import with_feed

from .status_block import StatusBlock
from .tcp_pose_panel import TcpPosePanel


_MODE_FEEDS: Dict[str, float] = {"Low": 6000.0, "Mid": 15000.0, "High": 50000.0}
_PERCENTS = (0, 20, 40, 50, 60, 80, 100)

_HOMING_LAYOUT = [
    ("Home $H",  "$H",  "homing_global"),
    ("Home $HX", "$HX", "homing_axis"),
    ("Home $HY", "$HY", "homing_axis"),
    ("Home $HZ", "$HZ", "homing_axis"),
    ("Home $HA", "$HA", "homing_axis"),
    ("Home $HB", "$HB", "homing_axis"),
    ("Home $HC", "$HC", "homing_axis"),
    ("Unlock $X", "$X", "other"),
    ("Zero",      None, "zero"),
    ("Go Home",   None, "go_home"),
    ("Home->Q",   None, "home_to_q"),
    ("Gripper Open",  "M3 S0",    "other"),
    ("Gripper Close", "M3 S1000", "other"),
    ("Pose 1", "Pose 1", "named_pose"),
    ("Pose 2", "Pose 2", "named_pose"),
]

_POSE_FALLBACK: Dict[str, str] = {
    "Pose 1": "G1 X45 Y90 Z45 A0 B0 C0 F6000",
    "Pose 2": "G1 X45 Y90 Z-45 A0 B0 C0 F6000",
}


class SpeedHomingPanel(ttk.LabelFrame):
    """Right-hand column with speed slider, homing buttons, status, endstops and TCP."""

    def __init__(self, parent: tk.Widget, app: object) -> None:
        super().__init__(parent, text="Speed", width=240)
        self.app = app
        self.pack_propagate(False)

        # ── Speed state ───────────────────────────────────────────────────
        self.speed_val: tk.DoubleVar = tk.DoubleVar(value=500.0)
        self.max_feed: tk.DoubleVar = tk.DoubleVar(value=_MODE_FEEDS["Mid"])
        self.speed_mode: tk.StringVar = tk.StringVar(value="Mid")

        # Endstop indicators populated in _build_endstops()
        self.endstop_indicators: Dict[str, Tuple[tk.Canvas, int, str]] = {}

        self._build_speed_header()
        self._build_mode_buttons()
        self._build_slider()
        self._build_percent_buttons()
        self._build_homing_grid()
        self._build_status_block()
        self._build_endstops()
        self._build_tcp_panel()
        self._build_action_buttons()

        self.speed_val.trace_add("write", self._on_speed_changed)

    # ── widget construction ───────────────────────────────────────────────

    def _build_speed_header(self) -> None:
        hdr = ttk.Frame(self)
        hdr.pack(fill="x", pady=(4, 2))
        ttk.Label(hdr, text="Speed:", font=("Segoe UI", 10, "bold")).pack(
            side=tk.LEFT, padx=(8, 2),
        )
        self.lbl_speed_val = ttk.Label(
            hdr, text=f"{self.speed_val.get():.1f}", width=6, anchor="e",
        )
        self.lbl_speed_val.pack(side=tk.LEFT, padx=(2, 8))

    def _build_mode_buttons(self) -> None:
        style = ttk.Style()
        style.configure("SpeedMode.TButton", font=("Segoe UI", 8))
        frame = ttk.Frame(self)
        frame.pack(pady=(0, 4))
        for mode in ("Low", "Mid", "High"):
            ttk.Button(
                frame, text=mode, width=6, style="SpeedMode.TButton",
                command=lambda m=mode: self._set_mode(m),
            ).pack(side=tk.LEFT, padx=2)

    def _build_slider(self) -> None:
        ttk.Scale(
            self, from_=0, to=1000, variable=self.speed_val,
            orient=tk.HORIZONTAL, length=220,
        ).pack(padx=8, pady=(0, 6))

    def _build_percent_buttons(self) -> None:
        style = ttk.Style()
        style.configure("SpeedPct.TButton", font=("Segoe UI", 8))
        frame = ttk.Frame(self)
        frame.pack(pady=(0, 0))
        for pct in _PERCENTS:
            ttk.Button(
                frame, text=f"{pct}%", width=3, style="SpeedPct.TButton",
                command=lambda p=pct: self._set_speed_percent(p),
            ).pack(side=tk.LEFT, padx=0)

    def _build_homing_grid(self) -> None:
        style = ttk.Style()
        style.configure("HomingCtrl.TButton", padding=(6, 1), font=("Segoe UI", 9))
        ctrl = ttk.LabelFrame(self, text="Homing / Control")
        ctrl.pack(fill="x", padx=6, pady=(8, 4))

        self._homing_global_buttons: list[ttk.Button] = []
        self._homing_axis_buttons: list[ttk.Button] = []

        for i, (label, cmd, kind) in enumerate(_HOMING_LAYOUT):
            r, c = divmod(i, 3)
            btn = ttk.Button(
                ctrl, text=label, width=10, style="HomingCtrl.TButton",
                command=self._make_homing_handler(cmd, kind),
            )
            btn.grid(row=r, column=c, padx=2, pady=1, sticky="ew")
            if kind == "homing_global":
                self._homing_global_buttons.append(btn)
            elif kind == "homing_axis":
                self._homing_axis_buttons.append(btn)

        for c in range(3):
            ctrl.columnconfigure(c, weight=1)

    def _build_status_block(self) -> None:
        self.status_block = StatusBlock(self, self.app)
        self.status_block.pack(fill="x", padx=4, pady=(4, 4))

    def _build_endstops(self) -> None:
        frame = ttk.Frame(self)
        frame.pack(fill="x", padx=8, pady=(0, 4))
        for ax in AXES:
            col = ttk.Frame(frame)
            col.pack(side=tk.LEFT, expand=True, padx=3)
            canvas = tk.Canvas(col, width=20, height=20, highlightthickness=0)
            oval = canvas.create_oval(3, 3, 17, 17, fill="#999999", outline="")
            canvas.pack()
            ttk.Label(col, text=ax, font=("Segoe UI", 8)).pack(pady=(0, 0))
            self.endstop_indicators[ax] = (canvas, oval, "unknown")

    def _build_tcp_panel(self) -> None:
        self.tcp_panel = TcpPosePanel(
            self, self.app, poll_interval_ms=150, title="",
        )
        self.tcp_panel.pack(fill="x", padx=4, pady=(6, 6))
        self.tcp_panel.start()

    def _build_action_buttons(self) -> None:
        style = ttk.Style()
        style.configure("TcpQueue.TButton", padding=(6, 1), font=("Segoe UI", 9))
        style.configure("TcpQueueSmall.TButton", padding=(4, 1), font=("Segoe UI", 8))

        ttk.Button(
            self, text="Pose to Queue", style="TcpQueue.TButton",
            command=self._pose_to_queue,
        ).pack(fill="x", padx=8, pady=(0, 4))

        ttk.Button(
            self, text="Sequence to Queue", style="TcpQueue.TButton",
            command=self._sequence_to_queue,
        ).pack(fill="x", padx=8, pady=(0, 4))

        grip = ttk.Frame(self)
        grip.pack(fill="x", padx=8, pady=(0, 6))
        ttk.Button(
            grip, text="Gripper Open\nTo Queue", style="TcpQueueSmall.TButton",
            command=lambda: self.app.enqueue("M3 S0"),
        ).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 2))
        ttk.Button(
            grip, text="Gripper Close\nTo Queue", style="TcpQueueSmall.TButton",
            command=lambda: self.app.enqueue("M3 S1000"),
        ).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2, 0))

    # ── speed helpers ─────────────────────────────────────────────────────

    def _on_speed_changed(self, *_: object) -> None:
        self.lbl_speed_val.config(text=f"{self.speed_val.get():.1f}")

    def _set_mode(self, mode: str) -> None:
        feed = _MODE_FEEDS.get(mode, _MODE_FEEDS["Mid"])
        self.speed_mode.set(mode)
        self.max_feed.set(feed)
        self.app.log(f"Max-Speed-Mode: {mode} ({feed:.0f} mm/min)")

    def _set_speed_percent(self, pct: int) -> None:
        val = max(0, min(1000, int(10 * pct)))
        self.speed_val.set(val)
        mm = (val / 1000.0) * self.max_feed.get()
        self.app.log(
            f"Speed set to {pct}% ({val}/1000 -> {mm:.0f} mm/min @ {self.speed_mode.get()})"
        )

    def current_feed_mm_min(self) -> float:
        """Return current commanded feed in mm/min."""
        return (self.speed_val.get() / 1000.0) * self.max_feed.get()

    # ── homing / control handlers ─────────────────────────────────────────

    def _make_homing_handler(self, cmd: str | None, kind: str):
        if kind == "zero":
            return lambda: self.app.send_now("G92 X0 Y0 Z0 A0 B0 C0")
        if kind == "go_home":
            return self._goto_home
        if kind == "home_to_q":
            return self._enqueue_home
        if kind == "named_pose":
            return lambda key=cmd: self._send_named_pose(key)
        # plain send_now: $H, $HX..$HC, $X, M3 S0/S1000
        return lambda c=cmd: self.app.send_now(c)

    def _send_named_pose(self, key: str) -> None:
        poses = getattr(self.app, "get_profile_section", lambda *_: {})(
            "named_poses", {}
        ) or {}
        gcode = poses.get(key) or _POSE_FALLBACK.get(key)
        if gcode:
            self.app.send_now("G90")
            self.app.send_now(with_feed(gcode, max(500.0, self.current_feed_mm_min())))
        else:
            self.app.log(f"[Pose] '{key}' not defined in profile")

    def _goto_home(self) -> None:
        feed = max(500.0, self.current_feed_mm_min())
        self.app.send_now("G90")
        self.app.send_now(f"G1 X0 Y0 Z0 A0 B0 C0 F{feed:.0f}")

    def _enqueue_home(self) -> None:
        feed = max(500.0, self.current_feed_mm_min())
        self.app.enqueue("G90")
        self.app.enqueue(f"G1 X0 Y0 Z0 A0 B0 C0 F{feed:.0f}")

    # ── pose / sequence handlers ──────────────────────────────────────────

    def _pose_to_queue(self) -> None:
        """Enqueue the current machine pose as a G1 move."""
        mpos = getattr(self.app, "mpos", {}) or {}
        if not mpos:
            self.app.log("[Pose] no current MPos available")
            return
        feed = max(500.0, self.current_feed_mm_min())
        parts = [f"{ax}{mpos.get(ax, 0.0):.3f}" for ax in AXES if ax in mpos]
        self.app.enqueue("G90")
        self.app.enqueue("G1 " + " ".join(parts) + f" F{feed:.0f}")

    def _sequence_to_queue(self) -> None:
        kin = getattr(self.app, "_tabs", {}).get("Kinematics")
        if kin is not None:
            for attr in ("queue_sequence", "_send_preview_to_queue"):
                fn = getattr(kin, attr, None)
                if callable(fn):
                    fn()
                    return
        self.app.log("[Sequence] no kinematics queue function available")

    # ── endstop indicator update ──────────────────────────────────────────

    def update_endstop_pins(self, pins: set[str]) -> None:
        """Colour the endstop circle for each axis whose pin is currently triggered."""
        for ax, (canvas, oval, _state) in self.endstop_indicators.items():
            triggered = ax in pins
            fill = "#d32f2f" if triggered else "#388e3c"
            canvas.itemconfigure(oval, fill=fill)
            self.endstop_indicators[ax] = (canvas, oval, "trig" if triggered else "ok")

    def clear_endstop_pins(self) -> None:
        """Grey out all endstop circles: no live data from the controller."""
        for ax, (canvas, oval, _state) in self.endstop_indicators.items():
            canvas.itemconfigure(oval, fill="#999999")
            self.endstop_indicators[ax] = (canvas, oval, "unknown")

    # ── homing button enable/disable ──────────────────────────────────────

    def set_homing_enabled(self, can_global: bool, can_axis: bool) -> None:
        """Enable/disable homing buttons based on profile + backend capability."""
        for btn in self._homing_global_buttons:
            btn.configure(state=("normal" if can_global else "disabled"))
        for btn in self._homing_axis_buttons:
            btn.configure(state=("normal" if can_axis else "disabled"))
