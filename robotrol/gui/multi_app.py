"""
Robotrol v2.0 — MultiRobotApp.

Four-robot coordinator with a 2×2 grid of RobotPanel widgets.
One shared gamepad thread broadcasts to ALL active panels simultaneously.
Any combination of robots can be gamepad-controlled at the same time.

Toolbar buttons are toggles: click to add/remove a robot from the
active gamepad set.  Multiple robots active = broadcast mode.

Start: python -m robotrol --multi
"""
from __future__ import annotations

import logging
import tkinter as tk
from tkinter import ttk, Toplevel, messagebox
from typing import Any, List, Optional, Set

from robotrol.config.app_config import AppConfig

logger = logging.getLogger(__name__)


# ── Gamepad proxy ─────────────────────────────────────────────────────────────

class _GamepadProxy:
    """Reads state from the primary (lowest-index) active panel.

    The gamepad loop reads attributes like ``speed_val``, ``fixed_tcp_enabled``
    from ``execute_app``.  We read them from the primary panel so the loop
    always has a valid target even when multiple panels are active.
    """

    def __init__(self) -> None:
        object.__setattr__(self, "_primary", None)

    def set_primary(self, panel: Optional[Any]) -> None:
        object.__setattr__(self, "_primary", panel)

    def __getattr__(self, name: str) -> Any:
        primary = object.__getattribute__(self, "_primary")
        if primary is not None:
            return getattr(primary, name)
        raise AttributeError(f"GamepadProxy: no active panel for '{name}'")

    def __setattr__(self, name: str, value: Any) -> None:
        primary = object.__getattribute__(self, "_primary")
        if primary is not None:
            setattr(primary, name, value)
        else:
            object.__setattr__(self, name, value)


# ── Serial broadcast proxy ────────────────────────────────────────────────────

class _SerialProxy:
    """Broadcasts every serial command to ALL active panels simultaneously.

    ``send_line`` and ``send_ctrl_x`` are sent to every active robot so
    they all move in sync.  Attribute reads fall through to the primary panel's
    SerialClient (needed for backend capability flags etc.).
    """

    def __init__(self) -> None:
        self._active_panels: List[Any] = []   # List[RobotPanel]
        self._primary: Optional[Any] = None   # primary panel (lowest slot)

    def set_active(self, panels: List[Any], primary: Optional[Any]) -> None:
        self._active_panels = list(panels)
        self._primary = primary

    def send_line(self, cmd: str) -> None:
        for panel in self._active_panels:
            try:
                panel.serial.send_line(cmd)
            except Exception:
                pass

    def send_ctrl_x(self) -> None:
        for panel in self._active_panels:
            try:
                panel.serial.send_ctrl_x()
            except Exception:
                pass

    def __getattr__(self, name: str) -> Any:
        if self._primary is not None:
            return getattr(self._primary.serial, name)
        raise AttributeError(f"SerialProxy: no active panels for '{name}'")


# ── MultiRobotApp ─────────────────────────────────────────────────────────────

_MULTI_GEOM = {1: "960x700", 2: "1800x720", 3: "1800x1100", 4: "1800x1100"}
_MULTI_TITLE = {
    1: "Single Robot",
    2: "Dual Robot",
    3: "Multi Robot (3×)",
    4: "Multi Robot (4×)",
}


class MultiRobotApp:
    """Four-robot coordinator.

    Builds a 2×2 grid of :class:`RobotPanel` widgets, one shared gamepad
    loop with broadcast routing, and a toolbar for toggling per-robot
    gamepad activation.
    """

    def __init__(self, root: tk.Tk, n_robots: int = 2) -> None:
        self.root = root
        self._n_robots = max(1, min(4, n_robots))
        title_sfx = _MULTI_TITLE.get(self._n_robots, f"Multi Robot ({self._n_robots}×)")
        self.root.title(f"Robotrol V7.5 — {title_sfx}")
        self.root.geometry(_MULTI_GEOM.get(self._n_robots, "1800x1020"))

        self.config = AppConfig.from_base_dir(self._detect_base_dir())

        self._panels: List[Any] = []
        self._active_slots: Set[int] = set()

        self._gp_proxy = _GamepadProxy()
        self._serial_proxy = _SerialProxy()
        self._gamepad_frame: Optional[tk.Widget] = None

        self._build_toolbar()
        self._build_grid()
        self._setup_gamepad()
        self._bind_mousewheel_dispatch()
        self._poll_ports()

        self.root.protocol("WM_DELETE_WINDOW", self.shutdown)

    # ──────────────────────────────────────────────────────────────────────
    #  Layout
    # ──────────────────────────────────────────────────────────────────────

    def _build_toolbar(self) -> None:
        bar = ttk.Frame(self.root, relief="raised")
        bar.pack(side="top", fill="x", padx=4, pady=(4, 0))

        ttk.Label(
            bar, text="Robotrol V7.5 — Multi Robot",
            font=("Segoe UI", 10, "bold"),
        ).pack(side="left", padx=8)

        ttk.Separator(bar, orient="vertical").pack(side="left", fill="y", padx=8)

        ttk.Label(bar, text="Gamepad (toggle):").pack(side="left", padx=(0, 4))

        # Toggle buttons — any combination can be active
        self._gp_slot_btns: List[ttk.Button] = []
        self._gp_btn_active: List[bool] = [False] * self._n_robots
        for i in range(self._n_robots):
            btn = ttk.Button(
                bar,
                text=f"R{i + 1}",
                width=4,
                command=lambda s=i: self._toggle_gamepad_slot(s),
            )
            btn.pack(side="left", padx=2)
            self._gp_slot_btns.append(btn)

        ttk.Button(
            bar, text="All", width=5,
            command=self._activate_all_gamepad,
        ).pack(side="left", padx=(4, 2))

        ttk.Button(
            bar, text="None", width=5,
            command=self._deactivate_all_gamepad,
        ).pack(side="left", padx=(0, 12))

        ttk.Separator(bar, orient="vertical").pack(side="left", fill="y", padx=8)

        # Active set display
        self._active_lbl_var = tk.StringVar(value="GP: none")
        ttk.Label(
            bar, textvariable=self._active_lbl_var,
            foreground="#4caf50", font=("Segoe UI", 9, "bold"),
        ).pack(side="left", padx=8)

        ttk.Separator(bar, orient="vertical").pack(side="left", fill="y", padx=8)
        ttk.Button(
            bar, text="🎮 Gamepad Config",
            command=self._open_gamepad_config,
        ).pack(side="left", padx=4)

    def _build_grid(self) -> None:
        from robotrol.gui.robot_panel import RobotPanel

        cols = min(self._n_robots, 2)
        rows = (self._n_robots + cols - 1) // cols

        grid = ttk.Frame(self.root)
        grid.pack(side="top", fill="both", expand=True, padx=4, pady=4)
        for r in range(rows):
            grid.rowconfigure(r, weight=1)
        for c in range(cols):
            grid.columnconfigure(c, weight=1)

        for i in range(self._n_robots):
            row, col = divmod(i, cols)
            panel = RobotPanel(
                grid,
                self.root,
                slot=i,
                config=self.config,
                on_gamepad_activate=self._toggle_gamepad_slot,
                on_connected_cb=self._on_robot_connected,
                on_disconnected_cb=self._on_robot_disconnected,
            )
            panel.grid(row=row, column=col, sticky="nsew", padx=2, pady=2)
            self._panels.append(panel)

    # ──────────────────────────────────────────────────────────────────────
    #  Gamepad setup
    # ──────────────────────────────────────────────────────────────────────

    def _setup_gamepad(self) -> None:
        try:
            from robotrol.gui.gamepad_block_v3 import attach_gamepad_tab
            self._gamepad_frame = ttk.Frame(self.root)
            attach_gamepad_tab(self._gamepad_frame, self._serial_proxy, self._gp_proxy)
            logger.info("Gamepad controller attached (broadcast proxy mode)")
        except ImportError:
            logger.warning("gamepad_block_v3 not available — gamepad disabled")
        except Exception as exc:
            logger.warning("Gamepad setup failed: %s", exc)

    # ──────────────────────────────────────────────────────────────────────
    #  Mousewheel dispatch + port poll + connection callbacks
    # ──────────────────────────────────────────────────────────────────────

    def _bind_mousewheel_dispatch(self) -> None:
        """Single root-level mousewheel handler — routes to the canvas under cursor."""
        def _on_wheel(e):
            w = self.root.winfo_containing(e.x_root, e.y_root)
            while w is not None:
                if getattr(w, "_robotrol_scroll", False):
                    w.yview_scroll(int(-1 * (e.delta / 120)), "units")
                    return
                w = getattr(w, "master", None)
        self.root.bind_all("<MouseWheel>", _on_wheel)

    def _poll_ports(self) -> None:
        for panel in self._panels:
            if panel._robot.serial.ser is None:
                panel._refresh_ports()
        self.root.after(5000, self._poll_ports)

    def _on_robot_connected(self, slot: int) -> None:
        self._active_slots.add(slot)
        self._apply_gamepad_routing()

    def _on_robot_disconnected(self, slot: int) -> None:
        self._active_slots.discard(slot)
        self._apply_gamepad_routing()

    # ──────────────────────────────────────────────────────────────────────
    #  Gamepad slot management
    # ──────────────────────────────────────────────────────────────────────

    def _toggle_gamepad_slot(self, slot: int) -> None:
        """Toggle one robot in/out of the active gamepad set."""
        if slot in self._active_slots:
            self._active_slots.discard(slot)
        else:
            self._active_slots.add(slot)
        self._apply_gamepad_routing()

    def _activate_all_gamepad(self) -> None:
        self._active_slots = set(range(self._n_robots))
        self._apply_gamepad_routing()

    def _deactivate_all_gamepad(self) -> None:
        self._active_slots = set()
        self._apply_gamepad_routing()

    def _apply_gamepad_routing(self) -> None:
        """Push current active_slots into the proxies and refresh all visuals."""
        active_panels = [self._panels[s] for s in sorted(self._active_slots)]
        primary = active_panels[0] if active_panels else None

        self._serial_proxy.set_active(active_panels, primary)
        self._gp_proxy.set_primary(primary)

        # Update panel visual states
        for i, panel in enumerate(self._panels):
            panel.set_gamepad_active(i in self._active_slots)

        # Update toolbar button appearance
        for i, btn in enumerate(self._gp_slot_btns):
            if i in self._active_slots:
                btn.configure(style="Accent.TButton")
            else:
                btn.configure(style="TButton")

        # Update active-set label
        if self._active_slots:
            names = " + ".join(f"R{s + 1}" for s in sorted(self._active_slots))
            self._active_lbl_var.set(f"GP: {names}")
        else:
            self._active_lbl_var.set("GP: none")

        logger.debug("Gamepad active slots: %s", sorted(self._active_slots))

    # ──────────────────────────────────────────────────────────────────────
    #  Gamepad config popup
    # ──────────────────────────────────────────────────────────────────────

    def _open_gamepad_config(self) -> None:
        if self._gamepad_frame is None:
            messagebox.showwarning("Gamepad", "Gamepad not available.")
            return
        win = Toplevel(self.root)
        win.title("Gamepad Config")
        win.geometry("700x480")
        win.resizable(True, True)
        ttk.Label(
            win,
            text=(
                "Gamepad config (axis params, button actions, speed modes)\n"
                "is controlled by gamepad_config.json.\n\n"
                "Use Single-Robot mode (python -m robotrol) to access\n"
                "the full interactive Gamepad Config tab."
            ),
            font=("Segoe UI", 11),
            justify="center",
            wraplength=560,
        ).pack(expand=True, fill="both", padx=30, pady=30)
        ttk.Button(win, text="Close", command=win.destroy).pack(pady=(0, 20))

    # ──────────────────────────────────────────────────────────────────────
    #  Helpers
    # ──────────────────────────────────────────────────────────────────────

    @staticmethod
    def _detect_base_dir() -> str:
        import os, sys
        env = os.environ.get("ROBOTROL_BASE")
        if env and os.path.isdir(env):
            return env
        if getattr(sys, "frozen", False):
            return os.path.dirname(sys.executable)
        return os.getcwd()

    # ──────────────────────────────────────────────────────────────────────
    #  Shutdown
    # ──────────────────────────────────────────────────────────────────────

    def shutdown(self) -> None:
        for panel in self._panels:
            try:
                panel.shutdown()
            except Exception as exc:
                logger.debug("Panel %d shutdown: %s", panel.slot, exc)
        try:
            self.config.save()
        except Exception:
            pass
        try:
            self.root.destroy()
        except Exception:
            pass
