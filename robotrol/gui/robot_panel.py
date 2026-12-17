"""
Robotrol v2.0 — RobotPanel.

Compact single-robot widget for multi-robot mode.
Acts as the 'app' interface (duck-typed parity with RobotrolApp) so the
existing tab classes work unchanged.

Each panel is scrollable: header + status row are fixed at the top;
the notebook + log area scroll independently per panel.
"""
from __future__ import annotations

import importlib
import logging
import tkinter as tk
from tkinter import ttk
from typing import Any, Callable, Dict, List, Optional

from robotrol.config.app_config import AppConfig
from robotrol.robot_instance import RobotInstance

logger = logging.getLogger(__name__)

# Tabs per panel — order determines tab strip sequence
_MULTI_TAB_REGISTRY = [
    ("robotrol.gui.tabs.manual_control", "ManualControlTab",  "Manual"),
    ("robotrol.gui.tabs.kinematics",     "KinematicsTab",     "Kinematics"),
    ("robotrol.gui.tabs.fixed_tcp",      "FixedTcpTab",       "Fixed TCP"),
    ("robotrol.gui.tabs.gcode",          "GCodeTab",          "GCODE"),
    ("robotrol.gui.tabs.multi_gamepad",  "MultiGamepadTab",   "Gamepad"),
    ("robotrol.gui.tabs.program",        "ProgramTab",        "Program"),
]

_FIXED_TCP_ATTRS = (
    "fixed_tcp_enabled", "fixed_tcp_gamepad_mode",
    "fixed_tcp_gp_xy_step", "fixed_tcp_gp_z_step",
    "fixed_tcp_gp_period_ms", "fixed_tcp_gp_auto_feed",
    "fixed_tcp_gp_max_iters", "fixed_tcp_gp_invert_x",
    "fixed_tcp_gp_invert_y", "fixed_tcp_gp_invert_z",
    "fixed_tcp_max_dist", "fixed_tcp_mode",
    "fixed_tcp_step", "fixed_tcp_feed",
    "fixed_tcp_exec_on_release",
    "fixed_tcp_origin_x", "fixed_tcp_origin_y", "fixed_tcp_origin_z",
    "fixed_tcp_origin_axes", "fixed_tcp_sync_pending",
    "fixed_tcp_user_dragging", "fixed_tcp_stable_count",
    "fixed_tcp_orient_frame", "fixed_tcp_orient_lock_z",
)
_FIXED_TCP_METHODS = ("fix_tcp_from_gamepad", "move_fixed_tcp_gamepad",
                      "jog_fixed_tcp_gamepad", "jog_fixed_c_gamepad",
                      "jog_tool_axis", "jog_tool_orient")


class RobotPanel(ttk.LabelFrame):
    """Compact scrollable GUI widget for one robot.  Acts as the ``app``.

    Parameters
    ----------
    parent : tk.Widget
        Parent container in the 2×2 grid.
    root : tk.Tk
        Top-level Tk window.
    slot : int
        Robot slot index 0-3.
    config : AppConfig
        Shared application config.
    on_gamepad_activate : Callable[[int], None]
        Called when "Activate Gamepad" is clicked for this panel.
    """

    def __init__(
        self,
        parent: tk.Widget,
        root: tk.Tk,
        slot: int,
        config: AppConfig,
        on_gamepad_activate: Callable[[int], None],
        on_connected_cb: Optional[Callable[[int], None]] = None,
        on_disconnected_cb: Optional[Callable[[int], None]] = None,
    ) -> None:
        super().__init__(parent, text=f" Robot {slot + 1} ", padding=4)
        self._root = root
        self.slot = slot
        self._on_gamepad_activate_cb = on_gamepad_activate
        self._on_connected_cb = on_connected_cb
        self._on_disconnected_cb = on_disconnected_cb

        # ── Backend ──────────────────────────────────────────────────────
        self._robot = RobotInstance(
            slot=slot,
            config=config,
            after_fn=self.after,
            log_fn=self._log_append,
        )

        self._tabs: Dict[str, Any] = {}
        self._gamepad_active = False
        self._gp_btn: Optional[ttk.Button] = None

        # ── Fixed header (does NOT scroll) ───────────────────────────────
        self._build_header(self)
        self._build_status_row(self)

        # ── Scrollable body (notebook + log) ─────────────────────────────
        self._body = self._make_scrollable_body()
        self._build_notebook(self._body)
        self._build_log(self._body)

        # ── Wire back-references ─────────────────────────────────────────
        self._robot.tcp_panel = self.tcp_panel
        self._robot.status_block = self.status_block
        self._robot.queue_panel = None
        self._robot.speed_panel = None

        self._bind_fixed_tcp_forwarding()
        self._robot.kinematics_tabs = self._tabs.get("Kinematics")
        self.kinematics_tabs = self._robot.kinematics_tabs

        self._robot.load_initial_profile()
        self._refresh_profile_list()
        self._refresh_ports()
        self._poll_status()

    # ──────────────────────────────────────────────────────────────────────
    #  Scrollable body
    # ──────────────────────────────────────────────────────────────────────

    def _make_scrollable_body(self) -> ttk.Frame:
        """Create a Canvas + Scrollbar and return the inner Frame for content."""
        outer = ttk.Frame(self)
        outer.pack(side="top", fill="both", expand=True, pady=(2, 0))

        canvas = tk.Canvas(outer, highlightthickness=0, bd=0)
        vsb = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=vsb.set)

        vsb.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)

        inner = ttk.Frame(canvas)
        win_id = canvas.create_window((0, 0), window=inner, anchor="nw")

        def _on_inner(e):
            canvas.configure(scrollregion=canvas.bbox("all"))

        def _on_canvas(e):
            canvas.itemconfig(win_id, width=e.width)

        inner.bind("<Configure>", _on_inner)
        canvas.bind("<Configure>", _on_canvas)
        # Marked for the root-level mousewheel dispatcher in MultiRobotApp
        canvas._robotrol_scroll = True

        return inner

    # ──────────────────────────────────────────────────────────────────────
    #  App interface — properties delegating to _robot
    # ──────────────────────────────────────────────────────────────────────

    @property
    def serial(self):
        return self._robot.serial

    @property
    def serial_client(self):
        return self._robot.serial

    @property
    def client(self):
        return self._robot.serial

    @property
    def dh(self):
        return self._robot.dh

    @property
    def queue(self):
        return self._robot.queue

    @property
    def config(self):
        return self._robot.config

    @property
    def profile_mgr(self):
        return self._robot.profile_mgr

    @property
    def axis_positions(self):
        return self._robot.axis_positions

    @property
    def mpos(self):
        return self._robot.mpos

    @property
    def wco(self):
        return self._robot.wco

    @property
    def _use_wpos(self):
        return self._robot._use_wpos

    @property
    def machine_state(self):
        return self._robot.machine_state

    @property
    def hw_limits(self):
        return self._robot.hw_limits

    @property
    def can_global_home(self):
        return self._robot.can_global_home

    @property
    def can_axis_home(self):
        return self._robot.can_axis_home

    @property
    def GEOM_DH(self):
        return self._robot.GEOM_DH

    @property
    def speed_val(self):
        return self._robot.speed_val

    @property
    def max_feed(self):
        return self._robot.max_feed

    @property
    def axis_limits(self):
        return self._robot.axis_limits

    @property
    def endstop_limits_enabled(self):
        return self._robot.endstop_limits_enabled

    @property
    def gamepad_mode_cycle(self):
        return self._robot.gamepad_mode_cycle

    @property
    def root(self):
        return self._root

    @property
    def udp(self):
        return self._robot.udp

    # ──────────────────────────────────────────────────────────────────────
    #  App interface — methods
    # ──────────────────────────────────────────────────────────────────────

    def log(self, msg: str) -> None:
        self._log_append(msg)

    def send_now(self, cmd: str) -> None:
        self._robot.send_now(cmd)

    def enqueue(self, cmd: str) -> None:
        self._robot.enqueue(cmd)

    def do_zero(self, persist_reference: bool = False, source: str = "zero") -> bool:
        return self._robot.do_zero(persist_reference=persist_reference, source=source)

    def manual_zero_current_pose(self) -> bool:
        return self._robot.manual_zero_current_pose()

    def get_current_tcp_mm(self) -> Dict[str, float]:
        return self._robot.get_current_tcp_mm()

    def on_gamepad_trigger(self, name: str, payload: Optional[Dict[str, Any]] = None) -> None:
        self._robot.on_gamepad_trigger(name, payload)

    def set_gamepad_mode_cycle(self, n: int) -> None:
        self._robot.set_gamepad_mode_cycle(n)

    def set_gamepad_config_ui(self, ui: Any) -> None:
        self._robot.set_gamepad_config_ui(ui)

    def get_gamepad_config(self) -> Optional[Dict[str, Any]]:
        return self._robot.get_gamepad_config()

    def save_gamepad_config(self, data: Dict[str, Any]) -> tuple:
        return self._robot.save_gamepad_config(data)

    def get_profile_section(self, key: str, default: Any = None) -> Any:
        return self._robot.get_profile_section(key, default)

    def set_profile_section(self, key: str, value: Any, save: bool = True) -> None:
        self._robot.set_profile_section(key, value, save)

    def apply_profile(self, name: str) -> None:
        self._robot.apply_profile(name)

    def save_cam_to_base(self, data: Dict[str, Any]) -> tuple:
        return self._robot.save_cam_to_base(data)

    def _send_vis_fixed_frame(self, origin, x_axis, y_axis, z_axis) -> None:
        self._robot._send_vis_fixed_frame(origin, x_axis, y_axis, z_axis)

    # ──────────────────────────────────────────────────────────────────────
    #  Fixed-TCP forwarding
    # ──────────────────────────────────────────────────────────────────────

    def _bind_fixed_tcp_forwarding(self) -> None:
        ftt = self._tabs.get("Fixed TCP")
        if ftt is None:
            return
        for attr in _FIXED_TCP_ATTRS:
            if hasattr(ftt, attr):
                val = getattr(ftt, attr)
                setattr(self, attr, val)
                setattr(self._robot, attr, val)
        for name in _FIXED_TCP_METHODS:
            fn = getattr(ftt, name, None)
            if callable(fn):
                setattr(self, name, fn)
                setattr(self._robot, name, fn)

    # ──────────────────────────────────────────────────────────────────────
    #  Gamepad
    # ──────────────────────────────────────────────────────────────────────

    def set_gamepad_active(self, active: bool) -> None:
        self._gamepad_active = active
        if self._gp_btn is not None:
            try:
                self._gp_btn.configure(text="🎮 ●" if active else "🎮 ○")
            except Exception:
                pass

    # ──────────────────────────────────────────────────────────────────────
    #  UI build helpers
    # ──────────────────────────────────────────────────────────────────────

    def _build_header(self, parent: tk.Widget) -> None:
        hdr = ttk.Frame(parent)
        hdr.pack(side="top", fill="x", pady=(0, 2))

        # Profile
        self._profile_var = tk.StringVar(value="Moveo")
        ttk.Label(hdr, text="Profile:").pack(side="left", padx=(0, 2))
        self._profile_cb = ttk.Combobox(
            hdr, textvariable=self._profile_var, width=8, state="readonly"
        )
        self._profile_cb.pack(side="left", padx=(0, 4))
        self._profile_cb.bind("<<ComboboxSelected>>", self._on_profile_select)

        # Port
        ttk.Label(hdr, text="Port:").pack(side="left", padx=(0, 2))
        self._port_var = tk.StringVar()
        self._port_cb = ttk.Combobox(hdr, textvariable=self._port_var, width=8)
        self._port_cb.pack(side="left", padx=(0, 1))
        self._port_cb.bind("<Button-1>", self._refresh_ports)
        ttk.Button(hdr, text="↺", width=2,
                   command=self._refresh_ports).pack(side="left", padx=(0, 3))

        # Backend
        self._backend_var = tk.StringVar(value="fluidnc")
        ttk.Combobox(
            hdr, textvariable=self._backend_var,
            values=["fluidnc", "grbl", "custom"], width=7, state="readonly",
        ).pack(side="left", padx=(0, 4))

        # Connect
        self._connect_btn = ttk.Button(hdr, text="Connect", command=self._toggle_connect, width=9)
        self._connect_btn.pack(side="left", padx=(0, 4))

        # Speed slider
        ttk.Label(hdr, text="Spd:").pack(side="left")
        ttk.Scale(
            hdr, from_=0, to=1000, orient="horizontal",
            variable=self._robot.speed_val, length=70,
        ).pack(side="left", padx=(0, 4))

        # Gamepad button
        self._gp_btn = ttk.Button(
            hdr, text="🎮 ○", width=5,
            command=lambda: self._on_gamepad_activate_cb(self.slot),
        )
        self._gp_btn.pack(side="left")

    def _build_status_row(self, parent: tk.Widget) -> None:
        from robotrol.gui.panels.status_block import StatusBlock
        from robotrol.gui.panels.tcp_pose_panel import TcpPosePanel

        row = ttk.Frame(parent)
        row.pack(side="top", fill="x", pady=(0, 2))

        self.status_block = StatusBlock(row, self)
        self.status_block.pack(side="left", padx=(0, 4))

        self.tcp_panel = TcpPosePanel(row, self, poll_interval_ms=250, title="TCP")
        self.tcp_panel.pack(side="left", fill="x", expand=True)

    def _build_notebook(self, parent: tk.Widget) -> None:
        self.notebook = ttk.Notebook(parent)
        self.notebook.pack(side="top", fill="both", expand=True)

        for module_path, class_name, label in _MULTI_TAB_REGISTRY:
            try:
                mod = importlib.import_module(module_path)
                cls = getattr(mod, class_name)
                tab = cls(self.notebook, self)
                self.notebook.add(tab, text=label)
                self._tabs[label] = tab
            except Exception as exc:
                logger.warning("[R%d] Tab %s failed: %s", self.slot, label, exc)

    def _build_log(self, parent: tk.Widget) -> None:
        self._log_text = tk.Text(
            parent, height=4, state="disabled", wrap="none",
            font=("Consolas", 8),
            bg="#1e1e1e", fg="#d4d4d4",
        )
        vsb = ttk.Scrollbar(parent, orient="vertical", command=self._log_text.yview)
        self._log_text.configure(yscrollcommand=vsb.set)
        vsb.pack(side="right", fill="y")
        self._log_text.pack(side="left", fill="x", expand=True, pady=(4, 0))

    # ──────────────────────────────────────────────────────────────────────
    #  Log
    # ──────────────────────────────────────────────────────────────────────

    def _log_append(self, msg: str) -> None:
        try:
            self._log_text.configure(state="normal")
            self._log_text.insert("end", msg + "\n")
            line_count = int(self._log_text.index("end-1c").split(".")[0])
            if line_count > 200:
                self._log_text.delete("1.0", f"{line_count - 200}.0")
            self._log_text.see("end")
            self._log_text.configure(state="disabled")
        except Exception:
            pass

    # ──────────────────────────────────────────────────────────────────────
    #  Header callbacks
    # ──────────────────────────────────────────────────────────────────────

    def _refresh_ports(self, _event=None) -> None:
        try:
            ports = self._robot.serial.list_ports()
            self._port_cb["values"] = ports
            if not self._port_var.get() and ports:
                # Pre-select a different port per slot so panels don't default to the same one.
                idx = self.slot % len(ports)
                self._port_var.set(ports[idx])
        except Exception:
            pass


    def _refresh_profile_list(self) -> None:
        try:
            profiles = self._robot.profile_mgr.available_profiles()
            self._profile_cb["values"] = profiles
            active = self._robot.profile_mgr.active_name
            if active:
                self._profile_var.set(active)
        except Exception:
            pass

    def _on_profile_select(self, _event=None) -> None:
        name = self._profile_var.get()
        if name:
            try:
                self._robot.apply_profile(name)
            except Exception as exc:
                self.log(f"Profile error: {exc}")

    def _toggle_connect(self) -> None:
        if self._robot.serial.ser is not None:
            try:
                self._robot.serial.disconnect()
                self._connect_btn.configure(text="Connect")
                self.log(f"[R{self.slot + 1}] Disconnected")
                if self._on_disconnected_cb is not None:
                    self._on_disconnected_cb(self.slot)
            except Exception as exc:
                self.log(f"Disconnect error: {exc}")
        else:
            port = self._port_var.get().strip()
            if not port:
                self.log("No port selected.")
                return
            backend = self._backend_var.get().strip() or "fluidnc"
            self._connect_btn.configure(text="Connecting…", state="disabled")
            self._start_connect_thread(port, backend)

    def _start_connect_thread(self, port: str, backend: str) -> None:
        import threading

        def _work():
            try:
                self._robot.serial.set_backend(backend)
                self._robot.serial.connect(port)
                self.after(0, self._on_connect_done, port, backend, None)
            except Exception as exc:
                self.after(0, self._on_connect_done, port, backend, exc)

        threading.Thread(target=_work, daemon=True).start()

    def _on_connect_done(self, port: str, backend: str, exc: Optional[Exception]) -> None:
        if exc is None:
            self._connect_btn.configure(text="Disconnect", state="normal")
            self.log(f"[R{self.slot + 1}] Connected -> {port} [{backend}]")
            if self._on_connected_cb is not None:
                self._on_connected_cb(self.slot)
        else:
            self._connect_btn.configure(text="Connect", state="normal")
            self.log(f"Connect error: {exc}")

    # ──────────────────────────────────────────────────────────────────────
    #  Status poll (200ms when connected)
    # ──────────────────────────────────────────────────────────────────────

    def _poll_status(self) -> None:
        if self._robot.serial.ser is not None:
            try:
                self._robot.serial.send_line(
                    self._robot.serial.status_query_line()
                )
            except Exception:
                pass
            self.after(200, self._poll_status)
        else:
            self.after(1000, self._poll_status)

    # ──────────────────────────────────────────────────────────────────────
    #  Cleanup
    # ──────────────────────────────────────────────────────────────────────

    def shutdown(self) -> None:
        if self.tcp_panel is not None and hasattr(self.tcp_panel, "stop"):
            try:
                self.tcp_panel.stop()
            except Exception:
                pass
        self._robot.shutdown()
