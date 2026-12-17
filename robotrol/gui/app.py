"""
Robotrol v2.0 — Main application coordinator.

Replaces the monolith's ExecuteApp class (6102 lines).
Connects backend modules (serial, kinematics, config, queue)
to GUI panels/tabs via a thin coordination layer.
"""

from __future__ import annotations

import logging
import time
import tkinter as tk
from tkinter import ttk
from typing import Any, Dict, Optional

from robotrol.config.constants import AXES, MOTION_EPS, SOFTMAX_RE
from robotrol.config.app_config import AppConfig
from robotrol.config.limits import parse_axis_limits
from robotrol.config.profiles import ProfileManager
from robotrol.serial.client import SerialClient
from robotrol.serial.protocol import parse_status_line, parse_softmax, is_homing_command
from robotrol.queue.gcode_queue import GCodeQueue
from robotrol.visualizer.udp_mirror import UDPMirror
from robotrol.kinematics.dh_model import DHModel
from robotrol.kinematics.fk import fk6_forward_mm

# ── Defensive imports for GUI components (may not exist yet) ─────────────────

try:
    from robotrol.gui.theme import ThemeManager
except ImportError:
    ThemeManager = None  # type: ignore[assignment,misc]

try:
    from robotrol.gui.toolbar import ToolbarFrame
except ImportError:
    ToolbarFrame = None  # type: ignore[assignment,misc]

try:
    from robotrol.gui.panels.queue_panel import QueuePanel
except ImportError:
    QueuePanel = None  # type: ignore[assignment,misc]

try:
    from robotrol.gui.panels.status_block import StatusBlock
except ImportError:
    StatusBlock = None  # type: ignore[assignment,misc]

try:
    from robotrol.gui.panels.tcp_pose_panel import TcpPosePanel
except ImportError:
    TcpPosePanel = None  # type: ignore[assignment,misc]

try:
    from robotrol.gui.panels.speed_homing_panel import SpeedHomingPanel
except ImportError:
    SpeedHomingPanel = None  # type: ignore[assignment,misc]

# ── Tab imports (all defensive) ───────────────────────────────────────────────
_TAB_REGISTRY = []

def _try_tab(module_path: str, class_name: str, label: str):
    """Register a tab for lazy import."""
    _TAB_REGISTRY.append((module_path, class_name, label))

_try_tab("robotrol.gui.tabs.manual_control", "ManualControlTab", "Manual")
_try_tab("robotrol.gui.tabs.programming", "ProgrammingTab", "Programming")
_try_tab("robotrol.gui.tabs.endstops", "EndstopsTab", "Endstops")
_try_tab("robotrol.gui.tabs.vision", "VisionTab", "Vision")
_try_tab("robotrol.gui.tabs.chess_vision", "ChessVisionTab", "Chess Vision")
_try_tab("robotrol.gui.tabs.ota_updater", "OtaUpdaterTab", "Config / OTA")
_try_tab("robotrol.gui.tabs.gamepad", "GamepadTab", "Gamepad")
_try_tab("robotrol.gui.tabs.kinematics", "KinematicsTab", "Kinematics")
_try_tab("robotrol.gui.tabs.fixed_tcp", "FixedTcpTab", "Fixed TCP")
_try_tab("robotrol.gui.tabs.pickplace", "PickPlaceTab", "Pick & Place")
_try_tab("robotrol.gui.tabs.gcode", "GCodeTab", "GCODE")
_try_tab("robotrol.gui.tabs.commands", "CommandsTab", "Commands")
_try_tab("robotrol.gui.tabs.simulation_pose", "SimulationPoseTab", "Simulation / Pose")


logger = logging.getLogger(__name__)

# Without a status report for this long, endstops/state are shown as unknown.
STATUS_TIMEOUT_S = 2.0


class RobotrolApp:
    """Main window coordinator.  Connects backend to GUI."""

    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Robotrol V7.5")
        self.root.geometry("1150x1000")

        # ── Backend (no tkinter dependencies) ────────────────────────────
        self.config = AppConfig.from_base_dir(self._detect_base_dir())
        self.profile_mgr = ProfileManager(self.config.base_dir)
        self.serial = SerialClient()
        from robotrol.gui.broadcast import BroadcastManager
        self.broadcast_mgr = BroadcastManager(self.serial)
        self.serial_client = self.broadcast_mgr  # gamepad_block_v3 + toolbar alias
        self.client = self.broadcast_mgr          # fixed_tcp + kinematics alias
        self.dh: Optional[DHModel] = None
        self.queue = GCodeQueue(
            send_fn=self.broadcast_mgr.send_line,
            on_log=self.log,
            send_ctrl_x_fn=self.broadcast_mgr.send_ctrl_x,
        )
        self.udp = UDPMirror()

        # ── State ────────────────────────────────────────────────────────
        self.axis_positions: Dict[str, float] = {ax: 0.0 for ax in AXES}
        self.mpos: Dict[str, float] = {ax: 0.0 for ax in AXES}
        self.wco: Dict[str, float] = {ax: 0.0 for ax in AXES}
        self.machine_state: str = "Unknown"
        # Live-status watchdog: see _check_status_stale()
        self._last_status_time: float = 0.0
        self._status_shown_live: bool = False
        self.hw_limits: Dict[str, tuple] = {}
        self.axis_limits: Dict[str, tuple] = parse_axis_limits(None)
        self.endstop_limits_enabled: bool = True
        self.can_global_home: bool = True
        self.can_axis_home: bool = True
        self._use_wpos: bool = False

        # Tk-compat alias: gamepad module schedules callbacks via app.after(...)
        self.after = self.root.after

        # Gamepad multi-mode (0=Normal, 1=Fixed/Tool, 2=Fixed/Point) — cycled
        # from the gamepad's RT trigger and surfaced in the toolbar GP label.
        self.gamepad_mode_cycle = tk.IntVar(value=0)
        self.gamepad_config_ui: Any = None

        # Visualizer state (v7.3 ExecuteApp parity)
        self._vis_skip_kin: bool = False
        self.kinematics_tabs: Any = None
        self.board_detector: Any = None
        # Default geometry (overridden by profile in _on_profile_changed).  An
        # empty dict here would let downstream IK6(self.geom) crash with
        # KeyError('L1') because GEOM_DH is consulted at tab-build time, before
        # the profile is loaded.
        self.GEOM_DH: Dict[str, Any] = {
            "L1": 240.0, "L2": 230.0, "L3": 250.0, "L4": 180.0,
        }

        # ── Theme (configures ttk styles, no widgets) ────────────────────
        self.theme: Any = None
        if ThemeManager is not None:
            self.theme = ThemeManager(root, self)

        # ── Layout container (vertical stack) ────────────────────────────
        # Tk forbids reparenting, so every widget is constructed with the
        # correct final parent. Pack order: toolbar (top), status (top),
        # tcp_panel (bottom) BEFORE main (expand=True) so the expand widget
        # claims only the leftover area.
        container = ttk.Frame(root)
        container.pack(fill="both", expand=True)

        self.toolbar: Any = None
        if ToolbarFrame is not None:
            self.toolbar = ToolbarFrame(container, self)
            self.toolbar.pack(side="top", fill="x")

        # Broadcast bar — R2/R3/R4 connect controls (v7.4)
        self.secondary_panel: Any = None
        try:
            from robotrol.gui.panels.secondary_panel import SecondaryRobotsPanel
            self.secondary_panel = SecondaryRobotsPanel(container, self)
            self.secondary_panel.pack(side="top", fill="x")
        except Exception as _exc:
            logger.debug("SecondaryRobotsPanel unavailable: %s", _exc)

        # Pack order matches v7.3: toolbar (top), queue (bottom) BEFORE
        # the expanding ``wrap`` so the wrap claims only the leftover area.
        self.queue_panel: Any = None
        if QueuePanel is not None:
            self.queue_panel = QueuePanel(container, self)
            self.queue_panel.pack(side="bottom", fill="x")

        wrap = ttk.Frame(container)
        wrap.pack(side="top", fill="both", expand=True, padx=4, pady=4)

        self.notebook = ttk.Notebook(wrap)
        self.notebook.pack(side="left", fill="both", expand=True, padx=(0, 2))

        # Right-hand speed/homing column with embedded StatusBlock and TcpPosePanel.
        self.speed_panel: Any = None
        self.status_block: Any = None
        self.tcp_panel: Any = None
        if SpeedHomingPanel is not None:
            self.speed_panel = SpeedHomingPanel(wrap, self)
            self.speed_panel.pack(side="left", fill="y", padx=2, pady=2)
            self.status_block = self.speed_panel.status_block
            self.tcp_panel = self.speed_panel.tcp_panel
            # Expose speed slider DoubleVar at app level (gamepad polling loop
            # reads ``execute_app.speed_val.get()``).
            self.speed_val: tk.DoubleVar = self.speed_panel.speed_val
            self.max_feed: tk.DoubleVar = self.speed_panel.max_feed
        else:
            # Fallback when speed panel module is unavailable: keep the
            # standalone status and TCP widgets so the GUI is still usable.
            self.speed_val = tk.DoubleVar(value=500.0)
            self.max_feed = tk.DoubleVar(value=15000.0)
            if StatusBlock is not None:
                self.status_block = StatusBlock(wrap, self)
                self.status_block.pack(side="top", fill="x")
            if TcpPosePanel is not None:
                self.tcp_panel = TcpPosePanel(wrap, self)
                self.tcp_panel.pack(side="bottom", fill="x")

        self._tabs: Dict[str, Any] = {}
        self._build_tabs()

        # ── Serial listener ──────────────────────────────────────────────
        self.serial.listeners.append(self._on_serial_line)

        # Mirror Fixed-TCP attrs from the tab onto the app so gamepad_block_v3
        # (which reads ``execute_app.fixed_tcp_*``) can find them.
        self._bind_fixed_tcp_forwarding()

        # Mirror other tab refs that v7.3 sub-modules look for on execute_app
        self.kinematics_tabs = self._tabs.get("Kinematics")
        # Pick & Place slows the slider feed down by the Manual factor (v7.3)
        manual_tab = self._tabs.get("Manual")
        self.manual_speed_factor = getattr(manual_tab, "manual_speed_factor", None)
        vision_tab = self._tabs.get("Vision")
        if vision_tab is not None:
            cam = getattr(vision_tab, "cam", None)
            if cam is not None:
                self.cam = cam
            bd = getattr(vision_tab, "board_detector", None)
            if bd is not None:
                self.board_detector = bd

        # ── Profile loading ──────────────────────────────────────────────
        self.profile_mgr.on_change(self._on_profile_changed)
        self._load_initial_profile()

        # Populate toolbar profile dropdown after initial profile is loaded
        if self.toolbar is not None and hasattr(self.toolbar, "set_profile_list"):
            try:
                self.toolbar.set_profile_list(
                    self.profile_mgr.available_profiles(),
                    self.profile_mgr.active_name,
                )
            except Exception as exc:
                logger.debug("toolbar.set_profile_list failed: %s", exc)

        # Start continuous ? polling so Pn: (endstop pins) and positions update live.
        self.root.after(500, self._poll_status)

    # ──────────────────────────────────────────────────────────────────────
    #  Status polling (200 ms)
    # ──────────────────────────────────────────────────────────────────────

    def _poll_status(self) -> None:
        """Send ? to the primary controller every 200 ms."""
        if self.serial.ser is not None:
            try:
                self.serial.send_line(self.serial.status_query_line())
            except Exception:
                pass
        self._check_status_stale()
        self.root.after(200, self._poll_status)

    def _check_status_stale(self) -> None:
        """Clear endstops and state display once the controller stops reporting.

        Covers a regular disconnect as well as a pulled USB cable or a
        powered-off controller, where the port object still looks open.
        """
        if not self._status_shown_live:
            return
        connected = self.serial.ser is not None
        age = time.monotonic() - self._last_status_time
        if connected and age < STATUS_TIMEOUT_S:
            return

        # Display only: machine_state stays untouched, MoveL planning reads it.
        self._status_shown_live = False
        if self.status_block is not None:
            self.status_block.update_state(
                "No response" if connected else "Disconnected"
            )
        if self.speed_panel is not None:
            self.speed_panel.clear_endstop_pins()

    # ──────────────────────────────────────────────────────────────────────
    #  Profile section access (compat shim for v7.3 monolith API)
    # ──────────────────────────────────────────────────────────────────────

    def apply_profile(self, name: str) -> None:
        """Switch the active profile.  Used by toolbar profile dropdown."""
        self.profile_mgr.load(name)

    # ──────────────────────────────────────────────────────────────────────
    #  Fixed-TCP forwarding (mirror tab attrs onto the app)
    # ──────────────────────────────────────────────────────────────────────

    _FIXED_TCP_ATTRS = (
        "fixed_tcp_enabled",
        "fixed_tcp_gamepad_mode",
        "fixed_tcp_gp_xy_step",
        "fixed_tcp_gp_z_step",
        "fixed_tcp_gp_period_ms",
        "fixed_tcp_gp_auto_feed",
        "fixed_tcp_gp_max_iters",
        "fixed_tcp_gp_invert_x",
        "fixed_tcp_gp_invert_y",
        "fixed_tcp_gp_invert_z",
        "fixed_tcp_max_dist",
        "fixed_tcp_mode",
        "fixed_tcp_step",
        "fixed_tcp_feed",
        "fixed_tcp_exec_on_release",
        "fixed_tcp_origin_x",
        "fixed_tcp_origin_y",
        "fixed_tcp_origin_z",
        "fixed_tcp_origin_axes",
        "fixed_tcp_sync_pending",
        "fixed_tcp_user_dragging",
        "fixed_tcp_stable_count",
        "fixed_tcp_orient_frame",
        "fixed_tcp_orient_lock_z",
    )

    _FIXED_TCP_METHODS = (
        "fix_tcp_from_gamepad",
        "move_fixed_tcp_gamepad",
        "jog_fixed_tcp_gamepad",
        "jog_fixed_c_gamepad",
        "jog_tool_axis",
        "jog_tool_orient",
    )

    def _bind_fixed_tcp_forwarding(self) -> None:
        """After tabs are built, copy Fixed-TCP attrs/methods onto self.

        The gamepad polling loop in gamepad_block_v3 reads
        ``execute_app.fixed_tcp_*`` and calls bound methods on it.  In v2
        the Fixed-TCP feature lives on a tab — we mirror the references so
        the polling loop sees them on the app.
        """
        ftt = self._tabs.get("Fixed TCP")
        if ftt is None:
            return
        for attr in self._FIXED_TCP_ATTRS:
            if hasattr(ftt, attr):
                setattr(self, attr, getattr(ftt, attr))
        for name in self._FIXED_TCP_METHODS:
            fn = getattr(ftt, name, None)
            if callable(fn):
                setattr(self, name, fn)

    # ──────────────────────────────────────────────────────────────────────
    #  Gamepad integration shims (consumed by gamepad_block_v3)
    # ──────────────────────────────────────────────────────────────────────

    _GP_MODE_LABELS = ("GP: Normal", "GP: Fixed/Tool", "GP: Fixed/Point")

    def set_gamepad_mode_cycle(self, n: int) -> None:
        """Set the gamepad cycle mode (0/1/2) and refresh the toolbar label."""
        n = int(n) % 3
        try:
            self.gamepad_mode_cycle.set(n)
        except Exception:
            pass
        if self.toolbar is not None and hasattr(self.toolbar, "gp_mode_var"):
            try:
                self.toolbar.gp_mode_var.set(self._GP_MODE_LABELS[n])
            except Exception as exc:
                logger.debug("toolbar gp_mode_var update failed: %s", exc)
        ftt = self._tabs.get("Fixed TCP") if hasattr(self, "_tabs") else None
        if ftt is not None and hasattr(ftt, "set_gamepad_mode_cycle"):
            try:
                ftt.set_gamepad_mode_cycle(n)
            except Exception as exc:
                logger.debug("FixedTcpTab.set_gamepad_mode_cycle failed: %s", exc)

    def set_gamepad_config_ui(self, ui: Any) -> None:
        """Stash a reference to the gamepad config UI (used by external code)."""
        self.gamepad_config_ui = ui

    def manual_zero_current_pose(self) -> bool:
        """Zero current pose + persist reference (v7.3 parity)."""
        return self.do_zero(persist_reference=True, source="manual_zero")

    def do_zero(self, persist_reference: bool = False, source: str = "zero") -> bool:
        """Apply ``G92`` to set the current pose as zero and update WCO tracking.

        Mirrors v7.3 ExecuteApp.do_zero (Z. 5322): pre-sets WCO so WPos=0
        becomes effective immediately, flips ``_use_wpos`` and resets the
        internal mpos/axis_positions caches.
        """
        import time as _t
        try:
            pre_pose = {ax: float(self.axis_positions.get(ax, 0.0)) for ax in AXES}
            for ax in AXES:
                self.wco[ax] = self.mpos.get(ax, 0.0)
            self.send_now("G92 X0 Y0 Z0 A0 B0 C0")
            self._use_wpos = True
            for ax in AXES:
                self.mpos[ax] = 0.0
                self.axis_positions[ax] = 0.0
            if self.tcp_panel is not None and hasattr(self.tcp_panel, "update_positions"):
                try:
                    self.tcp_panel.update_positions(self.axis_positions)
                except Exception:
                    pass
            if persist_reference:
                payload = {
                    "source": str(source),
                    "profile": self.profile_mgr.active_name,
                    "pre_g92_machine_pose": pre_pose,
                    "timestamp": _t.time(),
                }
                self.set_profile_section("manual_zero_reference", payload, save=True)
                self.log("Zero reference saved + G92 applied.")
            else:
                self.log("Zero All (G92)")
            return True
        except Exception as exc:
            self.log(f"Zero error: {exc}")
            return False

    def save_cam_to_base(self, data: Dict[str, Any]) -> tuple[bool, str]:
        """Persist a ``cam_to_base`` calibration block to the active profile."""
        if not isinstance(data, dict):
            return False, "cam_to_base invalid."
        self.set_profile_section("cam_to_base", data, save=True)
        return True, "cam_to_base saved to profile"

    def _send_vis_fixed_frame(self, origin, x_axis, y_axis, z_axis) -> None:
        """Forward a fixed-TCP frame definition to the UDP visualizer."""
        if hasattr(self.udp, "send_fixed_frame"):
            try:
                self.udp.send_fixed_frame(origin, x_axis, y_axis, z_axis)
            except Exception as exc:
                logger.debug("udp.send_fixed_frame failed: %s", exc)

    def on_gamepad_trigger(self, name: str, payload: Dict[str, Any] | None = None) -> None:
        """Dispatch a configurable-button action from the gamepad.

        ``name`` matches the trigger strings emitted by gamepad_block_v3 (e.g.
        ``"tcp_add_pose_to_queue"``).  Unknown triggers are logged.
        """
        if name == "tcp_add_pose_to_queue":
            if self.speed_panel is not None and hasattr(self.speed_panel, "_pose_to_queue"):
                self.speed_panel._pose_to_queue()
            else:
                self.log("[Gamepad] add pose to queue: speed_panel unavailable")
            return
        kin = self._tabs.get("Kinematics") if hasattr(self, "_tabs") else None

        if name == "tcp_pose_to_mask_and_generate":
            if kin is not None and hasattr(kin, "pose_to_mask_and_generate"):
                try:
                    kin.pose_to_mask_and_generate()
                except Exception as exc:
                    self.log(f"[Gamepad] pose_to_mask_and_generate failed: {exc}")
            else:
                self.log("[Gamepad] pose_to_mask_and_generate: Kinematics tab unavailable")
            return

        if name == "tcp_set_tcp_as_reference":
            if kin is not None and hasattr(kin, "set_tcp_as_reference"):
                try:
                    kin.set_tcp_as_reference()
                except Exception as exc:
                    self.log(f"[Gamepad] set_tcp_as_reference failed: {exc}")
            else:
                self.log("[Gamepad] set_tcp_as_reference: Kinematics tab unavailable")
            return

        if name == "tcp_seq_preview":
            if kin is not None and hasattr(kin, "preview_sequence"):
                try:
                    kin.preview_sequence()
                except Exception as exc:
                    self.log(f"[Gamepad] tcp_seq_preview failed: {exc}")
            return

        if name == "tcp_solve_seq_and_execute":
            if kin is not None and hasattr(kin, "solve_and_execute_sequence"):
                try:
                    kin.solve_and_execute_sequence()
                except Exception as exc:
                    self.log(f"[Gamepad] tcp_solve_seq_and_execute failed: {exc}")
            return

        if name == "tcp_seq_execute_cli":
            if kin is not None and hasattr(kin, "_send_preview_to_cli"):
                try:
                    kin.world._send_preview_to_cli()
                except Exception as exc:
                    self.log(f"[Gamepad] tcp_seq_execute_cli failed: {exc}")
            return
        self.log(f"[Gamepad] unknown trigger: {name}")

    def _gamepad_config_path(self) -> str:
        import os
        return os.path.join(self.config.base_dir, "gamepad_config.json")

    def get_gamepad_config(self) -> Optional[Dict[str, Any]]:
        """Load the persisted gamepad config (or None on miss)."""
        import json
        import os
        path = self._gamepad_config_path()
        if not os.path.isfile(path):
            return None
        try:
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception as exc:
            logger.warning("get_gamepad_config failed: %s", exc)
            return None

    def save_gamepad_config(self, data: Dict[str, Any]) -> tuple[bool, str]:
        """Persist the gamepad config to ``gamepad_config.json``."""
        import json
        path = self._gamepad_config_path()
        try:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2)
            return True, f"Config saved -> {path}"
        except Exception as exc:
            return False, f"Save error: {exc}"

    def get_profile_section(self, key: str, default: Any = None) -> Any:
        return self.profile_mgr.get_section(key, default)

    def set_profile_section(self, key: str, value: Any, save: bool = True) -> None:
        self.profile_mgr.set_section(key, value)
        if save:
            try:
                self.profile_mgr.save()
            except Exception as exc:
                logger.warning("set_profile_section save failed: %s", exc)

    # ──────────────────────────────────────────────────────────────────────
    #  Tab registration
    # ──────────────────────────────────────────────────────────────────────

    def _build_tabs(self) -> None:
        """Instantiate and register all GUI tabs from _TAB_REGISTRY."""
        import importlib
        for module_path, class_name, label in _TAB_REGISTRY:
            try:
                mod = importlib.import_module(module_path)
                cls = getattr(mod, class_name)
                tab = cls(self.notebook, self)
                self.notebook.add(tab, text=label)
                self._tabs[label] = tab
                # Vision tab owns the camera/board_detector — eagerly publish
                # them to the app so later tabs (e.g. Chess Vision) can pick
                # them up during their own ``__init__``.
                if label == "Vision":
                    cam = getattr(tab, "cam", None)
                    if cam is not None:
                        self.cam = cam
                    bd = getattr(tab, "board_detector", None)
                    if bd is not None:
                        self.board_detector = bd
                logger.debug("Tab loaded: %s", label)
            except Exception as exc:
                logger.warning("Tab %s failed to load: %s", label, exc)

    # ──────────────────────────────────────────────────────────────────────
    #  Base-dir detection
    # ──────────────────────────────────────────────────────────────────────

    @staticmethod
    def _detect_base_dir() -> str:
        """Determine the application base directory.

        Uses the ``ROBOTROL_BASE`` environment variable if set,
        otherwise falls back to the current working directory.
        """
        import os
        import sys

        env = os.environ.get("ROBOTROL_BASE")
        if env and os.path.isdir(env):
            return env
        if getattr(sys, "frozen", False):
            return os.path.dirname(sys.executable)
        return os.getcwd()

    # ──────────────────────────────────────────────────────────────────────
    #  Profile management
    # ──────────────────────────────────────────────────────────────────────

    def _load_initial_profile(self) -> None:
        """Load the last-used profile from saved settings, or the default."""
        last = self.config.settings.get("last_profile", "")
        name = last if last else None
        try:
            self.profile_mgr.load(name)
        except Exception as exc:
            logger.warning("Failed to load profile %r: %s", name, exc)
            try:
                self.profile_mgr.load()
            except Exception as exc2:
                logger.error("Failed to load default profile: %s", exc2)

    def update_axis_limits(self) -> None:
        """Take the joint limits for TCP moves and Manual from the profile."""
        self.axis_limits = parse_axis_limits(self.profile_mgr.get_section("endstops"))
        self.endstop_limits_enabled = True

    def _on_profile_changed(self, name: str, data: Dict[str, Any]) -> None:
        """Callback when the active profile changes.

        Reloads the DH model, updates hardware limit info, and refreshes
        homing capability flags.
        """
        # Rebuild DH model from profile data
        self.dh = DHModel.from_profile(data)
        try:
            self.GEOM_DH = dict(self.dh.geom) if self.dh and hasattr(self.dh, "geom") else {}
        except Exception:
            self.GEOM_DH = {}

        self.update_axis_limits()
        endstops_tab = self._tabs.get("Endstops") if hasattr(self, "_tabs") else None
        if endstops_tab is not None:
            endstops_tab.show_profile_limits()

        # Update homing capability flags
        has_endstops = self.profile_mgr.has_endstops(name, data)
        self.can_global_home = has_endstops and self.serial.supports_global_homing
        self.can_axis_home = has_endstops and self.serial.supports_axis_homing

        # Persist last-used profile
        self.config.settings["last_profile"] = name
        try:
            self.config.save()
        except Exception as exc:
            logger.warning("Could not persist last_profile: %s", exc)

        # Notify GUI components that may need to refresh
        if self.tcp_panel is not None and hasattr(self.tcp_panel, "set_geom_dh"):
            try:
                self.tcp_panel.set_geom_dh(self.dh.geom)
            except Exception as exc:
                logger.debug("tcp_panel.set_geom_dh failed: %s", exc)

        # Enable/disable homing buttons based on profile + backend
        if self.speed_panel is not None and hasattr(self.speed_panel, "set_homing_enabled"):
            try:
                self.speed_panel.set_homing_enabled(
                    self.can_global_home, self.can_axis_home,
                )
            except Exception as exc:
                logger.debug("speed_panel.set_homing_enabled failed: %s", exc)

        # Keep toolbar dropdown in sync
        if self.toolbar is not None and hasattr(self.toolbar, "set_profile_list"):
            try:
                self.toolbar.set_profile_list(
                    self.profile_mgr.available_profiles(), name,
                )
            except Exception as exc:
                logger.debug("toolbar.set_profile_list (refresh) failed: %s", exc)

        # Update Kinematics tab IK solver + DH table with new geometry
        kin_tab = self._tabs.get("Kinematics") if hasattr(self, "_tabs") else None
        if kin_tab is not None and hasattr(kin_tab, "update_geom"):
            try:
                kin_tab.update_geom(self.GEOM_DH)
            except Exception as exc:
                logger.debug("kinematics update_geom failed: %s", exc)

        self.log(f"[Profile] Loaded: {name}")

    # ──────────────────────────────────────────────────────────────────────
    #  Serial RX handling
    # ──────────────────────────────────────────────────────────────────────

    def _on_serial_line(self, line: str) -> None:
        """Process a single line received from the serial port.

        Runs on the RX thread — schedules GUI updates via ``root.after``.
        """
        if not line:
            return

        # ACK / error — notify queue worker
        if line == "ok":
            self.queue.notify_ack()
            return

        if line.startswith("error:"):
            self.queue.notify_error(line)
            return

        # Controller reboot / alarm resets G92 state
        if line.startswith("Grbl ") or line.startswith("ALARM"):
            self.queue.notify_reset()
            self._use_wpos = False
            self.wco = {ax: 0.0 for ax in AXES}

        # Soft-limit / MaxTravel ($130..$135)
        parsed_sm = parse_softmax(line)
        if parsed_sm is not None:
            ax, max_travel = parsed_sm
            self.hw_limits[ax] = (0.0, max_travel)

        # Real-time status line  <State|MPos:...|...>
        if line.startswith("<") and line.endswith(">"):
            status = parse_status_line(line)
            self._apply_status(status)
            return

        # Everything else — log non-noise lines
        if not self._is_noise(line):
            self.root.after(0, self.log, "RX: " + line)

    def _apply_status(self, status: Dict[str, Any]) -> None:
        """Apply parsed status data to internal state and schedule UI update."""
        self._last_status_time = time.monotonic()
        state = status.get("state")
        if state:
            self.machine_state = state

        mpos = status.get("mpos", {})
        wpos = status.get("wpos", {})
        wco_update = status.get("wco", {})
        endstop_pins = status.get("pn", set())

        # Update WCO cache
        if wco_update:
            self.wco.update(wco_update)

        # Keep mpos updated — always subtract WCO so mpos = work position
        if mpos:
            for ax, val in mpos.items():
                if ax in AXES:
                    self.mpos[ax] = val - self.wco.get(ax, 0.0)

        # Determine display positions (always work coordinates)
        if wpos:
            pose_src = wpos
        elif mpos:
            pose_src = {
                ax: mpos[ax] - self.wco.get(ax, 0.0)
                for ax in mpos
            }
        else:
            pose_src = {}

        # Update axis positions
        updated = False
        for ax, val in pose_src.items():
            if ax not in AXES:
                continue
            if abs(val - self.axis_positions.get(ax, 0.0)) > MOTION_EPS:
                self.axis_positions[ax] = val
                updated = True

        # Store last status on client for external consumers
        effective_wpos = wpos
        if not effective_wpos and self._use_wpos and mpos:
            effective_wpos = {
                ax: mpos[ax] - self.wco.get(ax, 0.0)
                for ax in mpos
            }
        self.serial.last_status = {
            "state": state,
            "MPos": mpos,
            "WPos": effective_wpos,
        }

        # UDP broadcast
        full_pose: Dict[str, float] = {}
        full_pose.update(pose_src)
        for ax in AXES:
            if ax not in full_pose and ax in self.axis_positions:
                full_pose[ax] = float(self.axis_positions[ax])
        if full_pose:
            self.udp.send_joints(full_pose)

        # Schedule GUI refresh on main thread
        if updated or state:
            self.root.after(0, self._refresh_gui_positions, state, endstop_pins)

    def _refresh_gui_positions(
        self,
        state: Optional[str],
        endstop_pins: set,
    ) -> None:
        """Update GUI elements with current positions and state.

        Called on the main thread via ``root.after``.
        """
        self._status_shown_live = True
        if self.status_block is not None and state and hasattr(self.status_block, "update_state"):
            try:
                self.status_block.update_state(state)
            except Exception as exc:
                logger.debug("status_block.update_state failed: %s", exc)

        if self.tcp_panel is not None and hasattr(self.tcp_panel, "update_positions"):
            try:
                self.tcp_panel.update_positions(self.axis_positions)
            except Exception as exc:
                logger.debug("tcp_panel.update_positions failed: %s", exc)

        if self.speed_panel is not None and hasattr(self.speed_panel, "update_endstop_pins"):
            try:
                self.speed_panel.update_endstop_pins(endstop_pins or set())
            except Exception as exc:
                logger.debug("speed_panel.update_endstop_pins failed: %s", exc)

        manual_tab = self._tabs.get("Manual") if hasattr(self, "_tabs") else None
        if manual_tab is not None and hasattr(manual_tab, "refresh_from_serial"):
            try:
                manual_tab.refresh_from_serial()
            except Exception as exc:
                logger.debug("manual_tab.refresh_from_serial failed: %s", exc)

    @staticmethod
    def _is_noise(line: str) -> bool:
        """Return True for lines that should not be logged."""
        return (
            line.startswith("<")
            or line == "ok"
            or line == "?"
            or line.startswith("[MSG:")
            or line.startswith("[GC:")
            or "MPos:" in line
            or "WPos:" in line
            or "FS:" in line
            or "Ov:" in line
        )

    # ──────────────────────────────────────────────────────────────────────
    #  FK / TCP computation
    # ──────────────────────────────────────────────────────────────────────

    def get_current_tcp_mm(self) -> Dict[str, float]:
        """Compute current TCP pose from machine positions via FK.

        Returns a dict with keys X_mm, Y_mm, Z_mm, Roll_deg, Pitch_deg,
        Yaw_deg.  Falls back to zeros on error.
        """
        zero_result: Dict[str, float] = {
            "X_mm": 0.0,
            "Y_mm": 0.0,
            "Z_mm": 0.0,
            "Roll_deg": 0.0,
            "Pitch_deg": 0.0,
            "Yaw_deg": 0.0,
        }

        if self.dh is None:
            return zero_result

        try:
            # Build joint angles in DH-row order with post-transform
            joints_transformed = self.dh.apply_post_transform(self.mpos)
            x, y, z, roll, pitch, yaw, _tilt = fk6_forward_mm(
                self.dh.geom,
                joints_transformed,
                dh_model=self.dh,
            )
            return {
                "X_mm": x,
                "Y_mm": y,
                "Z_mm": z,
                "Roll_deg": roll,
                "Pitch_deg": pitch,
                "Yaw_deg": yaw,
            }
        except Exception as exc:
            logger.debug("FK computation failed: %s", exc)
            return zero_result

    # ──────────────────────────────────────────────────────────────────────
    #  Public command interface
    # ──────────────────────────────────────────────────────────────────────

    def log(self, msg: str) -> None:
        """Log a message.  Delegates to queue_panel if available."""
        if self.queue_panel is not None and hasattr(self.queue_panel, "log"):
            try:
                self.queue_panel.log(msg)
                return
            except Exception:
                pass
        print(msg)

    def send_now(self, cmd: str) -> None:
        """Send a G-Code command immediately (bypassing the queue).

        Blocks homing commands when the profile has no endstops.
        """
        stripped = cmd.strip()
        if not stripped:
            return

        # Homing safety lock
        if is_homing_command(stripped) and not self.can_global_home:
            profile = self.profile_mgr.active_name
            self.log(
                f"BLOCKED: Homing '{stripped}' disabled for "
                f"'{profile}' (no endstops)."
            )
            return

        # Homing resets work coordinates
        if stripped.startswith("$H"):
            self._use_wpos = False
            self.wco = {ax: 0.0 for ax in AXES}
        _su = stripped.upper().replace(" ", "")
        if _su.startswith("G92.1") or _su.startswith("G92.2"):
            self._use_wpos = False
            self.wco = {ax: 0.0 for ax in AXES}
        elif _su.startswith("G92") and not _su.startswith("G92."):
            for ax in AXES:
                self.wco[ax] = self.mpos.get(ax, 0.0)
            self._use_wpos = True
            for ax in AXES:
                self.mpos[ax] = 0.0
                self.axis_positions[ax] = 0.0

        try:
            self.broadcast_mgr.send_line(stripped)
            self.log("TX: " + stripped)
            if stripped.startswith("$H"):
                self.broadcast_mgr.send_line("G92.1")
                self.log("TX: G92.1")
        except Exception as exc:
            self.log(f"Send error: {exc}")

    def enqueue(self, cmd: str) -> None:
        """Add a G-Code line to the execution queue."""
        self.queue.enqueue(cmd)

    # ──────────────────────────────────────────────────────────────────────
    #  Shutdown / cleanup
    # ──────────────────────────────────────────────────────────────────────

    def shutdown(self) -> None:
        """Clean up all resources and destroy the main window."""
        # Stop TCP panel updates
        if self.tcp_panel is not None and hasattr(self.tcp_panel, "stop"):
            try:
                self.tcp_panel.stop()
            except Exception as exc:
                logger.debug("tcp_panel.stop failed: %s", exc)

        # Disconnect secondaries, then primary
        try:
            self.broadcast_mgr.disconnect_all_secondaries()
        except Exception as exc:
            logger.debug("secondary disconnect failed: %s", exc)
        try:
            self.serial.disconnect()
        except Exception as exc:
            logger.debug("serial.disconnect failed: %s", exc)

        # Close UDP socket
        try:
            self.udp.close()
        except Exception as exc:
            logger.debug("udp.close failed: %s", exc)

        # Save config
        try:
            self.config.save()
        except Exception as exc:
            logger.debug("config.save failed: %s", exc)

        # Destroy the window
        try:
            self.root.destroy()
        except Exception:
            pass
