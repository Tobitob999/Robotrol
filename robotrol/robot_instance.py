"""
Robotrol v2.0 — RobotInstance.

Pure backend state for one robot.  No tkinter widget dependency
(except for DoubleVar/IntVar which require an initialised Tk root).
One instance per robot slot in multi-robot mode.
"""
from __future__ import annotations

import json
import logging
import os
import time
from typing import Any, Callable, Dict, Optional

from robotrol.config.constants import AXES, MOTION_EPS
from robotrol.config.app_config import AppConfig
from robotrol.config.limits import parse_axis_limits
from robotrol.config.profiles import ProfileManager
from robotrol.serial.client import SerialClient
from robotrol.serial.protocol import parse_status_line, parse_softmax, is_homing_command
from robotrol.queue.gcode_queue import GCodeQueue
from robotrol.visualizer.udp_mirror import UDPMirror
from robotrol.kinematics.dh_model import DHModel
from robotrol.kinematics.fk import fk6_forward_mm

logger = logging.getLogger(__name__)


class RobotInstance:
    """Backend state and logic for one robot slot.

    Parameters
    ----------
    slot : int
        0-based robot index.  Used for naming and UDP port offset.
    config : AppConfig
        Shared application config (base_dir, settings).
    after_fn : Callable, optional
        ``root.after`` — set by RobotPanel after widget creation.
    log_fn : Callable, optional
        Called with (msg: str) for log output.
    """

    def __init__(
        self,
        slot: int,
        config: AppConfig,
        after_fn: Optional[Callable] = None,
        log_fn: Optional[Callable] = None,
    ) -> None:
        self.slot = slot
        self.name = f"Robot {slot + 1}"
        self.config = config

        self.after: Callable = after_fn or (lambda ms, fn, *a: None)
        self._log_fn: Callable = log_fn or print

        # ── Backend ──────────────────────────────────────────────────────
        self.profile_mgr = ProfileManager(config.base_dir)
        self.serial = SerialClient()
        self.serial_client = self.serial
        self.client = self.serial
        self.dh: Optional[DHModel] = None
        self.queue = GCodeQueue(
            send_fn=self.serial.send_line,
            on_log=self.log,
            send_ctrl_x_fn=self.serial.send_ctrl_x,
        )
        # UDP visualiser — each slot gets its own port (9999, 10000, 10001, 10002)
        self.udp = UDPMirror(addr=("127.0.0.1", 9999 + slot))

        # ── Machine state ────────────────────────────────────────────────
        self.axis_positions: Dict[str, float] = {ax: 0.0 for ax in AXES}
        self.mpos: Dict[str, float] = {ax: 0.0 for ax in AXES}
        self.wco: Dict[str, float] = {ax: 0.0 for ax in AXES}
        self.machine_state: str = "Unknown"
        self.hw_limits: Dict[str, tuple] = {}
        self.axis_limits: Dict[str, tuple] = parse_axis_limits(None)
        self.endstop_limits_enabled: bool = True
        self.can_global_home: bool = True
        self.can_axis_home: bool = True
        self._use_wpos: bool = False
        self.GEOM_DH: Dict[str, Any] = {
            "L1": 240.0, "L2": 230.0, "L3": 250.0, "L4": 180.0,
        }

        # ── Gamepad state (gamepad_block_v3 reads these from execute_app) ─
        import tkinter as tk
        self.gamepad_mode_cycle = tk.IntVar(value=0)
        self.gamepad_config_ui: Any = None
        self.speed_val = tk.DoubleVar(value=500.0)
        self.max_feed = tk.DoubleVar(value=15000.0)

        # Fixed-TCP attrs (forwarded from FixedTcpTab by RobotPanel)
        self.fixed_tcp_enabled: Any = None
        self.fixed_tcp_gamepad_mode: Any = None

        # GUI widget refs — set by RobotPanel after widget construction
        self.tcp_panel: Any = None
        self.status_block: Any = None
        self.speed_panel: Any = None
        self.queue_panel: Any = None
        self.kinematics_tabs: Any = None

        # Wire serial listener
        self.serial.listeners.append(self._on_serial_line)

    # ──────────────────────────────────────────────────────────────────────
    #  Profile
    # ──────────────────────────────────────────────────────────────────────

    def load_initial_profile(self, name: Optional[str] = None) -> None:
        """Register profile-change callback and load the initial profile."""
        self.profile_mgr.on_change(self._on_profile_changed)
        try:
            self.profile_mgr.load(name)
        except Exception as exc:
            logger.warning("[R%d] Profile %r failed: %s", self.slot, name, exc)
            try:
                self.profile_mgr.load()
            except Exception as exc2:
                logger.error("[R%d] Default profile failed: %s", self.slot, exc2)

    def update_axis_limits(self) -> None:
        """Take the joint limits for TCP moves and Manual from the profile."""
        self.axis_limits = parse_axis_limits(self.profile_mgr.get_section("endstops"))
        self.endstop_limits_enabled = True

    def _on_profile_changed(self, name: str, data: Dict[str, Any]) -> None:
        self.dh = DHModel.from_profile(data)
        try:
            self.GEOM_DH = dict(self.dh.geom) if self.dh and hasattr(self.dh, "geom") else {}
        except Exception:
            self.GEOM_DH = {}
        self.update_axis_limits()
        has_endstops = self.profile_mgr.has_endstops(name, data)
        self.can_global_home = has_endstops and self.serial.supports_global_homing
        self.can_axis_home = has_endstops and self.serial.supports_axis_homing
        if self.tcp_panel is not None and hasattr(self.tcp_panel, "set_geom_dh"):
            try:
                self.tcp_panel.set_geom_dh(self.dh.geom)
            except Exception:
                pass
        self.log(f"[Profile] {name}")

    def apply_profile(self, name: str) -> None:
        self.profile_mgr.load(name)

    def get_profile_section(self, key: str, default: Any = None) -> Any:
        return self.profile_mgr.get_section(key, default)

    def set_profile_section(self, key: str, value: Any, save: bool = True) -> None:
        self.profile_mgr.set_section(key, value)
        if save:
            try:
                self.profile_mgr.save()
            except Exception as exc:
                logger.warning("[R%d] save profile section failed: %s", self.slot, exc)

    # ──────────────────────────────────────────────────────────────────────
    #  Serial RX
    # ──────────────────────────────────────────────────────────────────────

    def _on_serial_line(self, line: str) -> None:
        if not line:
            return
        if line == "ok":
            self.queue.notify_ack()
            return
        if line.startswith("error:"):
            self.queue.notify_error(line)
            return
        if line.startswith("Grbl ") or line.startswith("ALARM"):
            self.queue.notify_reset()
            self._use_wpos = False
            self.wco = {ax: 0.0 for ax in AXES}
        parsed_sm = parse_softmax(line)
        if parsed_sm is not None:
            ax, max_travel = parsed_sm
            self.hw_limits[ax] = (0.0, max_travel)
        if line.startswith("<") and line.endswith(">"):
            self._apply_status(parse_status_line(line))
            return
        if not self._is_noise(line):
            self.after(0, self.log, "RX: " + line)

    def _apply_status(self, status: Dict[str, Any]) -> None:
        state = status.get("state")
        if state:
            self.machine_state = state
        mpos = status.get("mpos", {})
        wpos = status.get("wpos", {})
        wco_update = status.get("wco", {})
        endstop_pins = status.get("pn", set())
        if wco_update:
            self.wco.update(wco_update)
        if mpos:
            for ax, val in mpos.items():
                if ax in AXES:
                    self.mpos[ax] = val - self.wco.get(ax, 0.0)
        if wpos:
            pose_src = wpos
        elif mpos:
            pose_src = {ax: mpos[ax] - self.wco.get(ax, 0.0) for ax in mpos}
        else:
            pose_src = {}
        updated = False
        for ax, val in pose_src.items():
            if ax not in AXES:
                continue
            if abs(val - self.axis_positions.get(ax, 0.0)) > MOTION_EPS:
                self.axis_positions[ax] = val
                updated = True
        effective_wpos = wpos or (
            {ax: mpos[ax] - self.wco.get(ax, 0.0) for ax in mpos}
            if self._use_wpos and mpos else {}
        )
        self.serial.last_status = {"state": state, "MPos": mpos, "WPos": effective_wpos}
        full_pose = {**pose_src, **{
            ax: float(self.axis_positions[ax]) for ax in AXES if ax not in pose_src
        }}
        if full_pose:
            self.udp.send_joints(full_pose)
        if updated or state:
            self.after(0, self._refresh_gui, state, endstop_pins)

    def _refresh_gui(self, state: Optional[str], endstop_pins: set) -> None:
        if self.status_block is not None and state and hasattr(self.status_block, "update_state"):
            try:
                self.status_block.update_state(state)
            except Exception:
                pass
        if self.tcp_panel is not None and hasattr(self.tcp_panel, "update_positions"):
            try:
                self.tcp_panel.update_positions(self.axis_positions)
            except Exception:
                pass

    @staticmethod
    def _is_noise(line: str) -> bool:
        return (
            line.startswith("<") or line == "ok" or line == "?"
            or line.startswith("[MSG:") or line.startswith("[GC:")
            or "MPos:" in line or "WPos:" in line
            or "FS:" in line or "Ov:" in line
        )

    # ──────────────────────────────────────────────────────────────────────
    #  Commands (app interface parity)
    # ──────────────────────────────────────────────────────────────────────

    def log(self, msg: str) -> None:
        self._log_fn(msg)

    def send_now(self, cmd: str) -> None:
        stripped = cmd.strip()
        if not stripped:
            return
        if is_homing_command(stripped) and not self.can_global_home:
            self.log(f"BLOCKED: Homing '{stripped}' disabled for '{self.profile_mgr.active_name}'.")
            return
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
            self.serial.send_line(stripped)
            self.log("TX: " + stripped)
            if stripped.startswith("$H"):
                self.serial.send_line("G92.1")
                self.log("TX: G92.1")
        except Exception as exc:
            self.log(f"Send error: {exc}")

    def enqueue(self, cmd: str) -> None:
        self.queue.enqueue(cmd)

    def do_zero(self, persist_reference: bool = False, source: str = "zero") -> bool:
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
                self.set_profile_section("manual_zero_reference", {
                    "source": str(source),
                    "profile": self.profile_mgr.active_name,
                    "pre_g92_machine_pose": pre_pose,
                    "timestamp": time.time(),
                }, save=True)
                self.log("Zero reference saved + G92 applied.")
            else:
                self.log("Zero All (G92)")
            return True
        except Exception as exc:
            self.log(f"Zero error: {exc}")
            return False

    def manual_zero_current_pose(self) -> bool:
        return self.do_zero(persist_reference=True, source="manual_zero")

    def get_current_tcp_mm(self) -> Dict[str, float]:
        zero: Dict[str, float] = {
            "X_mm": 0.0, "Y_mm": 0.0, "Z_mm": 0.0,
            "Roll_deg": 0.0, "Pitch_deg": 0.0, "Yaw_deg": 0.0,
        }
        if self.dh is None:
            return zero
        try:
            joints = self.dh.apply_post_transform(self.mpos)
            x, y, z, roll, pitch, yaw, _tilt = fk6_forward_mm(
                self.dh.geom, joints, dh_model=self.dh
            )
            return {"X_mm": x, "Y_mm": y, "Z_mm": z,
                    "Roll_deg": roll, "Pitch_deg": pitch, "Yaw_deg": yaw}
        except Exception as exc:
            logger.debug("[R%d] FK failed: %s", self.slot, exc)
            return zero

    def on_gamepad_trigger(self, name: str, payload: Optional[Dict[str, Any]] = None) -> None:
        if name == "tcp_add_pose_to_queue":
            if self.speed_panel is not None and hasattr(self.speed_panel, "_pose_to_queue"):
                self.speed_panel._pose_to_queue()
            else:
                self.log("[Gamepad] add pose to queue: speed_panel unavailable")
            return
        self.log(f"[Gamepad] trigger: {name}")

    _GP_MODE_LABELS = ("GP: Normal", "GP: Fixed/Tool", "GP: Fixed/Point")

    def set_gamepad_mode_cycle(self, n: int) -> None:
        try:
            self.gamepad_mode_cycle.set(int(n) % 3)
        except Exception:
            pass

    def set_gamepad_config_ui(self, ui: Any) -> None:
        self.gamepad_config_ui = ui

    def _gamepad_config_path(self) -> str:
        return os.path.join(self.config.base_dir, "gamepad_config.json")

    def get_gamepad_config(self) -> Optional[Dict[str, Any]]:
        path = self._gamepad_config_path()
        if not os.path.isfile(path):
            return None
        try:
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception as exc:
            logger.warning("[R%d] get_gamepad_config failed: %s", self.slot, exc)
            return None

    def save_gamepad_config(self, data: Dict[str, Any]) -> tuple:
        path = self._gamepad_config_path()
        try:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2)
            return True, f"Saved -> {path}"
        except Exception as exc:
            return False, f"Save error: {exc}"

    def save_cam_to_base(self, data: Dict[str, Any]) -> tuple:
        if not isinstance(data, dict):
            return False, "cam_to_base invalid."
        self.set_profile_section("cam_to_base", data, save=True)
        return True, "cam_to_base saved to profile"

    def _send_vis_fixed_frame(self, origin, x_axis, y_axis, z_axis) -> None:
        if hasattr(self.udp, "send_fixed_frame"):
            try:
                self.udp.send_fixed_frame(origin, x_axis, y_axis, z_axis)
            except Exception:
                pass

    # ──────────────────────────────────────────────────────────────────────
    #  Cleanup
    # ──────────────────────────────────────────────────────────────────────

    def shutdown(self) -> None:
        try:
            self.serial.disconnect()
        except Exception:
            pass
        try:
            self.udp.close()
        except Exception:
            pass
