"""Gamepad configuration and control tab.

If the v7.3 ``gamepad_block_v3`` module is importable, the rich
configuration UI is mounted via :func:`attach_gamepad_tab`.  Otherwise a
minimal fallback panel is shown that still allows detecting the
controller AND activating a simple jog loop translating stick deflection
into FluidNC ``$J=`` jog commands.
"""

from __future__ import annotations

import logging
import threading
import time
import tkinter as tk
from tkinter import ttk
from typing import Any, Optional

logger = logging.getLogger(__name__)

# Stick deadzone (analog axis values |v| <= DEADZONE are treated as 0)
_DEADZONE = 0.18
# Maximum jog distance per poll tick at full deflection (mm)
_MAX_STEP_MM = 4.0
# Poll interval (seconds) — also the max length of the jog motion segment
_POLL_INTERVAL = 0.08
# Default feed if no SpeedHomingPanel is available
_DEFAULT_FEED = 6000.0


class GamepadTab(ttk.Frame):
    """Tab that embeds the full gamepad configuration and jog control UI."""

    def __init__(self, parent: ttk.Widget, app: Any):
        super().__init__(parent)
        self.app = app
        self._stop_gamepad: Optional[Any] = None

        # Minimal-mode state
        self._js: Any = None
        self._active = False
        self._thread: Optional[threading.Thread] = None
        self._status_var: Optional[tk.StringVar] = None

        self._build_ui()

    # ------------------------------------------------------------------
    #  UI construction
    # ------------------------------------------------------------------

    def _build_ui(self) -> None:
        try:
            from robotrol.gui.gamepad_block_v3 import attach_gamepad_tab
            self._stop_gamepad = attach_gamepad_tab(
                self,
                self.app.serial_client,
                self.app,
            )
        except ImportError:
            logger.warning("gamepad_block_v3 not importable -- showing minimal panel")
            self._build_minimal()
        except AttributeError as exc:
            logger.warning("Gamepad init failed (missing app attribute): %s", exc)
            self._build_minimal()

    def _build_minimal(self) -> None:
        """Fallback UI: detect + activate + simple jog mapping."""
        ttk.Label(
            self, text="Gamepad Control (minimal)",
            font=("Segoe UI", 14, "bold"),
        ).pack(pady=(20, 6))
        ttk.Label(
            self,
            text="Left stick -> X / Y    Right stick -> Z / A   (FluidNC jog)",
        ).pack(pady=(0, 12))

        ctl = ttk.LabelFrame(self, text="Status")
        ctl.pack(padx=20, pady=10, fill=tk.X)

        self._status_var = tk.StringVar(value="No gamepad detected")
        ttk.Label(ctl, textvariable=self._status_var).pack(padx=10, pady=6)

        btns = ttk.Frame(ctl)
        btns.pack(padx=10, pady=(0, 10))
        ttk.Button(btns, text="Detect Gamepad",
                   command=self._detect).pack(side=tk.LEFT, padx=4)
        self._btn_activate = ttk.Button(
            btns, text="Activate", command=self._activate, state=tk.DISABLED,
        )
        self._btn_activate.pack(side=tk.LEFT, padx=4)
        self._btn_deactivate = ttk.Button(
            btns, text="Deactivate", command=self._deactivate, state=tk.DISABLED,
        )
        self._btn_deactivate.pack(side=tk.LEFT, padx=4)

    # ------------------------------------------------------------------
    #  Detect / Activate / Deactivate
    # ------------------------------------------------------------------

    def _detect(self) -> None:
        if self._status_var is None:
            return
        try:
            import pygame
        except ImportError:
            self._status_var.set("pygame not installed")
            return

        try:
            if not pygame.get_init():
                pygame.init()
            if not pygame.joystick.get_init():
                pygame.joystick.init()

            if self._js is not None:
                try:
                    self._js.quit()
                except Exception:
                    pass
                self._js = None

            count = pygame.joystick.get_count()
            if count == 0:
                self._status_var.set("No gamepad detected")
                self._btn_activate.configure(state=tk.DISABLED)
                return

            js = pygame.joystick.Joystick(0)
            js.init()
            self._js = js
            self._status_var.set(
                f"Detected: {js.get_name()} ({js.get_numaxes()} axes)",
            )
            self._btn_activate.configure(state=tk.NORMAL)
        except RuntimeError as exc:
            self._status_var.set(f"Detection error: {exc}")
            self._btn_activate.configure(state=tk.DISABLED)

    def _activate(self) -> None:
        if self._active or self._js is None or self._status_var is None:
            return
        self._active = True
        self._btn_activate.configure(state=tk.DISABLED)
        self._btn_deactivate.configure(state=tk.NORMAL)
        self._status_var.set(f"Active: {self._js.get_name()}")
        self._thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._thread.start()
        try:
            self.app.log("[Gamepad] activated")
        except Exception:
            pass

    def _deactivate(self) -> None:
        if not self._active:
            return
        self._active = False
        self._btn_deactivate.configure(state=tk.DISABLED)
        self._btn_activate.configure(
            state=(tk.NORMAL if self._js is not None else tk.DISABLED),
        )
        if self._status_var is not None and self._js is not None:
            self._status_var.set(f"Inactive: {self._js.get_name()}")
        # Cancel any in-flight FluidNC jog (0x85)
        try:
            ser = getattr(self.app, "serial", None)
            ser_obj = getattr(ser, "ser", None) if ser is not None else None
            if ser_obj is not None and ser_obj.is_open:
                with ser.lock:
                    ser_obj.write(b"\x85")
        except Exception:
            pass
        try:
            self.app.log("[Gamepad] deactivated")
        except Exception:
            pass

    # ------------------------------------------------------------------
    #  Polling loop (background thread)
    # ------------------------------------------------------------------

    def _poll_loop(self) -> None:
        import pygame
        last_zero = True
        while self._active:
            try:
                pygame.event.pump()
                if self._js is None:
                    break
                lx = _apply_dz(self._js.get_axis(0))
                ly = _apply_dz(self._js.get_axis(1))
                rx = _apply_dz(self._js.get_axis(2)) if self._js.get_numaxes() > 2 else 0.0
                ry = _apply_dz(self._js.get_axis(3)) if self._js.get_numaxes() > 3 else 0.0

                if lx == 0.0 and ly == 0.0 and rx == 0.0 and ry == 0.0:
                    last_zero = True
                    time.sleep(_POLL_INTERVAL)
                    continue

                # Y-axis is inverted on most controllers (-1 = up)
                dx = lx * _MAX_STEP_MM
                dy = -ly * _MAX_STEP_MM
                dz = -ry * _MAX_STEP_MM
                da = rx * _MAX_STEP_MM

                feed = self._current_feed()
                parts = []
                if abs(dx) > 1e-3:
                    parts.append(f"X{dx:.3f}")
                if abs(dy) > 1e-3:
                    parts.append(f"Y{dy:.3f}")
                if abs(dz) > 1e-3:
                    parts.append(f"Z{dz:.3f}")
                if abs(da) > 1e-3:
                    parts.append(f"A{da:.3f}")
                if parts:
                    cmd = f"$J=G91 G21 {' '.join(parts)} F{feed:.0f}"
                    self.app.client.send_line(cmd)
                    last_zero = False
                time.sleep(_POLL_INTERVAL)
            except Exception as exc:
                logger.warning("Gamepad poll error: %s", exc)
                time.sleep(0.25)
        _ = last_zero  # silence unused

    def _current_feed(self) -> float:
        sp = getattr(self.app, "speed_panel", None)
        if sp is not None and hasattr(sp, "current_feed_mm_min"):
            try:
                v = float(sp.current_feed_mm_min())
                if v > 100.0:
                    return v
            except Exception:
                pass
        return _DEFAULT_FEED

    # ------------------------------------------------------------------
    #  Shutdown hook
    # ------------------------------------------------------------------

    def stop(self) -> None:
        """Stop the gamepad polling thread (call on app shutdown)."""
        if callable(self._stop_gamepad):
            try:
                self._stop_gamepad()
            except RuntimeError as exc:
                logger.warning("Error stopping gamepad: %s", exc)
        if self._active:
            self._deactivate()


def _apply_dz(v: float) -> float:
    if abs(v) <= _DEADZONE:
        return 0.0
    sign = 1.0 if v > 0 else -1.0
    return sign * (abs(v) - _DEADZONE) / (1.0 - _DEADZONE)
