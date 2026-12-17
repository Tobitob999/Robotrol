"""Gamepad access through SDL, with the same layout for every Windows driver.

The raw joystick API numbers the axes differently per driver (RawInput:
LX LY RX RY LT RT, XInput: LX LY LT RX RY RT) and reports 0.0 for a trigger that
has not sent anything yet, which looks like a half pressed one.  SDL's game
controller API maps all of them to one layout, so only that one is used for
known pads.

All methods must be called from the same thread: SDL binds its message windows
to the thread that initialised it.  No tkinter here.
"""

from __future__ import annotations

import os
import time
from typing import Any, List, NamedTuple, Optional, Tuple

import pygame

# Tried in this order.  XInput alone is synchronous and immune to other HID devices
# (e.g. a SpaceMouse, which also shows up as a game controller).
BACKENDS = (
    ("XInput", {"SDL_JOYSTICK_RAWINPUT": "0", "SDL_JOYSTICK_WGI": "0", "SDL_DIRECTINPUT_ENABLED": "0"}),
    ("RawInput/WGI", {"SDL_JOYSTICK_RAWINPUT": "1", "SDL_JOYSTICK_WGI": "1", "SDL_DIRECTINPUT_ENABLED": "0"}),
    ("DirectInput", {"SDL_JOYSTICK_RAWINPUT": "1", "SDL_JOYSTICK_WGI": "1", "SDL_DIRECTINPUT_ENABLED": "1"}),
)
RESCAN_S = 1.0


class PadState(NamedTuple):
    sticks: Tuple[float, float, float, float]   # LX LY RX RY, -1..1, down/right positive
    lt: float                                   # 0..1
    rt: float
    buttons: List[bool]                         # A B X Y LB RB BACK START
    hat: Tuple[int, int]                        # right/up positive


class GamepadInput:
    """One gamepad: open(), read() in a loop, close()."""

    def __init__(self) -> None:
        self._pad: Any = None
        self._mapped = False
        self._last_scan = 0.0
        self.name = ""
        self.backend = ""

    def open(self, use_directinput: bool = True) -> bool:
        """Find a gamepad.  False if there is none."""
        for name, hints in BACKENDS:
            if name == "DirectInput" and not use_directinput:
                continue
            self.close()
            os.environ.update(hints)    # SDL reads them when it is initialised
            pygame.init()
            pygame.joystick.init()
            if name != "XInput":        # these report their devices with a delay
                end = time.monotonic() + 0.5
                while time.monotonic() < end and not self._select():
                    pygame.event.pump()
                    time.sleep(0.02)
            if self._pad is not None or self._select():
                self.backend = name
                return True
        self.close()
        return False

    def close(self) -> None:
        self._pad = None
        pygame.quit()

    def _select(self) -> bool:
        from pygame._sdl2 import controller

        controller.init()
        self._pad = None
        fallback: Optional[int] = None
        for i in range(pygame.joystick.get_count()):
            if controller.is_controller(i):
                self._pad, self._mapped = controller.Controller(i), True
                self.name = controller.name_forindex(i) or "Gamepad"
                return True
            js = pygame.joystick.Joystick(i)
            # A SpaceMouse must not drive the robot: it has only a few buttons
            if fallback is None and js.get_numaxes() >= 4 and js.get_numbuttons() >= 8:
                fallback = i
        if fallback is not None:
            self._pad, self._mapped = pygame.joystick.Joystick(fallback), False
            self.name = self._pad.get_name()
            return True
        return False

    def read(self) -> Optional[PadState]:
        """Current state, None while the gamepad is disconnected."""
        pygame.event.pump()
        if self._pad is not None:
            attached = self._pad.attached() if self._mapped else self._pad.get_init()
            if attached:
                return self._read_mapped() if self._mapped else self._read_raw()
            self._pad = None
        now = time.monotonic()
        if now - self._last_scan >= RESCAN_S:
            self._last_scan = now
            self._select()
        return None

    def _read_mapped(self) -> PadState:
        p = self._pad

        def ax(n: int) -> float:
            return max(-1.0, min(1.0, p.get_axis(n) / 32767.0))

        def b(n: int) -> bool:
            return bool(p.get_button(n))

        return PadState(
            (ax(pygame.CONTROLLER_AXIS_LEFTX), ax(pygame.CONTROLLER_AXIS_LEFTY),
             ax(pygame.CONTROLLER_AXIS_RIGHTX), ax(pygame.CONTROLLER_AXIS_RIGHTY)),
            max(0.0, ax(pygame.CONTROLLER_AXIS_TRIGGERLEFT)),
            max(0.0, ax(pygame.CONTROLLER_AXIS_TRIGGERRIGHT)),
            [b(n) for n in (
                pygame.CONTROLLER_BUTTON_A, pygame.CONTROLLER_BUTTON_B,
                pygame.CONTROLLER_BUTTON_X, pygame.CONTROLLER_BUTTON_Y,
                pygame.CONTROLLER_BUTTON_LEFTSHOULDER, pygame.CONTROLLER_BUTTON_RIGHTSHOULDER,
                pygame.CONTROLLER_BUTTON_BACK, pygame.CONTROLLER_BUTTON_START)],
            (b(pygame.CONTROLLER_BUTTON_DPAD_RIGHT) - b(pygame.CONTROLLER_BUTTON_DPAD_LEFT),
             b(pygame.CONTROLLER_BUTTON_DPAD_UP) - b(pygame.CONTROLLER_BUTTON_DPAD_DOWN)),
        )

    def _read_raw(self) -> PadState:
        """Unknown device: usual layout LX LY RX RY LT RT."""
        p = self._pad
        a = [p.get_axis(i) for i in range(p.get_numaxes())] + [0.0] * 4

        def trigger(n: int) -> float:
            # exactly 0.0 = nothing reported yet, not half pressed
            return (a[n] + 1.0) / 2.0 if p.get_numaxes() > n and a[n] != 0.0 else 0.0

        return PadState(
            (a[0], a[1], a[2], a[3]), trigger(4), trigger(5),
            [bool(p.get_button(i)) for i in range(8)],
            p.get_hat(0) if p.get_numhats() else (0, 0),
        )
