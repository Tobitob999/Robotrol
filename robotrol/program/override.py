"""Speed override of a running program (FluidNC/GRBL realtime bytes, no GUI).

The controller applies these bytes at once, also to moves it has buffered already.
"""

from __future__ import annotations

from typing import Callable, Optional

MIN_PCT, MAX_PCT = 10, 100      # below 10 % the controller does not go

_FEED_RESET, _FEED_UP10, _FEED_DOWN10, _FEED_UP1, _FEED_DOWN1 = 0x90, 0x91, 0x92, 0x93, 0x94
_RAPID_100, _RAPID_50, _RAPID_25 = 0x95, 0x96, 0x97


def _rapid(pct: int) -> int:
    """G0 knows three steps only: never faster than the slider says, except at < 25 %."""
    return _RAPID_100 if pct >= 100 else _RAPID_50 if pct >= 50 else _RAPID_25


def feed_steps(old: int, new: int) -> bytes:
    """Bytes that change the feed override from old to new percent."""
    tens, ones = divmod(abs(new - old), 10)
    up = new > old
    return bytes([_FEED_UP10 if up else _FEED_DOWN10] * tens
                 + [_FEED_UP1 if up else _FEED_DOWN1] * ones)


class SpeedOverride:
    def __init__(self, send: Callable[[bytes], None]) -> None:
        self._send = send
        self._pct: Optional[int] = None     # None = not active (controller at 100 %)

    @property
    def active(self) -> bool:
        return self._pct is not None

    @staticmethod
    def clamp(pct: float) -> int:
        return max(MIN_PCT, min(MAX_PCT, round(pct)))

    def start(self, pct: float) -> None:
        """Before the first line of a program: known state, then the slider value."""
        new = self.clamp(pct)
        self._send(bytes([_FEED_RESET]) + feed_steps(100, new) + bytes([_rapid(new)]))
        self._pct = new

    def update(self, pct: float) -> None:
        """Slider moved.  Ignored while no program is active."""
        new = self.clamp(pct)
        if self._pct is None or new == self._pct:
            return
        data = feed_steps(self._pct, new)
        if _rapid(new) != _rapid(self._pct):
            data += bytes([_rapid(new)])
        self._send(data)
        self._pct = new

    def reset(self) -> None:
        """Back to 100 %.  Only call this when the robot stands still."""
        if self._pct is not None:
            self._send(bytes([_FEED_RESET, _RAPID_100]))
            self._pct = None
