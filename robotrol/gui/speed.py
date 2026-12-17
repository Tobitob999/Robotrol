"""The one speed slider: every motion feed of the GUI comes from here."""

from __future__ import annotations

import re
import tkinter as tk
from typing import Any

MIN_FEED = 100.0    # mm/min or deg/min; F0 would be rejected by the controller
REF_FEED = 7500.0   # slider 50 % in "Mid": jog speeds are given for this setting

_F_WORD = re.compile(r"\s*F[\d.]+", re.IGNORECASE)


def slider_feed(app: Any) -> float:
    """Feed selected with slider and Low/Mid/High, 0 at slider 0."""
    max_feed = getattr(app, "max_feed", None)
    top = float(max_feed.get()) if max_feed is not None else 15000.0
    return max(0.0, min(1000.0, float(app.speed_val.get()))) / 1000.0 * top


def speed_ratio(app: Any) -> float:
    """1.0 at the default slider setting, proportional to the slider."""
    return slider_feed(app) / REF_FEED


def with_feed(gcode: str, feed: float) -> str:
    """Replace (or add) the F word of a G1 line."""
    return f"{_F_WORD.sub('', gcode)} F{max(MIN_FEED, feed):.0f}"


def link_feed_to_slider(app: Any, var: tk.Variable) -> None:
    """Keep a feed field in step with the slider.

    A typed value stays until the slider or Low/Mid/High is moved again.
    """
    if getattr(app, "speed_val", None) is None or getattr(app, "max_feed", None) is None:
        return

    def _sync(*_: Any) -> None:
        var.set(round(max(MIN_FEED, slider_feed(app))))

    app.speed_val.trace_add("write", _sync)
    app.max_feed.trace_add("write", _sync)
    _sync()
