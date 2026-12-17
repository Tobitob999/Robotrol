"""Axis limits from profile data (no GUI dependency)."""

from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

from .constants import AXES, AXIS_LIMITS_DEFAULT


def parse_axis_limits(
    section: Any, default: Optional[Dict[str, Tuple[float, float]]] = None,
) -> Dict[str, Tuple[float, float]]:
    """Read ``{"axes": {"X": {"min": .., "max": ..}}}`` (or the flat form).

    Axes that are missing or invalid get the default.
    """
    out = dict(default or AXIS_LIMITS_DEFAULT)
    if not isinstance(section, dict):
        return out
    axes = section.get("axes")
    if not isinstance(axes, dict):
        axes = section
    for ax in AXES:
        entry = axes.get(ax)
        if not isinstance(entry, dict):
            continue
        try:
            lo, hi = float(entry["min"]), float(entry["max"])
        except (KeyError, TypeError, ValueError):
            continue
        out[ax] = (min(lo, hi), max(lo, hi))
    return out
