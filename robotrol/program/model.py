"""
Robotrol v2.0 — Teach-in program model (backend, no tkinter).

A *RobotProgram* consists of
  * a point library  — named joint poses (taught from the current position),
  * sequences        — ordered step lists; ``main`` is the entry point,
                       every other sequence is a reusable sub-routine.

Steps reference points by *name*, so re-teaching a point updates every
move that uses it.  Sequences are called via ``call`` steps with a repeat
count, which covers recurring motions (e.g. a pick cycle).
"""
from __future__ import annotations

import copy
import json
import os
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

from robotrol.config.constants import AXES

FORMAT_VERSION = 1
MAIN_SEQUENCE = "main"

# Step kinds and their default parameters
STEP_DEFAULTS: Dict[str, Dict[str, Any]] = {
    "move":    {"point": "", "mode": "G1", "speed_pct": 100.0, "offset": {}},
    "gripper": {"value": 0.0},
    "wait":    {"seconds": 1.0},
    "sync":    {},
    "call":    {"sequence": "", "repeat": 1},
    "gcode":   {"code": ""},
    "comment": {"text": ""},
}
STEP_KINDS = list(STEP_DEFAULTS.keys())


@dataclass
class TeachPoint:
    """A named joint pose (work coordinates, degrees)."""

    name: str
    joints: Dict[str, float]
    note: str = ""
    tcp: Optional[Dict[str, float]] = None   # informative only (FK at teach time)

    def to_dict(self) -> Dict[str, Any]:
        d: Dict[str, Any] = {
            "name": self.name,
            "joints": {ax: float(self.joints.get(ax, 0.0)) for ax in AXES},
            "note": self.note,
        }
        if self.tcp:
            d["tcp"] = {k: round(float(v), 3) for k, v in self.tcp.items()}
        return d

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "TeachPoint":
        joints_raw = d.get("joints", {}) or {}
        joints = {ax: float(joints_raw.get(ax, 0.0)) for ax in AXES}
        tcp = d.get("tcp")
        return cls(
            name=str(d.get("name", "")),
            joints=joints,
            note=str(d.get("note", "")),
            tcp=dict(tcp) if isinstance(tcp, dict) else None,
        )


@dataclass
class Step:
    """One program instruction."""

    kind: str
    params: Dict[str, Any] = field(default_factory=dict)
    enabled: bool = True

    def __post_init__(self) -> None:
        if self.kind not in STEP_DEFAULTS:
            raise ValueError(f"Unknown step kind: {self.kind!r}")
        merged = copy.deepcopy(STEP_DEFAULTS[self.kind])
        merged.update(self.params or {})
        self.params = merged

    def to_dict(self) -> Dict[str, Any]:
        return {"kind": self.kind, "params": copy.deepcopy(self.params), "enabled": self.enabled}

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "Step":
        return cls(
            kind=str(d.get("kind", "comment")),
            params=dict(d.get("params", {}) or {}),
            enabled=bool(d.get("enabled", True)),
        )

    def describe(self) -> str:
        """Short human-readable summary (English UI text)."""
        p = self.params
        k = self.kind
        if k == "move":
            off = {ax: v for ax, v in (p.get("offset") or {}).items() if v}
            off_s = ""
            if off:
                off_s = "  offset " + " ".join(f"{ax}{v:+g}" for ax, v in off.items())
            return f"{p.get('mode', 'G1')} -> {p.get('point') or '?'}  @ {p.get('speed_pct', 100):g}%{off_s}"
        if k == "gripper":
            return f"Gripper S{float(p.get('value', 0)):g}"
        if k == "wait":
            return f"Wait {float(p.get('seconds', 0)):g} s"
        if k == "sync":
            return "Wait until motion finished"
        if k == "call":
            rep = int(p.get("repeat", 1))
            return f"Call '{p.get('sequence') or '?'}'" + (f"  x{rep}" if rep != 1 else "")
        if k == "gcode":
            code = str(p.get("code", "")).replace("\n", " | ")
            return code if len(code) <= 60 else code[:57] + "..."
        if k == "comment":
            return f"; {p.get('text', '')}"
        return k


class RobotProgram:
    """Point library + named sequences."""

    def __init__(self) -> None:
        self.name: str = "untitled"
        self.profile: str = ""
        self.default_feed: float = 1000.0     # feed at 100 % speed
        self.points: Dict[str, TeachPoint] = {}
        self.sequences: Dict[str, List[Step]] = {MAIN_SEQUENCE: []}

    # ── Points ────────────────────────────────────────────────────────────
    def unique_point_name(self, prefix: str = "P") -> str:
        i = 1
        while f"{prefix}{i}" in self.points:
            i += 1
        return f"{prefix}{i}"

    def add_point(self, point: TeachPoint) -> None:
        if not point.name:
            raise ValueError("Point name must not be empty")
        if point.name in self.points:
            raise ValueError(f"Point '{point.name}' already exists")
        self.points[point.name] = point

    def rename_point(self, old: str, new: str) -> int:
        """Rename a point and update all move references.  Returns ref count."""
        new = new.strip()
        if old not in self.points:
            raise KeyError(old)
        if not new:
            raise ValueError("Point name must not be empty")
        if new != old and new in self.points:
            raise ValueError(f"Point '{new}' already exists")
        pt = self.points.pop(old)
        pt.name = new
        self.points[new] = pt
        n = 0
        for steps in self.sequences.values():
            for st in steps:
                if st.kind == "move" and st.params.get("point") == old:
                    st.params["point"] = new
                    n += 1
        return n

    def point_usage(self, name: str) -> int:
        return sum(
            1 for steps in self.sequences.values() for st in steps
            if st.kind == "move" and st.params.get("point") == name
        )

    # ── Sequences ─────────────────────────────────────────────────────────
    def add_sequence(self, name: str) -> None:
        name = name.strip()
        if not name:
            raise ValueError("Sequence name must not be empty")
        if name in self.sequences:
            raise ValueError(f"Sequence '{name}' already exists")
        self.sequences[name] = []

    def rename_sequence(self, old: str, new: str) -> None:
        new = new.strip()
        if old == MAIN_SEQUENCE:
            raise ValueError("The main sequence cannot be renamed")
        if old not in self.sequences:
            raise KeyError(old)
        if not new:
            raise ValueError("Sequence name must not be empty")
        if new != old and new in self.sequences:
            raise ValueError(f"Sequence '{new}' already exists")
        # keep insertion order
        self.sequences = {
            (new if k == old else k): v for k, v in self.sequences.items()
        }
        for steps in self.sequences.values():
            for st in steps:
                if st.kind == "call" and st.params.get("sequence") == old:
                    st.params["sequence"] = new

    def delete_sequence(self, name: str) -> None:
        if name == MAIN_SEQUENCE:
            raise ValueError("The main sequence cannot be deleted")
        self.sequences.pop(name, None)

    # ── Serialization ─────────────────────────────────────────────────────
    def to_dict(self) -> Dict[str, Any]:
        return {
            "format": "robotrol-program",
            "version": FORMAT_VERSION,
            "name": self.name,
            "profile": self.profile,
            "default_feed": self.default_feed,
            "points": [p.to_dict() for p in self.points.values()],
            "sequences": {
                name: [st.to_dict() for st in steps]
                for name, steps in self.sequences.items()
            },
        }

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "RobotProgram":
        prog = cls()
        prog.name = str(d.get("name", "untitled"))
        prog.profile = str(d.get("profile", ""))
        prog.default_feed = float(d.get("default_feed", 1000.0))
        prog.points = {}
        for pd in d.get("points", []) or []:
            pt = TeachPoint.from_dict(pd)
            if pt.name:
                prog.points[pt.name] = pt
        prog.sequences = {}
        for name, steps in (d.get("sequences", {}) or {}).items():
            prog.sequences[str(name)] = [Step.from_dict(s) for s in steps or []]
        if MAIN_SEQUENCE not in prog.sequences:
            prog.sequences = {MAIN_SEQUENCE: [], **prog.sequences}
        return prog

    def save(self, path: str) -> None:
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, indent=2)
        os.replace(tmp, path)

    @classmethod
    def load(cls, path: str) -> "RobotProgram":
        with open(path, "r", encoding="utf-8") as f:
            return cls.from_dict(json.load(f))
