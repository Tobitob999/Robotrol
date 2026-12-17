"""
Robotrol v2.0 — Teach-in program compiler (backend, no tkinter).

Expands a RobotProgram (points + sequences + calls) into flat G-code
lines for the ACK-based GCodeQueue.  Every emitted line carries an
*origin* (sequence, step index) of the step in the starting sequence that
produced it, so the GUI can highlight the active step while running.

Safety: every move target is checked against the joint limits passed in.
Out-of-range targets are reported as errors and the program will not
compile — targets are never silently clamped.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from robotrol.config.constants import AXES
from robotrol.program.model import MAIN_SEQUENCE, RobotProgram, Step

MAX_CALL_DEPTH = 16
MAX_LINES = 200_000

Limits = Dict[str, Tuple[float, float]]


@dataclass
class CompileResult:
    lines: List[str] = field(default_factory=list)
    origins: List[Tuple[str, int]] = field(default_factory=list)
    errors: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.errors


def move_target(program: RobotProgram, step: Step) -> Optional[Dict[str, float]]:
    """Return the absolute joint target of a move step (point + offset)."""
    pt = program.points.get(step.params.get("point", ""))
    if pt is None:
        return None
    offset = step.params.get("offset") or {}
    return {
        ax: float(pt.joints.get(ax, 0.0)) + float(offset.get(ax, 0.0) or 0.0)
        for ax in AXES
    }


def format_move(target: Dict[str, float], mode: str, feed: Optional[float]) -> str:
    axes = " ".join(f"{ax}{target[ax]:.3f}" for ax in AXES)
    if mode == "G0" or feed is None:
        return f"G0 {axes}"
    return f"G1 {axes} F{feed:.0f}"


def compile_program(
    program: RobotProgram,
    limits: Optional[Limits] = None,
    sequence: str = MAIN_SEQUENCE,
    start_index: int = 0,
    only_index: Optional[int] = None,
) -> CompileResult:
    """Compile *sequence* of *program* into G-code.

    start_index : skip steps before this index of the starting sequence.
    only_index  : compile just this single step (single-step execution).
    """
    res = CompileResult()
    if sequence not in program.sequences:
        res.errors.append(f"Sequence '{sequence}' does not exist")
        return res

    res.lines.append("G90")
    res.origins.append((sequence, -1))

    steps = program.sequences[sequence]
    if only_index is not None:
        indices = [only_index] if 0 <= only_index < len(steps) else []
    else:
        indices = list(range(max(0, start_index), len(steps)))

    for idx in indices:
        _emit_step(program, limits, steps[idx], (sequence, idx),
                   [sequence], f"{sequence}[{idx + 1}]", res)
        if len(res.lines) > MAX_LINES:
            res.errors.append(f"Program too large (> {MAX_LINES} lines)")
            break
    return res


def _emit_step(
    program: RobotProgram,
    limits: Optional[Limits],
    step: Step,
    origin: Tuple[str, int],
    stack: List[str],
    where: str,
    res: CompileResult,
) -> None:
    if not step.enabled:
        return
    p = step.params
    kind = step.kind

    def emit(line: str) -> None:
        res.lines.append(line)
        res.origins.append(origin)

    if kind == "move":
        name = p.get("point", "")
        target = move_target(program, step)
        if target is None:
            res.errors.append(f"{where}: unknown point '{name}'")
            return
        if limits:
            for ax in AXES:
                if ax not in limits:
                    continue
                lo, hi = limits[ax]
                if not (lo - 1e-6 <= target[ax] <= hi + 1e-6):
                    res.errors.append(
                        f"{where}: point '{name}' axis {ax}={target[ax]:.3f} "
                        f"outside limits [{lo:g}, {hi:g}]"
                    )
                    return
        mode = "G0" if p.get("mode") == "G0" else "G1"
        try:
            pct = float(p.get("speed_pct", 100.0))
        except (TypeError, ValueError):
            pct = 100.0
        pct = max(1.0, min(100.0, pct))
        feed = program.default_feed * pct / 100.0 if mode == "G1" else None
        emit(format_move(target, mode, feed))

    elif kind == "gripper":
        try:
            val = float(p.get("value", 0.0))
        except (TypeError, ValueError):
            res.errors.append(f"{where}: invalid gripper value")
            return
        val = max(0.0, min(1000.0, val))
        emit(f"M3 S{val:.0f}")

    elif kind == "wait":
        try:
            sec = float(p.get("seconds", 0.0))
        except (TypeError, ValueError):
            res.errors.append(f"{where}: invalid wait time")
            return
        if sec < 0:
            res.errors.append(f"{where}: negative wait time")
            return
        emit(f"G4 P{sec:.3f}")

    elif kind == "sync":
        # G4 P0 is only acknowledged once the planner buffer is empty,
        # i.e. all preceding motion has finished.
        emit("G4 P0")

    elif kind == "call":
        target_seq = p.get("sequence", "")
        if target_seq not in program.sequences:
            res.errors.append(f"{where}: unknown sequence '{target_seq}'")
            return
        if target_seq in stack:
            res.errors.append(
                f"{where}: recursive call {' -> '.join(stack + [target_seq])}"
            )
            return
        if len(stack) >= MAX_CALL_DEPTH:
            res.errors.append(f"{where}: call depth > {MAX_CALL_DEPTH}")
            return
        try:
            repeat = int(p.get("repeat", 1))
        except (TypeError, ValueError):
            repeat = 1
        if repeat < 1:
            res.warnings.append(f"{where}: repeat < 1, call skipped")
            return
        sub = program.sequences[target_seq]
        for r in range(repeat):
            for j, st in enumerate(sub):
                _emit_step(program, limits, st, origin, stack + [target_seq],
                           f"{where} > {target_seq}[{j + 1}]", res)
                if res.errors or len(res.lines) > MAX_LINES:
                    return

    elif kind == "gcode":
        for raw in str(p.get("code", "")).splitlines():
            ln = raw.strip()
            if not ln or ln.startswith(";") or ln.startswith("("):
                continue
            up = ln.upper().replace(" ", "")
            if up.startswith("$H") or up.startswith("G92"):
                # The queue bypasses app.send_now(), i.e. the homing guard
                # and the WCO bookkeeping -> never allow these in programs.
                res.errors.append(
                    f"{where}: '{ln}' is not allowed in programs "
                    "(use the Homing / Zero buttons)"
                )
                return
            emit(ln)

    elif kind == "comment":
        pass
