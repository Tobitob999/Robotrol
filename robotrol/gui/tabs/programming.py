"""
Robotrol v2.0 — Programming Tab (teach-in).

* Point library: teach the current robot position as a named point,
  re-teach, jog to it.  Moves reference points by name.
* Sequences: ``main`` + reusable sub-routines, called with repeat count.
* Steps: move, gripper, wait, sync, call, raw G-code, comment.
* Run / run from step / single step / pause / stop / loop.
* Programs are stored as JSON (data/programs/*.rprog.json) and can be
  exported to plain G-code.  Every change is auto-saved.

Shortcuts (while this tab is visible):
  F9      Teach current position as new point + append move step
  Ctrl+Z  Undo        Del  Delete selected step
"""
from __future__ import annotations

import copy
import logging
import os
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk
from typing import Any, Dict, List, Optional, Tuple

from robotrol.config.constants import AXES, DEFAULT_ENDSTOP_LIMITS
from robotrol.program import (
    MAIN_SEQUENCE, RobotProgram, Step, TeachPoint, compile_program,
)
from robotrol.program.override import SpeedOverride
from robotrol.program.compiler import CompileResult, format_move

logger = logging.getLogger(__name__)

AUTOSAVE_NAME = "_autosave.rprog.json"
FILE_TYPES = [("Robotrol program", "*.rprog.json"), ("JSON", "*.json"), ("All files", "*.*")]
UNDO_DEPTH = 50

STEP_LABELS = {
    "move": "Move", "gripper": "Gripper", "wait": "Wait", "sync": "Sync",
    "call": "Call", "gcode": "G-code", "comment": "Comment",
}


class ProgrammingTab(ttk.Frame):
    """Teach-in programming tab."""

    def __init__(self, parent: tk.Widget, app: Any) -> None:
        super().__init__(parent)
        self.app = app
        self.program = RobotProgram()
        self._path: Optional[str] = None
        self._dirty = False
        self._undo: List[Dict[str, Any]] = []
        self._clipboard: List[Dict[str, Any]] = []

        # Run state (set while *this tab* owns the queue)
        self._run_active = False
        self._run_seq: str = MAIN_SEQUENCE
        self._run_origins: List[Tuple[str, int]] = []

        self._override = SpeedOverride(self._send_override)
        self._idle_polls = 0
        self._build_ui()
        app.speed_val.trace_add("write", lambda *_: self._on_speed_slider())
        self._on_speed_slider()
        self._load_autosave()
        self._refresh_all()
        self._bind_keys()
        self.after(300, self._poll)

    # ══════════════════════════════════════════════════════════════════════
    #  Helpers: paths, limits, positions
    # ══════════════════════════════════════════════════════════════════════

    def _programs_dir(self) -> str:
        base = getattr(getattr(self.app, "config", None), "base_dir", None) or os.getcwd()
        d = os.path.join(base, "data", "programs")
        try:
            os.makedirs(d, exist_ok=True)
        except OSError as exc:
            logger.debug("programs dir: %s", exc)
        return d

    def _limits(self) -> Dict[str, Tuple[float, float]]:
        """Joint limits of the active profile (endstops.axes), else defaults."""
        limits = dict(DEFAULT_ENDSTOP_LIMITS)
        try:
            es = self.app.profile_mgr.get_section("endstops", {}) or {}
            for ax, lim in (es.get("axes", {}) or {}).items():
                if ax in AXES and isinstance(lim, dict):
                    limits[ax] = (float(lim.get("min", -180.0)), float(lim.get("max", 180.0)))
        except (AttributeError, TypeError, ValueError) as exc:
            logger.debug("limits fallback: %s", exc)
        return limits

    def _current_joints(self) -> Dict[str, float]:
        pos = getattr(self.app, "axis_positions", {}) or {}
        return {ax: round(float(pos.get(ax, 0.0)), 3) for ax in AXES}

    def _current_tcp(self) -> Optional[Dict[str, float]]:
        try:
            return dict(self.app.get_current_tcp_mm())
        except (AttributeError, TypeError, ValueError):
            return None

    def _connected(self) -> bool:
        return getattr(getattr(self.app, "serial", None), "ser", None) is not None

    def _profile_name(self) -> str:
        try:
            return str(self.app.profile_mgr.active_name)
        except AttributeError:
            return ""

    def _log(self, msg: str) -> None:
        try:
            self.app.log(f"[Program] {msg}")
        except AttributeError:
            pass

    # ══════════════════════════════════════════════════════════════════════
    #  UI
    # ══════════════════════════════════════════════════════════════════════

    def _build_ui(self) -> None:
        # ── File bar ────────────────────────────────────────────────────
        bar = ttk.Frame(self)
        bar.pack(fill="x", padx=4, pady=(4, 2))
        for text, cmd in (("New", self._new), ("Open…", self._open), ("Save", self._save),
                          ("Save As…", self._save_as), ("Export G-code…", self._export_gcode),
                          ("Preview", self._preview)):
            ttk.Button(bar, text=text, command=cmd).pack(side="left", padx=(0, 3))
        ttk.Label(bar, text="  Feed @100%:").pack(side="left")
        self._feed_var = tk.StringVar(value="1000")
        feed_entry = ttk.Entry(bar, textvariable=self._feed_var, width=7)
        feed_entry.pack(side="left")
        feed_entry.bind("<FocusOut>", lambda _e: self._apply_feed())
        feed_entry.bind("<Return>", lambda _e: self._apply_feed())
        self._title_var = tk.StringVar()
        ttk.Label(bar, textvariable=self._title_var, foreground="#888").pack(side="right")

        paned = ttk.PanedWindow(self, orient="horizontal")
        paned.pack(fill="both", expand=True, padx=4, pady=2)

        # ── Points ──────────────────────────────────────────────────────
        pts = ttk.LabelFrame(paned, text="Points")
        paned.add(pts, weight=2)

        self._live_var = tk.StringVar(value="Current: —")
        ttk.Label(pts, textvariable=self._live_var, font=("Consolas", 8)).pack(
            anchor="w", padx=4, pady=(2, 0))

        tree_frm = ttk.Frame(pts)
        tree_frm.pack(fill="both", expand=True, padx=2, pady=2)
        cols = ("name",) + tuple(AXES) + ("used",)
        self._pt_tree = ttk.Treeview(tree_frm, columns=cols, show="headings",
                                     selectmode="extended", height=12)
        self._pt_tree.heading("name", text="Name")
        self._pt_tree.column("name", width=80, anchor="w")
        for ax in AXES:
            self._pt_tree.heading(ax, text=ax)
            self._pt_tree.column(ax, width=52, anchor="e")
        self._pt_tree.heading("used", text="Used")
        self._pt_tree.column("used", width=36, anchor="center")
        sb = ttk.Scrollbar(tree_frm, orient="vertical", command=self._pt_tree.yview)
        self._pt_tree.configure(yscrollcommand=sb.set)
        self._pt_tree.pack(side="left", fill="both", expand=True)
        sb.pack(side="left", fill="y")
        self._pt_tree.bind("<Double-1>", lambda _e: self._edit_point())

        r1 = ttk.Frame(pts)
        r1.pack(fill="x", padx=2, pady=(0, 2))
        ttk.Button(r1, text="Teach new", command=self._teach_new).pack(side="left", padx=1)
        ttk.Button(r1, text="Re-teach", command=self._reteach).pack(side="left", padx=1)
        ttk.Button(r1, text="Go to", command=self._goto_point).pack(side="left", padx=1)
        ttk.Button(r1, text="Add move →", command=self._add_move_selected_points).pack(
            side="left", padx=1)
        r2 = ttk.Frame(pts)
        r2.pack(fill="x", padx=2, pady=(0, 4))
        ttk.Button(r2, text="Edit…", command=self._edit_point).pack(side="left", padx=1)
        ttk.Button(r2, text="Duplicate", command=self._duplicate_point).pack(side="left", padx=1)
        ttk.Button(r2, text="Delete", command=self._delete_points).pack(side="left", padx=1)
        ttk.Label(r2, text="Go-to speed %").pack(side="left", padx=(8, 2))
        self._goto_pct = tk.StringVar(value="30")
        ttk.Spinbox(r2, from_=1, to=100, textvariable=self._goto_pct, width=4).pack(side="left")

        # ── Sequence ────────────────────────────────────────────────────
        seq = ttk.LabelFrame(paned, text="Sequence")
        paned.add(seq, weight=3)

        srow = ttk.Frame(seq)
        srow.pack(fill="x", padx=2, pady=2)
        ttk.Label(srow, text="Sequence:").pack(side="left")
        self._seq_var = tk.StringVar(value=MAIN_SEQUENCE)
        self._seq_combo = ttk.Combobox(srow, textvariable=self._seq_var, state="readonly", width=16)
        self._seq_combo.pack(side="left", padx=2)
        self._seq_combo.bind("<<ComboboxSelected>>", lambda _e: self._refresh_steps())
        ttk.Button(srow, text="New", command=self._new_sequence, width=5).pack(side="left", padx=1)
        ttk.Button(srow, text="Rename", command=self._rename_sequence, width=7).pack(side="left", padx=1)
        ttk.Button(srow, text="Delete", command=self._delete_sequence, width=6).pack(side="left", padx=1)
        ttk.Button(srow, text="Selection → sub", command=self._extract_sequence).pack(
            side="left", padx=1)

        add_row = ttk.Frame(seq)
        add_row.pack(fill="x", padx=2, pady=(0, 2))
        ttk.Button(add_row, text="+ Teach & Move (F9)", command=self._teach_and_move).pack(
            side="left", padx=1)
        for text, kind in (("+ Gripper", "gripper"), ("+ Wait", "wait"), ("+ Sync", "sync"),
                           ("+ Call", "call"), ("+ G-code", "gcode"), ("+ Comment", "comment")):
            ttk.Button(add_row, text=text,
                       command=lambda k=kind: self._add_step_dialog(k)).pack(side="left", padx=1)

        st_frm = ttk.Frame(seq)
        st_frm.pack(fill="both", expand=True, padx=2, pady=2)
        self._st_tree = ttk.Treeview(st_frm, columns=("n", "on", "type", "detail"),
                                     show="headings", selectmode="extended", height=12)
        for c, t, w, a in (("n", "#", 34, "e"), ("on", "On", 30, "center"),
                           ("type", "Type", 70, "w"), ("detail", "Details", 320, "w")):
            self._st_tree.heading(c, text=t)
            self._st_tree.column(c, width=w, anchor=a, stretch=(c == "detail"))
        sb2 = ttk.Scrollbar(st_frm, orient="vertical", command=self._st_tree.yview)
        self._st_tree.configure(yscrollcommand=sb2.set)
        self._st_tree.pack(side="left", fill="both", expand=True)
        sb2.pack(side="left", fill="y")
        self._st_tree.tag_configure("disabled", foreground="#888888")
        self._st_tree.tag_configure("comment", foreground="#6a9955")
        self._st_tree.tag_configure("active", background="#264f78", foreground="white")
        self._st_tree.bind("<Double-1>", lambda _e: self._edit_step())

        e_row = ttk.Frame(seq)
        e_row.pack(fill="x", padx=2, pady=(0, 4))
        for text, cmd in (("Edit…", self._edit_step), ("▲", lambda: self._move_steps(-1)),
                          ("▼", lambda: self._move_steps(1)), ("On/Off", self._toggle_steps),
                          ("Copy", self._copy_steps), ("Paste", self._paste_steps),
                          ("Delete", self._delete_steps), ("Undo", self._undo_action)):
            ttk.Button(e_row, text=text, command=cmd,
                       width=(3 if text in ("▲", "▼") else None)).pack(side="left", padx=1)

        # ── Execution ───────────────────────────────────────────────────
        ex = ttk.LabelFrame(self, text="Execution (sequence shown above)")
        ex.pack(fill="x", padx=4, pady=(2, 4))
        row = ttk.Frame(ex)
        row.pack(fill="x", padx=4, pady=(4, 2))
        self._btn_run = ttk.Button(row, text="▶ Run", command=self._run)
        self._btn_run.pack(side="left", padx=(0, 3))
        ttk.Button(row, text="▶ Run from selected", command=self._run_from_selected).pack(
            side="left", padx=(0, 3))
        ttk.Button(row, text="⏭ Step", command=self._single_step).pack(side="left", padx=(0, 3))
        self._btn_pause = ttk.Button(row, text="⏸ Pause", command=self._pause)
        self._btn_pause.pack(side="left", padx=(0, 3))
        ttk.Button(row, text="⏹ Stop", command=self._stop).pack(side="left", padx=(0, 10))
        ttk.Label(row, text="Cycles:").pack(side="left")
        self._cycles_var = tk.StringVar(value="1")
        ttk.Spinbox(row, from_=1, to=9999, textvariable=self._cycles_var, width=5).pack(side="left")
        self._progress = ttk.Progressbar(row, mode="determinate", length=160)
        self._progress.pack(side="left", fill="x", expand=True, padx=(10, 4))
        self._speed_var = tk.StringVar()
        ttk.Label(ex, textvariable=self._speed_var, foreground="#1565c0").pack(anchor="w", padx=4)
        self._status_var = tk.StringVar(value="Idle")
        ttk.Label(ex, textvariable=self._status_var, foreground="#888", wraplength=900,
                  justify="left").pack(anchor="w", padx=4, pady=(0, 4))

    def _bind_keys(self) -> None:
        root = self.winfo_toplevel()
        root.bind("<F9>", self._key(self._teach_and_move), add="+")
        self._st_tree.bind("<Control-z>", lambda _e: self._undo_action())
        self._pt_tree.bind("<Control-z>", lambda _e: self._undo_action())
        self._st_tree.bind("<Delete>", lambda _e: self._delete_steps())
        self._st_tree.bind("<Control-c>", lambda _e: self._copy_steps())
        self._st_tree.bind("<Control-v>", lambda _e: self._paste_steps())
        self._pt_tree.bind("<Delete>", lambda _e: self._delete_points())

    def _key(self, fn):
        def handler(_event: tk.Event) -> Optional[str]:
            if self._is_visible():
                fn()
                return "break"
            return None
        return handler

    def _is_visible(self) -> bool:
        try:
            nb = self.app.notebook
            return nb.nametowidget(nb.select()) is self
        except (AttributeError, KeyError, tk.TclError):
            return False

    # ══════════════════════════════════════════════════════════════════════
    #  Refresh
    # ══════════════════════════════════════════════════════════════════════

    def _refresh_all(self) -> None:
        self._feed_var.set(f"{self.program.default_feed:g}")
        self._refresh_sequences()
        self._refresh_points()
        self._refresh_steps()
        self._refresh_title()

    def _refresh_title(self) -> None:
        name = os.path.basename(self._path) if self._path else "(not saved)"
        prof = f"  [{self.program.profile}]" if self.program.profile else ""
        self._title_var.set(f"{name}{' *' if self._dirty else ''}{prof}")

    def _refresh_sequences(self) -> None:
        names = list(self.program.sequences.keys())
        self._seq_combo["values"] = names
        if self._seq_var.get() not in names:
            self._seq_var.set(MAIN_SEQUENCE)

    def _refresh_points(self, select: Optional[List[str]] = None) -> None:
        limits = self._limits()
        tree = self._pt_tree
        keep = select if select is not None else list(tree.selection())
        tree.delete(*tree.get_children())
        for name, pt in self.program.points.items():
            vals = [name] + [f"{pt.joints.get(ax, 0.0):.2f}" for ax in AXES]
            vals.append(str(self.program.point_usage(name)))
            out = any(not (limits[ax][0] <= pt.joints.get(ax, 0.0) <= limits[ax][1])
                      for ax in AXES if ax in limits)
            tree.insert("", "end", iid=name, values=vals, tags=("bad",) if out else ())
        tree.tag_configure("bad", foreground="#e05050")
        sel = [n for n in keep if tree.exists(n)]
        if sel:
            tree.selection_set(sel)
            tree.see(sel[-1])

    def _steps(self) -> List[Step]:
        return self.program.sequences.setdefault(self._seq_var.get(), [])

    def _refresh_steps(self, select: Optional[List[int]] = None) -> None:
        tree = self._st_tree
        keep = select if select is not None else self._selected_steps()
        tree.delete(*tree.get_children())
        for i, st in enumerate(self._steps()):
            tags = []
            if not st.enabled:
                tags.append("disabled")
            elif st.kind == "comment":
                tags.append("comment")
            tree.insert("", "end", iid=str(i), tags=tags, values=(
                i + 1, "✓" if st.enabled else "–", STEP_LABELS.get(st.kind, st.kind),
                st.describe()))
        sel = [str(i) for i in keep if tree.exists(str(i))]
        if sel:
            tree.selection_set(sel)
            tree.see(sel[-1])

    def _selected_steps(self) -> List[int]:
        return sorted(int(i) for i in self._st_tree.selection())

    def _selected_points(self) -> List[str]:
        return list(self._pt_tree.selection())

    # ══════════════════════════════════════════════════════════════════════
    #  Change tracking / undo / autosave
    # ══════════════════════════════════════════════════════════════════════

    def _checkpoint(self) -> None:
        """Snapshot before a mutation (for undo)."""
        self._undo.append(self.program.to_dict())
        if len(self._undo) > UNDO_DEPTH:
            self._undo.pop(0)

    def _changed(self) -> None:
        self._dirty = True
        self._refresh_title()
        self._autosave()

    def _undo_action(self) -> None:
        if not self._undo:
            self._status_var.set("Nothing to undo.")
            return
        seq = self._seq_var.get()
        self.program = RobotProgram.from_dict(self._undo.pop())
        if seq in self.program.sequences:
            self._seq_var.set(seq)
        self._refresh_all()
        self._changed()
        self._status_var.set("Undone.")

    def _autosave(self) -> None:
        try:
            self.program.save(os.path.join(self._programs_dir(), AUTOSAVE_NAME))
        except OSError as exc:
            logger.debug("autosave failed: %s", exc)

    def _load_autosave(self) -> None:
        path = os.path.join(self._programs_dir(), AUTOSAVE_NAME)
        if not os.path.isfile(path):
            return
        try:
            self.program = RobotProgram.load(path)
            self._status_var.set("Restored last session (autosave).")
        except (OSError, ValueError, KeyError, TypeError) as exc:
            logger.warning("autosave load failed: %s", exc)

    # ══════════════════════════════════════════════════════════════════════
    #  File operations
    # ══════════════════════════════════════════════════════════════════════

    def _apply_feed(self) -> None:
        try:
            feed = float(self._feed_var.get())
        except ValueError:
            self._feed_var.set(f"{self.program.default_feed:g}")
            return
        feed = max(1.0, min(100000.0, feed))
        if feed != self.program.default_feed:
            self._checkpoint()
            self.program.default_feed = feed
            self._changed()
        self._feed_var.set(f"{feed:g}")

    def _confirm_discard(self) -> bool:
        if not self._dirty:
            return True
        return messagebox.askyesno("Unsaved changes",
                                   "Discard unsaved changes of the current program?",
                                   parent=self)

    def _new(self) -> None:
        if not self._confirm_discard():
            return
        self._checkpoint()
        self.program = RobotProgram()
        self.program.profile = self._profile_name()
        self._path = None
        self._seq_var.set(MAIN_SEQUENCE)
        self._refresh_all()
        self._changed()
        self._dirty = False
        self._refresh_title()

    def _open(self) -> None:
        if not self._confirm_discard():
            return
        path = filedialog.askopenfilename(title="Open program", initialdir=self._programs_dir(),
                                          filetypes=FILE_TYPES, parent=self)
        if not path:
            return
        try:
            prog = RobotProgram.load(path)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            messagebox.showerror("Open failed", str(exc), parent=self)
            return
        self._checkpoint()
        self.program = prog
        self._path = path
        self._seq_var.set(MAIN_SEQUENCE)
        self._refresh_all()
        self._autosave()
        self._dirty = False
        self._refresh_title()
        msg = f"Loaded {os.path.basename(path)}"
        if prog.profile and prog.profile != self._profile_name():
            msg += f"  — WARNING: taught on profile '{prog.profile}', active is '{self._profile_name()}'"
        self._status_var.set(msg)

    def _save(self) -> None:
        if not self._path:
            self._save_as()
            return
        self._write(self._path)

    def _save_as(self) -> None:
        path = filedialog.asksaveasfilename(
            title="Save program", initialdir=self._programs_dir(),
            initialfile=(self.program.name or "program") + ".rprog.json",
            defaultextension=".rprog.json", filetypes=FILE_TYPES, parent=self)
        if path:
            self._write(path)

    def _write(self, path: str) -> None:
        self._apply_feed()
        if not self.program.profile:
            self.program.profile = self._profile_name()
        base = os.path.basename(path)
        self.program.name = base[:-len(".rprog.json")] if base.endswith(".rprog.json") \
            else os.path.splitext(base)[0]
        try:
            self.program.save(path)
        except OSError as exc:
            messagebox.showerror("Save failed", str(exc), parent=self)
            return
        self._path = path
        self._dirty = False
        self._refresh_title()
        self._autosave()
        self._status_var.set(f"Saved {base}")

    def _compile(self, **kw: Any) -> Optional[CompileResult]:
        self._apply_feed()
        res = compile_program(self.program, self._limits(), **kw)
        if not res.ok:
            shown = "\n".join(res.errors[:12])
            more = f"\n… and {len(res.errors) - 12} more" if len(res.errors) > 12 else ""
            messagebox.showerror("Program errors", shown + more, parent=self)
            self._status_var.set(f"{len(res.errors)} error(s) — not started.")
            return None
        if res.warnings:
            self._status_var.set("Warnings: " + "; ".join(res.warnings[:3]))
        return res

    def _export_gcode(self) -> None:
        res = self._compile(sequence=self._seq_var.get())
        if res is None:
            return
        path = filedialog.asksaveasfilename(
            title="Export G-code", initialdir=self._programs_dir(),
            initialfile=(self.program.name or "program") + ".gcode",
            defaultextension=".gcode", filetypes=[("G-Code", "*.gcode *.nc")], parent=self)
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as f:
                f.write(f"; Robotrol program '{self.program.name}' "
                        f"sequence '{self._seq_var.get()}' profile '{self.program.profile}'\n")
                f.write("\n".join(res.lines) + "\n")
        except OSError as exc:
            messagebox.showerror("Export failed", str(exc), parent=self)
            return
        self._status_var.set(f"Exported {len(res.lines)} lines → {os.path.basename(path)}")

    def _preview(self) -> None:
        res = compile_program(self.program, self._limits(), sequence=self._seq_var.get())
        win = tk.Toplevel(self)
        win.title(f"G-code preview — {self._seq_var.get()}")
        win.geometry("640x480")
        txt = tk.Text(win, font=("Consolas", 9), wrap="none", bg="#1e1e1e", fg="#d4d4d4")
        txt.pack(fill="both", expand=True)
        for e in res.errors:
            txt.insert("end", f"; ERROR: {e}\n")
        for w in res.warnings:
            txt.insert("end", f"; WARNING: {w}\n")
        txt.insert("end", "\n".join(res.lines))
        txt.configure(state="disabled")

    # ══════════════════════════════════════════════════════════════════════
    #  Points
    # ══════════════════════════════════════════════════════════════════════

    def _teach_point(self, name: Optional[str] = None) -> Optional[TeachPoint]:
        if not self._connected():
            if not messagebox.askyesno(
                    "Not connected",
                    "No robot connected — the displayed position may be stale.\n"
                    "Teach anyway?", parent=self):
                return None
        joints = self._current_joints()
        limits = self._limits()
        bad = [ax for ax in AXES if ax in limits
               and not (limits[ax][0] <= joints[ax] <= limits[ax][1])]
        if bad:
            messagebox.showwarning("Outside limits",
                                   f"Current position is outside the profile limits on "
                                   f"{', '.join(bad)}.\nThe point is stored but a move to "
                                   f"it will be rejected.", parent=self)
        return TeachPoint(name=name or self.program.unique_point_name(),
                          joints=joints, tcp=self._current_tcp())

    def _teach_new(self) -> Optional[str]:
        pt = self._teach_point()
        if pt is None:
            return None
        self._checkpoint()
        self.program.add_point(pt)
        self._refresh_points(select=[pt.name])
        self._changed()
        self._status_var.set(f"Taught {pt.name}")
        return pt.name

    def _reteach(self) -> None:
        sel = self._selected_points()
        if len(sel) != 1:
            self._status_var.set("Select exactly one point to re-teach.")
            return
        name = sel[0]
        used = self.program.point_usage(name)
        if not messagebox.askyesno(
                "Re-teach", f"Overwrite '{name}' with the current position?\n"
                            f"It is used by {used} move step(s).", parent=self):
            return
        pt = self._teach_point(name)
        if pt is None:
            return
        self._checkpoint()
        pt.note = self.program.points[name].note
        self.program.points[name] = pt
        self._refresh_points(select=[name])
        self._refresh_steps()
        self._changed()
        self._status_var.set(f"Re-taught {name}")

    def _goto_point(self) -> None:
        sel = self._selected_points()
        if len(sel) != 1:
            self._status_var.set("Select one point.")
            return
        if self._queue_busy():
            return
        pt = self.program.points[sel[0]]
        target = {ax: pt.joints.get(ax, 0.0) for ax in AXES}
        limits = self._limits()
        for ax in AXES:
            lo, hi = limits.get(ax, (-1e9, 1e9))
            if not (lo <= target[ax] <= hi):
                messagebox.showerror("Outside limits",
                                     f"{pt.name}: {ax}={target[ax]:.2f} outside [{lo:g}, {hi:g}]",
                                     parent=self)
                return
        try:
            pct = max(1.0, min(100.0, float(self._goto_pct.get())))
        except ValueError:
            pct = 30.0
        self._apply_feed()
        self.app.send_now("G90")
        scale = 1.0 if self._override.active else self._slider_pct() / 100.0
        feed = max(1.0, self.program.default_feed * pct / 100.0 * scale)
        self.app.send_now(format_move(target, "G1", feed))
        self._status_var.set(f"Moving to {pt.name} @ {pct:g}%")

    def _edit_point(self) -> None:
        sel = self._selected_points()
        if len(sel) != 1:
            return
        old = sel[0]
        pt = self.program.points[old]
        dlg = _PointDialog(self, pt)
        if dlg.result is None:
            return
        new_name, joints, note = dlg.result
        self._checkpoint()
        try:
            if new_name != old:
                self.program.rename_point(old, new_name)
        except ValueError as exc:
            self._undo.pop()
            messagebox.showerror("Rename failed", str(exc), parent=self)
            return
        p = self.program.points[new_name]
        if joints != p.joints:
            p.joints = joints
            p.tcp = None   # no longer matches the taught TCP
        p.note = note
        self._refresh_points(select=[new_name])
        self._refresh_steps()
        self._changed()

    def _duplicate_point(self) -> None:
        sel = self._selected_points()
        if not sel:
            return
        self._checkpoint()
        new = []
        for name in sel:
            src = self.program.points[name]
            nn = name + "_copy"
            i = 2
            while nn in self.program.points:
                nn = f"{name}_copy{i}"
                i += 1
            self.program.add_point(TeachPoint(nn, dict(src.joints), src.note,
                                              dict(src.tcp) if src.tcp else None))
            new.append(nn)
        self._refresh_points(select=new)
        self._changed()

    def _delete_points(self) -> None:
        sel = self._selected_points()
        if not sel:
            return
        used = {n: self.program.point_usage(n) for n in sel}
        msg = f"Delete {len(sel)} point(s)?"
        if any(used.values()):
            msg += "\n\nStill used: " + ", ".join(f"{n} ({c}x)" for n, c in used.items() if c)
            msg += "\nThose move steps will report errors until fixed."
        if not messagebox.askyesno("Delete points", msg, parent=self):
            return
        self._checkpoint()
        for n in sel:
            self.program.points.pop(n, None)
        self._refresh_points(select=[])
        self._refresh_steps()
        self._changed()

    # ══════════════════════════════════════════════════════════════════════
    #  Steps
    # ══════════════════════════════════════════════════════════════════════

    def _insert_steps(self, steps: List[Step]) -> None:
        """Insert after the last selected step (or append)."""
        seq = self._steps()
        sel = self._selected_steps()
        pos = sel[-1] + 1 if sel else len(seq)
        for k, st in enumerate(steps):
            seq.insert(pos + k, st)
        self._refresh_steps(select=list(range(pos, pos + len(steps))))
        self._refresh_points()
        self._changed()

    def _teach_and_move(self) -> None:
        pt = self._teach_point()
        if pt is None:
            return
        self._checkpoint()
        self.program.add_point(pt)
        self._insert_steps([Step("move", {"point": pt.name, "mode": "G1", "speed_pct": 100.0})])
        self._refresh_points(select=[pt.name])
        self._status_var.set(f"Taught {pt.name} and added move step.")

    def _add_move_selected_points(self) -> None:
        sel = self._selected_points()
        if not sel:
            self._status_var.set("Select point(s) in the list first.")
            return
        self._checkpoint()
        self._insert_steps([Step("move", {"point": n}) for n in sel])

    def _add_step_dialog(self, kind: str) -> None:
        step = Step(kind)
        if kind == "call":
            others = [s for s in self.program.sequences if s != self._seq_var.get()]
            if not others:
                messagebox.showinfo("No sub-sequence",
                                    "Create another sequence first (Sequence → New).", parent=self)
                return
            step.params["sequence"] = others[0]
        if kind != "sync":
            dlg = _StepDialog(self, step, self.program, self._seq_var.get())
            if dlg.result is None:
                return
            step = dlg.result
        self._checkpoint()
        self._insert_steps([step])

    def _edit_step(self) -> None:
        sel = self._selected_steps()
        if len(sel) != 1:
            return
        idx = sel[0]
        st = self._steps()[idx]
        if st.kind == "sync":
            return
        dlg = _StepDialog(self, st, self.program, self._seq_var.get())
        if dlg.result is None:
            return
        self._checkpoint()
        self._steps()[idx] = dlg.result
        self._refresh_steps(select=[idx])
        self._refresh_points()
        self._changed()

    def _move_steps(self, delta: int) -> None:
        sel = self._selected_steps()
        seq = self._steps()
        if not sel:
            return
        if (delta < 0 and sel[0] == 0) or (delta > 0 and sel[-1] == len(seq) - 1):
            return
        self._checkpoint()
        order = sel if delta < 0 else list(reversed(sel))
        for i in order:
            seq[i], seq[i + delta] = seq[i + delta], seq[i]
        self._refresh_steps(select=[i + delta for i in sel])
        self._changed()

    def _toggle_steps(self) -> None:
        sel = self._selected_steps()
        if not sel:
            return
        self._checkpoint()
        seq = self._steps()
        new_state = not all(seq[i].enabled for i in sel)
        for i in sel:
            seq[i].enabled = new_state
        self._refresh_steps(select=sel)
        self._changed()

    def _copy_steps(self) -> None:
        sel = self._selected_steps()
        self._clipboard = [self._steps()[i].to_dict() for i in sel]
        self._status_var.set(f"Copied {len(sel)} step(s).")

    def _paste_steps(self) -> None:
        if not self._clipboard:
            return
        self._checkpoint()
        self._insert_steps([Step.from_dict(copy.deepcopy(d)) for d in self._clipboard])

    def _delete_steps(self) -> None:
        sel = self._selected_steps()
        if not sel:
            return
        self._checkpoint()
        seq = self._steps()
        for i in reversed(sel):
            del seq[i]
        self._refresh_steps(select=[min(sel[0], len(seq) - 1)] if seq else [])
        self._refresh_points()
        self._changed()

    # ══════════════════════════════════════════════════════════════════════
    #  Sequences
    # ══════════════════════════════════════════════════════════════════════

    def _ask_name(self, title: str, initial: str = "") -> Optional[str]:
        name = simpledialog.askstring(title, "Name:", initialvalue=initial, parent=self)
        return name.strip() if name and name.strip() else None

    def _new_sequence(self) -> None:
        name = self._ask_name("New sequence")
        if not name:
            return
        self._checkpoint()
        try:
            self.program.add_sequence(name)
        except ValueError as exc:
            self._undo.pop()
            messagebox.showerror("New sequence", str(exc), parent=self)
            return
        self._seq_var.set(name)
        self._refresh_sequences()
        self._refresh_steps(select=[])
        self._changed()

    def _rename_sequence(self) -> None:
        old = self._seq_var.get()
        if old == MAIN_SEQUENCE:
            self._status_var.set("'main' cannot be renamed.")
            return
        name = self._ask_name("Rename sequence", old)
        if not name or name == old:
            return
        self._checkpoint()
        try:
            self.program.rename_sequence(old, name)
        except (ValueError, KeyError) as exc:
            self._undo.pop()
            messagebox.showerror("Rename sequence", str(exc), parent=self)
            return
        self._seq_var.set(name)
        self._refresh_sequences()
        self._refresh_steps()
        self._changed()

    def _delete_sequence(self) -> None:
        name = self._seq_var.get()
        if name == MAIN_SEQUENCE:
            self._status_var.set("'main' cannot be deleted.")
            return
        calls = sum(1 for steps in self.program.sequences.values() for s in steps
                    if s.kind == "call" and s.params.get("sequence") == name)
        msg = f"Delete sequence '{name}'?"
        if calls:
            msg += f"\nIt is called {calls}x — those calls will report errors."
        if not messagebox.askyesno("Delete sequence", msg, parent=self):
            return
        self._checkpoint()
        self.program.delete_sequence(name)
        self._seq_var.set(MAIN_SEQUENCE)
        self._refresh_sequences()
        self._refresh_steps(select=[])
        self._changed()

    def _extract_sequence(self) -> None:
        """Move the selected steps into a new sub-sequence and replace them by a call."""
        sel = self._selected_steps()
        if not sel:
            self._status_var.set("Select the steps to turn into a sub-sequence.")
            return
        if sel != list(range(sel[0], sel[-1] + 1)):
            self._status_var.set("Selection must be contiguous.")
            return
        name = self._ask_name("New sub-sequence from selection")
        if not name:
            return
        if name in self.program.sequences:
            messagebox.showerror("Sub-sequence", f"'{name}' already exists.", parent=self)
            return
        self._checkpoint()
        seq = self._steps()
        moved = seq[sel[0]:sel[-1] + 1]
        self.program.sequences[name] = moved
        seq[sel[0]:sel[-1] + 1] = [Step("call", {"sequence": name, "repeat": 1})]
        self._refresh_sequences()
        self._refresh_steps(select=[sel[0]])
        self._changed()
        self._status_var.set(f"Created sub-sequence '{name}' with {len(moved)} step(s).")

    # ══════════════════════════════════════════════════════════════════════
    #  Execution
    # ══════════════════════════════════════════════════════════════════════

    def _slider_pct(self) -> int:
        return SpeedOverride.clamp(float(self.app.speed_val.get()) / 10.0)

    def _on_speed_slider(self) -> None:
        self._speed_var.set(f"Speed slider: {self._slider_pct()}% of the programmed speed")
        self._override.update(self._slider_pct())

    def _send_override(self, data: bytes) -> None:
        serial = self.app.serial
        if not getattr(serial, "is_custom", False):
            self.app.client.send_realtime(data)

    def _check_override_end(self) -> None:
        """Back to 100 % once the program is done AND the robot stands still.

        The queue is finished as soon as the last line is buffered: the robot still
        drives then and must not suddenly speed up.
        """
        if not self._override.active:
            return
        state = str(getattr(self.app, "machine_state", "") or "").lower()
        done = not self.app.queue.running and (
            state.startswith(("idle", "alarm")) or not self._connected())
        self._idle_polls = self._idle_polls + 1 if done else 0
        if self._idle_polls >= 3:   # 0.75 s: longer than a status report may be old
            self._override.reset()
            self._idle_polls = 0

    def _queue_busy(self) -> bool:
        q = self.app.queue
        if q.running:
            self._status_var.set("Queue is busy — stop it first.")
            return True
        return False

    def _start(self, res: CompileResult, cycles: int, label: str) -> None:
        if not self._connected():
            messagebox.showwarning("Not connected", "Connect the robot first.", parent=self)
            return
        q = self.app.queue
        q.clear()
        q.repeat_enabled = cycles > 1
        q.repeat_times = cycles
        q.enqueue_many(res.lines)
        self._run_origins = list(res.origins)
        self._run_seq = self._seq_var.get()
        self._run_active = True
        try:
            self.app.queue_panel._refresh_listbox()
        except AttributeError:
            pass
        self._idle_polls = 0
        self._override.start(self._slider_pct())
        q.start_run()
        self._btn_pause.configure(text="⏸ Pause")
        self._status_var.set(f"{label}: {len(res.lines)} lines"
                             + (f" × {cycles} cycles" if cycles > 1 else ""))
        self._log(f"{label} '{self._run_seq}' — {len(res.lines)} lines, {cycles} cycle(s)")

    def _cycles(self) -> int:
        try:
            return max(1, min(9999, int(self._cycles_var.get())))
        except ValueError:
            return 1

    def _run(self) -> None:
        if self._queue_busy():
            return
        res = self._compile(sequence=self._seq_var.get())
        if res is not None:
            self._start(res, self._cycles(), "Run")

    def _run_from_selected(self) -> None:
        sel = self._selected_steps()
        if not sel:
            self._status_var.set("Select the start step.")
            return
        if self._queue_busy():
            return
        res = self._compile(sequence=self._seq_var.get(), start_index=sel[0])
        if res is not None:
            self._start(res, 1, f"Run from step {sel[0] + 1}")

    def _single_step(self) -> None:
        if self._queue_busy():
            return
        seq = self._steps()
        if not seq:
            return
        sel = self._selected_steps()
        idx = sel[0] if sel else 0
        res = self._compile(sequence=self._seq_var.get(), only_index=idx)
        if res is None:
            return
        self._start(res, 1, f"Step {idx + 1}")
        nxt = min(idx + 1, len(seq) - 1)
        self._st_tree.selection_set(str(nxt))
        self._st_tree.see(str(nxt))

    def _pause(self) -> None:
        q = self.app.queue
        if not q.running:
            return
        if q.paused:
            q.resume_run()
            self._btn_pause.configure(text="⏸ Pause")
        else:
            q.pause_run()
            self._btn_pause.configure(text="▶ Resume")

    def _stop(self) -> None:
        self.app.queue.stop_abort()
        self._run_active = False
        self._btn_pause.configure(text="⏸ Pause")
        self._progress["value"] = 0
        self._clear_active()
        self._status_var.set("Stopped (soft reset sent).")
        self._log("Stop/Abort")

    def _clear_active(self) -> None:
        for iid in self._st_tree.tag_has("active"):
            tags = [t for t in self._st_tree.item(iid, "tags") if t != "active"]
            self._st_tree.item(iid, tags=tags)

    def _poll(self) -> None:
        try:
            self._check_override_end()
            j = self._current_joints()
            self._live_var.set("Current: " + "  ".join(f"{ax}{j[ax]:.2f}" for ax in AXES))
            if self._run_active:
                q = self.app.queue
                if not q.running:
                    self._run_active = False
                    self._clear_active()
                    self._progress["value"] = 100
                    self._status_var.set("Finished.")
                else:
                    i = q.current_index
                    n = len(self._run_origins)
                    if 0 <= i < n:
                        self._progress["value"] = 100.0 * (i + 1) / n
                        seq, step_idx = self._run_origins[i]
                        self._clear_active()
                        if seq == self._seq_var.get() and step_idx >= 0 \
                                and self._st_tree.exists(str(step_idx)):
                            iid = str(step_idx)
                            self._st_tree.item(iid, tags=list(
                                self._st_tree.item(iid, "tags")) + ["active"])
                            self._st_tree.see(iid)
        except (AttributeError, tk.TclError) as exc:
            logger.debug("program poll: %s", exc)
        self.after(250, self._poll)


# ══════════════════════════════════════════════════════════════════════════
#  Dialogs
# ══════════════════════════════════════════════════════════════════════════

class _PointDialog(simpledialog.Dialog):
    def __init__(self, parent: tk.Widget, pt: TeachPoint) -> None:
        self._pt = pt
        self.result: Optional[Tuple[str, Dict[str, float], str]] = None
        super().__init__(parent, title=f"Edit point {pt.name}")

    def body(self, master: tk.Frame) -> tk.Widget:
        ttk.Label(master, text="Name").grid(row=0, column=0, sticky="w")
        self._name = tk.StringVar(value=self._pt.name)
        first = ttk.Entry(master, textvariable=self._name, width=20)
        first.grid(row=0, column=1, sticky="w")
        self._j: Dict[str, tk.StringVar] = {}
        for r, ax in enumerate(AXES, start=1):
            ttk.Label(master, text=f"{ax} [deg]").grid(row=r, column=0, sticky="w")
            v = tk.StringVar(value=f"{self._pt.joints.get(ax, 0.0):.3f}")
            ttk.Entry(master, textvariable=v, width=12).grid(row=r, column=1, sticky="w")
            self._j[ax] = v
        r = len(AXES) + 1
        ttk.Label(master, text="Note").grid(row=r, column=0, sticky="w")
        self._note = tk.StringVar(value=self._pt.note)
        ttk.Entry(master, textvariable=self._note, width=30).grid(row=r, column=1, sticky="w")
        if self._pt.tcp:
            t = self._pt.tcp
            ttk.Label(master, foreground="#888", text=(
                f"TCP at teach: X{t.get('X_mm', 0):.1f} Y{t.get('Y_mm', 0):.1f} "
                f"Z{t.get('Z_mm', 0):.1f} mm")).grid(row=r + 1, column=0, columnspan=2, sticky="w")
        return first

    def validate(self) -> bool:
        try:
            self._parsed = {ax: float(self._j[ax].get()) for ax in AXES}
        except ValueError:
            messagebox.showerror("Invalid value", "Joint values must be numbers.", parent=self)
            return False
        if not self._name.get().strip():
            messagebox.showerror("Invalid name", "Name must not be empty.", parent=self)
            return False
        return True

    def apply(self) -> None:
        self.result = (self._name.get().strip(), self._parsed, self._note.get())


class _StepDialog(simpledialog.Dialog):
    def __init__(self, parent: tk.Widget, step: Step, program: RobotProgram,
                 current_seq: str) -> None:
        self._step = Step.from_dict(step.to_dict())
        self._program = program
        self._current_seq = current_seq
        self.result: Optional[Step] = None
        super().__init__(parent, title=f"{STEP_LABELS.get(step.kind, step.kind)} step")

    def body(self, master: tk.Frame) -> Optional[tk.Widget]:
        p = self._step.params
        k = self._step.kind
        self._vars: Dict[str, Any] = {}
        first: Optional[tk.Widget] = None

        def row(r: int, label: str, widget: tk.Widget) -> None:
            ttk.Label(master, text=label).grid(row=r, column=0, sticky="w", padx=2, pady=2)
            widget.grid(row=r, column=1, sticky="w", padx=2, pady=2)

        if k == "move":
            v = tk.StringVar(value=p.get("point", ""))
            first = ttk.Combobox(master, textvariable=v, state="readonly",
                                 values=list(self._program.points.keys()), width=18)
            row(0, "Point", first)
            self._vars["point"] = v
            m = tk.StringVar(value=p.get("mode", "G1"))
            mf = ttk.Frame(master)
            ttk.Radiobutton(mf, text="G1 (feed)", value="G1", variable=m).pack(side="left")
            ttk.Radiobutton(mf, text="G0 (rapid)", value="G0", variable=m).pack(side="left")
            row(1, "Mode", mf)
            self._vars["mode"] = m
            s = tk.StringVar(value=f"{float(p.get('speed_pct', 100)):g}")
            row(2, "Speed % (G1)", ttk.Spinbox(master, from_=1, to=100, textvariable=s, width=6))
            self._vars["speed_pct"] = s
            ttk.Label(master, text="Joint offset [deg] (approach / retreat):",
                      foreground="#888").grid(row=3, column=0, columnspan=2, sticky="w", pady=(6, 0))
            of = ttk.Frame(master)
            of.grid(row=4, column=0, columnspan=2, sticky="w")
            off = p.get("offset") or {}
            self._off: Dict[str, tk.StringVar] = {}
            for i, ax in enumerate(AXES):
                ttk.Label(of, text=ax).grid(row=0, column=2 * i, padx=(4, 1))
                ov = tk.StringVar(value=f"{float(off.get(ax, 0.0)):g}")
                ttk.Entry(of, textvariable=ov, width=6).grid(row=0, column=2 * i + 1)
                self._off[ax] = ov
        elif k == "gripper":
            v = tk.DoubleVar(value=float(p.get("value", 0.0)))
            gf = ttk.Frame(master)
            ttk.Scale(gf, from_=0, to=1000, variable=v, length=200).pack(side="left")
            e = ttk.Entry(gf, textvariable=v, width=7)
            e.pack(side="left", padx=4)
            row(0, "S (0=open … 1000=closed)", gf)
            qf = ttk.Frame(master)
            ttk.Button(qf, text="Open", command=lambda: v.set(0)).pack(side="left")
            ttk.Button(qf, text="Close", command=lambda: v.set(1000)).pack(side="left", padx=4)
            row(1, "", qf)
            self._vars["value"] = v
            first = e
        elif k == "wait":
            v = tk.StringVar(value=f"{float(p.get('seconds', 1.0)):g}")
            first = ttk.Entry(master, textvariable=v, width=8)
            row(0, "Seconds", first)
            self._vars["seconds"] = v
        elif k == "call":
            v = tk.StringVar(value=p.get("sequence", ""))
            first = ttk.Combobox(master, textvariable=v, state="readonly", width=18,
                                 values=[s for s in self._program.sequences if s != self._current_seq])
            row(0, "Sequence", first)
            self._vars["sequence"] = v
            r = tk.StringVar(value=str(int(p.get("repeat", 1))))
            row(1, "Repeat", ttk.Spinbox(master, from_=1, to=9999, textvariable=r, width=6))
            self._vars["repeat"] = r
        elif k == "gcode":
            ttk.Label(master, text="One command per line ($H / G92 not allowed):").grid(
                row=0, column=0, sticky="w")
            t = tk.Text(master, width=48, height=8, font=("Consolas", 9))
            t.grid(row=1, column=0, padx=2, pady=2)
            t.insert("1.0", p.get("code", ""))
            self._vars["code"] = t
            first = t
        elif k == "comment":
            v = tk.StringVar(value=p.get("text", ""))
            first = ttk.Entry(master, textvariable=v, width=40)
            row(0, "Text", first)
            self._vars["text"] = v
        return first

    def validate(self) -> bool:
        k = self._step.kind
        try:
            if k == "move":
                if not self._vars["point"].get():
                    raise ValueError("Choose a point.")
                pct = float(self._vars["speed_pct"].get())
                if not 1 <= pct <= 100:
                    raise ValueError("Speed must be 1…100 %.")
                self._off_parsed = {ax: float(self._off[ax].get() or 0) for ax in AXES}
            elif k == "gripper":
                val = float(self._vars["value"].get())
                if not 0 <= val <= 1000:
                    raise ValueError("Gripper value must be 0…1000.")
            elif k == "wait":
                if float(self._vars["seconds"].get()) < 0:
                    raise ValueError("Wait time must be ≥ 0.")
            elif k == "call":
                if not self._vars["sequence"].get():
                    raise ValueError("Choose a sequence.")
                if int(self._vars["repeat"].get()) < 1:
                    raise ValueError("Repeat must be ≥ 1.")
        except (ValueError, tk.TclError) as exc:
            msg = str(exc) if str(exc) and "could not convert" not in str(exc) \
                and "invalid literal" not in str(exc) else "Please enter valid numbers."
            messagebox.showerror("Invalid input", msg, parent=self)
            return False
        return True

    def apply(self) -> None:
        k = self._step.kind
        p = self._step.params
        if k == "move":
            p["point"] = self._vars["point"].get()
            p["mode"] = self._vars["mode"].get()
            p["speed_pct"] = float(self._vars["speed_pct"].get())
            p["offset"] = {ax: v for ax, v in self._off_parsed.items() if v}
        elif k == "gripper":
            p["value"] = round(float(self._vars["value"].get()))
        elif k == "wait":
            p["seconds"] = float(self._vars["seconds"].get())
        elif k == "call":
            p["sequence"] = self._vars["sequence"].get()
            p["repeat"] = int(self._vars["repeat"].get())
        elif k == "gcode":
            p["code"] = self._vars["code"].get("1.0", "end").strip()
        elif k == "comment":
            p["text"] = self._vars["text"].get()
        self.result = self._step
