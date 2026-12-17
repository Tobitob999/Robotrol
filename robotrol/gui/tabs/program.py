"""
Robotrol v2.0 — Program Tab (Multi-Robot).

G-code program runner per robot panel.
Load/Save .gcode files, Start/Pause/Stop execution via GCodeQueue.
"""
from __future__ import annotations

import os
import tkinter as tk
from tkinter import ttk, filedialog, scrolledtext
from typing import Any, List, Optional


class ProgramTab(ttk.Frame):
    """G-code program loader and runner.

    Load a .gcode file, inspect it, then start/pause/stop execution.
    Uses ``app.queue`` (GCodeQueue) for ACK-based sequential execution.
    """

    def __init__(self, parent: tk.Widget, app: Any) -> None:
        super().__init__(parent)
        self.app = app

        self._filepath: Optional[str] = None
        self._lines: List[str] = []          # raw program lines
        self._exec_lines: List[str] = []     # filtered (non-empty, non-comment)
        self._total_exec: int = 0

        self._build_ui()
        self._poll_status()

    # ──────────────────────────────────────────────────────────────────────
    #  UI
    # ──────────────────────────────────────────────────────────────────────

    def _build_ui(self) -> None:
        # ── File section ─────────────────────────────────────────────────
        file_frm = ttk.LabelFrame(self, text="Program File")
        file_frm.pack(fill="x", padx=4, pady=(4, 2))

        path_row = ttk.Frame(file_frm)
        path_row.pack(fill="x", padx=4, pady=2)
        self._path_var = tk.StringVar(value="<no file>")
        ttk.Entry(path_row, textvariable=self._path_var, state="readonly").pack(
            side="left", fill="x", expand=True, padx=(0, 4)
        )
        ttk.Button(path_row, text="Browse…", command=self._browse, width=8).pack(side="left")

        btn_row = ttk.Frame(file_frm)
        btn_row.pack(fill="x", padx=4, pady=(0, 4))
        ttk.Button(btn_row, text="Load", command=self._load, width=8).pack(side="left", padx=(0, 4))
        ttk.Button(btn_row, text="Save", command=self._save, width=8).pack(side="left", padx=(0, 4))
        ttk.Button(btn_row, text="Clear", command=self._clear_program, width=8).pack(side="left")

        self._info_var = tk.StringVar(value="No program loaded")
        ttk.Label(file_frm, textvariable=self._info_var, foreground="#888").pack(
            anchor="w", padx=4, pady=(0, 4)
        )

        # ── Program viewer ────────────────────────────────────────────────
        view_frm = ttk.LabelFrame(self, text="Program")
        view_frm.pack(fill="both", expand=True, padx=4, pady=2)

        self._prog_text = scrolledtext.ScrolledText(
            view_frm, height=10, state="disabled", wrap="none",
            font=("Consolas", 8), bg="#1e1e1e", fg="#ce9178",
        )
        self._prog_text.pack(fill="both", expand=True, padx=2, pady=2)

        # Highlight tags
        self._prog_text.tag_configure("current", background="#264f78", foreground="white")
        self._prog_text.tag_configure("done", foreground="#555555")
        self._prog_text.tag_configure("comment", foreground="#6a9955")

        # ── Execution controls ────────────────────────────────────────────
        ctrl_frm = ttk.LabelFrame(self, text="Execution")
        ctrl_frm.pack(fill="x", padx=4, pady=2)

        top_row = ttk.Frame(ctrl_frm)
        top_row.pack(fill="x", padx=4, pady=(4, 2))

        self._btn_start = ttk.Button(top_row, text="▶ Start", command=self._start, width=10)
        self._btn_start.pack(side="left", padx=(0, 4))
        self._btn_pause = ttk.Button(
            top_row, text="⏸ Pause", command=self._pause, width=10, state="disabled"
        )
        self._btn_pause.pack(side="left", padx=(0, 4))
        self._btn_stop = ttk.Button(
            top_row, text="⏹ Stop", command=self._stop, width=10, state="disabled"
        )
        self._btn_stop.pack(side="left", padx=(0, 8))

        # Loop checkbox
        self._loop_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(top_row, text="Loop", variable=self._loop_var).pack(side="left")

        # Progress bar + counter
        prog_row = ttk.Frame(ctrl_frm)
        prog_row.pack(fill="x", padx=4, pady=(2, 4))
        self._progress = ttk.Progressbar(prog_row, mode="determinate", length=200)
        self._progress.pack(side="left", fill="x", expand=True, padx=(0, 8))
        self._prog_lbl_var = tk.StringVar(value="—")
        ttk.Label(prog_row, textvariable=self._prog_lbl_var, width=16).pack(side="left")

        # Status
        self._status_var = tk.StringVar(value="Idle")
        status_lbl = ttk.Label(ctrl_frm, textvariable=self._status_var, foreground="#888")
        status_lbl.pack(anchor="w", padx=4, pady=(0, 4))

    # ──────────────────────────────────────────────────────────────────────
    #  File operations
    # ──────────────────────────────────────────────────────────────────────

    def _browse(self) -> None:
        path = filedialog.askopenfilename(
            title="Open G-Code File",
            filetypes=[("G-Code", "*.gcode *.gc *.nc *.txt"), ("All files", "*.*")],
        )
        if path:
            self._path_var.set(path)
            self._load_from_path(path)

    def _load(self) -> None:
        path = self._path_var.get().strip()
        if not path or path == "<no file>":
            self._browse()
            return
        self._load_from_path(path)

    def _load_from_path(self, path: str) -> None:
        try:
            with open(path, "r", encoding="utf-8", errors="replace") as f:
                raw = f.read()
        except OSError as exc:
            self._status_var.set(f"Load error: {exc}")
            return
        self._filepath = path
        self._path_var.set(path)
        self._lines = raw.splitlines()
        self._exec_lines = [
            ln for ln in self._lines
            if ln.strip() and not ln.strip().startswith(";") and not ln.strip().startswith("(")
        ]
        self._total_exec = len(self._exec_lines)
        self._info_var.set(
            f"{len(self._lines)} lines  |  {self._total_exec} commands  |  "
            f"{os.path.basename(path)}"
        )
        self._render_program()
        self._status_var.set("Loaded — ready.")

    def _save(self) -> None:
        path = filedialog.asksaveasfilename(
            title="Save G-Code",
            defaultextension=".gcode",
            filetypes=[("G-Code", "*.gcode *.nc"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            content = "\n".join(self._lines)
            with open(path, "w", encoding="utf-8") as f:
                f.write(content)
            self._filepath = path
            self._path_var.set(path)
            self._status_var.set(f"Saved: {os.path.basename(path)}")
        except OSError as exc:
            self._status_var.set(f"Save error: {exc}")

    def _clear_program(self) -> None:
        self._lines = []
        self._exec_lines = []
        self._total_exec = 0
        self._filepath = None
        self._path_var.set("<no file>")
        self._info_var.set("No program loaded")
        self._render_program()
        self._status_var.set("Cleared.")

    def _render_program(self) -> None:
        self._prog_text.configure(state="normal")
        self._prog_text.delete("1.0", "end")
        for ln in self._lines:
            stripped = ln.strip()
            if stripped.startswith(";") or stripped.startswith("("):
                self._prog_text.insert("end", ln + "\n", "comment")
            else:
                self._prog_text.insert("end", ln + "\n")
        self._prog_text.configure(state="disabled")

    # ──────────────────────────────────────────────────────────────────────
    #  Execution
    # ──────────────────────────────────────────────────────────────────────

    def _start(self) -> None:
        if not self._exec_lines:
            self._status_var.set("No program loaded.")
            return
        q = self.app.queue
        q.clear()
        q.repeat_enabled = self._loop_var.get()
        q.repeat_times = 999 if self._loop_var.get() else 1
        q.enqueue_many(self._exec_lines)
        q.start_run()
        self._btn_start.configure(state="disabled")
        self._btn_pause.configure(state="normal")
        self._btn_stop.configure(state="normal")
        self._status_var.set("Running…")
        self.app.log(f"[Program] Start — {self._total_exec} commands")

    def _pause(self) -> None:
        q = self.app.queue
        if q.paused:
            q.resume_run()
            self._btn_pause.configure(text="⏸ Pause")
            self._status_var.set("Running…")
        else:
            q.pause_run()
            self._btn_pause.configure(text="▶ Resume")
            self._status_var.set("Paused")

    def _stop(self) -> None:
        self.app.queue.stop_abort()
        self._btn_start.configure(state="normal")
        self._btn_pause.configure(state="disabled", text="⏸ Pause")
        self._btn_stop.configure(state="disabled")
        self._progress["value"] = 0
        self._prog_lbl_var.set("Stopped")
        self._status_var.set("Stopped.")
        self.app.log("[Program] Stop/Abort")

    # ──────────────────────────────────────────────────────────────────────
    #  Progress polling (every 300ms)
    # ──────────────────────────────────────────────────────────────────────

    def _poll_status(self) -> None:
        try:
            q = self.app.queue
            if self._total_exec > 0 and q.running:
                remaining = q.count()
                done = max(0, self._total_exec - remaining)
                pct = (done / self._total_exec) * 100
                self._progress["value"] = pct
                self._prog_lbl_var.set(f"Line {done} / {self._total_exec}")
            elif not q.running and self._total_exec > 0:
                # Queue finished
                if self._btn_start["state"] == "disabled":
                    self._btn_start.configure(state="normal")
                    self._btn_pause.configure(state="disabled", text="⏸ Pause")
                    self._btn_stop.configure(state="disabled")
                    self._progress["value"] = 100 if not q.paused else self._progress["value"]
                    self._prog_lbl_var.set(f"{self._total_exec} / {self._total_exec}")
                    self._status_var.set("Finished.")
        except Exception:
            pass
        self.after(300, self._poll_status)
