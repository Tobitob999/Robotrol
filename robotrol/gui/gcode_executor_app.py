"""
GCode Executor — standalone 4-robot GCode sender.

Four independent SerialClient connections (R1–R4).
R1 drives ok-based flow control; R2–R4 receive the same lines
simultaneously and their responses are silently discarded.

Slot config (name, port, backend, robot_type) persisted in
configs/gcode_executor.json.  Robot type can be set manually there
or auto-detected via the Test button ($I firmware query).

Start: python -m robotrol --gcode-exec
"""
from __future__ import annotations

import json
import os
import sys
import threading
import tkinter as tk
from tkinter import filedialog, scrolledtext, ttk
from typing import Callable, Dict, List, Optional

import serial.tools.list_ports

from robotrol.serial.client import SerialClient

N_ROBOTS = 4
BACKENDS = ["fluidnc", "grbl", "custom"]

_DEFAULT_SLOTS: List[Dict] = [
    {"name": f"R{i + 1}", "port": "", "backend": "fluidnc", "robot_type": ""}
    for i in range(N_ROBOTS)
]


# ── helpers ───────────────────────────────────────────────────────────────────

def _list_ports() -> List[str]:
    return [p.device for p in serial.tools.list_ports.comports()]


def _detect_base_dir() -> str:
    env = os.environ.get("ROBOTROL_BASE")
    if env and os.path.isdir(env):
        return env
    if getattr(sys, "frozen", False):
        return os.path.dirname(sys.executable)
    return os.getcwd()


def _parse_firmware(lines: List[str]) -> str:
    """Extract a short firmware/type string from $I response lines."""
    for line in lines:
        if "FluidNC" in line:
            # e.g. [VER:3.7.14:FluidNC v3.7.14]
            try:
                return line.split("FluidNC")[1].split("]")[0].strip() or "FluidNC"
            except IndexError:
                return "FluidNC"
        if "[VER:" in line:
            # GRBL: [VER:1.1h.20190825:]
            try:
                return "GRBL " + line.split("[VER:")[1].split(":")[0]
            except IndexError:
                return "GRBL"
    return ""


def _parse_state(lines: List[str]) -> str:
    """Extract machine state from a ? response line."""
    for line in lines:
        if line.startswith("<"):
            parts = line.lstrip("<").split("|")
            return parts[0] if parts else ""
    return ""


# ── RobotRow ──────────────────────────────────────────────────────────────────

class _RobotRow:
    """Two-line slot widget: controls row + status row."""

    def __init__(self, parent: tk.Widget, index: int,
                 slot_cfg: Dict,
                 on_log: Callable[[str], None],
                 on_config_change: Callable[[], None]) -> None:
        self.index = index
        self.sc = SerialClient()
        self._on_log = on_log
        self._on_config_change = on_config_change

        outer = ttk.Frame(parent, relief="groove", borderwidth=1)
        outer.pack(fill="x", padx=4, pady=2)

        # ── controls row ──────────────────────────────────────────────────────
        top = ttk.Frame(outer)
        top.pack(fill="x", padx=4, pady=(3, 1))

        ttk.Label(top, text=f"R{index + 1}", width=3,
                  font=("Segoe UI", 9, "bold")).pack(side="left")

        # Editable name
        self._name_var = tk.StringVar(value=slot_cfg.get("name", f"R{index + 1}"))
        name_entry = ttk.Entry(top, textvariable=self._name_var, width=10)
        name_entry.pack(side="left", padx=(4, 2))
        self._name_var.trace_add("write", lambda *_: self._on_config_change())

        # Port
        self._port_var = tk.StringVar(value=slot_cfg.get("port", ""))
        self._port_cb = ttk.Combobox(top, textvariable=self._port_var,
                                     width=10, state="readonly")
        self._port_cb.pack(side="left", padx=2)
        self._port_var.trace_add("write", lambda *_: self._on_config_change())

        # Backend
        self._backend_var = tk.StringVar(
            value=slot_cfg.get("backend", "fluidnc"))
        ttk.Combobox(top, textvariable=self._backend_var,
                     values=BACKENDS, width=8,
                     state="readonly").pack(side="left", padx=2)
        self._backend_var.trace_add("write", lambda *_: self._on_config_change())

        # Buttons
        self._conn_btn = ttk.Button(top, text="Connect", width=10,
                                    command=self._toggle_connect)
        self._conn_btn.pack(side="left", padx=(6, 2))

        self._test_btn = ttk.Button(top, text="Test", width=5,
                                    command=self._run_test, state="disabled")
        self._test_btn.pack(side="left", padx=2)

        self._abort_btn = ttk.Button(top, text="⬛ Abort", width=8,
                                     command=self._abort, state="disabled")
        self._abort_btn.pack(side="left", padx=2)

        # Robot type label (detected / from config)
        self._type_var = tk.StringVar(
            value=slot_cfg.get("robot_type", "") or "—")
        ttk.Label(top, textvariable=self._type_var,
                  font=("Consolas", 8), foreground="#888",
                  width=14).pack(side="left", padx=(10, 0))

        # ── status row ────────────────────────────────────────────────────────
        bot = ttk.Frame(outer)
        bot.pack(fill="x", padx=4, pady=(0, 3))

        self._status_lbl = tk.Label(bot, text="○  not connected",
                                    anchor="w", font=("Consolas", 8))
        self._status_lbl.pack(fill="x")

        self._saved_type = slot_cfg.get("robot_type", "")
        self.refresh_ports(slot_cfg.get("port", ""))

    # ── port list ─────────────────────────────────────────────────────────────

    def refresh_ports(self, preselect: str = "") -> None:
        ports = _list_ports()
        self._port_cb.configure(values=ports)
        target = preselect or self._port_var.get()
        if target and target in ports:
            self._port_var.set(target)
        elif ports and not self._port_var.get():
            self._port_cb.current(0)

    # ── slot config snapshot (for saving) ────────────────────────────────────

    def slot_config(self) -> Dict:
        return {
            "name": self._name_var.get(),
            "port": self._port_var.get(),
            "backend": self._backend_var.get(),
            "robot_type": self._saved_type,
        }

    # ── connect / disconnect ──────────────────────────────────────────────────

    def _toggle_connect(self) -> None:
        if self.connected:
            self._disconnect()
        else:
            self._connect()

    def _connect(self) -> None:
        port = self._port_var.get()
        if not port:
            self._set_status("✗  no port selected", "#e53935")
            return
        backend = self._backend_var.get()
        self._conn_btn.configure(state="disabled")
        self._test_btn.configure(state="disabled")
        self._abort_btn.configure(state="disabled")
        self._set_status("…  connecting…", "#aaaaaa")
        threading.Thread(target=self._do_connect,
                         args=(port, backend), daemon=True).start()

    def _do_connect(self, port: str, backend: str) -> None:
        try:
            self.sc.set_backend(backend)
            self.sc.connect(port)
            self._status_lbl.after(0, self._on_connected, port)
        except Exception as exc:
            self._status_lbl.after(0, self._on_connect_fail, str(exc))

    def _on_connected(self, port: str) -> None:
        self._conn_btn.configure(state="normal", text="Disconnect")
        self._test_btn.configure(state="normal")
        self._abort_btn.configure(state="normal")
        self._set_status(f"●  {port}  — detecting…", "#aaaaaa")
        self._on_log(f"[R{self.index + 1}] connected on {port}\n")
        threading.Thread(target=self._do_detect, daemon=True).start()

    def _on_connect_fail(self, msg: str) -> None:
        self._conn_btn.configure(state="normal", text="Connect")
        self._test_btn.configure(state="disabled")
        self._abort_btn.configure(state="disabled")
        self._set_status(f"✗  {msg[:60]}", "#e53935")
        self._on_log(f"[R{self.index + 1}] connect failed: {msg}\n")

    def _disconnect(self) -> None:
        try:
            self.sc.disconnect()
        except Exception:
            pass
        self._conn_btn.configure(text="Connect")
        self._test_btn.configure(state="disabled")
        self._abort_btn.configure(state="disabled")
        self._set_status("○  not connected", "")
        self._on_log(f"[R{self.index + 1}] disconnected\n")
        self._on_config_change()

    # ── abort ────────────────────────────────────────────────────────────────

    def _abort(self) -> None:
        label = f"R{self.index + 1}"
        try:
            self.sc.send_ctrl_x()
            self._on_log(f"[{label}] ⬛ ABORT sent (Ctrl-X)\n")
            self._set_status(
                self._status_lbl.cget("text").split("—")[0].strip() +
                "  — ABORTED (Ctrl-X)",
                "#ff9800",
            )
        except Exception as exc:
            self._on_log(f"[{label}] abort error: {exc}\n")

    # ── test / detect ─────────────────────────────────────────────────────────

    def _run_test(self) -> None:
        if not self.connected:
            return
        self._test_btn.configure(state="disabled")
        port = self._port_var.get()
        self._set_status(f"●  {port}  — testing…", "#aaaaaa")
        self._on_log(f"[R{self.index + 1}] running connection test…\n")
        threading.Thread(target=self._do_detect, daemon=True).start()

    def _do_detect(self) -> None:
        """Detect firmware and machine state.

        Phase 1 — alive probe: polls '?' every second for up to POLL_MAX_S.
        This handles DTR-triggered hardware resets (ESP32 boot takes 2-4 s):
        the first '?' sent while firmware is still booting is silently dropped,
        subsequent polls catch the firmware once it is up.

        Phase 2 — firmware query: once alive, sends '$I' and waits for 'ok'.
        """
        POLL_MAX_S = 6      # max seconds to wait for first ? response
        FW_TIMEOUT_S = 3    # max seconds to wait for $I response

        collected: List[str] = []
        alive_evt = threading.Event()
        ok_evt = threading.Event()

        def _listener(line: str) -> None:
            stripped = line.strip()
            if not stripped:
                return
            collected.append(stripped)
            if stripped.startswith("<"):
                alive_evt.set()           # ? answered → firmware is up
            low = stripped.lower()
            if low == "ok" or low.startswith("error"):
                ok_evt.set()              # $I completed

        self.sc.listeners.append(_listener)
        got_alive = False
        try:
            # Phase 1: poll ? until firmware responds or timeout.
            # alive_evt is cleared BEFORE each send so we only count
            # responses that arrive AFTER our own ? was sent.
            for _ in range(POLL_MAX_S):
                if not self.connected:
                    break
                alive_evt.clear()
                try:
                    self.sc.send_line("?")
                except Exception:
                    break
                if alive_evt.wait(timeout=1.0):
                    got_alive = True
                    break

            # Phase 2: request firmware info
            if got_alive and self.sc.backend_type != "custom":
                ok_evt.clear()
                try:
                    self.sc.send_line("$I")
                    ok_evt.wait(timeout=FW_TIMEOUT_S)
                except Exception:
                    pass
        finally:
            try:
                self.sc.listeners.remove(_listener)
            except ValueError:
                pass

        port = self._port_var.get()
        label = f"R{self.index + 1}"

        if not got_alive:
            status_text = f"●  {port}  ✗ no response ({POLL_MAX_S}s)"
            status_color = "#e53935"   # red — no response
            fw = ""
            state = ""
            log_line = f"[{label}] test FAILED — no response\n"
        else:
            fw = _parse_firmware(collected)
            state = _parse_state(collected)
            low_state = state.lower()

            if low_state.startswith("alarm"):
                status_color = "#ff9800"   # orange — alarm, needs attention
            elif low_state in ("run", "hold", "home", "jog"):
                status_color = "#2196f3"   # blue — active/busy
            else:
                status_color = "#4caf50"   # green — idle / ready

            parts = [p for p in [fw, state] if p]
            detail = "  |  ".join(parts) if parts else "responded"
            status_text = f"●  {port}  ✓  {detail}"
            log_line = (
                f"[{label}] test OK — firmware: {fw or 'n/a'}"
                f"  state: {state or 'n/a'}\n"
            )
            for raw in collected:
                self._status_lbl.after(
                    0, self._on_log, f"[{label}] << {raw}\n"
                )

        # Update type if detected
        if fw and fw != self._saved_type:
            self._saved_type = fw
            self._status_lbl.after(0, self._type_var.set, fw)
            self._status_lbl.after(0, self._on_config_change)

        self._status_lbl.after(0, self._set_status, status_text, status_color)
        self._status_lbl.after(0, self._on_log, log_line)
        self._status_lbl.after(
            0, self._test_btn.configure, {"state": "normal"})

    # ── helpers ───────────────────────────────────────────────────────────────

    def _set_status(self, text: str, color: str) -> None:
        self._status_lbl.configure(text=text, foreground=color or "")

    @property
    def connected(self) -> bool:
        return self.sc.ser is not None and self.sc.ser.is_open


# ── GCodeExecutorApp ──────────────────────────────────────────────────────────

class GCodeExecutorApp:
    """Minimal 4-robot GCode executor window."""

    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        root.title("GCode Executor — Robotrol")
        root.geometry("860x760")
        root.resizable(True, True)

        base = _detect_base_dir()
        self._config_path = os.path.join(base, "configs", "gcode_executor.json")
        self._slot_cfgs = self._load_config()

        self._running = False
        self._stop_event = threading.Event()
        self._save_pending = False

        self._build_ui()
        self._poll_ports()
        root.protocol("WM_DELETE_WINDOW", self._shutdown)

    # ── config I/O ────────────────────────────────────────────────────────────

    def _load_config(self) -> List[Dict]:
        try:
            with open(self._config_path, encoding="utf-8") as fh:
                data = json.load(fh)
            slots = data.get("slots", [])
            # Pad / trim to N_ROBOTS
            while len(slots) < N_ROBOTS:
                slots.append(dict(_DEFAULT_SLOTS[len(slots)]))
            return slots[:N_ROBOTS]
        except (OSError, json.JSONDecodeError):
            return [dict(s) for s in _DEFAULT_SLOTS]

    def _save_config(self) -> None:
        self._save_pending = False
        data = {"slots": [r.slot_config() for r in self._rows]}
        try:
            with open(self._config_path, "w", encoding="utf-8") as fh:
                json.dump(data, fh, indent=2)
        except OSError as exc:
            self._log_append(f"[config] save error: {exc}\n")

    def _schedule_save(self) -> None:
        """Debounce: save 1 s after last change."""
        if self._save_pending:
            return
        self._save_pending = True
        self.root.after(1000, self._save_config)

    # ── UI build ──────────────────────────────────────────────────────────────

    def _build_ui(self) -> None:
        # ── connection grid ──────────────────────────────────────────────────
        conn_frame = ttk.LabelFrame(self.root, text="Connections")
        conn_frame.pack(fill="x", padx=6, pady=(6, 2))

        self._rows: List[_RobotRow] = []
        for i in range(N_ROBOTS):
            row = _RobotRow(
                conn_frame, i,
                slot_cfg=self._slot_cfgs[i],
                on_log=self._log_append,
                on_config_change=self._schedule_save,
            )
            self._rows.append(row)

        btn_row = ttk.Frame(conn_frame)
        btn_row.pack(fill="x", padx=4, pady=(2, 4))
        ttk.Button(btn_row, text="Refresh Ports",
                   command=self._refresh_ports).pack(side="left", padx=(0, 6))
        ttk.Button(btn_row, text="Test All",
                   command=self._test_all).pack(side="left", padx=(0, 6))
        ttk.Button(btn_row, text="⬛ Abort All",
                   command=self._abort_all).pack(side="left")

        # ── GCode editor ─────────────────────────────────────────────────────
        editor_frame = ttk.LabelFrame(self.root, text="GCode")
        editor_frame.pack(fill="both", expand=True, padx=6, pady=2)

        editor_btns = ttk.Frame(editor_frame)
        editor_btns.pack(fill="x", padx=4, pady=(4, 2))
        ttk.Button(editor_btns, text="Load file…",
                   command=self._load_file).pack(side="left", padx=(0, 4))
        ttk.Button(editor_btns, text="Clear",
                   command=self._clear_editor).pack(side="left")

        self._editor = scrolledtext.ScrolledText(editor_frame, height=10,
                                                 font=("Consolas", 9))
        self._editor.pack(fill="both", expand=True, padx=4, pady=(0, 4))

        # ── controls ─────────────────────────────────────────────────────────
        ctrl_frame = ttk.LabelFrame(self.root, text="Execute")
        ctrl_frame.pack(fill="x", padx=6, pady=2)

        ctrl_row = ttk.Frame(ctrl_frame)
        ctrl_row.pack(fill="x", padx=4, pady=4)

        self._exec_btn = ttk.Button(ctrl_row, text="▶  Execute", width=14,
                                    command=self._start_execute)
        self._exec_btn.pack(side="left", padx=(0, 6))

        ttk.Button(ctrl_row, text="■  Stop", width=10,
                   command=self._stop_execute).pack(side="left", padx=(0, 16))

        ttk.Label(ctrl_row, text="Flow:").pack(side="left")
        self._flow_var = tk.StringVar(value="ok-sync")
        ttk.Combobox(ctrl_row, textvariable=self._flow_var,
                     values=["ok-sync", "fire-and-forget"],
                     width=16, state="readonly").pack(side="left", padx=4)

        self._progress_var = tk.StringVar(value="Ready")
        ttk.Label(ctrl_frame, textvariable=self._progress_var,
                  font=("Consolas", 8)).pack(anchor="w", padx=6, pady=(0, 4))

        # ── log ───────────────────────────────────────────────────────────────
        log_frame = ttk.LabelFrame(self.root, text="Log")
        log_frame.pack(fill="both", expand=True, padx=6, pady=(2, 6))

        self._log = scrolledtext.ScrolledText(log_frame, height=10,
                                              font=("Consolas", 8),
                                              state="disabled")
        self._log.pack(fill="both", expand=True, padx=4, pady=4)
        ttk.Button(log_frame, text="Clear log",
                   command=self._clear_log).pack(anchor="e", padx=4, pady=(0, 4))

    # ── port / test / abort helpers ───────────────────────────────────────────

    def _refresh_ports(self) -> None:
        for row in self._rows:
            row.refresh_ports()

    def _poll_ports(self) -> None:
        self._refresh_ports()
        self.root.after(5000, self._poll_ports)

    def _test_all(self) -> None:
        for row in self._rows:
            if row.connected:
                row._run_test()

    def _abort_all(self) -> None:
        for row in self._rows:
            if row.connected:
                row._abort()

    # ── editor helpers ────────────────────────────────────────────────────────

    def _load_file(self) -> None:
        path = filedialog.askopenfilename(
            filetypes=[("GCode files", "*.gcode *.nc *.g *.txt"),
                       ("All files", "*.*")]
        )
        if not path:
            return
        try:
            with open(path, encoding="utf-8", errors="replace") as fh:
                content = fh.read()
        except OSError as exc:
            self._log_append(f"[!] Could not load file: {exc}\n")
            return
        self._editor.delete("1.0", tk.END)
        self._editor.insert("1.0", content)
        self._log_append(f"[file] Loaded: {path}\n")

    def _clear_editor(self) -> None:
        self._editor.delete("1.0", tk.END)

    # ── log helpers ───────────────────────────────────────────────────────────

    def _log_append(self, text: str) -> None:
        self._log.configure(state="normal")
        self._log.insert(tk.END, text)
        self._log.see(tk.END)
        self._log.configure(state="disabled")

    def _clear_log(self) -> None:
        self._log.configure(state="normal")
        self._log.delete("1.0", tk.END)
        self._log.configure(state="disabled")

    # ── execute ───────────────────────────────────────────────────────────────

    def _start_execute(self) -> None:
        if self._running:
            return
        raw = self._editor.get("1.0", tk.END)
        lines = [ln.strip() for ln in raw.splitlines()
                 if ln.strip() and not ln.strip().startswith(";")]
        if not lines:
            self._log_append("[!] Nothing to execute.\n")
            return
        connected = [r for r in self._rows if r.connected]
        if not connected:
            self._log_append("[!] No robots connected.\n")
            return

        self._running = True
        self._stop_event.clear()
        self._exec_btn.configure(state="disabled")
        self._progress_var.set(f"0 / {len(lines)} lines")
        mode = self._flow_var.get()

        threading.Thread(target=self._execute_thread,
                         args=(lines, connected, mode), daemon=True).start()

    def _stop_execute(self) -> None:
        self._stop_event.set()

    def _execute_thread(self, lines: List[str],
                        connected: List[_RobotRow], mode: str) -> None:
        primary = connected[0]
        secondaries = connected[1:]
        ok_event = threading.Event()

        def _r1_listener(line: str) -> None:
            self.root.after(
                0, self._log_append,
                f"[R{primary.index + 1}] << {line}\n"
            )
            if line.strip().lower().startswith("ok"):
                ok_event.set()

        primary.sc.listeners.append(_r1_listener)
        try:
            for i, cmd in enumerate(lines):
                if self._stop_event.is_set():
                    self.root.after(0, self._log_append,
                                    "[stop] Execution stopped.\n")
                    break

                self.root.after(0, self._log_append, f"[>>] {cmd}\n")
                self.root.after(0, self._progress_var.set,
                                f"{i + 1} / {len(lines)}: {cmd[:50]}")

                if primary.connected:
                    try:
                        primary.sc.send_line(cmd)
                    except Exception as exc:
                        self.root.after(
                            0, self._log_append,
                            f"[R{primary.index + 1}] send error: {exc}\n"
                        )

                for row in secondaries:
                    if row.connected:
                        try:
                            row.sc.send_line(cmd)
                        except Exception as exc:
                            self.root.after(
                                0, self._log_append,
                                f"[R{row.index + 1}] send error: {exc}\n"
                            )

                if mode == "ok-sync":
                    ok_event.clear()
                    got_ok = ok_event.wait(timeout=30.0)
                    if not got_ok and not self._stop_event.is_set():
                        self.root.after(0, self._log_append,
                                        f"[!] Timeout on line {i + 1}, continuing\n")
            else:
                self.root.after(0, self._progress_var.set,
                                f"Done — {len(lines)} lines sent")
                self.root.after(0, self._log_append, "[done] All lines sent.\n")
        finally:
            try:
                primary.sc.listeners.remove(_r1_listener)
            except ValueError:
                pass
            self.root.after(0, self._on_execute_done)

    def _on_execute_done(self) -> None:
        self._running = False
        self._exec_btn.configure(state="normal")

    # ── shutdown ──────────────────────────────────────────────────────────────

    def _shutdown(self) -> None:
        self._stop_event.set()
        self._save_config()
        for row in self._rows:
            try:
                row.sc.disconnect()
            except Exception:
                pass
        self.root.destroy()
