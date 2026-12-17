"""
Robotrol v2.0 — ToolbarFrame.

Extracted from Robotrol_FluidNC_v7_3.py (lines 649-785).
Top toolbar with port/baud selection, connect/disconnect, profile
dropdown, backend selector, and theme toggle.
"""

from __future__ import annotations

import threading
import tkinter as tk
from tkinter import ttk
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    pass  # app protocol would go here


# ── Firmware detection helpers ─────────────────────────────────────────────────

def _parse_fw(lines: list) -> str:
    for line in lines:
        if "FluidNC" in line:
            try:
                return "FluidNC" + line.split("FluidNC")[1].split("]")[0].strip()
            except IndexError:
                return "FluidNC"
        if "[VER:" in line:
            try:
                return "GRBL " + line.split("[VER:")[1].split(":")[0]
            except IndexError:
                return "GRBL"
    return ""


def _parse_state(lines: list) -> str:
    for line in lines:
        if line.startswith("<"):
            return line.lstrip("<").split("|")[0]
    return ""

# ── Defaults ──────────────────────────────────────────────────────────────────

BAUD_RATES = [115200, 230400, 460800, 921600]
DEFAULT_BAUD = 115200

BACKENDS = ["FluidNC", "GRBL", "Custom"]
_BACKEND_MAP = {"FluidNC": "fluidnc", "GRBL": "grbl", "Custom": "custom"}


class ToolbarFrame(ttk.Frame):
    """Horizontal toolbar for serial connection and application settings.

    Parameters
    ----------
    parent : tk.Widget
        Parent container (usually the root window).
    app : object
        Main application coordinator.  Expected attributes/methods:
        - ``app.serial_client``   — SerialClient with connect/disconnect/list_ports
        - ``app.theme``           — ThemeManager with toggle()
        - ``app.profile_mgr``    — profile manager (load_profile, PROFILE_FILES)
        - ``app.apply_profile(name)`` — apply a named profile
        - ``app.on_connected()`` / ``app.on_disconnected()`` — optional callbacks
    """

    def __init__(self, parent: tk.Widget, app: object) -> None:
        super().__init__(parent)
        self.app = app

        self._build_widgets()
        self.refresh_ports()

    # ── Widget construction ───────────────────────────────────────────────

    def _build_widgets(self) -> None:
        """Create all toolbar widgets."""
        # --- Port selection ---
        ttk.Label(self, text="Port:").pack(side=tk.LEFT, padx=(4, 2))
        self.combo_ports = ttk.Combobox(self, width=18, state="readonly")
        self.combo_ports.pack(side=tk.LEFT, padx=(0, 10))

        # --- Baud rate ---
        ttk.Label(self, text="Baud:").pack(side=tk.LEFT, padx=(0, 2))
        self.combo_baud = ttk.Combobox(
            self, width=10, state="readonly",
            values=BAUD_RATES,
        )
        self.combo_baud.set(DEFAULT_BAUD)
        self.combo_baud.pack(side=tk.LEFT, padx=(0, 10))

        # --- Backend selection ---
        ttk.Label(self, text="Backend:").pack(side=tk.LEFT, padx=(0, 2))
        self.combo_backend = ttk.Combobox(
            self, width=10, state="readonly",
            values=BACKENDS,
        )
        self.combo_backend.set("FluidNC")
        self.combo_backend.pack(side=tk.LEFT, padx=(0, 10))

        # --- Action buttons ---
        ttk.Button(self, text="Refresh", width=8,
                   command=self.refresh_ports).pack(side=tk.LEFT, padx=2)
        ttk.Button(self, text="Connect",
                   command=self._on_connect).pack(side=tk.LEFT, padx=2)
        ttk.Button(self, text="Disconnect",
                   command=self._on_disconnect).pack(side=tk.LEFT, padx=2)
        ttk.Button(self, text="Theme", width=12,
                   command=self._on_toggle_theme).pack(side=tk.LEFT, padx=4)

        # --- Profile dropdown ---
        ttk.Label(self, text="Config:").pack(side=tk.LEFT, padx=(4, 2))
        self._profile_var = tk.StringVar()
        self.combo_profile = ttk.Combobox(
            self, width=10, state="readonly",
            textvariable=self._profile_var,
        )
        self.combo_profile.pack(side=tk.LEFT, padx=(0, 6))
        self.combo_profile.bind("<<ComboboxSelected>>", self._on_profile_select)

        # --- Connection status label (right-aligned) ---
        self.conn_label = ttk.Label(
            self, text="Disconnected",
            foreground="#b71c1c", width=14, anchor="e",
        )
        self.conn_label.pack(side=tk.RIGHT, padx=8)

        # --- Firmware / type label (right-aligned, filled after detection) ---
        self._fw_var = tk.StringVar(value="")
        self._fw_label = tk.Label(
            self, textvariable=self._fw_var,
            font=("Consolas", 8), anchor="e", width=28,
        )
        self._fw_label.pack(side=tk.RIGHT, padx=(0, 2))

        # --- Gamepad-mode label (right-aligned, mirrors v7.3 _gp_mode_lbl) ---
        self.gp_mode_var = tk.StringVar(value="GP: Normal")
        self.gp_mode_label = tk.Label(
            self, textvariable=self.gp_mode_var,
            bg="#455a64", fg="white", padx=7, pady=2,
            font=("", 8, "bold"), relief="flat", cursor="hand2",
        )
        self.gp_mode_label.pack(side=tk.RIGHT, padx=(2, 4))

    # ── Public helpers ────────────────────────────────────────────────────

    def refresh_ports(self) -> None:
        """Scan serial ports and populate the port combobox."""
        try:
            ports = self.app.serial_client.list_ports()
        except AttributeError:
            ports = []
        self.combo_ports["values"] = ports
        if ports:
            self.combo_ports.set(ports[0])
        print("[INFO] Ports refreshed:", ports)

    def set_profile_list(self, names: list[str], current: str = "") -> None:
        """Populate the profile dropdown with *names* and optionally select *current*."""
        self.combo_profile["values"] = names
        if current:
            self._profile_var.set(current)

    def set_connected(self, connected: bool) -> None:
        """Update the connection status label."""
        if connected:
            self.conn_label.configure(text="Connected", foreground="#2e7d32")
            self._fw_var.set("detecting…")
            self._fw_label.configure(foreground="#aaaaaa")
        else:
            self.conn_label.configure(text="Disconnected", foreground="#b71c1c")
            self._fw_var.set("")

    # ── Callbacks ─────────────────────────────────────────────────────────

    def _on_connect(self) -> None:
        """Connect to the selected serial port."""
        port = self.combo_ports.get().strip()
        if not port:
            print("[WARN] No port selected")
            return

        baud = int(self.combo_baud.get())
        backend_key = _BACKEND_MAP.get(self.combo_backend.get(), "fluidnc")

        # Opening a COM port can block for seconds (flaky USB / driver), so
        # do it off the GUI thread and finish in _on_connect_done().
        if getattr(self, "_connecting", False):
            return
        self._connecting = True
        self.conn_label.configure(text="Connecting…", foreground="#aaaaaa")

        def _work():
            exc = None
            try:
                self.app.serial_client.set_backend(backend_key)
                self.app.serial_client.connect(port, baud)
            except (OSError, ValueError) as e:  # SerialException is an OSError
                exc = e
            try:
                self.after(0, self._on_connect_done, port, baud, backend_key, exc)
            except (tk.TclError, RuntimeError):
                pass  # window already closed

        threading.Thread(target=_work, daemon=True).start()

    def _on_connect_done(self, port, baud, backend_key, exc) -> None:
        self._connecting = False
        if exc is not None:
            self.set_connected(False)
            print(f"[ERROR] Connect: {exc}")
            return
        try:
            self.set_connected(True)
            print(f"[INFO] Connected to {port} @ {baud} Backend={backend_key}")

            # Notify app if callback exists
            if hasattr(self.app, "on_connected"):
                self.app.on_connected()

            # Firmware/type detection in background
            sc = self.app.serial_client
            threading.Thread(
                target=self._detect_firmware, args=(sc,), daemon=True
            ).start()
        except (OSError, ValueError) as exc:
            self.set_connected(False)
            print(f"[ERROR] Connect: {exc}")

    def _detect_firmware(self, sc) -> None:
        """Background: poll ? for up to 6 s, then query $I for firmware info."""
        POLL_MAX = 6
        FW_TIMEOUT = 3.0

        collected: list = []
        alive_evt = threading.Event()
        ok_evt = threading.Event()

        def _listener(line: str) -> None:
            s = line.strip()
            if not s:
                return
            collected.append(s)
            if s.startswith("<"):
                alive_evt.set()
            low = s.lower()
            if low == "ok" or low.startswith("error"):
                ok_evt.set()

        sc.listeners.append(_listener)
        got_alive = False
        try:
            for _ in range(POLL_MAX):
                if sc.ser is None or not sc.ser.is_open:
                    break
                alive_evt.clear()
                try:
                    sc.send_line("?")
                except Exception:
                    break
                if alive_evt.wait(timeout=1.0):
                    got_alive = True
                    break

            if got_alive and getattr(sc, "backend_type", "") != "custom":
                ok_evt.clear()
                try:
                    sc.send_line("$I")
                    ok_evt.wait(timeout=FW_TIMEOUT)
                except Exception:
                    pass
        finally:
            try:
                sc.listeners.remove(_listener)
            except ValueError:
                pass

        fw = _parse_fw(collected)
        state = _parse_state(collected)

        if not got_alive:
            text = "no response"
            color = "#ff9800"
        else:
            low_state = state.lower()
            parts = [p for p in [fw, state] if p]
            text = "  |  ".join(parts) if parts else "responded"
            if low_state.startswith("alarm"):
                color = "#ff9800"
            elif low_state in ("run", "hold", "home", "jog"):
                color = "#2196f3"
            else:
                color = "#4caf50"

        self._fw_label.after(0, self._fw_var.set, text)
        self._fw_label.after(0, self._fw_label.configure, {"foreground": color})

    def _on_disconnect(self) -> None:
        """Disconnect from the serial port."""
        try:
            self.app.serial_client.disconnect()
            self.set_connected(False)
            print("[INFO] Disconnected")

            if hasattr(self.app, "on_disconnected"):
                self.app.on_disconnected()
        except OSError as exc:
            print(f"[ERROR] Disconnect: {exc}")

    def _on_toggle_theme(self) -> None:
        """Toggle between dark and light theme."""
        try:
            self.app.theme.toggle()
        except AttributeError:
            print("[WARN] No theme manager available on app")

    def _on_profile_select(self, _event: tk.Event | None = None) -> None:
        """Handle profile combobox selection."""
        name = self._profile_var.get().strip()
        if not name:
            return
        try:
            self.app.apply_profile(name)
        except (AttributeError, KeyError, ValueError) as exc:
            print(f"[WARN] Profile switch failed: {exc}")
