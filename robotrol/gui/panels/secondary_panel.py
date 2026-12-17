"""
Robotrol v7.5 — SecondaryRobotsPanel.

Compact horizontal strip for connecting R2, R3, R4 in broadcast mode.
Commands from the queue, gamepad, and all tabs go to all connected robots.
Only R1's responses update the GUI state.
"""
from __future__ import annotations

import logging
import threading
import tkinter as tk
from tkinter import ttk
from typing import TYPE_CHECKING, List, Optional

if TYPE_CHECKING:
    from robotrol.gui.app import RobotrolApp

logger = logging.getLogger(__name__)

_N = 3  # R2, R3, R4


class SecondaryRobotsPanel(ttk.Frame):
    """Horizontal strip with port-select + connect controls for R2, R3, R4."""

    def __init__(self, parent: tk.Widget, app: "RobotrolApp") -> None:
        super().__init__(parent, relief="groove", padding=(4, 2))
        self.app = app

        self._port_vars: List[tk.StringVar] = []
        self._backend_vars: List[tk.StringVar] = []
        self._status_vars: List[tk.StringVar] = []
        self._connect_btns: List[ttk.Button] = []
        self._port_cbs: List[ttk.Combobox] = []
        self._status_lbls: List[ttk.Label] = []

        ttk.Label(self, text="Broadcast:", font=("Segoe UI", 8, "bold")).pack(
            side="left", padx=(0, 8)
        )

        for i in range(_N):
            self._build_slot(i)

        self.after(200, self._refresh_all_ports)

    def _build_slot(self, i: int) -> None:
        frm = ttk.Frame(self)
        frm.pack(side="left", padx=(0, 12))

        ttk.Label(frm, text=f"R{i + 2}:").pack(side="left", padx=(0, 2))

        pv = tk.StringVar()
        self._port_vars.append(pv)
        cb = ttk.Combobox(frm, textvariable=pv, width=7)
        cb.pack(side="left", padx=(0, 2))
        cb.bind("<Button-1>", lambda _e, idx=i: self._refresh_ports(idx))
        self._port_cbs.append(cb)

        bv = tk.StringVar(value="fluidnc")
        self._backend_vars.append(bv)
        ttk.Combobox(
            frm, textvariable=bv,
            values=["fluidnc", "grbl", "custom"],
            width=6, state="readonly",
        ).pack(side="left", padx=(0, 2))

        btn = ttk.Button(frm, text="Connect", width=9,
                         command=lambda idx=i: self._toggle(idx))
        btn.pack(side="left", padx=(0, 3))
        self._connect_btns.append(btn)

        sv = tk.StringVar(value="○")
        self._status_vars.append(sv)
        lbl = ttk.Label(frm, textvariable=sv, foreground="#888", width=2,
                        font=("Segoe UI", 9))
        lbl.pack(side="left")
        self._status_lbls.append(lbl)

    # ── Port list ─────────────────────────────────────────────────────────────

    def _refresh_all_ports(self) -> None:
        for i in range(_N):
            self._refresh_ports(i)

    def _refresh_ports(self, slot: int) -> None:
        try:
            ports = self.app.serial.list_ports()
            self._port_cbs[slot]["values"] = ports
        except Exception:
            pass

    # ── Connect / disconnect ──────────────────────────────────────────────────

    def _toggle(self, slot: int) -> None:
        bm = self.app.broadcast_mgr
        sc = bm._secondaries[slot]
        if sc is not None and sc.ser is not None:
            try:
                bm.disconnect_secondary(slot)
            except Exception as exc:
                logger.warning("R%d disconnect: %s", slot + 2, exc)
            self._connect_btns[slot].configure(text="Connect")
            self._set_status(slot, "○", "#888")
        else:
            port = self._port_vars[slot].get().strip()
            if not port:
                return
            backend = self._backend_vars[slot].get() or "fluidnc"
            self._connect_btns[slot].configure(text="Connecting…", state="disabled")
            threading.Thread(
                target=self._connect_worker, args=(slot, port, backend), daemon=True
            ).start()

    def _connect_worker(self, slot: int, port: str, backend: str) -> None:
        try:
            self.app.broadcast_mgr.connect_secondary(slot, port, backend)
            self.after(0, self._on_done, slot, None)
        except Exception as exc:
            self.after(0, self._on_done, slot, exc)

    def _on_done(self, slot: int, exc: Optional[Exception]) -> None:
        if exc is None:
            self._connect_btns[slot].configure(text="Disconnect", state="normal")
            self._set_status(slot, "●", "#4caf50")
        else:
            self._connect_btns[slot].configure(text="Connect", state="normal")
            self._set_status(slot, "✗", "#f44336")
            logger.warning("Secondary R%d failed: %s", slot + 2, exc)

    def _set_status(self, slot: int, text: str, color: str) -> None:
        self._status_vars[slot].set(text)
        try:
            self._status_lbls[slot].configure(foreground=color)
        except Exception:
            pass
