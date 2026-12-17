"""
Robotrol v2.0 — MultiGamepadTab.

Per-panel gamepad control tab for multi-robot mode.
Shows active status, activate/deactivate button, speed slider,
speed mode selector, and GP mode cycle buttons.

Does NOT start its own gamepad thread — routing is handled by
MultiRobotApp's shared GamepadCoordinator.
"""
from __future__ import annotations

import tkinter as tk
from tkinter import ttk
from typing import Any


_SPEED_MODES = {
    "Slow":   0.4,
    "Normal": 1.0,
    "Fast":   2.0,
}

_GP_MODES = ["Normal", "Fixed/Tool", "Fixed/Point"]
_GP_MODE_COLORS = ["#455a64", "#1565c0", "#6a1b9a"]


class MultiGamepadTab(ttk.Frame):
    """Gamepad status and control for one robot panel.

    Does not own a gamepad thread — the shared thread in MultiRobotApp
    is routed here when this robot is active.
    """

    def __init__(self, parent: tk.Widget, app: Any) -> None:
        super().__init__(parent)
        self.app = app
        self._build_ui()
        self._poll_status()

    def _build_ui(self) -> None:
        # ── Activation status ────────────────────────────────────────────
        status_frm = ttk.LabelFrame(self, text="Gamepad Status")
        status_frm.pack(fill="x", padx=6, pady=(6, 4))

        self._active_lbl = tk.Label(
            status_frm,
            text="○  Inactive",
            font=("Segoe UI", 12, "bold"),
            bg="#444444", fg="white",
            padx=10, pady=6,
            relief="groove",
        )
        self._active_lbl.pack(fill="x", padx=6, pady=6)

        self._activate_btn = ttk.Button(
            status_frm, text="Toggle Gamepad (add/remove this Robot)",
            command=self._activate,
        )
        self._activate_btn.pack(fill="x", padx=6, pady=(0, 6))

        # ── Speed ────────────────────────────────────────────────────────
        spd_frm = ttk.LabelFrame(self, text="Speed  (shared with header slider)")
        spd_frm.pack(fill="x", padx=6, pady=4)

        slider_row = ttk.Frame(spd_frm)
        slider_row.pack(fill="x", padx=6, pady=4)
        ttk.Label(slider_row, text="0").pack(side="left")
        ttk.Scale(
            slider_row, from_=0, to=1000, orient="horizontal",
            variable=self.app.speed_val,
        ).pack(side="left", fill="x", expand=True, padx=4)
        ttk.Label(slider_row, text="1000").pack(side="left")

        self._speed_val_lbl = ttk.Label(spd_frm, text="500")
        self._speed_val_lbl.pack(anchor="center", pady=(0, 4))

        mode_row = ttk.Frame(spd_frm)
        mode_row.pack(fill="x", padx=6, pady=(0, 6))
        for label, factor in _SPEED_MODES.items():
            ttk.Button(
                mode_row,
                text=f"{label} ({factor}×)",
                command=lambda f=factor, l=label: self._set_speed_mode(f, l),
                width=12,
            ).pack(side="left", padx=2)

        # ── Gamepad mode cycle ────────────────────────────────────────────
        gp_frm = ttk.LabelFrame(self, text="Gamepad Mode  (RT cycles)")
        gp_frm.pack(fill="x", padx=6, pady=4)

        self._gp_mode_btns = []
        btn_row = ttk.Frame(gp_frm)
        btn_row.pack(fill="x", padx=6, pady=6)
        for i, label in enumerate(_GP_MODES):
            btn = ttk.Button(
                btn_row, text=label,
                command=lambda n=i: self.app.set_gamepad_mode_cycle(n),
                width=12,
            )
            btn.pack(side="left", padx=2)
            self._gp_mode_btns.append(btn)

        self._gp_mode_lbl = tk.Label(
            gp_frm, text="Mode: Normal",
            font=("Segoe UI", 9, "bold"),
            bg=_GP_MODE_COLORS[0], fg="white",
            padx=8, pady=4, relief="groove",
        )
        self._gp_mode_lbl.pack(fill="x", padx=6, pady=(0, 6))

        # ── Info ─────────────────────────────────────────────────────────
        info_frm = ttk.LabelFrame(self, text="Info")
        info_frm.pack(fill="x", padx=6, pady=4)
        ttk.Label(
            info_frm,
            text=(
                "Gamepad config (axis params, button actions)\n"
                "→ use Single-Robot mode or toolbar Gamepad Config button."
            ),
            foreground="#888888",
            justify="left",
        ).pack(padx=8, pady=6, anchor="w")

    # ──────────────────────────────────────────────────────────────────────
    #  Controls
    # ──────────────────────────────────────────────────────────────────────

    def _activate(self) -> None:
        cb = getattr(self.app, "_on_gamepad_activate_cb", None)
        if callable(cb):
            cb(self.app.slot)

    def _set_speed_mode(self, factor: float, label: str) -> None:
        # Scale speed_val by the mode factor relative to 500 mid-point
        # (just set it to the canonical value for that mode)
        canonical = {0.4: 200.0, 1.0: 500.0, 2.0: 1000.0}
        val = canonical.get(factor, 500.0)
        try:
            self.app.speed_val.set(val)
        except Exception:
            pass

    # ──────────────────────────────────────────────────────────────────────
    #  Status poll (every 250ms)
    # ──────────────────────────────────────────────────────────────────────

    def _poll_status(self) -> None:
        try:
            active = getattr(self.app, "_gamepad_active", False)
            if active:
                self._active_lbl.configure(text="●  Active (Gamepad linked)", bg="#1b5e20")
            else:
                self._active_lbl.configure(text="○  Not linked", bg="#444444")

            # Speed label
            spd = self.app.speed_val.get()
            self._speed_val_lbl.configure(text=f"{spd:.0f}")

            # GP mode
            mode_n = self.app.gamepad_mode_cycle.get()
            if 0 <= mode_n < len(_GP_MODES):
                self._gp_mode_lbl.configure(
                    text=f"Mode: {_GP_MODES[mode_n]}",
                    bg=_GP_MODE_COLORS[mode_n],
                )
        except Exception:
            pass
        self.after(250, self._poll_status)
