# ============================================================
#  gamepad_block_full_v3_6.py - New GUI + Button mapping
# ============================================================
# Requirements / integration:
# - call attach_gamepad_tab(tab_gamepad, client, execute_app)
# - client.send_line(...) available
# - execute_app.speed_val (0..1000) available
# - execute_app.on_gamepad_trigger(name, payload) available (for actions)
#
# Features:
# - GUI layout: log at top (5 lines), below 3 side-by-side columns:
#   (left)   parameter table (tabs slow/normal/fast) + button actions
#   (middle) start/stop + save/reload/defaults
#   (right)  speed-mode buttons + colored active mode status
# - 3 speed modes (slow/normal/fast) with separate per-axis params (X,Y,Z,A,B,C)
# - JSON presets: gamepad_config.json (loaded/saved, incl. current_mode)
# - Jog mapping:
#     * X,Y via axes 0/1 (left stick)
#     * Z via axis 3 (right stick vertical)
#     * B (roll) via axis 2 (right stick horizontal)
#     * A (yaw) via LB/RB (buttons 4/5) as discrete jog
#     * C (aux) via D-pad left/right as fine jog
#     * Fixed TCP mode: right stick horizontal turns the tool steplessly
#       about its own axis (TCP position and tool axis stay)
#     * Fixed TCP mode, LB held: left stick up/down = tilt, left/right = yaw
#       about the TCP (tool or world axes, Fixed TCP tab); right stick
#       vertical (Z) locked unless "Lock Z while LB held" is off
#     * Fixed TCP mode, RB held: slow motion (x0.1) for all of the above
#     * Gripper via buttons 0/1 -> M3 S[0..1000], step = step*C*1000, debounce 0.25s
#     * Fine gripper via buttons 2/3 (X/Y) -> smaller steps
# - Configurable actions (free buttons only):
#     * BACK  (button 6)
#     * START (button 7)
#     * D-pad UP
#     * D-pad DOWN
#   Available actions:
#     - none
#     - add_current_pose_to_queue
#     - preview_queue_sequence
#     - execute_queue_sequence
#     - set_tcp_as_kinematics_ref
#     - solve_and_run_tcp_sequence
#     - goto_home
#     - goto_zero
#     - tbd_1, tbd_2, tbd_3
#
# - Feedrate: main speed slider (incl. Low/Mid/High) * speed_mode_factor (0.4/1.0/2.0)
# - Clean start/stop thread behavior
# ============================================================

import os
import sys
import math
import json
import time
import subprocess
import threading
import tkinter as tk
from tkinter import ttk

from robotrol.gui.gamepad_input import GamepadInput
from robotrol.gui.speed import slider_feed, speed_ratio

CONFIG_PATH = "gamepad_config.json"

SPEED_MODES = {"slow": 0.4, "normal": 1.0, "fast": 2.0}
SLOW_FACTOR = 0.1   # LT half press, and RB held in Fixed TCP mode
AXES = ["X", "Y", "Z", "A", "B", "C"]  # C = aux / fine jog + gripper step

# Assignable buttons (only buttons not used by axes/gripper)
BUTTON_ACTION_KEYS = ["back", "start", "dpad_up", "dpad_down"]

# Available actions (shown in dropdown and persisted)
ACTION_CHOICES = [
    "none",
    "add_current_pose_to_queue",
    "preview_queue_sequence",
    "execute_queue_sequence",
    "pose_to_mask_and_generate",
    "set_tcp_as_kinematics_ref",
    "solve_and_run_tcp_sequence",
    "goto_home",
    "goto_zero",
    "tbd_1",
    "tbd_2",
    "tbd_3",
]

# Default button assignments
DEFAULT_BUTTON_ACTIONS = {
    "back": "pose_to_mask_and_generate",
    "start": "solve_and_run_tcp_sequence",
    "dpad_up": "add_current_pose_to_queue",
    "dpad_down": "none",
}


def DEFAULT_AXIS():
    return {"step": 0.5, "alpha": 0.25, "deadzone": 0.35, "speed_scale": 1.0, "invert": 1}


def _rpy_to_R(roll_deg, pitch_deg, yaw_deg):
    yaw_r = math.radians(yaw_deg)
    pitch_r = math.radians(pitch_deg)
    roll_r = math.radians(roll_deg)

    cy, sy = math.cos(yaw_r), math.sin(yaw_r)
    cp, sp = math.cos(pitch_r), math.sin(pitch_r)
    cr, sr = math.cos(roll_r), math.sin(roll_r)

    # R = Rz(yaw) * Ry(pitch) * Rx(roll)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]

# --------------------------------------------
# UI: Config table with tabs per speed mode + button actions
# --------------------------------------------
class GamepadConfigUI(ttk.Frame):
    def __init__(self, master, config_provider=None):
        super().__init__(master)
        self.pack(fill=tk.BOTH, expand=True)
        self.config_provider = config_provider
        # Data structure per mode
        self.modes = {m: {ax: DEFAULT_AXIS().copy() for ax in AXES} for m in SPEED_MODES}
        self.current_mode = tk.StringVar(value="normal")
        self.entries = {m: {} for m in SPEED_MODES}      # entries[mode][ax][key] -> tk.StringVar
        self.invert_vars = {m: {} for m in SPEED_MODES}  # invert_vars[mode][ax] -> tk.BooleanVar

        # Button-Aktionen (BACK/START/D-Pad Up/Down)
        self.button_actions = DEFAULT_BUTTON_ACTIONS.copy()
        self.button_action_vars = {}  # key -> StringVar

        self._load_config()
        self._build_ui()

    def _build_ui(self):
        title = ttk.Label(self, text=" Gamepad-Parameter", font=("Segoe UI", 11, "bold"))
        title.pack(anchor="w", pady=(0, 6))

        # Tabs slow/normal/fast
        self.nb = ttk.Notebook(self)
        self.nb.pack(fill=tk.BOTH, expand=True)

        for mode in SPEED_MODES:
            frm = ttk.Frame(self.nb)
            self.nb.add(frm, text=f"{mode.capitalize()} ({SPEED_MODES[mode]})")
            self._build_table(frm, mode)

        # set current_mode on tab change
        def on_tab_changed(event=None):
            idx = self.nb.index(self.nb.select())
            m = list(SPEED_MODES.keys())[idx]
            self.current_mode.set(m)

        self.nb.bind("<<NotebookTabChanged>>", on_tab_changed)

        # set correctly on init
        try:
            wanted = list(SPEED_MODES.keys()).index(self.current_mode.get())
            self.nb.select(wanted)
        except Exception:
            pass

        # --- Button action mapping directly below tabs ---
        self._build_button_mapping(self)

    def _build_table(self, parent, mode):
        # Header
        head = ttk.Frame(parent)
        head.pack(fill=tk.X, padx=4)
        for name, w in zip(["Axis", "Step", "Alpha", "Deadzone", "Speed", "Invert"], [6, 8, 8, 9, 8, 8]):
            ttk.Label(head, text=name, width=w, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=3)

        body = ttk.Frame(parent)
        body.pack(fill=tk.BOTH, expand=True, padx=4, pady=(2, 6))
        self.entries[mode] = {}
        self.invert_vars[mode] = {}

        for ax, vals in self.modes[mode].items():
            row = ttk.Frame(body)
            row.pack(fill=tk.X, pady=1)
            ttk.Label(row, text=ax, width=6).pack(side=tk.LEFT, padx=3)
            self.entries[mode][ax] = {}
            for key, w in zip(["step", "alpha", "deadzone", "speed_scale"], [8, 8, 9, 8]):
                var = tk.StringVar(value=f"{float(vals[key]):.3f}")
                ttk.Entry(row, textvariable=var, width=w, justify="center").pack(side=tk.LEFT, padx=3)
                self.entries[mode][ax][key] = var
            inv_var = tk.BooleanVar(value=(vals["invert"] == -1))
            ttk.Checkbutton(row, variable=inv_var).pack(side=tk.LEFT, padx=6)
            self.invert_vars[mode][ax] = inv_var

    def _build_button_mapping(self, parent):
        frm = ttk.LabelFrame(parent, text="Button Aktionen (frei belegbar)")
        frm.pack(fill=tk.X, padx=4, pady=(8, 4))

        nice_names = {
            "back": "BACK (Button 6)",
            "start": "START (Button 7)",
            "dpad_up": "D-Pad ",
            "dpad_down": "D-Pad ",
        }

        for key in BUTTON_ACTION_KEYS:
            row = ttk.Frame(frm)
            row.pack(fill=tk.X, pady=2)
            lbl_txt = nice_names.get(key, key)
            ttk.Label(row, text=lbl_txt, width=18).pack(side=tk.LEFT, padx=3)
            var = tk.StringVar(value=self.button_actions.get(key, "none"))
            cb = ttk.Combobox(row, textvariable=var, state="readonly", width=32)
            cb["values"] = ACTION_CHOICES
            cb.pack(side=tk.LEFT, padx=4)
            self.button_action_vars[key] = var

    # ---- Datei-Handling ----
    def _load_config(self):
        try:
            data = None
            if self.config_provider and hasattr(self.config_provider, "get_gamepad_config"):
                try:
                    data = self.config_provider.get_gamepad_config()
                except Exception:
                    data = None
            if not isinstance(data, dict) or not data:
                if os.path.exists(CONFIG_PATH):
                    with open(CONFIG_PATH, "r", encoding="utf-8") as f:
                        data = json.load(f)
            if isinstance(data, dict) and data:
                # Achs-Parameter
                for m in SPEED_MODES:
                    for ax, vals in data.get("modes", {}).get(m, {}).items():
                        if ax in self.modes[m]:
                            self.modes[m][ax].update(vals)
                # aktueller Mode
                if "current_mode" in data and data["current_mode"] in SPEED_MODES:
                    self.current_mode.set(data["current_mode"])
                # Button-Aktionen
                ba = data.get("button_actions", {})
                for k, v in ba.items():
                    if k in self.button_actions and v in ACTION_CHOICES:
                        self.button_actions[k] = v
        except Exception as e:
            print(" Load error:", e)

    def save_config(self):
        try:
            # GUI -> data structure: axes
            for m in SPEED_MODES:
                for ax in AXES:
                    for k, var in self.entries[m][ax].items():
                        self.modes[m][ax][k] = float(var.get())
                    self.modes[m][ax]["invert"] = -1 if self.invert_vars[m][ax].get() else 1

            # Pull button actions from GUI
            btn_actions = {}
            for key, var in self.button_action_vars.items():
                val = var.get()
                if val not in ACTION_CHOICES:
                    val = "none"
                btn_actions[key] = val
                self.button_actions[key] = val

            data = {
                "modes": self.modes,
                "current_mode": self.current_mode.get(),
                "button_actions": btn_actions,
            }
            if self.config_provider and hasattr(self.config_provider, "save_gamepad_config"):
                try:
                    ok, msg = self.config_provider.save_gamepad_config(data)
                    return bool(ok), msg
                except Exception as e:
                    return False, f"Save error: {e}"
            with open(CONFIG_PATH, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2)
            return True, f"Config saved -> {CONFIG_PATH}"
        except Exception as e:
            return False, f"Save error: {e}"

    def reload_into_ui(self):
        # Datei  Struktur  Variablen
        self._load_config()

        # Push axis values back into the UI
        for m in SPEED_MODES:
            for ax in AXES:
                for k in ["step", "alpha", "deadzone", "speed_scale"]:
                    self.entries[m][ax][k].set(self.modes[m][ax][k])
                self.invert_vars[m][ax].set(self.modes[m][ax]["invert"] == -1)

        # Push button actions back into the UI
        for key, var in self.button_action_vars.items():
            var.set(self.button_actions.get(key, "none"))

        # select matching tab
        try:
            idx = list(SPEED_MODES.keys()).index(self.current_mode.get())
            self.nb.select(idx)
        except Exception:
            pass
        return True, "Config reloaded."

    def reset_defaults(self):
        # Axis defaults
        for m in SPEED_MODES:
            for ax in AXES:
                vals = DEFAULT_AXIS()
                for k in ["step", "alpha", "deadzone", "speed_scale"]:
                    self.entries[m][ax][k].set(vals[k])
                    self.modes[m][ax][k] = vals[k]
                self.invert_vars[m][ax].set(False)
                self.modes[m][ax]["invert"] = 1

        # Button-Defaults
        for key in BUTTON_ACTION_KEYS:
            default_val = DEFAULT_BUTTON_ACTIONS.get(key, "none")
            self.button_actions[key] = default_val
            if key in self.button_action_vars:
                self.button_action_vars[key].set(default_val)

        self.current_mode.set("normal")
        try:
            self.nb.select(list(SPEED_MODES.keys()).index("normal"))
        except Exception:
            pass
        return True, "Defaults restored."

    # ---- Laufzeit-Zugriff ----
    def get_params(self):
        m = self.current_mode.get()
        params = {}
        for ax, d in self.entries[m].items():
            params[ax] = {k: float(v.get()) for k, v in d.items()}
            params[ax]["invert"] = -1 if self.invert_vars[m][ax].get() else 1
        return params

    def get_speed_factor(self):
        return SPEED_MODES[self.current_mode.get()]

    def get_button_actions(self):
        acts = {}
        for key, var in self.button_action_vars.items():
            val = var.get()
            if val not in ACTION_CHOICES:
                val = "none"
            acts[key] = val
        return acts


# --------------------------------------------
# Attach in Tab + Thread/Loop
# --------------------------------------------
def attach_gamepad_tab(tab_gamepad, client, execute_app):
    # ------- Layout: Log oben -------
    log_box = tk.Text(tab_gamepad, height=5)
    log_box.pack(fill=tk.X, padx=10, pady=(8, 6))

    def log(msg: str):
        # Must be thread-safe: gamepad_loop runs in a background thread.
        def _insert(m=msg):
            try:
                log_box.insert(tk.END, m + "\n")
                log_box.see(tk.END)
            except Exception:
                pass
        try:
            log_box.after(0, _insert)
        except Exception:
            pass

    # ------- Hauptzeile: 3 Spalten -------
    row = ttk.Frame(tab_gamepad)
    row.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 8))

    left = ttk.Frame(row)
    left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
    mid = ttk.Frame(row)
    mid.pack(side=tk.LEFT, fill=tk.Y, padx=10)
    right = ttk.Frame(row)
    right.pack(side=tk.LEFT, fill=tk.Y)

    # (left) Config table + button actions
    cfg_frame = ttk.LabelFrame(left, text="Parameters per mode + button actions")
    cfg_frame.pack(fill=tk.BOTH, expand=True)
    config_ui = GamepadConfigUI(cfg_frame, config_provider=execute_app)
    if hasattr(execute_app, "set_gamepad_config_ui"):
        execute_app.set_gamepad_config_ui(config_ui)

    # (center) Start/Stop + file buttons
    ctl = ttk.LabelFrame(mid, text="Gamepad Steuerung")
    ctl.pack(fill=tk.X, pady=(0, 8))
    btn_start = ttk.Button(ctl, text=" Start Gamepad")
    btn_start.pack(fill=tk.X, padx=8, pady=(10, 6))
    btn_stop = ttk.Button(ctl, text=" Stop Gamepad", state="disabled")
    btn_stop.pack(fill=tk.X, padx=8, pady=(0, 10))

    filef = ttk.LabelFrame(mid, text="Configuration")
    filef.pack(fill=tk.X)
    btn_save = ttk.Button(filef, text=" Speichern", command=lambda: _on_save())
    btn_save.pack(fill=tk.X, padx=8, pady=4)
    btn_reload = ttk.Button(filef, text=" Neu laden", command=lambda: _on_reload())
    btn_reload.pack(fill=tk.X, padx=8, pady=4)
    btn_defaults = ttk.Button(filef, text=" Standardwerte", command=lambda: _on_reset())
    btn_defaults.pack(fill=tk.X, padx=8, pady=(4, 8))

    # (rechts) Speed-Mode Buttons + Status
    spdf = ttk.LabelFrame(right, text="Speed Mode")
    spdf.pack(fill=tk.Y)
    speed_btns = {}

    # Styles for active state display
    style = ttk.Style()
    style.configure("ModeActive.TButton", font=("Segoe UI", 9, "bold"))

    def _refresh_mode_buttons(active_mode):
        for m, b in speed_btns.items():
            b.configure(style="ModeActive.TButton" if m == active_mode else "TButton")
        # farbiger Mode-Status
        m = active_mode
        factor = SPEED_MODES[m]
        txt = f"Mode: {m.upper()} {factor}"
        color = {"slow": "#1565c0", "normal": "#2e7d32", "fast": "#ef6c00"}[m]
        lbl_mode.config(text=txt, background=color, foreground="white")

    def _switch_mode(m):
        config_ui.current_mode.set(m)
        # Notebook-Tab synchronisieren
        try:
            config_ui.nb.select(list(SPEED_MODES.keys()).index(m))
        except Exception:
            pass
        _refresh_mode_buttons(m)
        log(f" Speed-Mode  {m} ({SPEED_MODES[m]})")

    for m in SPEED_MODES:
        speed_btns[m] = ttk.Button(
            spdf, text=f"{m.capitalize()} ({SPEED_MODES[m]})", command=lambda mm=m: _switch_mode(mm)
        )
        speed_btns[m].pack(fill=tk.X, padx=8, pady=4)

    lbl_mode = tk.Label(spdf, text="Mode: ", width=24, height=2, bg="#777", fg="white")
    lbl_mode.pack(fill=tk.X, padx=8, pady=(6, 8))
    _refresh_mode_buttons(config_ui.current_mode.get())

    # ------- Save/Reload/Defaults Handler -------
    def _on_save():
        ok, msg = config_ui.save_config()
        log((" " if ok else " ") + msg)

    def _on_reload():
        ok, msg = config_ui.reload_into_ui()
        log((" " if ok else " ") + msg)
        _refresh_mode_buttons(config_ui.current_mode.get())

    def _on_reset():
        ok, msg = config_ui.reset_defaults()
        log((" " if ok else " ") + msg)
        _refresh_mode_buttons(config_ui.current_mode.get())

    # ------- Gamepad-Thread/Loop -------
    running = False
    thread = None
    stop_event = threading.Event()  # one per start: an old loop can never come back

    def _do_action(action_name: str):
        """Dispatch for configurable actions (BACK/START/D-Pad Up/Down)."""
        if not action_name or action_name == "none":
            return
        try:
            if action_name == "add_current_pose_to_queue":
                # Add current TCP pose to queue
                execute_app.on_gamepad_trigger("tcp_add_pose_to_queue", {})
                log(" [Action] Aktuelle TCP-Pose  Queue")

            elif action_name == "preview_queue_sequence":
                execute_app.on_gamepad_trigger("tcp_seq_preview", {"dist_cm": 5.0, "grip": "keep"})
                log(" [Action] Preview TCP Sequence")

            elif action_name == "execute_queue_sequence":
                execute_app.on_gamepad_trigger("tcp_seq_execute_cli", {"dist_cm": 5.0, "grip": "keep"})
                log(" [Action] Execute TCP Sequence")

            elif action_name == "pose_to_mask_and_generate":
                execute_app.on_gamepad_trigger("tcp_pose_to_mask_and_generate", {})
                log("Pose to Mask + Generate")

            elif action_name == "set_tcp_as_kinematics_ref":
                execute_app.on_gamepad_trigger("tcp_set_tcp_as_reference", {})
                log(" [Action] TCP set as kinematics reference")

            elif action_name == "solve_and_run_tcp_sequence":
                execute_app.on_gamepad_trigger("tcp_solve_seq_and_execute", {"grip": "keep"})
                log(" [Action] Solve & Run TCP Sequence")

            elif action_name == "goto_home":
                feed = int(max(500.0, slider_feed(execute_app)))
                client.send_line(f"G90 G1 X0 Y0 Z0 A0 B0 C0 F{feed}")
                log(f" [Action] Goto Home (F={feed})")

            elif action_name == "goto_zero":
                if hasattr(execute_app, "manual_zero_current_pose"):
                    execute_app.manual_zero_current_pose()
                    log("0 [Action] Current pose set as zero reference (G92)")
                elif hasattr(execute_app, "do_zero"):
                    execute_app.do_zero()
                    log("0 [Action] Zero reference set (G92)")
                else:
                    log(" [Action] goto_zero not available")

            elif action_name == "tbd_1":
                log("i [Action] tbd_1 (not assigned yet)")

            elif action_name == "tbd_2":
                log("i [Action] tbd_2 (not assigned yet)")

            elif action_name == "tbd_3":
                log("i [Action] tbd_3 (not assigned yet)")

            else:
                log(f" Unbekannte Aktion: {action_name}")
        except Exception as e:
            log(f"[Action {action_name}] error: {e}")

    def gamepad_loop(pad, stopped):
        poll_dt = 0.025     # s; the jog steps and alpha values refer to this
        max_pending = 6     # unanswered lines (2 jogs): more would only make the robot lag
        loop_time = time.monotonic()
        connected = True
        smooth = {ax: 0.0 for ax in AXES}
        gripper_pos = 0.0
        last_grip_time = 0.0
        last_fixed_gp_time = 0.0
        gui_pending = set()  # steps the GUI thread has not processed yet

        def post_latest(key, fn, *args):
            """Run fn on the GUI thread; drop it while the previous one still waits."""
            if key in gui_pending:
                return
            gui_pending.add(key)

            def _run():
                try:
                    fn(*args)
                finally:
                    gui_pending.discard(key)

            try:
                execute_app.after(0, _run)
            except Exception:
                gui_pending.discard(key)  # main loop not running (yet)
                raise

        lt_fix_time = 0.0   # debounce for LT "fix from current"
        rt_cycle_time = 0.0  # debounce for RT mode-cycle
        prev_fixed_enabled = False  # track fixed-mode transitions for smooth reset
        prev_orient_layer = False   # LB orientation layer active in the last pass
        prev_rb_slow = False        # RB slow motion active in the last pass

        # Debounce for configurable buttons
        button_last_time = {key: 0.0 for key in BUTTON_ACTION_KEYS}
        button_debounce = 0.3  # Sekunden

        while not stopped.is_set():
            try:
                state = pad.read()
                if (state is not None) != connected:
                    connected = state is not None
                    log(f" Gamepad connected: {pad.name}" if connected
                        else " Gamepad disconnected - waiting for it to come back.")
                t = time.monotonic()
                # Time since the last pass in units of poll_dt
                ticks = min(4.0, (t - loop_time) / poll_dt)
                loop_time = t
                if state is None:
                    smooth = {ax: 0.0 for ax in AXES}
                    time.sleep(0.1)
                    continue

                params = config_ui.get_params()
                spd_factor = config_ui.get_speed_factor()
                button_actions = config_ui.get_button_actions()

                # Read inputs
                axes_vals = state.sticks    # LX LY RX RY
                buttons = state.buttons     # A B X Y LB RB BACK START
                hat = state.hat
                lt, rt = state.lt, state.rt

                now = time.time()

                # Slow override disabled by default
                speed_factor_override = 1.0
                if lt > 0.1:
                    speed_factor_override = SLOW_FACTOR  # LT pressed -> slow mode
                if lt > 0.8:
                    # Full press: fix from current TCP (one-shot, debounced)
                    if now - lt_fix_time > 0.8:
                        lt_fix_time = now
                        if hasattr(execute_app, "fix_tcp_from_gamepad") and hasattr(execute_app, "after"):
                            execute_app.after(0, execute_app.fix_tcp_from_gamepad)
                            log(" LT  Fix from current TCP")
                fixed_enabled_var = getattr(execute_app, "fixed_tcp_enabled", None)
                fixed_enabled = bool(fixed_enabled_var.get()) if fixed_enabled_var else False


                jog = {}
                # X/Y via Stick 0/1
                if len(axes_vals) >= 2:
                    ax0 = float(axes_vals[0])
                    ax1 = float(axes_vals[1])
                    if abs(ax0) > params["X"]["deadzone"]:
                        jog["X"] = params["X"]["invert"] * ax0 * params["X"]["step"]
                    if abs(ax1) > params["Y"]["deadzone"]:
                        jog["Y"] = params["Y"]["invert"] * (-ax1) * params["Y"]["step"]

                # Z via axis 3 (right stick vertical)
                if len(axes_vals) > 3:
                    az = float(axes_vals[3])
                    if abs(az) > params["Z"]["deadzone"]:
                        jog["Z"] = params["Z"]["invert"] * (-az) * params["Z"]["step"]

                # Fixed mode step buttons disabled (GUI controls only)

                # B (roll) via axis 2 (right stick horizontal)
                if len(axes_vals) > 2:
                    fixed_enabled_var = getattr(execute_app, "fixed_tcp_enabled", None)
                    fixed_enabled = bool(fixed_enabled_var.get()) if fixed_enabled_var else False
                    if not fixed_enabled:
                        ab = float(axes_vals[2])
                        if abs(ab) > params["B"]["deadzone"]:
                            jog["B"] = params["B"]["invert"] * ab * params["B"]["step"]

                # A (Yaw) via LB/RB (Buttons 4/5)
                if len(buttons) > 5:
                    fixed_enabled_var = getattr(execute_app, "fixed_tcp_enabled", None)
                    fixed_enabled = bool(fixed_enabled_var.get()) if fixed_enabled_var else False
                    if not fixed_enabled:
                        if buttons[4]:
                            jog["A"] = -params["A"]["invert"] * params["A"]["step"]
                        elif buttons[5]:
                            jog["A"] = params["A"]["invert"] * params["A"]["step"]

                # Greifer (0=open, 1=close)
                grip_delay = 0.25
                if len(buttons) > 1:
                    if buttons[0] and (now - last_grip_time > grip_delay):
                        gripper_pos -= params["C"]["invert"] * params["C"]["step"] * 1000.0
                        gripper_pos = max(0.0, gripper_pos)
                        client.send_line(f"M3 S{int(gripper_pos)}")
                        log(f" Gripper open -> M3 S{int(gripper_pos)}")
                        last_grip_time = now
                    elif buttons[1] and (now - last_grip_time > grip_delay):
                        gripper_pos += params["C"]["invert"] * params["C"]["step"] * 1000.0
                        gripper_pos = min(1000.0, gripper_pos)
                        client.send_line(f"M3 S{int(gripper_pos)}")
                        log(f" Gripper close -> M3 S{int(gripper_pos)}")
                        last_grip_time = now

                # C via D-Pad links/rechts (feiner Jog)
                fixed_enabled_var = getattr(execute_app, "fixed_tcp_enabled", None)
                fixed_enabled = bool(fixed_enabled_var.get()) if fixed_enabled_var else False
                if not fixed_enabled:
                    if hat[0] == -1:
                        jog["C"] = -params["C"]["invert"] * params["C"]["step"] * 0.1
                    elif hat[0] == 1:
                        jog["C"] = params["C"]["invert"] * params["C"]["step"] * 0.1

                # === Fine gripper open/close with X/Y (button 2/3)
                if len(buttons) > 3:
                    if buttons[2] and (now - last_grip_time > grip_delay):
                        gripper_pos -= params["C"]["invert"] * params["C"]["step"] * 200.0
                        gripper_pos = max(0.0, gripper_pos)
                        client.send_line(f"M3 S{int(gripper_pos)}")
                        log(f" Gripper fine open -> M3 S{int(gripper_pos)}")
                        last_grip_time = now
                    elif buttons[3] and (now - last_grip_time > grip_delay):
                        gripper_pos += params["C"]["invert"] * params["C"]["step"] * 200.0
                        gripper_pos = min(1000.0, gripper_pos)
                        client.send_line(f"M3 S{int(gripper_pos)}")
                        log(f" Gripper fine close -> M3 S{int(gripper_pos)}")
                        last_grip_time = now

                # === RT (Right Trigger): Gamepad-Modus cyclen  0→1→2→0
                if rt > 0.8 and now - rt_cycle_time > 0.5:
                    rt_cycle_time = now
                    if hasattr(execute_app, "set_gamepad_mode_cycle") and hasattr(execute_app, "gamepad_mode_cycle"):
                        cur = int(execute_app.gamepad_mode_cycle.get())
                        nxt = (cur + 1) % 3
                        execute_app.after(0, execute_app.set_gamepad_mode_cycle, nxt)
                        log(f" RT  Gamepad mode \u2192 {nxt}")

                # === Configurable buttons: BACK/START ===
                BACK_BTN, START_BTN = 6, 7
                if len(buttons) > BACK_BTN and buttons[BACK_BTN]:
                    if now - button_last_time["back"] > button_debounce:
                        _do_action(button_actions.get("back", "none"))
                        button_last_time["back"] = now

                if len(buttons) > START_BTN and buttons[START_BTN]:
                    if now - button_last_time["start"] > button_debounce:
                        _do_action(button_actions.get("start", "none"))
                        button_last_time["start"] = now

                # === Configurable D-Pad UP/DOWN ===
                # UP: hat[1] = +1, DOWN: hat[1] = -1
                if not fixed_enabled:
                    if hat[1] == 1:
                        if now - button_last_time["dpad_up"] > button_debounce:
                            _do_action(button_actions.get("dpad_up", "none"))
                            button_last_time["dpad_up"] = now
                    elif hat[1] == -1:
                        if now - button_last_time["dpad_down"] > button_debounce:
                            _do_action(button_actions.get("dpad_down", "none"))
                            button_last_time["dpad_down"] = now

                # === Glättung + Jog senden ===

                for ax in AXES:
                    target = float(jog.get(ax, 0.0))
                    a = 1.0 - (1.0 - min(1.0, float(params[ax]["alpha"]))) ** ticks
                    smooth[ax] = (1.0 - a) * float(smooth[ax]) + a * target

                fixed_enabled_var = getattr(execute_app, "fixed_tcp_enabled", None)
                fixed_enabled = bool(fixed_enabled_var.get()) if fixed_enabled_var else False

                # On mode transition: reset smooth so no residual jog values cause a jerk
                if fixed_enabled and not prev_fixed_enabled:
                    smooth = {ax: 0.0 for ax in AXES}
                prev_fixed_enabled = fixed_enabled

                if fixed_enabled:
                    # LB held = orientation layer: left stick tilts/yaws the tool about
                    # the TCP instead of moving it (LB is free in fixed mode)
                    orient_layer = len(buttons) > 4 and bool(buttons[4]) and hasattr(
                        execute_app, "jog_tool_orient")
                    if orient_layer != prev_orient_layer:
                        smooth = {ax: 0.0 for ax in AXES}   # no carry-over between layers
                        prev_orient_layer = orient_layer
                        log(" LB  Orientation: left stick = tilt/yaw" if orient_layer
                            else " LB  released: left stick = move")
                    # RB held = slow motion for everything in fixed mode (RB is free
                    # there; in normal mode it jogs A).  Same factor as LT half press.
                    rb_slow = len(buttons) > 5 and bool(buttons[5])
                    if rb_slow:
                        speed_factor_override = min(speed_factor_override, SLOW_FACTOR)
                    if rb_slow != prev_rb_slow:
                        prev_rb_slow = rb_slow
                        log(" RB  Slow motion on" if rb_slow else " RB  Slow motion off")
                    lock_var = getattr(execute_app, "fixed_tcp_orient_lock_z", None)
                    lock_z = bool(lock_var.get()) if lock_var is not None else True
                    gp_var = getattr(execute_app, "fixed_tcp_gamepad_mode", None)
                    gp_mode = bool(gp_var.get()) if gp_var is not None else False
                    # Cadence is GUI-tunable (Fixed TCP tab -> Period [ms]).  The speed does
                    # not depend on it: the tab turns the deflection into mm/s.
                    _tcp_dt = 0.01
                    try:
                        _pv = getattr(execute_app, "fixed_tcp_gp_period_ms", None)
                        if _pv is not None:
                            _tcp_dt = max(0.005, float(_pv.get()) / 1000.0)
                    except Exception:
                        pass
                    if gp_mode and (now - last_fixed_gp_time >= 0.8 * _tcp_dt):
                        defl = [smooth[ax] / (float(params[ax]["step"]) or 1.0) for ax in "XYZ"]
                        if orient_layer:
                            defl = [0.0, 0.0, 0.0 if lock_z else defl[2]]
                        if any(abs(v) > 0.001 for v in defl):
                            post_latest(
                                "xyz", execute_app.jog_fixed_tcp_gamepad,
                                defl[0], defl[1], -defl[2],
                                spd_factor * speed_factor_override,
                            )
                        last_fixed_gp_time = now
                    # Right stick left/right (unused in fixed mode): turn the tool
                    # steplessly about its own axis, speed proportional to deflection.
                    # With LB: left stick up/down = tilt, left/right = yaw.
                    if len(axes_vals) > 2 and hasattr(execute_app, "jog_tool_orient"):
                        def _dz(v, ax):
                            dz = min(0.9, float(params[ax]["deadzone"]))
                            return math.copysign((abs(v) - dz) / (1.0 - dz), v) if abs(v) > dz else 0.0
                        rot = _dz(float(axes_vals[2]), "B")
                        tilt = yaw = 0.0
                        if orient_layer:
                            tilt = _dz(-float(axes_vals[1]), "Y")   # stick up = positive
                            yaw = _dz(float(axes_vals[0]), "X")
                        if rot or tilt or yaw:
                            post_latest(
                                "tool", execute_app.jog_tool_orient,
                                tilt, yaw, rot, spd_factor * speed_factor_override,
                            )
                    # C-axis (tool roll) via D-Pad left/right in fixed modes 1 & 2
                    # Bypasses IK, only rotates the tool axis
                    gp_cycle_var = getattr(execute_app, "gamepad_mode_cycle", None)
                    gp_cycle = int(gp_cycle_var.get()) if gp_cycle_var else 0
                    if gp_cycle in (1, 2) and hat[0] != 0:
                        rate = (params["C"]["step"] / poll_dt * speed_ratio(execute_app)
                                * spd_factor * speed_factor_override)  # deg/s
                        c_delta = params["C"]["invert"] * rate * hat[0] * ticks * poll_dt
                        if rate > 0.0:
                            post_latest("c", execute_app.jog_fixed_c_gamepad, c_delta, rate * 60.0 * 1.3)
                    time.sleep(min(poll_dt, _tcp_dt))
                    continue
                else:
                    # Slider and LT change the step too: the feed alone is only an upper
                    # limit, the jog speed is step per tick.
                    ratio = speed_ratio(execute_app) * speed_factor_override
                    waiting = int(getattr(client, "pending_lines", 0) or 0) > max_pending
                    if ratio > 0.0 and not waiting and any(abs(v) > 0.01 for v in smooth.values()):
                        feed = max(1, int(slider_feed(execute_app) * spd_factor * speed_factor_override))

                        # Nur die eigentliche Bewegung (G1 ...) bauen
                        move_parts = ["G1"]
                        for ax, val in smooth.items():
                            if abs(val) > 0.01:
                                s = float(params[ax]["speed_scale"])
                                move_parts.append(f"{ax}{(val * s * ratio):.3f}")
                        move_parts.append(f"F{feed}")
                        move_line = " ".join(move_parts)

                        # Important: switch briefly to G91, then back to G90
                        client.send_line("G91")
                        client.send_line(move_line)
                        client.send_line("G90")

                        log(f"TX jog (rel): G91 / {move_line} / G90")


                time.sleep(poll_dt)
            except Exception as e:
                log(f"[Gamepad error] {e}")
                time.sleep(0.1)

    # ------- Start/stop -------
    # DirectInput enumeration can block forever when a USB/HID device does not
    # respond, and pygame holds the GIL meanwhile, so a thread alone does not keep
    # the GUI alive.  It is the last resort, and probed in a subprocess first.
    # All SDL calls (init, polling, quit) are made by the one worker thread.
    init_busy = False
    PROBE_TIMEOUT_S = 8.0

    def _directinput_usable():
        """False if enumerating DirectInput devices hangs."""
        if getattr(sys, "frozen", False):
            return False  # no interpreter for -c in a frozen build: do not risk a hang
        code = ("import os; os.environ['PYGAME_HIDE_SUPPORT_PROMPT']='1'\n"
                "import pygame; pygame.joystick.init()\n"
                "print(pygame.joystick.get_count())")
        env = dict(os.environ)
        env["SDL_DIRECTINPUT_ENABLED"] = "1"
        try:
            subprocess.run(
                [sys.executable, "-c", code], env=env, check=True,
                capture_output=True, text=True, timeout=PROBE_TIMEOUT_S,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            return True
        except (subprocess.SubprocessError, OSError):
            return False

    def _init_and_run(result, stopped, previous):
        if previous is not None:
            previous.join(5.0)  # the old loop must have released SDL
        pad = GamepadInput()
        try:
            found = pad.open(use_directinput=False)
            if not found and _directinput_usable():
                found = pad.open()
            if not found:
                result["status"] = "none"
                return
            result["name"] = f"{pad.name} ({pad.backend})"
            result["status"] = "ok"
            gamepad_loop(pad, stopped)
        except Exception as e:  # pygame.error and friends
            result["error"] = e
            result["status"] = "error"
        finally:
            pad.close()

    def start(auto=False):
        nonlocal thread, init_busy, running, stop_event
        if running or init_busy:
            return
        init_busy = True
        btn_start.config(state="disabled")
        result = {}
        stop_event = threading.Event()
        thread = threading.Thread(
            target=_init_and_run, args=(result, stop_event, thread), daemon=True)
        thread.start()

        def _poll():
            nonlocal init_busy, running
            status = result.get("status")
            if status is None:
                try:
                    tab_gamepad.after(200, _poll)
                except tk.TclError:
                    pass
                return
            init_busy = False
            if status == "ok":
                running = True
                log(f" Gamepad erkannt: {result.get('name')}")
                btn_stop.config(state="normal")
            else:
                btn_start.config(state="normal")
                if status == "none":
                    log("i Auto-start skipped (no gamepad connected)." if auto
                        else " No gamepad found.")
                else:
                    log(f"Init error: {result.get('error')}")

        tab_gamepad.after(200, _poll)

    def stop():
        nonlocal running
        stop_event.set()    # the worker releases SDL itself
        if not running:
            return
        running = False
        log(" Gamepad stopped")
        btn_start.config(state="normal")
        btn_stop.config(state="disabled")

    btn_start.config(command=start)
    btn_stop.config(command=stop)

    # highlight the saved mode button at startup
    _refresh_mode_buttons(config_ui.current_mode.get())

    # --- Auto-start (only if a gamepad is present) ---
    try:
        start(auto=True)
    except tk.TclError as e:
        log(f"Auto-start error: {e}")

    # Public: return a stop callback (for app shutdown)
    return stop
