# -*- mode: python ; coding: utf-8 -*-
# PyInstaller spec for Robotrol V7.5 (main + visualizer)
# Build: pyinstaller robotrol_v7_4.spec --clean  (from robotrol_v2/)

from PyInstaller.utils.hooks import collect_all, collect_submodules

cv2_datas, cv2_bins, cv2_hiddenimports = collect_all("cv2")
pygame_datas, pygame_bins, pygame_hiddenimports = collect_all("pygame")
mpl_datas, mpl_bins, mpl_hiddenimports = collect_all("matplotlib")
np_datas, np_bins, np_hiddenimports = collect_all("numpy")

robotrol_hiddenimports = collect_submodules("robotrol")

# Explicit tab imports — importlib.import_module() at runtime isn't detected by PyInstaller
tab_hiddenimports = [
    "robotrol.gui.tabs.manual_control",
    "robotrol.gui.tabs.programming",
    "robotrol.program",
    "robotrol.program.model",
    "robotrol.program.compiler",
    "robotrol.gui.tabs.endstops",
    "robotrol.gui.tabs.vision",
    "robotrol.gui.tabs.chess_vision",
    "robotrol.gui.tabs.ota_updater",
    "robotrol.gui.tabs.gamepad",
    "robotrol.gui.tabs.kinematics",
    "robotrol.gui.tabs.fixed_tcp",
    "robotrol.gui.tabs.pickplace",
    "robotrol.gui.tabs.gcode",
    "robotrol.gui.tabs.commands",
    "robotrol.gui.tabs.simulation_pose",
    "robotrol.gui.tabs._pickplace_inner",
]

common_datas = [
    ("profiles",   "profiles"),
    ("configs",    "configs"),
    ("model",      "model"),
    ("data",       "data"),
    ("gamepad_config.json", "."),
]

# ── Main application ─────────────────────────────────────────────────────────

a = Analysis(
    ["run.py"],
    pathex=["."],
    binaries=cv2_bins + pygame_bins,
    datas=common_datas + cv2_datas + pygame_datas,
    hiddenimports=[
        "serial.tools.list_ports",
        "PIL._tkinter_finder",
    ] + cv2_hiddenimports + pygame_hiddenimports + robotrol_hiddenimports + tab_hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
    optimize=0,
)

pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name="Robotrol_v7_5",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)

# ── Visualizer ───────────────────────────────────────────────────────────────

a_vis = Analysis(
    ["run_visualizer.py"],
    pathex=["."],
    binaries=mpl_bins + np_bins,
    datas=common_datas + mpl_datas + np_datas,
    hiddenimports=[
        "matplotlib.backends.backend_tkagg",
        "matplotlib.figure",
    ] + mpl_hiddenimports + np_hiddenimports + robotrol_hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
    optimize=0,
)

pyz_vis = PYZ(a_vis.pure)

exe_vis = EXE(
    pyz_vis,
    a_vis.scripts,
    a_vis.binaries,
    a_vis.datas,
    [],
    name="Robotrol_Visualizer",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)
