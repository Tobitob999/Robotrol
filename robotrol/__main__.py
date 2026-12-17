"""Entry point: python -m robotrol  |  python -m robotrol --multi [N]"""

from __future__ import annotations

import argparse
import logging
import tkinter as tk


def _enable_dpi_awareness() -> None:
    """Tell Windows we handle DPI ourselves; otherwise Win10/11 bitmap-stretches
    a small logical window onto the whole screen, which makes the GUI look like
    a tiny zoomed-in fragment."""
    try:
        import sys
        if sys.platform != "win32":
            return
        from ctypes import windll
        try:
            windll.shcore.SetProcessDpiAwareness(2)  # per-monitor v2
        except Exception:
            windll.user32.SetProcessDPIAware()
    except Exception:
        pass


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Robotrol V7.5")
    p.add_argument(
        "--multi",
        type=int,
        nargs="?",
        const=2,
        metavar="N",
        help="Multi-robot GUI with N robots (1-4, default 2)",
    )
    p.add_argument(
        "--gcode-exec",
        action="store_true",
        help="Standalone 4-robot GCode executor",
    )
    return p.parse_args()


def main() -> None:
    """Launch the Robotrol V7.5 GUI application."""
    args = _parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    _enable_dpi_awareness()
    root = tk.Tk()

    if args.gcode_exec:
        from robotrol.gui.gcode_executor_app import GCodeExecutorApp
        GCodeExecutorApp(root)
        root.mainloop()
    elif args.multi is not None:
        n = max(1, min(4, args.multi))
        from robotrol.gui.multi_app import MultiRobotApp
        MultiRobotApp(root, n_robots=n)
        root.mainloop()
    else:
        from robotrol.gui.app import RobotrolApp
        root.geometry("1400x900")
        app = RobotrolApp(root)
        root.protocol("WM_DELETE_WINDOW", app.shutdown)
        root.mainloop()


if __name__ == "__main__":
    main()
