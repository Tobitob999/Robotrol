"""Entry point: python -m robotrol"""

from __future__ import annotations

import logging
import tkinter as tk

from robotrol.gui.app import RobotrolApp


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


def main() -> None:
    """Launch the Robotrol V2.0 GUI application."""
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    _enable_dpi_awareness()
    root = tk.Tk()
    root.geometry("1400x900")
    app = RobotrolApp(root)
    root.protocol("WM_DELETE_WINDOW", app.shutdown)
    root.mainloop()


if __name__ == "__main__":
    main()
