"""Queue panel CLI: 'Send now' must use the app's send path."""
import types

import pytest


def test_send_now_uses_app_send_path():
    pytest.importorskip("tkinter")
    from robotrol.gui.panels.queue_panel import QueuePanel

    sent, cleared, history = [], [], []
    p = QueuePanel.__new__(QueuePanel)  # no Tk root needed
    p.app = types.SimpleNamespace(send_now=sent.append)
    p.entry_cmd = types.SimpleNamespace(
        get=lambda: " G90 G0 A60 ", delete=lambda *a: cleared.append(a))
    p._cli_history = types.SimpleNamespace(add=history.append)
    p._cli_send_now()
    assert sent == ["G90 G0 A60"] and history == ["G90 G0 A60"] and cleared
