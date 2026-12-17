"""Endstop/state display must not keep stale values after the link is lost."""

import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from robotrol.gui.app import STATUS_TIMEOUT_S, RobotrolApp


def _app(ser, age):
    return SimpleNamespace(
        serial=SimpleNamespace(ser=ser),
        _last_status_time=time.monotonic() - age,
        _status_shown_live=True,
        machine_state="Idle",
        status_block=MagicMock(),
        speed_panel=MagicMock(),
    )


@pytest.mark.parametrize("ser, age, text", [
    (None, 0.0, "Disconnected"),
    (object(), STATUS_TIMEOUT_S + 1, "No response"),
])
def test_lost_link_clears_display_once(ser, age, text):
    app = _app(ser, age)
    RobotrolApp._check_status_stale(app)
    RobotrolApp._check_status_stale(app)
    app.speed_panel.clear_endstop_pins.assert_called_once_with()
    app.status_block.update_state.assert_called_once_with(text)
    assert app.machine_state == "Idle"  # display only, motion planning reads it


def test_live_status_is_kept():
    app = _app(object(), 0.0)
    RobotrolApp._check_status_stale(app)
    app.speed_panel.clear_endstop_pins.assert_not_called()
    assert app.machine_state == "Idle"
