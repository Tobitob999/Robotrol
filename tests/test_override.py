"""Speed slider acts on a running program."""
from types import SimpleNamespace

from robotrol.program.override import SpeedOverride


class Controller:
    """Feed/rapid override as in FluidNC 4.0.3."""
    feed = rapid = 100

    def send(self, data):
        for b in data:
            step = {0x91: 10, 0x92: -10, 0x93: 1, 0x94: -1}.get(b)
            if b == 0x90:
                self.feed = 100
            elif step:
                self.feed = max(10, min(200, self.feed + step))
            else:
                self.rapid = {0x95: 100, 0x96: 50, 0x97: 25}[b]


def test_override_follows_slider():
    c = Controller()
    o = SpeedOverride(c.send)
    o.update(30)
    assert c.feed == 100                # no program: untouched
    c.feed = 70                         # left over from somewhere else
    o.start(57)
    assert (c.feed, c.rapid) == (57, 50)
    for pct in (12, 100, 43, 0, 99, 250):
        o.update(pct)
        assert c.feed == max(10, min(100, pct))
    assert c.rapid == 100
    o.update(20)
    assert c.rapid == 25
    o.reset()
    assert (c.feed, c.rapid) == (100, 100) and not o.active


def test_reset_waits_until_robot_stands_still():
    from robotrol.gui.tabs.programming import ProgrammingTab

    c = Controller()
    t = ProgrammingTab.__new__(ProgrammingTab)
    t._override, t._idle_polls = SpeedOverride(c.send), 0
    t._connected = lambda: True
    t.app = SimpleNamespace(machine_state="Run", queue=SimpleNamespace(running=True))
    t._override.start(30)
    t.app.queue.running = False         # everything buffered, robot still drives
    for _ in range(10):
        t._check_override_end()
    assert c.feed == 30
    t.app.machine_state = "Idle"
    for _ in range(3):
        t._check_override_end()
    assert c.feed == 100
