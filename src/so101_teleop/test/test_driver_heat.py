from types import SimpleNamespace

from so101_teleop import so101_driver as drv
from so101_teleop.arm import MAX_TEMP_C


class Log:
    def __init__(self):
        self.lines = []

    def info(self, m, **_):
        self.lines.append(m)

    warn = error = info


def run(readings, monkeypatch):
    """readings: [(t, max temp)] once a second, as the driver reads them -> fake node after."""
    log = Log()
    node = SimpleNamespace(hot_since=None, overheated=False, get_logger=lambda: log)
    for t, temp in readings:
        monkeypatch.setattr(drv.time, "monotonic", lambda t=t: t)
        if not node.overheated:
            drv.So101Driver.check_heat(node, [40, temp, 40, 40, 40, 40], "shoulder_lift")
    return node


def test_short_spike_does_not_stop(monkeypatch):
    hot = MAX_TEMP_C
    node = run([(0, hot), (1, hot), (2, hot - 2), (3, hot), (4, hot), (5, hot), (6, hot - 1)], monkeypatch)
    assert not node.overheated and node.hot_since is None


def test_five_seconds_hot_stops(monkeypatch):
    node = run([(t, MAX_TEMP_C + 1) for t in range(7)], monkeypatch)
    assert node.overheated


def test_four_seconds_hot_keeps_going(monkeypatch):
    node = run([(t, MAX_TEMP_C) for t in range(5)], monkeypatch)
    assert not node.overheated and node.hot_since == 0
