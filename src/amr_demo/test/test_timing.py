"""Time limits must not depend on how fast the simulation runs."""
import sys
import types

import pytest
from amr_demo import timing


class Fake:
    """A robot clock that runs at `speed` times the wall clock."""

    def __init__(self, monkeypatch, speed):
        self.wall, self.speed = 100.0, speed
        monkeypatch.setattr(timing, 'time', types.SimpleNamespace(
            monotonic=lambda: self.wall, sleep=self.pass_time))

    def pass_time(self, s):
        self.wall += s

    def get_clock(self):
        return self

    def now(self):
        return Stamp(self.wall * self.speed)


class Stamp(float):
    def __sub__(self, other):
        return types.SimpleNamespace(nanoseconds=(float(self) - float(other)) * 1e9)


@pytest.mark.parametrize('speed, wall', [(1.0, 10), (0.2, 50), (3.0, 10), (0.0, 120)])
def test_the_slower_clock_counts_and_a_dead_simulation_ends_it(monkeypatch, speed, wall):
    n = Fake(monkeypatch, speed)
    limit, t0 = timing.Deadline(n, 10.0), n.wall
    while not limit.over():
        n.pass_time(0.1)
    assert n.wall - t0 == pytest.approx(wall, abs=0.25)


def test_pause_lets_the_time_pass_on_both_clocks(monkeypatch):
    n = Fake(monkeypatch, 0.5)
    t0 = n.wall
    timing.pause(n, 1.0)
    assert n.wall - t0 == pytest.approx(2.0, abs=0.05)


def test_standstill_ignores_noise_but_not_turning():
    still = timing.Standstill()
    for i in range(50):                                          # 5 s with 1 cm of noise
        waited = still(0.1 * i, (1.0 + 0.01 * (i % 2), 2.0, 3.14 * (-1) ** i))
    assert waited == pytest.approx(4.9)
    assert still(5.0, (1.0, 2.0, 2.9)) == 0.0                    # turns
    assert still(6.0, (1.1, 2.0, 2.9)) == 0.0                    # drives
    assert still(8.0, (1.1, 2.0, 2.9)) == pytest.approx(2.0)


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
