"""When does the animal detector stop the robot? (no ROS messages involved)"""
import sys

import pytest

pytest.importorskip('nav2_msgs')                       # mission_executive needs a ROS workspace
from amr_demo.mission_executive import animal_close    # noqa: E402


def det(conf, rng=1.0, size=(0.8, 0.6), label='horse'):
    return {'label': label, 'confidence': conf, 'range_m': rng, 'size_m': list(size)}


def frames(*per_frame, now=10.0, dt=0.33):
    n = len(per_frame)
    return [(0.0, d, now - (n - 1 - i) * dt) for i, d in enumerate(per_frame)]


def test_a_sure_animal_stops_at_once():
    assert animal_close(frames([det(0.8)]), 10.0, 1.5)['label'] == 'horse'


def test_an_unsure_one_needs_a_second_picture():
    assert animal_close(frames([det(0.4)], [], []), 10.0, 1.5) is None
    assert animal_close(frames([det(0.4)], [det(0.38)]), 10.0, 1.5)


def test_far_away_small_or_old_does_not_stop():
    assert animal_close(frames([det(0.9, rng=3.0)]), 10.0, 1.5) is None
    bird = det(0.9, rng=0.4, size=(0.09, 0.06), label='bird')
    assert animal_close(frames([bird], [bird]), 10.0, 1.5) is None
    assert animal_close(frames([det(0.9)], now=7.0), 10.0, 1.5) is None


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
