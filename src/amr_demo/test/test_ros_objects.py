"""ROS objects are created when a node starts and stay until it ends."""
import glob
import os
import re
import sys

import pytest

CODE = os.path.join(os.path.dirname(__file__), '..', 'amr_demo', '*.py')


def test_nothing_is_destroyed_while_a_node_runs():
    """25 December: the floor watch destroyed a subscription after every search. The executor of
    rclpy (Jazzy) raises InvalidHandle when that happens while it builds its wait set, spin() ends,
    and the mission node was gone in the middle of a job."""
    bad = []
    for path in glob.glob(CODE):
        with open(path) as fh:
            bad += [f'{os.path.basename(path)}: {hit}' for hit in re.findall(
                r'destroy_(?:subscription|publisher|client|service|timer)\b', fh.read())]
    assert not bad


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
