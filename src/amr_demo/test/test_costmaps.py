"""Small objects on the floor must be real obstacles for the path planner."""
import os
import sys

import pytest
import yaml

PARAMS = os.path.join(os.path.dirname(__file__), '..', 'config', 'nav2_params.yaml')


@pytest.mark.parametrize('name', ['local_costmap', 'global_costmap'])
def test_small_objects_are_inflated_like_walls(name):
    """24 December: they were no-go zones of a costmap filter. Filters come after the inflation,
    so the 0.27 m ring around an object had to be drawn into the mask with cost 99 of 100. In the
    costmap that is 251, and NavFn stops at 253: with no other way free the planner led the
    robot over a paper ball. As a layer below the inflation the object gets the same ring as a
    wall (253 up to the robot's radius)."""
    with open(PARAMS) as fh:
        p = yaml.safe_load(fh)[name][name]['ros__parameters']
    order = p['plugins']
    assert order[-1] == 'inflation_layer' and 'low_objects_layer' in order
    assert p['low_objects_layer']['plugin'] == 'nav2_costmap_2d::StaticLayer'
    assert p['low_objects_layer']['map_topic'] == '/coverage/low_objects'
    assert p['use_maximum'] is True          # otherwise this layer would erase the ones before it
    assert not p.get('filters')
    assert p['robot_radius'] >= 0.264 + 0.02  # chassis corner plus half a cell


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
