"""Reading the pose message of Gazebo."""
import sys

import pytest
from amr_demo.gz_truth import parse

TEXT = """header { stamp { sec: 5 } }
pose {
  name: "waste_can"
  id: 383
  position {
    x: 4.2
    y: -3.0000003041345065
    z: 0.0237
  }
  orientation {
    z: 0.29546310211269028
    w: 0.95535415176255234
  }
}
pose {
  name: "link"
  id: 384
  position {
  }
}
"""


def test_position_heading_and_id():
    x, y, z, yaw, n = parse(TEXT)['waste_can']
    assert (x, round(y, 3), z, n) == (4.2, -3.0, 0.0237, '383')
    assert yaw == pytest.approx(0.6, abs=0.001)


def test_zeros_are_left_out_of_the_message():
    assert parse(TEXT)['link'] == (0.0, 0.0, 0.0, 0.0, '384')
    assert parse('') == {}


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
