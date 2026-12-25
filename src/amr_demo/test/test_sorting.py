"""Book-keeping of the sorting mission (no robot needed)."""
import sys

import pytest

pytest.importorskip('std_srvs')                        # waste_sorting needs a ROS workspace
from amr_demo.waste_sorting import add_neighbours, alive, merge_sightings     # noqa: E402


def test_sightings_of_one_object_are_merged_and_near_ones_count_more():
    known = []
    merge_sightings(known, [(1.00, 1.00, 2.4), (3.0, 1.0, 2.0)])
    merge_sightings(known, [(1.10, 1.00, 0.6)])
    assert len(known) == 2 and known[0]['n'] == 2
    assert known[0]['x'] == pytest.approx(1.094, abs=0.002)


def test_something_lying_where_an_object_was_taken_away_is_a_new_object():
    known = merge_sightings([], [(1.0, 1.0, 1.0)])
    known[0]['status'] = 'sorted'
    merge_sightings(known, [(1.05, 1.0, 1.0)])
    assert [k['status'] for k in known] == ['sorted', 'found']


def test_an_object_that_was_left_is_not_counted_twice():
    known = merge_sightings([], [(1.0, 1.0, 1.0)])
    known[0]['status'] = 'left'
    merge_sightings(known, [(1.05, 1.0, 1.0)])
    assert len(known) == 1 and known[0]['x'] == 1.0    # and its place stays as reported


def test_two_things_side_by_side_are_told_apart_from_close_by():
    known = merge_sightings([], [(1.03, 1.0, 2.0), (1.0, 1.0, 1.5), (1.065, 1.0, 1.5)])
    assert len(known) == 1                                      # from a distance: one
    known[0]['x'] = 1.0                                         # the view from above
    for _ in range(3):
        add_neighbours(known, [(1.001, 1.0), (1.065, 1.0)])
    assert len(known) == 2 and known[1]['status'] == 'found' and known[1]['n'] >= 3
    known[0]['status'] = 'sorted'                               # one is gone, the other stays
    merge_sightings(known, [(1.06, 1.0, 1.0)])
    assert len(known) == 2
    known[1]['status'] = 'blocked'
    assert len(add_neighbours(known, [(1.066, 1.001)])) == 2


def test_two_directions_have_to_agree_that_it_is_an_animal():
    assert alive([[0, 0, 0]]) is False
    assert alive([[0, 0.52, 0]]) is None               # one suspicion: look from another side
    assert alive([[0, 0.52, 0], [0, 0]]) is False      # not confirmed, a trick of the view
    assert alive([[0, 0.52, 0], [0.36, 0]]) is True
    assert alive([[0, 0.52, 0], [0]]) is None          # one picture is not enough to clear it
    assert alive([]) is False                          # no animal detector running
    assert alive([[], []]) is False


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
