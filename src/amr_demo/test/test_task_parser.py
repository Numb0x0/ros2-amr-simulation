"""Command parser tests: commands it must understand and commands it must refuse.

Run with `colcon test --packages-select amr_demo`, `python3 -m pytest`, or directly:
    python3 src/amr_demo/test/test_task_parser.py
"""
import os
import sys

import pytest
import yaml

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, PKG)
from amr_demo.task_parser import ParseError, parse  # noqa: E402

with open(os.path.join(PKG, 'config', 'rooms.yaml')) as fh:
    ROOMS = yaml.safe_load(fh)

PP = 'pick_and_place'
CASES = [
 ("Pick the red box from Room A and place it on the table in Room E", dict(intent=PP, object_colour='red', source_room='A', destination_room='E', surface='table_E')),
 ("pick up the red box from room A and put it on the table in room E.", dict(intent=PP, source_room='A', destination_room='E', surface='table_E')),
 ("Grab the red cube in Room A, then drop it on the table in Room E", dict(intent=PP, source_room='A', destination_room='E')),
 ("Take the red box from room A to the table in room E", dict(intent=PP, source_room='A', destination_room='E', surface='table_E')),
 ("Go to Room C, find the red object, pick it up and bring it to Room A.", dict(intent=PP, object_colour='red', source_room='C', destination_room='A', surface=None)),
 ("Go to Room B, pick up the blue object and deliver it to Room F.", dict(intent=PP, object_colour='blue', source_room='B', destination_room='F')),
 ("Pick up the green object from Room B and deliver it to Room E.", dict(intent=PP, object_colour='green', source_room='B', destination_room='E', surface='table_E')),
 ("Navigate to Room B, pick up the red object and deliver it to Room E", dict(intent=PP, object_colour='red', source_room='B', destination_room='E')),
 ("Navigate to Room C, identify the blue object and deliver it to Room A", dict(intent=PP, object_colour='blue', source_room='C', destination_room='A')),
 ("Pick up the green object from Room F and bring it to Room D", dict(intent=PP, object_colour='green', source_room='F', destination_room='D')),
 ("Move the blue box in room C to room A", dict(intent=PP, object_colour='blue', source_room='C', destination_room='A')),
 ("bring the green cube from room F into room D please", dict(intent=PP, source_room='F', destination_room='D')),
 ("Go to Room C", dict(intent='navigate', destination_room='C')),
 ("Go to Room A.", dict(intent='navigate', destination_room='A')),
 ("navigate to room b please", dict(intent='navigate', destination_room='B')),
 ("Find the red object in Room C.", dict(intent='find', object_colour='red', room='C')),
 ("go to room B and look for the green object", dict(intent='find', object_colour='green', room='B')),
 ("Go to Room D and inspect for animals.", dict(intent='inspect', room='D')),
 ("Go to Room D and inspect the environment.", dict(intent='inspect', room='D')),
 ("scan room f", dict(intent='inspect', room='F')),
 ("Tell me your current location.", dict(intent='status')),
 ("where are you?", dict(intent='status')),
 ("Show me what your camera sees.", dict(intent='camera')),
 ("Stop the robot.", dict(intent='stop')),
 ("STOP", dict(intent='stop')),
 ("resume", dict(intent='resume')),
 ("Return to the home position.", dict(intent='home')),
 ("go home", dict(intent='home')),
 ("Hi!", dict(intent='greet')),
 ("Bring the red box to Room E", dict(intent=PP, object_colour='red', source_room=None, destination_room='E', surface='table_E')),
 ("Find the red box", dict(intent='find', object_colour='red', room=None)),
 ("where is the blue object?", dict(intent='find', object_colour='blue', room=None)),
 ("Explore Room A", dict(intent='explore', rooms=['A'])),
 ("Cover room B without leaving any space", dict(intent='explore', rooms=['B'])),
 ("explore rooms", dict(intent='explore', rooms=list('ABCDEF'))),
 ("Explore the whole building", dict(intent='explore', rooms=list('ABCDEF'))),
 ("What is left to cover?", dict(intent='coverage')),
 ("how much of the room have you covered", dict(intent='coverage')),
 ("which part of the room is left?", dict(intent='coverage')),
 ("Sort the waste in Room F", dict(intent='sort', rooms=['F'], only=None, pick=True)),
 ("Clean Room C and Room F", dict(intent='sort', rooms=['C', 'F'], only=None, pick=True)),
 ("go to room C and pick up all the trash", dict(intent='sort', rooms=['C'], only=None, pick=True)),
 ("Collect the plastic waste in Room F", dict(intent='sort', rooms=['F'], only=['plastic'], pick=True)),
 ("collect all cans and glass in room F", dict(intent='sort', rooms=['F'], only=['metal', 'glass'], pick=True)),
 ("What waste is in Room F?", dict(intent='sort', rooms=['F'], only=None, pick=False)),
 ("Identify the waste in Room C", dict(intent='sort', rooms=['C'], only=None, pick=False)),
 ("find the cardboard in room c", dict(intent='sort', rooms=['C'], only=['paper'], pick=False)),
 ("Sort all the waste in the building", dict(intent='sort', rooms=list('ABCDEF'), pick=True)),
 ("Sort the waste", 'error'),
 ("pick up the can in room F and deliver it to room E", 'error'),
 ("Go to Room B and bring me the blue object", 'error'),
 ("explore", 'error'),
 ("pick up the object from room B and deliver it to room E", 'error'),
 ("pick up the yellow object from room B and deliver it to room E", 'error'),
 ("pick up the red and blue objects from room B and deliver them to room E", 'error'),
 ("Pick the red box from Room A and place it on the table in Room D", 'error'),
 ("Pick the red box from Room A and place it in Room Z", 'error'),
 ("pick up the red object from room B and deliver it to room B", 'error'),
 ("inspect", 'error'),
 ("make me a sandwich", 'error'),
]


@pytest.mark.parametrize('text, expected', CASES)
def test_command(text, expected):
    if expected == 'error':
        with pytest.raises(ParseError):
            parse(text, ROOMS)
        return
    task = parse(text, ROOMS)
    assert {k: task.get(k) for k in expected} == expected


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
