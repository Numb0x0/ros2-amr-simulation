import os, sys, yaml
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from amr_demo.task_parser import parse, ParseError
sem = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'rooms.yaml')))
PP = 'pick_and_place'
cases = [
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
 ("Go to Room B and bring me the blue object", 'error'),
 ("Bring the red box to Room E", 'error'),
 ("pick up the object from room B and deliver it to room E", 'error'),
 ("pick up the yellow object from room B and deliver it to room E", 'error'),
 ("pick up the red and blue objects from room B and deliver them to room E", 'error'),
 ("Pick the red box from Room A and place it on the table in Room D", 'error'),
 ("Pick the red box from Room A and place it in Room Z", 'error'),
 ("pick up the red object from room B and deliver it to room B", 'error'),
 ("inspect", 'error'),
 ("make me a sandwich", 'error'),
]
ok = 0
for text, exp in cases:
    try:
        r = parse(text, sem)
        good = exp != 'error' and all(r.get(k) == v for k, v in exp.items())
        print(('PASS' if good else 'FAIL'), text, '->', {k: r[k] for k in r if k != 'text'})
    except ParseError as e:
        good = exp == 'error'
        print(('PASS' if good else 'FAIL'), text, '-> ParseError:', e)
    ok += good
print(f'{ok}/{len(cases)} passed')
sys.exit(0 if ok == len(cases) else 1)
