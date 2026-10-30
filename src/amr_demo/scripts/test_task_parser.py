import sys, yaml
import os; sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from amr_demo.task_parser import parse, ParseError
sem = yaml.safe_load(open(os.path.join(os.path.dirname(__file__), '..', 'config', 'rooms.yaml')))
cases = [
 ("Pick the red box from Room A and place it on the table in Room E", dict(intent='pick_and_place', object='red_box', source_room='A', destination_room='E', surface='table_E')),
 ("pick up the red box from room A and put it on the table in room E.", dict(intent='pick_and_place', source_room='A', destination_room='E')),
 ("Grab the red cube in Room A, then drop it on the table in Room E", dict(intent='pick_and_place', object='red_box', destination_room='E')),
 ("Bring the red box to Room E", dict(intent='pick_and_place', source_room='A', destination_room='E', surface='table_E')),
 ("Go to Room C", dict(intent='navigate', destination_room='C')),
 ("navigate to room b please", dict(intent='navigate', destination_room='B')),
 ("Pick the blue box from Room A and place it on the table in Room E", 'error'),
 ("Pick the red box from Room B and place it on the table in Room E", 'error'),
 ("Pick the red box from Room A and place it on the table in Room D", 'error'),
 ("Pick the red box from Room A and place it on the table in Room Z", 'error'),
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
