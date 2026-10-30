"""Rule-based natural-language task parser (no ROS dependency, unit-testable).

Turns a command such as
    "Pick the red box from Room A and place it on the table in Room E"
into a structured task:
    {'intent': 'pick_and_place', 'object': 'red_box', 'source_room': 'A',
     'destination_room': 'E', 'surface': 'table_E'}

The vocabulary (rooms, objects, surfaces) comes from config/rooms.yaml, so adding an
object to the world and to rooms.yaml is enough for the parser to understand it.
This is deliberately rule-based: a fixed grammar is predictable and explainable for a
demo; an LLM/ML parser can replace parse() later behind the same output contract.
"""
import re

PICK_VERBS = r'(?:pick(?:\s+up)?|grab|fetch|take|get|bring|carry|move|collect|deliver)'
PLACE_VERBS = r'(?:place|put|drop|leave|set|deliver|bring|take|move|carry)'
GO_VERBS = r'(?:go|navigate|drive|move|head)'
ROOM = r'room\s+([a-f])\b'
COLOURS = ['red', 'green', 'blue', 'yellow', 'white', 'black', 'orange']
TYPES = {'box': 'box', 'cube': 'box', 'block': 'box'}
SURFACE_WORDS = {'table': 'table', 'desk': 'table', 'stand': 'stand', 'shelf': 'shelf'}


class ParseError(ValueError):
    pass


def _norm(text):
    t = text.lower().strip()
    t = re.sub(r'[^a-z0-9\s]', ' ', t)
    return re.sub(r'\s+', ' ', t)


def _find_object(t, objects):
    colour = next((c for c in COLOURS if re.search(rf'\b{c}\b', t)), None)
    otype = next((TYPES[w] for w in TYPES if re.search(rf'\b{w}s?\b', t)), None)
    if otype is None:
        return None, colour, otype
    matches = [k for k, o in objects.items()
               if o.get('type') == otype and (colour is None or o.get('colour') == colour)]
    if len(matches) > 1:
        raise ParseError(f'ambiguous object: {colour or ""} {otype} matches {matches}')
    return (matches[0] if matches else None), colour, otype


def parse(text, semantics):
    """Parse a command. `semantics` is the dict loaded from rooms.yaml."""
    rooms = semantics.get('rooms', {})
    objects = semantics.get('objects', {})
    surfaces = semantics.get('surfaces', {})
    t = _norm(text)
    if not t:
        raise ParseError('empty command')

    obj, colour, otype = _find_object(t, objects)
    room_mentions = [(m.start(), m.group(1).upper()) for m in re.finditer(ROOM, t)]
    for _, r in room_mentions:
        if r not in rooms:
            raise ParseError(f'unknown room {r}')

    # --- pick-and-place: an object plus a destination clause
    place_m = re.search(rf'\b(?:and\s+)?(?:then\s+)?{PLACE_VERBS}\b.*?\b(?:on|onto|to|into|in|at)\b', t)
    if otype is not None:
        if obj is None:
            raise ParseError(f'no known {colour or ""} {otype} in the world'.replace('  ', ' '))
        split = place_m.start() if place_m and place_m.start() > 0 else None
        if split is None:   # "bring the red box to room e"
            to_m = re.search(rf'\b(?:to|into)\b\s+(?:the\s+)?(?:\w+\s+)?(?:in\s+)?{ROOM}', t)
            split = to_m.start() if to_m else len(t)
        before = [r for pos, r in room_mentions if pos < split]
        after = [r for pos, r in room_mentions if pos >= split]
        source = before[-1] if before else objects[obj].get('room')
        if source != objects[obj].get('room'):
            raise ParseError(f'{obj} is known to be in Room {objects[obj].get("room")}, '
                             f'not Room {source}')
        if not after:
            raise ParseError('no destination room given (e.g. "... in Room E")')
        dest = after[-1]
        surface = None
        sw = next((SURFACE_WORDS[w] for w in SURFACE_WORDS if re.search(rf'\b{w}\b', t[split:])),
                  None)
        if sw:
            cands = [k for k, s in surfaces.items() if s.get('room') == dest and sw in k]
            if not cands:
                raise ParseError(f'no {sw} known in Room {dest}')
            surface = cands[0]
        else:
            cands = [k for k, s in surfaces.items() if s.get('room') == dest]
            surface = cands[0] if cands else None
        if surface is None:
            raise ParseError(f'no placement surface known in Room {dest}')
        return {'intent': 'pick_and_place', 'object': obj, 'object_colour': colour,
                'object_type': otype, 'source_room': source, 'destination_room': dest,
                'surface': surface, 'text': text}

    # --- navigation only: "go to room c"
    if re.search(rf'\b{GO_VERBS}\b', t) and room_mentions:
        return {'intent': 'navigate', 'destination_room': room_mentions[-1][1], 'text': text}

    raise ParseError('could not understand the command; try e.g. '
                     '"Pick the red box from Room A and place it on the table in Room E"')
