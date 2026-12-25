"""Rule-based natural-language command parser (no ROS dependency, unit-testable).

Turns a command into a structured task, e.g.
    "Go to Room B, pick up the blue object and deliver it to Room F."
    -> {'intent': 'pick_and_place', 'object_colour': 'blue', 'object_type': 'object',
        'source_room': 'B', 'destination_room': 'F', 'surface': None}

Intents
    pick_and_place  colour + source room + destination room (+ surface if a table is named
                    or the destination room has one)
                    source room None = not given: search the building
    find            "find the red object in Room C"         (navigate, look, report)
                    "find the red object"                   (room None: search the building)
    explore         "explore Room A", "explore all rooms"   (look at all floor, report what
                    was seen, what is left and which objects are there; rooms = list)
    sort            "sort the waste in Room F", "clean Room C", "collect the plastic in Room F"
                    (find everything small, name its material, put it into the compartments;
                    only = list of materials or None; pick False for "what waste is in Room F?")
    inspect         "go to Room D and inspect for animals"  (navigate, scan, report hazards)
    navigate        "go to Room A"
    home            "return to the home position"
    status          "tell me your current location"
    coverage        "what is left to cover?"
    camera          "show me what your camera sees"
    stop            "stop the robot"
    resume          "resume" / "clear the emergency stop"
    greet           "hi"

The parser knows the building (rooms and furniture, config/rooms.yaml) but NOT where the
objects are: that comes from the camera at run time. If a command is ambiguous (no colour,
no destination, two different sources ...) it raises ParseError with the
reason, and the robot reports it instead of guessing.

Deliberately rule-based: a fixed grammar is predictable and explainable. An LLM parser
can replace parse() later behind the same output contract (see docs/architecture.md).
"""
import re

COLOURS = ['red', 'green', 'blue']
UNSUPPORTED_COLOURS = ['yellow', 'white', 'black', 'orange', 'purple', 'pink', 'brown']
TYPES = {'box': 'box', 'cube': 'box', 'block': 'box', 'object': 'object', 'item': 'object',
         'thing': 'object', 'one': 'object'}
SURFACE_WORDS = {'table': 'table', 'desk': 'table'}

ROOM = r'room\s+([a-z])\b'
GO = r'(?:go|navigate|drive|head|move|travel|proceed)'
DELIVER = r'(?:place|put|drop|leave|set|deliver|bring|take|move|carry|transport)'
PICK = r'(?:pick|grab|fetch|take|get|bring|carry|collect|deliver|transport|move)'
FIND = r'(?:find|locate|search|look\s+for|identify|detect|where\s+is)'
INSPECT = r'(?:inspect|scan|survey|check|examine|patrol)'
EXPLORE = r'(?:explore|cover|sweep)'
WASTE = r'(?:waste|trash|garbage|rubbish|litter|recyclables?|recycling)'
SORT = r'(?:sort|segregate|separate|recycle|clean|tidy|collect|pick|gather|clear|remove|dispose)'
MATERIALS = {'paper': 'paper', 'cardboard': 'paper', 'carton': 'paper', 'plastic': 'plastic',
             'metal': 'metal', 'can': 'metal', 'tin': 'metal', 'aluminium': 'metal',
             'aluminum': 'metal', 'glass': 'glass'}
EVERYWHERE = r'(?:all|whole|every|entire|everywhere|building|rooms)'


class ParseError(ValueError):
    pass


def _norm(text):
    t = text.lower().strip()
    t = re.sub(r'[^a-z0-9\s]', ' ', t)
    return re.sub(r'\s+', ' ', t).strip()


def _rooms(t, known):
    """Room mentions with a role guess: [(position, room, role)],
    role in source | visit | dest | loc."""
    out = []
    for m in re.finditer(ROOM, t):
        r = m.group(1).upper()
        if r not in known:
            raise ParseError(f'unknown room "Room {r}" (known rooms: {", ".join(sorted(known))})')
        before = t[:m.start()].split()[-4:]
        prev = before[-1] if before else ''
        if prev == 'the' and len(before) > 1:
            prev = before[-2]
        prev2 = ' '.join(before[-3:])
        if prev in ('from', 'of'):
            role = 'source'
        elif prev in ('to', 'into', 'towards', 'toward') and re.search(rf'\b{GO}\s+(?:\w+\s+)?$',
                                                                        prev2 + ' '):
            role = 'visit'
        elif prev in ('to', 'into', 'towards', 'toward'):
            role = 'dest'
        else:
            role = 'loc'
        out.append((m.start(), r, role))
    return out


def _one(rooms, what):
    rooms = list(dict.fromkeys(rooms))
    if len(rooms) > 1:
        raise ParseError(f'ambiguous {what}: Room {" and Room ".join(rooms)} are both mentioned')
    return rooms[0] if rooms else None


def parse(text, semantics):
    """Parse a command. `semantics` is the dict loaded from rooms.yaml."""
    rooms = semantics.get('rooms', {})
    surfaces = semantics.get('surfaces', {})
    t = _norm(text)
    if not t:
        raise ParseError('empty command')
    base = {'text': text}

    # ---- commands without an object or a room
    if re.search(r'\b(?:resume|continue|clear (?:the )?(?:emergency )?stop|release (?:the )?stop)\b', t):
        return {'intent': 'resume', **base}
    if re.search(r'\b(?:stop|halt|freeze|abort|cancel|e stop|estop)\b', t):
        return {'intent': 'stop', **base}
    if re.fullmatch(r'(?:hi|hello|hey|good (?:morning|afternoon|evening))(?: robot| there)?', t):
        return {'intent': 'greet', **base}
    if re.search(r'\b(?:where are you|your (?:current )?(?:location|position|status)|'
                 r'which room are you|status|what are you doing)\b', t):
        return {'intent': 'status', **base}
    if re.search(r'\bcamera\b', t) and re.search(r'\b(?:show|see|sees|view|display|open)\b', t):
        return {'intent': 'camera', **base}
    if re.search(r'\b(?:coverage|(?:what|which|how much)\b.*\b(?:left|covered|explored|seen))\b', t):
        return {'intent': 'coverage', **base}
    if re.search(r'\bhome\b', t) and re.search(rf'\b(?:{GO}|return|back|come)\b', t):
        return {'intent': 'home', **base}

    mentions = _rooms(t, rooms)
    colours = [c for c in COLOURS if re.search(rf'\b{c}\b', t)]
    bad = [c for c in UNSUPPORTED_COLOURS if re.search(rf'\b{c}\b', t)]
    otype = next((TYPES[w] for w in TYPES if re.search(rf'\b{w}s?\b', t)), None)
    has_pick = re.search(rf'\b{PICK}\b', t) is not None
    has_deliver = re.search(rf'\b{DELIVER}\b', t) is not None
    has_find = re.search(rf'\b{FIND}\b', t) is not None
    has_inspect = re.search(rf'\b{INSPECT}\b', t) is not None

    # ---- waste: sort it, or only find out what there is
    material = list(dict.fromkeys(MATERIALS[w] for w in MATERIALS
                                  if re.search(rf'\b{w}s?\b', t)))
    if not colours and (re.search(rf'\b{WASTE}\b', t) or
                        (material and re.search(rf'\b(?:{SORT}|{FIND})\b', t)) or
                        re.search(r'\b(?:clean|tidy)\b', t)):
        named = list(dict.fromkeys(r for _, r, _ in mentions))
        if not named and not re.search(rf'\b{EVERYWHERE}\b', t):
            raise ParseError('in which room? (e.g. "sort the waste in Room F")')
        if any(role == 'dest' for _, _, role in mentions):
            raise ParseError('waste goes to the sorting station, not to another room '
                             '(e.g. "sort the waste in Room F")')
        ask = re.search(rf'\b(?:what|which|{FIND}|{INSPECT}|list|show)\b', t) is not None
        act = re.search(rf'\b{SORT}\b', t) is not None
        return {'intent': 'sort', 'rooms': named or sorted(rooms), 'only': material or None,
                'pick': act or not ask, **base}

    # ---- look at all floor of one or more rooms
    if re.search(rf'\b{EXPLORE}\b', t) and not colours and not has_inspect:
        named = list(dict.fromkeys(r for _, r, _ in mentions))
        if not named and not re.search(rf'\b{EVERYWHERE}\b', t):
            raise ParseError('which room should I explore? (e.g. "explore Room A" or '
                             '"explore all rooms")')
        return {'intent': 'explore', 'rooms': named or sorted(rooms), **base}

    # ---- inspect a room for hazards
    if has_inspect and not (colours and (has_pick or has_deliver)):
        r = _one([r for _, r, _ in mentions], 'room to inspect')
        if r is None:
            raise ParseError('which room should I inspect? (e.g. "inspect Room D")')
        return {'intent': 'inspect', 'room': r, **base}

    wants_object = bool(colours or bad or otype) and (has_pick or has_deliver or has_find)
    if wants_object:
        if bad and not colours:
            raise ParseError(f'I cannot recognise {bad[0]} objects (known colours: '
                             f'{", ".join(COLOURS)})')
        if not colours:
            raise ParseError('which colour? (I recognise ' + ', '.join(COLOURS) + ' objects)')
        if len(colours) > 1:
            raise ParseError(f'ambiguous object: {" and ".join(colours)} are both mentioned; '
                             'give one object per command')
        colour = colours[0]
        otype = otype or 'object'

        # split the sentence at the delivery clause: "... and deliver it to Room F"
        deliver_m = None
        for m in re.finditer(rf'\b{DELIVER}\b', t):
            tail = t[m.end():]
            if re.match(r'\s+(?:it|them|that|this)\b', tail) or \
                    re.match(r'\s+(?:\w+\s+){0,5}?(?:on|onto|to|into)\b', tail):
                deliver_m = m
                if re.match(r'\s+(?:it|them|that|this)\b', tail):
                    break
        split = deliver_m.start() if deliver_m and deliver_m.start() > 0 else None
        if split is None:
            to_m = re.search(rf'\b(?:to|into|onto|on)\b\s+(?:the\s+)?(?:\w+\s+)?(?:in\s+)?{ROOM}', t)
            # "take the red box from room a to room e": the 'to' after the source
            cands = [m for m in re.finditer(r'\b(?:to|into|onto)\b', t)
                     if not re.search(rf'\b{GO}\s+$', t[:m.start()] + ' ')]
            split = cands[-1].start() if cands else (to_m.start() if to_m else len(t))

        src = [r for pos, r, role in mentions if role == 'source']
        visit = [r for pos, r, role in mentions if role == 'visit' and pos < split]
        loc_before = [r for pos, r, role in mentions if role == 'loc' and pos < split]
        dst = [r for pos, r, role in mentions if role == 'dest' and pos >= split]
        loc_after = [r for pos, r, role in mentions if role == 'loc' and pos >= split]
        source = _one(src or visit or loc_before, 'source room')

        if has_find and not has_pick and not has_deliver or \
                (has_find and not (dst or loc_after) and not re.search(r'\bpick\b', t)):
            if source is None:
                source = _one([r for _, r, _ in mentions], 'room')
            return {'intent': 'find', 'object_colour': colour, 'object_type': otype,
                    'room': source, **base}

        dest = _one(dst or loc_after, 'destination room')
        if dest is None:
            raise ParseError('where should I deliver it? (e.g. "... and deliver it to Room E")')
        if dest == source:
            raise ParseError(f'source and destination are both Room {source}')
        after = t[split:]
        sw = next((SURFACE_WORDS[w] for w in SURFACE_WORDS if re.search(rf'\b{w}\b', after)),
                  None)
        in_room = [k for k, s in surfaces.items() if s.get('room') == dest]
        if sw:
            cands = [k for k in in_room if sw in k]
            if not cands:
                raise ParseError(f'no {sw} known in Room {dest}; say "deliver it to Room '
                                 f'{dest}" to put it in the drop zone on the floor')
            surface = cands[0]
        else:
            surface = in_room[0] if in_room else None     # None = floor drop zone
        return {'intent': 'pick_and_place', 'object_colour': colour, 'object_type': otype,
                'source_room': source, 'destination_room': dest, 'surface': surface, **base}

    # ---- navigation only
    if mentions and (re.search(rf'\b{GO}\b', t) or re.fullmatch(rf'(?:to\s+)?{ROOM}', t)):
        return {'intent': 'navigate', 'destination_room': mentions[-1][1], **base}

    raise ParseError('I did not understand that. Examples: "go to Room C", "pick up the red '
                     'object from Room B and deliver it to Room E", "sort the waste in Room F", '
                     '"explore Room A", "inspect Room D", "where are you", "stop"')
