"""Where things really are, according to Gazebo. For checking results only: the robot never uses
this to find or reach anything.

`gz model -m NAME -p` gives the same, but makes Gazebo write out its complete state: 13 s per
call with the waste in the building, and the simulation nearly stands still meanwhile. One
message from the pose topic takes 0.8 s and holds everything that can move."""
import math
import re
import subprocess


def parse(text):
    """{model: (x, y, z, yaw, id)} from the text form of a gz.msgs.Pose_V message."""
    out = {}
    for block in text.split('pose {')[1:]:
        name = re.search(r'name: "([^"]+)"', block)
        pos = re.search(r'position \{([^}]*)\}', block)
        if not name or not pos or name.group(1) in out:
            continue
        turn = re.search(r'orientation \{([^}]*)\}', block)
        p, q = (dict(re.findall(r'([xyzw]): ([-\d.e]+)', t))
                for t in (pos.group(1), turn.group(1) if turn else 'w: 1'))
        x, y, z, w = (float(q.get(k, 0.0)) for k in 'xyzw')          # zeros are left out
        n = re.search(r'id: (\d+)', block)
        out[name.group(1)] = (*(float(p.get(k, 0.0)) for k in 'xyz'),
                              math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
                              n.group(1) if n else None)
    return out


def poses(world='amr_building', timeout=30, tries=2):
    """Poses of all models that can move; {} if the simulator does not answer."""
    for _ in range(tries):
        try:
            return parse(subprocess.run(
                ['gz', 'topic', '-e', '-n', '1', '-t', f'/world/{world}/dynamic_pose/info'],
                capture_output=True, text=True, timeout=timeout).stdout)
        except subprocess.TimeoutExpired:
            continue
    return {}
