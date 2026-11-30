"""The per-step message from the supervisor to the drone's controller.

It travels through the drone's Webots customData field. Both sides use this
module, so the format is defined in one place:
    {"sent": Webots time when written, "t": seconds since the walk began (0 before it starts),
     "seen": bool, "p": [x, y] or null, "run_dir": folder of this run}
"p" (the person's position) is only filled in while the person is visible:
that is all the drone may know about them. The controller reads its other
inputs (the building map) once, from <run_dir>/controller_input.json, and
writes its own log to <run_dir>/controller.csv.
"""

import json


def encode(sent_time, walk_time, seen, person_xy, run_dir):
    return json.dumps({"sent": round(sent_time, 3), "t": round(walk_time, 3), "seen": bool(seen),
                       "p": [round(float(person_xy[0]), 4), round(float(person_xy[1]), 4)] if seen else None,
                       "run_dir": str(run_dir)})


def decode(text):
    """The message as a dict, or None if the field does not hold a message (yet)."""
    try:
        message = json.loads(text)
    except ValueError:
        return None
    return message if isinstance(message, dict) and "sent" in message else None
