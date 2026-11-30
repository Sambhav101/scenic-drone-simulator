"""Box geometry needed for drawing scenes.

The distances used for SCORING come from the logged trace (computed during
the flight by drone/geometry.py). This file only draws boxes and answers
"which building carries the balcony".
"""

import numpy as np

from drone.geometry import footprint_corners as drone_footprint_corners


def footprint_corners(box):
    """The 4 ground-plan corners (x, y) of a box from scene.json, in order around it, as an array.

    One definition for the whole project: drone.geometry.footprint_corners. Checked against
    the data: balcony centre = building centre + R(yaw) * (width/2 + 1, 0).
    """
    return np.array(drone_footprint_corners(box))
