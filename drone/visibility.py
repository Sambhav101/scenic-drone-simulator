"""Can the drone see the person? Line of sight and the visibility margin s.

The person is seen when the straight segment from the drone to the person's
"eye point" (1 m above their feet) misses every building box.

Visibility margin s (DESIGN.md, report Section 4): picture a lamp at the eye
point. Each building casts a shadow: the set of drone positions from which
that building blocks the view. For a box the shadow is convex (the convex
hull of the box corners and of the same corners pushed far away from the
eye point). Then
    s > 0  : distance from the drone to the nearest shadow (person visible)
    s <= 0 : minus how deep the drone is inside a shadow (person hidden)
so s > 0 exactly when the line of sight is clear.

DESIGN CHOICE: where shadows overlap, the depth is the largest single-shadow
depth. The sign of s is exact; its size inside overlapping shadows is an
approximation (the true depth in the union can be larger).

Boxes use the same dict format as drone/geometry.py.
"""

import math

import numpy as np
from scipy.spatial import ConvexHull

from drone.geometry import box_corners, segment_hits_box

# DESIGN CHOICE: shadow corners are pushed 100 km from the eye point. The hull
# then contains every shadow point up to (100 km / farthest corner distance)
# times farther from the eye than the box itself, far beyond the 100 m block.
SHADOW_REACH_M = 100_000.0


def line_of_sight(viewer, eye, boxes):
    """True if no box blocks the segment from viewer to eye."""
    return not any(segment_hits_box(viewer, eye, box) for box in boxes)


def closest_points_on_triangles(p, a, b, c):
    """Closest point to p on each triangle (a[i], b[i], c[i]); arrays of shape (n, 3).

    Vectorised version of the region test in Ericson, "Real-Time Collision
    Detection", Sec. 5.1.5. Regions are applied from lowest to highest
    priority, so the result equals the book's early-return order.
    """
    ab, ac = b - a, c - a
    ap, bp, cp = p - a, p - b, p - c
    dot = lambda u, v: np.einsum("ij,ij->i", u, v)  # noqa: E731
    d1, d2 = dot(ab, ap), dot(ac, ap)
    d3, d4 = dot(ab, bp), dot(ac, bp)
    d5, d6 = dot(ab, cp), dot(ac, cp)
    va = d3 * d6 - d5 * d4
    vb = d5 * d2 - d1 * d6
    vc = d1 * d4 - d3 * d2
    with np.errstate(divide="ignore", invalid="ignore"):
        denominator = va + vb + vc
        result = a + ab * (vb / denominator)[:, None] + ac * (vc / denominator)[:, None]   # inside the face
        w_bc = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        on_bc = (va <= 0) & (d4 - d3 >= 0) & (d5 - d6 >= 0)
        result = np.where(on_bc[:, None], b + (c - b) * w_bc[:, None], result)
        w_ac = d2 / (d2 - d6)
        on_ac = (vb <= 0) & (d2 >= 0) & (d6 <= 0)
        result = np.where(on_ac[:, None], a + ac * w_ac[:, None], result)
        result = np.where(((d6 >= 0) & (d5 <= d6))[:, None], c, result)
        v_ab = d1 / (d1 - d3)
        on_ab = (vc <= 0) & (d1 >= 0) & (d3 <= 0)
        result = np.where(on_ab[:, None], a + ab * v_ab[:, None], result)
        result = np.where(((d3 >= 0) & (d4 <= d3))[:, None], b, result)
        result = np.where(((d1 <= 0) & (d2 <= 0))[:, None], a, result)
    return result


class Shadow:
    """The shadow one box casts from one eye point (convex, truncated very far away)."""

    def __init__(self, eye, box, reach=SHADOW_REACH_M):
        eye = np.asarray(eye, dtype=float)
        corners = np.array(box_corners(box))
        offsets = corners - eye
        distances = np.linalg.norm(offsets, axis=1)
        if distances.min() < 1e-6:
            raise ValueError(f"eye point is on a corner of {box['name']}")
        pushed = eye + offsets * (reach / distances)[:, None]
        hull = ConvexHull(np.vstack([corners, pushed]))
        self.name = box["name"]
        # Outward facet planes: n . x + d <= 0 inside.
        self.normals = hull.equations[:, :3]
        self.offsets = hull.equations[:, 3]
        triangles = hull.points[hull.simplices]
        self.a, self.b, self.c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
        if self.contains(eye):
            raise ValueError(f"eye point is inside {box['name']}")

    def contains(self, point):
        return bool(np.all(self.normals @ np.asarray(point, dtype=float) + self.offsets <= 0))

    def lower_bound(self, point):
        """Largest facet-plane value: minus the depth if inside; never more than the true distance if outside."""
        return float((self.normals @ np.asarray(point, dtype=float) + self.offsets).max())

    def signed_distance(self, point):
        """Distance to the shadow from outside (> 0), or minus the depth inside (<= 0)."""
        point = np.asarray(point, dtype=float)
        bound = self.lower_bound(point)
        if bound <= 0:
            return bound   # inside: exact depth for a convex set
        return self.outside_distance(point)

    def outside_distance(self, point):
        """Exact distance from an outside point: the nearest point on any boundary triangle."""
        p = np.broadcast_to(point, self.a.shape)
        closest = closest_points_on_triangles(p, self.a, self.b, self.c)
        return float(np.linalg.norm(closest - point, axis=1).min())


class ShadowSet:
    """All building shadows for one eye point; answers queries for any drone position."""

    def __init__(self, eye, boxes):
        self.shadows = [Shadow(eye, box) for box in boxes]

    def margin(self, viewer):
        """The visibility margin s of the viewer (see module docstring)."""
        viewer = np.asarray(viewer, dtype=float)
        bounds = [(shadow.lower_bound(viewer), shadow) for shadow in self.shadows]
        inside = [bound for bound, _ in bounds if bound <= 0]
        if inside:
            return min(inside)
        # Outside every shadow. A plane value never exceeds the true distance, so the exact
        # (costly) distance is only needed for shadows whose bound beats the best so far.
        best = math.inf
        for bound, shadow in sorted(bounds, key=lambda item: item[0]):
            if bound >= best:
                break
            best = min(best, shadow.outside_distance(viewer))
        return best
