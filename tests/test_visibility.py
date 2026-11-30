"""Tests for drone/visibility.py: hand-checked cases plus brute-force cross-checks."""

import math

import numpy as np
import pytest
from scipy.optimize import minimize

from drone.geometry import box_corners, point_to_box_distance, world_to_box_frame
from drone.visibility import (
    Shadow,
    ShadowSet,
    closest_points_on_triangles,
    line_of_sight,
    segment_hits_box,
)


from tests.helpers import make_box


def random_box(rng, name="box"):
    return make_box(name, rng.uniform(-10, 10, 3), rng.uniform(1, 8, 3), rng.uniform(-math.pi, math.pi))


# Hand-checked: unit cube [-1, 1]^3, eye at (5, 0, 0). The shadow's side faces are
# planes through the eye and the near edges, e.g. x + 4y - 5 = 0 (through (5, 0) and
# (1, 1) in the top view), so a point's distance to that plane is |x + 4y - 5| / sqrt(17).
EYE = (5, 0, 0)
SIDE = 10 / math.sqrt(17)


def test_hidden_point_directly_behind_the_box():
    shadows = ShadowSet(EYE, [make_box()])
    assert not line_of_sight((-5, 0, 0), EYE, [make_box()])
    assert shadows.margin((-5, 0, 0)) == pytest.approx(-SIDE)


def test_visible_point_beside_the_shadow():
    shadows = ShadowSet(EYE, [make_box()])
    assert line_of_sight((-5, 5, 0), EYE, [make_box()])
    assert shadows.margin((-5, 5, 0)) == pytest.approx(SIDE)


def test_point_between_eye_and_box_is_visible():
    # 2 m in front of the near face (x = 1): outside the shadow by exactly 2 m.
    assert ShadowSet(EYE, [make_box()]).margin((3, 0, 0)) == pytest.approx(2.0)


def test_overlapping_shadows_use_the_largest_depth():
    near = make_box("near")
    far = make_box("far", centre=(-3, 0, 0))
    point = (-6, 0, 0)
    depths = [-Shadow(EYE, box).signed_distance(point) for box in (near, far)]
    assert ShadowSet(EYE, [near, far]).margin(point) == pytest.approx(-max(depths))


def test_no_buildings_means_always_visible():
    assert ShadowSet(EYE, []).margin((0, 0, 0)) == math.inf
    assert line_of_sight((0, 0, 0), EYE, [])


def test_eye_inside_a_box_is_an_error():
    with pytest.raises(ValueError):
        Shadow((0, 0, 0), make_box())


def test_box_corners_of_a_turned_box():
    corners = np.array(box_corners(make_box(size=(4, 2, 2), yaw=math.pi / 2)))
    # Turned by 90 degrees, the 4 m side lies along y.
    assert np.ptp(corners[:, 0]) == pytest.approx(2)
    assert np.ptp(corners[:, 1]) == pytest.approx(4)


def test_segment_test_matches_dense_sampling():
    rng = np.random.default_rng(1)
    checked = 0
    for _ in range(300):
        box = random_box(rng)
        a, b = rng.uniform(-15, 15, 3), rng.uniform(-15, 15, 3)
        local_a, local_b = np.array(world_to_box_frame(a, box)), np.array(world_to_box_frame(b, box))
        samples = local_a + np.linspace(0, 1, 4001)[:, None] * (local_b - local_a)
        overshoot = np.maximum(np.abs(samples) - np.asarray(box["size"]) / 2, 0)
        closest = np.linalg.norm(overshoot, axis=1).min()   # same formula as point_to_box_distance
        if 0 < closest < 0.02:
            continue    # grazing case: sampling cannot decide it
        assert segment_hits_box(a, b, box) == (closest == 0)
        checked += 1
    assert checked > 250


def test_sign_of_margin_matches_line_of_sight():
    rng = np.random.default_rng(2)
    for _ in range(300):
        boxes = [random_box(rng, f"b{i}") for i in range(3)]
        eye = rng.uniform(-20, 20, 3)
        if any(point_to_box_distance(eye, box) < 0.1 for box in boxes):
            continue
        viewer = rng.uniform(-30, 30, 3)
        margin = ShadowSet(eye, boxes).margin(viewer)
        if abs(margin) < 1e-6:
            continue
        assert (margin > 0) == line_of_sight(viewer, eye, boxes)


def test_closest_point_on_triangle_matches_sampling():
    rng = np.random.default_rng(3)
    weights = np.array([(u, v) for u in np.linspace(0, 1, 201) for v in np.linspace(0, 1, 201) if u + v <= 1])
    for _ in range(50):
        a, b, c, p = (rng.uniform(-5, 5, 3) for _ in range(4))
        exact = closest_points_on_triangles(p[None], a[None], b[None], c[None])[0]
        samples = a + np.outer(weights[:, 0], b - a) + np.outer(weights[:, 1], c - a)
        sampled = np.linalg.norm(samples - p, axis=1).min()
        assert np.linalg.norm(exact - p) <= sampled + 1e-9
        assert np.linalg.norm(exact - p) == pytest.approx(sampled, abs=0.05)


def distance_by_optimisation(shadow, point):
    """Distance from an outside point to the shadow, found numerically over hull vertices."""
    vertices = np.unique(np.vstack([shadow.a, shadow.b, shadow.c]), axis=0)
    n = len(vertices)
    result = minimize(lambda w: np.sum((w @ vertices - point) ** 2), np.full(n, 1 / n), method="SLSQP",
                      bounds=[(0, 1)] * n, constraints=[{"type": "eq", "fun": lambda w: w.sum() - 1}],
                      options={"ftol": 1e-14, "maxiter": 500})
    return math.sqrt(result.fun)


def test_outside_distance_matches_optimisation():
    rng = np.random.default_rng(4)
    checked = 0
    for _ in range(40):
        box = random_box(rng)
        eye = rng.uniform(-20, 20, 3)
        if point_to_box_distance(eye, box) < 0.5:
            continue
        # A small reach keeps the optimisation well scaled; the method is the same.
        shadow = Shadow(eye, box, reach=60.0)
        point = rng.uniform(-25, 25, 3)
        exact = shadow.signed_distance(point)
        if exact <= 0:
            continue
        assert exact == pytest.approx(distance_by_optimisation(shadow, point), abs=1e-3)
        checked += 1
    assert checked > 15
