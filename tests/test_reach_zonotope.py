import numpy as np
import pytest

from reach.zonotope import (Zonotope, classify_polygon, polygon_distance, polygon_from_halfspaces)

RNG = np.random.default_rng(1)


def random_zonotope(n=3, m=6):
    return Zonotope(RNG.normal(size=n), RNG.normal(size=(n, m)))


def test_linear_map_and_sum_are_exact_on_samples():
    Z, Y = random_zonotope(), random_zonotope()
    M = RNG.normal(size=(2, 3))
    S = (Z.linear_map(M) + Y.linear_map(M)) + np.array([1.0, -2.0])
    a, b = RNG.uniform(-1, 1, Z.G.shape[1]), RNG.uniform(-1, 1, Y.G.shape[1])
    point = M @ (Z.c + Z.G @ a) + M @ (Y.c + Y.G @ b) + np.array([1.0, -2.0])
    for d in RNG.normal(size=(20, 2)):
        assert d @ point <= S.support(d) + 1e-9


def test_support_and_interval_hull_of_a_box():
    Z = Zonotope.from_box([0, -1], [2, 3])
    assert Z.support([1, 0]) == pytest.approx(2)
    assert Z.bounds_along([0, 1]) == pytest.approx((-1, 3))
    lo, hi = Z.interval_hull()
    assert np.allclose(lo, [0, -1]) and np.allclose(hi, [2, 3])


def test_reduce_and_hull_enclosure_over_approximate():
    Z = random_zonotope(3, 30)
    R = Z.reduce(2)
    assert R.G.shape[1] <= 6
    Y = random_zonotope(3, 4)
    H = Z.hull_enclosure(Y)
    for d in RNG.normal(size=(200, 3)):
        assert R.support(d) >= Z.support(d) - 1e-9
        assert H.support(d) >= max(Z.support(d), Y.support(d)) - 1e-9


def test_split_covers_the_original():
    Z = random_zonotope(2, 4)
    A, B = Z.split(2)
    for d in RNG.normal(size=(100, 2)):
        assert max(A.support(d), B.support(d)) == pytest.approx(Z.support(d))


def test_vertices_2d_match_support():
    Z = random_zonotope(2, 5)
    V = Z.vertices_2d()
    assert len(V) == 10
    for d in RNG.normal(size=(50, 2)):
        assert (V @ d).max() == pytest.approx(Z.support(d))


def test_polygon_from_halfspaces_and_distance():
    square = polygon_from_halfspaces(np.array([[1, 0], [-1, 0], [0, 1], [0, -1]]), np.array([1, 1, 1, 1]))
    assert len(square) == 4 and np.allclose(np.abs(square), 1)
    other = square + np.array([5.0, 0.0])
    assert polygon_distance(square, other) == pytest.approx(3.0)
    corner = square + np.array([4.0, 5.0])
    assert polygon_distance(square, corner) == pytest.approx(np.hypot(2, 3))
    assert polygon_distance(square, square + 0.5) == 0.0
    assert len(polygon_from_halfspaces(np.array([[1, 0], [-1, 0]]), np.array([-1, -1]))) == 0


def test_classify_against_polygon():
    normals, offsets = np.array([[1, 0], [-1, 0], [0, 1], [0, -1]]), np.array([2, 2, 2, 2])
    assert classify_polygon(Zonotope.from_box([-1, -1], [1, 1]), normals, offsets) == "hidden"
    assert classify_polygon(Zonotope.from_box([3, 3], [4, 4]), normals, offsets) == "visible"
    assert classify_polygon(Zonotope.from_box([1, 1], [3, 3]), normals, offsets) == "straddling"
    # a thin diagonal zonotope near the corner that only the zonotope's own edge normal separates
    Z = Zonotope([2.6, 2.6], [[0.5, 0.01], [-0.5, 0.01]])
    assert classify_polygon(Z, normals, offsets) == "visible"
