"""Hand-checkable tests for the small helpers in analysis/ (no result files needed)."""

import math

import pytest

from analysis.geometry import delivery_building_name, footprint_corners, horizontal_distance_to_footprint
from analysis.stats import mean_and_standard_error, wilson_interval


def test_wilson_interval_half():
    # 5 of 10 with z = 2: centre 1/2, half-width 2*sqrt(0.025 + 0.01)/1.4.
    low, high = wilson_interval(5, 10, 2)
    half = 2 * math.sqrt(0.035) / 1.4
    assert low == pytest.approx(0.5 - half)
    assert high == pytest.approx(0.5 + half)


def test_wilson_interval_zero_successes_stays_inside_0_1():
    low, high = wilson_interval(0, 25, 1.959964)
    assert low == pytest.approx(0)
    assert 0 < high < 1


def test_wilson_interval_needs_runs():
    with pytest.raises(ValueError):
        wilson_interval(0, 0, 2)


def test_mean_and_standard_error():
    # values 1, 2, 3: mean 2, sample std 1, standard error 1/sqrt(3).
    mean, error = mean_and_standard_error([1, 2, 3])
    assert mean == pytest.approx(2)
    assert error == pytest.approx(1 / math.sqrt(3))


def box(name, centre, size, yaw):
    return {"name": name, "centre": list(centre), "size": list(size), "yaw": yaw}


def test_footprint_unturned():
    corners = footprint_corners(box("building_0", (10, 20, 5), (4, 2, 10), 0))
    assert sorted(map(tuple, corners.round(9))) == [(8, 19), (8, 21), (12, 19), (12, 21)]


def test_footprint_quarter_turn_swaps_width_and_length():
    corners = footprint_corners(box("building_0", (0, 0, 5), (4, 2, 10), math.pi / 2))
    assert sorted(map(tuple, corners.round(9) + 0.0)) == [(-1, -2), (-1, 2), (1, -2), (1, 2)]


def test_distance_to_footprint():
    b = box("building_0", (0, 0, 5), (4, 2, 10), 0)
    assert horizontal_distance_to_footprint((0, 0), b) == 0          # inside
    assert horizontal_distance_to_footprint((5, 0), b) == pytest.approx(3)   # 3 m off the face
    assert horizontal_distance_to_footprint((5, 5), b) == pytest.approx(5)   # corner: 3-4-5


def test_delivery_building_is_the_one_next_to_the_balcony():
    scene = {"obstacles": [
        box("building_0", (0, 0, 5), (4, 4, 10), 0),
        box("building_1", (30, 0, 5), (4, 4, 10), 0),
        box("balcony_0", (27, 0, 5), (2, 3, 0.2), 0),
    ]}
    assert delivery_building_name(scene) == "building_1"


def test_city_maps_draw_buildings_only():
    from analysis.fig_city_maps import building_boxes
    scene = {"obstacles": [{"name": "building_0"}, {"name": "balcony_0"}, {"name": "building_1"}]}
    assert [box["name"] for box in building_boxes(scene)] == ["building_0", "building_1"]
