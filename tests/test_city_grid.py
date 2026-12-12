"""The grid city: the pure layout, the Scenic scenario that draws it, and the walks on it."""

import random
from pathlib import Path

import numpy as np
import pytest
import scenic
from shapely.geometry import LineString, Polygon, box as rectangle

from drone import city_grid as grid
from drone.geometry import footprint_corners, horizontal_distance
from drone.looks import ground_look
from drone.scene_io import scene_to_dict
from drone.walk import WALK_STYLES, default_walk_settings, generate_walk

ROOT = Path(__file__).resolve().parents[1]


def plan_from(seed, p_high=0.3, p_low=0.3):
    rng = np.random.default_rng(seed)
    return grid.city_plan(rng.random(2), rng.random(2), p_high, p_low, rng.random(9),
                          rng.random(grid.BUILDINGS * grid.NUMBERS_PER_BUILDING), rng.random(9 * grid.NUMBERS_PER_ALLEY))


def footprints(plan):
    return [Polygon(footprint_corners({"centre": (x, y, h / 2), "size": [w, l, h], "yaw": 0.0}))
            for x, y, w, l, h in plan["buildings"]]


@pytest.mark.parametrize("seed", range(20))
def test_buildings_are_disjoint_inside_their_blocks_and_the_city(seed):
    plan = plan_from(seed)
    assert len(plan["buildings"]) == grid.BUILDINGS
    polygons = footprints(plan)
    half = grid.CITY_SIZE_M / 2 - grid.RING_M
    for k, polygon in enumerate(polygons):
        block = plan["blocks"][k // grid.LOTS ** 2]
        assert polygon.within(rectangle(block["x0"], block["y0"], block["x1"], block["y1"]))
        assert polygon.bounds[0] >= -half - 1e-9 and polygon.bounds[2] <= half + 1e-9
        assert all(not polygon.intersects(other) for other in polygons[:k])


def test_streets_are_the_drawn_width_apart_and_at_least_the_minimum():
    plan = plan_from(3)
    block = plan["blocks"]
    assert block[1]["x0"] - block[0]["x1"] == pytest.approx(plan["street_widths_x"][0])
    assert block[2]["x0"] - block[1]["x1"] == pytest.approx(plan["street_widths_x"][1])
    assert block[3]["y0"] - block[0]["y1"] == pytest.approx(plan["street_widths_y"][0])
    assert min(plan["street_widths_x"] + plan["street_widths_y"]) >= grid.STREET_WIDTH_M[0] - 1e-9
    assert plan["streets_x"][0] == pytest.approx((block[0]["x1"] + block[1]["x0"]) / 2)


def test_each_district_keeps_to_its_height_and_setback_range():
    for seed in range(10):
        plan = plan_from(seed, 0.35, 0.35)
        for k, (x, y, w, l, h) in enumerate(plan["buildings"]):
            block = plan["blocks"][k // grid.LOTS ** 2]
            rules = grid.DISTRICTS[block["district"]]
            assert rules["height_m"][0] <= h <= rules["height_m"][1]
            if block["alley"] is None:
                lot_w, lot_l = (block["x1"] - block["x0"]) / grid.LOTS, (block["y1"] - block["y0"]) / grid.LOTS
                assert lot_w - w >= 2 * rules["setback_m"][0] - 1e-9 and lot_l - l >= 2 * rules["setback_m"][0] - 1e-9


def test_district_shares_decide_the_block_types():
    assert grid.district_of(0.1, 0.3, 0.3) == "high"
    assert grid.district_of(0.4, 0.3, 0.3) == "low"
    assert grid.district_of(0.9, 0.3, 0.3) == "mid"
    assert {b["district"] for b in plan_from(0, 1.0, 0.0)["blocks"]} == {"high"}
    assert {b["district"] for b in plan_from(0, 0.0, 1.0)["blocks"]} == {"low"}


def test_street_points_lie_on_a_street_centre_line_or_the_ring_road():
    plan = plan_from(1)
    ring = grid.CITY_SIZE_M / 2 - grid.RING_M / 2
    for axis_u in (0.1, 0.9):
        for street_u in (0.0, 0.3, 0.6, 0.99):
            x, y = grid.street_point(plan, axis_u, street_u, 0.5)
            fixed = x if axis_u < 0.5 else y
            assert any(abs(fixed - c) < 1e-9 for c in (*plan["streets_x" if axis_u < 0.5 else "streets_y"], -ring, ring))


@pytest.fixture(scope="module")
def scenes():
    scenario = scenic.scenarioFromFile(str(ROOT / "tracking_city_grid.scenic"), params={"stepCallback": None})
    result = []
    for seed in range(9100, 9108):
        random.seed(seed)
        np.random.seed(seed)
        scene, _ = scenario.generate(maxIterations=20000)
        result.append((scene, scene_to_dict(scene)))
    return result


def test_scenario_draws_the_planned_city_and_a_clear_drone_start(scenes):
    for scene, data in scenes:
        boxes = data["obstacles"]
        assert len(boxes) == grid.BUILDINGS and scene.params["layout"] == "grid"
        assert all(b["yaw"] == pytest.approx(0) and b["centre"][2] - b["size"][2] / 2 == pytest.approx(0, abs=1e-3) for b in boxes)
        assert min(horizontal_distance(data["drone_start"]["position"], b) for b in boxes) >= 3 - 1e-6
        assert sum(scene.params["cityLayout"]["districts"].values()) == grid.BLOCKS ** 2
        assert scene.params["walkStyle"] in WALK_STYLES


def test_a_walk_exists_for_every_style_and_keeps_clear_of_buildings(scenes):
    for scene, data in scenes[:3]:
        for style in WALK_STYLES:
            settings = {**default_walk_settings(), "style": style, "block_half_m": grid.CITY_SIZE_M / 2}
            walk = generate_walk(data["obstacles"], data["drone_start"]["position"], 1.2, int(scene.params["walkSeed"]), settings)
            route = LineString(walk.waypoints)
            assert min(Polygon(footprint_corners(b)).distance(route) for b in data["obstacles"]) >= 1.0 - 1e-9


def test_ground_slab_is_a_flat_picture_without_collision():
    text = ground_look((10.0, -5.0, 40.0, 30.0, "low"), 4)
    assert text.startswith("DEF LOOK_BLOCK_4 Pose") and "translation 10.0000 -5.0000 0.0200" in text
    assert "Solid" not in text and "size 40.0000 30.0000 0.0400" in text


def test_alley_is_exactly_its_drawn_width_between_building_faces():
    seen = 0
    for seed in range(30):
        plan = plan_from(seed)
        polygons = footprints(plan)
        for index, block in enumerate(plan["blocks"]):
            alley = block["alley"]
            if alley is None:
                continue
            seen += 1
            assert grid.ALLEY_WIDTH_M[0] - 1e-9 <= alley["width"] <= grid.ALLEY_WIDTH_M[1] + 1e-9
            lots = polygons[index * grid.LOTS ** 2:(index + 1) * grid.LOTS ** 2]
            index_axis = 0 if alley["axis"] == "y" else 1        # the alley splits this coordinate
            middle = (block["x0"] + block["x1"]) / 2 if index_axis == 0 else (block["y0"] + block["y1"]) / 2
            low = max(p.bounds[index_axis + 2] for p in lots if p.bounds[index_axis + 2] <= middle)
            high = min(p.bounds[index_axis] for p in lots if p.bounds[index_axis] >= middle)
            assert high - low == pytest.approx(alley["width"])
    assert seen > 40            # about 60% of 9 blocks in 30 cities
    shares = [p["alley"] is not None for seed in range(60) for p in plan_from(seed)["blocks"]]
    assert 0.45 < sum(shares) / len(shares) < 0.75


def test_alley_slabs_follow_the_block_slabs_in_the_ground_picture():
    plan = plan_from(2)
    slabs = grid.ground_slabs(plan)
    alleys = [b for b in plan["blocks"] if b["alley"]]
    assert len(slabs) == grid.BLOCKS ** 2 + len(alleys)
    assert [slab[4] for slab in slabs[grid.BLOCKS ** 2:]] == ["alley"] * len(alleys)
