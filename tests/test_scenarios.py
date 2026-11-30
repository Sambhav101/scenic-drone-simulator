"""Scenic scenarios sampled without Webots: do the samples meet what the scenario promises?"""

import math
import random
from pathlib import Path

import numpy as np
import pytest
import scenic
from shapely.geometry import LineString, Polygon

from drone.geometry import footprint_corners
from drone.scene_io import scene_to_dict
from drone.walk import default_walk_settings, generate_walk


@pytest.fixture(scope="module")
def alley_scenes():
    scenario = scenic.scenarioFromFile(str(Path(__file__).resolve().parents[1] / "tracking_alley.scenic"))
    scenes = []
    for seed in range(6):
        random.seed(seed)
        np.random.seed(seed)
        scene, _ = scenario.generate(maxIterations=20000)
        scenes.append((scene, scene_to_dict(scene)))
    return scenes


def test_alley_road_is_two_parallel_buildings_the_sampled_width_apart(alley_scenes):
    for scene, data in alley_scenes:
        first, second = data["obstacles"][:2]
        gap = Polygon(footprint_corners(first)).distance(Polygon(footprint_corners(second)))
        assert gap == pytest.approx(float(scene.params["roadWidth"]), abs=1e-6)
        assert 4 <= gap <= 7
        assert first["yaw"] == pytest.approx(second["yaw"])
        for box in (first, second):
            assert box["centre"][2] - box["size"][2] / 2 == pytest.approx(0, abs=1e-3)   # stands on the ground (Scenic leaves 0.05 mm)


def test_alley_other_buildings_keep_away_from_the_road(alley_scenes):
    # Also checks that Scenic captured each loop's building in its requirement.
    for _, data in alley_scenes:
        road, others = data["obstacles"][:2], data["obstacles"][2:]
        assert len(others) == 2
        assert all(math.dist(o["centre"][:2], r["centre"][:2]) >= 32 for o in others for r in road)


def test_alley_walk_exists_and_keeps_clear_of_every_building(alley_scenes):
    settings = {**default_walk_settings(), "route": "alley"}
    for seed, (_, data) in enumerate(alley_scenes):
        walk = generate_walk(data["obstacles"], data["drone_start"]["position"], 1.2, seed, settings)
        assert data["drone_start"]["position"][2] == pytest.approx(0.1, abs=1e-3)
        path = LineString(walk.waypoints)
        assert min(Polygon(footprint_corners(box)).distance(path) for box in data["obstacles"]) >= 1.0 - 1e-9
