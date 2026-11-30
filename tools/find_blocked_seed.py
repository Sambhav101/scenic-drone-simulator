"""Geometric estimate: how close does the autopilot's planned route pass to buildings? (No Webots.)

This is NOT a flight result. It measures the ideal route (three straight
legs) against the sampled boxes; a real flight drifts, overshoots and
starts the level leg 1 m below its height.

The route, for both modes: up from the start point, level in a straight
line to the point above the goal, down onto the goal. The height of the
level leg is 45 m ("flyover") or goal height + 3 m ("direct") - the same
numbers as in the autopilot's default_config().

Uses: picking scenes for videos, and estimating how often random scenes
are hard. The flight batches themselves are plain random sampling.

Run:  venv/bin/python tools/find_blocked_seed.py FIRST_SEED LAST_SEED OUT.json [flyover|direct]
      (route mode defaults to flyover)
"""

import json
import math
import pathlib
import sys

import scenic


def leg_clearance(start, end, boxes, nearest_obstacle):
    """Smallest centre-to-surface distance along a straight leg, checked every 1/4 m."""
    length = math.dist(start, end)
    steps = max(1, math.ceil(length / 0.25))
    best = (float("inf"), "none")
    for i in range(steps + 1):
        fraction = i / steps
        point = [start[axis] + fraction * (end[axis] - start[axis]) for axis in range(3)]
        best = min(best, nearest_obstacle(point, boxes))
    return best


def level_height(goal, route_mode):
    """Must match cruise_altitude() in the autopilot."""
    if route_mode == "direct":
        return goal[2] + 3.0
    if route_mode == "flyover":
        return 45.0
    raise ValueError(f"unknown route mode {route_mode!r}")


def main():
    project_root = pathlib.Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(project_root))
    from drone.geometry import nearest_obstacle
    from drone.scene_io import sample_scene, scene_to_dict

    first_seed, last_seed = int(sys.argv[1]), int(sys.argv[2])
    out_path = pathlib.Path(sys.argv[3])
    route_mode = sys.argv[4] if len(sys.argv) > 4 else "flyover"
    scenario = scenic.scenarioFromFile(str(project_root / "city_drone.scenic"), params={"numBuildings": 6})

    # DESIGN CHOICE: "close" = a leg passes within 1/2 m of a building (the safety margin);
    # "blocked" = a leg passes through a building (distance 0).
    close_limit = 0.5
    rows = []
    for seed in range(first_seed, last_seed + 1):
        scene, _, _ = sample_scene(scenario, seed, 20000)
        data = scene_to_dict(scene)
        buildings = [box for box in data["obstacles"] if box["name"].startswith("building")]
        # The goal is 1 m from the delivery building's wall by construction, so that
        # building is left out of the descent leg (it would always read about 1 m).
        other_buildings = [box for box in buildings if box["name"] != "building_0"]
        start = data["drone_start"]["position"]
        goal = data["goal"]
        height = level_height(goal, route_mode)
        above_start = [start[0], start[1], height]
        above_goal = [goal[0], goal[1], height]

        climb = leg_clearance(start, above_start, buildings, nearest_obstacle)
        level = leg_clearance(above_start, above_goal, buildings, nearest_obstacle)
        descent = leg_clearance(above_goal, goal, other_buildings, nearest_obstacle)
        smallest = min(climb[0], level[0], descent[0])
        row = {"seed": seed, "level_height_m": height,
               "climb_clearance_m": climb[0], "climb_nearest": climb[1],
               "level_clearance_m": level[0], "level_nearest": level[1],
               "descent_clearance_m": descent[0], "descent_nearest": descent[1],
               "close": smallest < close_limit, "blocked": smallest == 0.0}
        rows.append(row)
        if row["close"]:
            print(row, flush=True)

    close = [row for row in rows if row["close"]]
    blocked = [row for row in rows if row["blocked"]]
    report = {"what": "geometric estimate from sampled scenes, not flight results",
              "route_mode": route_mode, "first_seed": first_seed, "last_seed": last_seed,
              "seeds": len(rows), "close_within_half_m": len(close), "blocked": len(blocked),
              "close_on_climb_leg": sum(1 for row in rows if row["climb_clearance_m"] < close_limit),
              "close_on_level_leg": sum(1 for row in rows if row["level_clearance_m"] < close_limit),
              "close_on_descent_leg": sum(1 for row in rows if row["descent_clearance_m"] < close_limit),
              "found": close, "all_rows": rows}
    out_path.write_text(json.dumps(report, indent=2) + "\n")
    print(f"{route_mode}: {len(close)} of {len(rows)} seeds within 1/2 m, {len(blocked)} of them blocked")


main()
