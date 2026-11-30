"""Score every drone flight of both batches with stl_robustness.drone_robustness.

Run from the project root:   ./venv/bin/python -m analysis.score_drone
Reads:  results/drone/<batch>/flights.csv and flights/flight_NNN/{trace.csv, scene.json}
Writes: results/drone/<batch>/robustness.csv   (batch = direct, flyover_45m)
"""

import numpy as np

import stl_robustness
from analysis.config import default_config
from analysis.data_io import as_bool, load_flights_table, load_scene, load_trace, write_csv_rows
from analysis.geometry import delivery_building_name, sideways_stray


def touched_flag(flight_row):
    """Did the flight touch an obstacle, per flights.csv?

    The direct batch has a `touched` column; in the older fly-over batch the
    same fact is the `crashed` column (see results/drone/flyover_45m/STATUS.md).
    """
    return as_bool(flight_row["touched"] if "touched" in flight_row else flight_row["crashed"])


def hit_group(touched, touched_obstacle, delivery_building):
    """Failure group used as a starting point for stage 3."""
    if not touched:
        return "none"
    return "delivery_building" if touched_obstacle == delivery_building else "other_building"


def score_flight(config, batch, flight_row):
    """One row of robustness.csv for one flight."""
    flight = int(flight_row["flight"])
    trace = load_trace(config, batch, flight)
    scene = load_scene(config, batch, flight)
    result = stl_robustness.drone_robustness(
        trace["sim_time"], trace["dist_nearest_obstacle"], trace["dist_goal"])
    closest = int(np.argmin(trace["dist_nearest_obstacle"]))
    closest_goal = int(np.argmin(trace["dist_goal"]))
    touch_steps = np.flatnonzero(trace["touching_obstacle"])
    first_touch = f"{trace['sim_time'][touch_steps[0]]:.3f}" if len(touch_steps) else ""
    arrived = as_bool(flight_row["arrived"])
    crashed = as_bool(flight_row["crashed"])
    touched = touched_flag(flight_row)
    delivery = delivery_building_name(scene)
    # Cross-check against the flags the simulator-side code wrote: a flight
    # that arrived and never touched anything "should" satisfy the rule, and
    # one that did not arrive or touched something should not. Any row where
    # this differs is reported, not hidden.
    flags_say_ok = arrived and not touched
    return {
        "flight": flight,
        "seed": int(flight_row["seed"]),
        "steps": len(trace["sim_time"]),
        "safety": f"{result['safety']:.4f}",
        "reach": f"{result['reach']:.4f}",
        "robustness": f"{result['robustness']:.4f}",
        "satisfied": result["satisfied"],
        "safety_failed": not stl_robustness.is_satisfied(result["safety"]),
        "reach_failed": not stl_robustness.is_satisfied(result["reach"]),
        "closest_obstacle_m": f"{trace['dist_nearest_obstacle'][closest]:.4f}",
        "closest_obstacle_name": trace["nearest_obstacle"][closest],
        "closest_obstacle_time_s": f"{trace['sim_time'][closest]:.3f}",
        "closest_goal_m": f"{trace['dist_goal'].min():.4f}",
        "closest_goal_time_s": f"{trace['sim_time'][closest_goal]:.3f}",
        "first_touch_time_s": first_touch,
        "arrived_flag": arrived,
        "touched_flag": touched,
        "crashed_flag": crashed,
        "satisfied_agrees_with_flags": result["satisfied"] == flags_say_ok,
        "touched_obstacle": flight_row["touched_obstacle"],
        "delivery_building": delivery,
        "hit_group": hit_group(touched, flight_row["touched_obstacle"], delivery),
        "sideways_stray_m": f"{sideways_stray(trace, scene):.2f}",
    }


def score_batch(config, batch):
    """Score one batch, write its CSV, return the rows."""
    rows = [score_flight(config, batch, row) for row in load_flights_table(config, batch)]
    write_csv_rows(config["drone_dir"] / batch / "robustness.csv", rows, list(rows[0].keys()))
    return rows


def main():
    config = default_config()
    for batch in config["drone_batches"]:
        rows = score_batch(config, batch)
        satisfied = sum(r["satisfied"] for r in rows)
        disagree = [r["flight"] for r in rows if not r["satisfied_agrees_with_flags"]]
        print(f"{batch}: {len(rows)} flights, {satisfied} satisfied, "
              f"flights where 'satisfied' disagrees with the flags: {disagree}")


if __name__ == "__main__":
    main()
