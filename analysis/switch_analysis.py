"""Mode-switch analysis of the baseline tracking runs (report Section 5 and Table 2).

Run from the project root:   ./venv/bin/python -m analysis.switch_analysis [--waypoint switch_row]
Reads:  results/tracking/baseline/robustness.csv (made by analysis.score_tracking),
        results/tracking/baseline/runs/run_NNN/{controller.csv, trace.csv, scene.json, summary.json},
        results/tracking/baseline_contacts/{robustness.csv, runs/run_NNN/summary.json}
Writes: results/tracking/baseline/switches.csv (one row per Follow -> Reacquire switch), and prints
        every Section 5 number next to the value the midterm report states.

A switch is a controller step whose mode is reacquire after a step in follow. The turn needed at a
switch is the angle between the drone's horizontal velocity (over the 0.1 s before the switch) and
the direction from the drone to the waypoint it must now fly to. The planner replans every 0.1 s,
so at the switch step itself the logged waypoint is often still the Follow one:
    --waypoint replanned   (default) waypoint logged 0.1 s after the switch, i.e. the new one
    --waypoint switch_row  waypoint logged at the switch step (what the midterm report measured)
"""

import argparse
import math
from pathlib import Path

import numpy as np

from analysis.config import default_config
from analysis.data_io import as_bool, column, read_csv_rows, walking_rows, write_csv_rows
from drone.scene_io import read_json

# DESIGN CHOICE: velocity over the last 0.1 s (12 controller steps of 8 ms); the turn results
# hardly move between 0.05 and 0.2 s.
VELOCITY_WINDOW_S = 0.1
OFF_COURSE_DEG = 60.0          # report: "more than 60 degrees away from its new waypoint"
# DESIGN CHOICE: "at a switch" = the 2 s after it (closest approaches in the safety runs came
# 0.3-3.6 s after the switch; 2 s keeps most of the turn and little of the next Follow stretch).
AFTER_SWITCH_S = 2.0


# ---------- pure functions (tested in tests/test_switch_analysis.py) ----------

def controller_arrays(rows):
    """controller.csv rows -> dict of numpy arrays (time = walk_time) plus the mode list."""
    return {
        "t": column(rows, "walk_time"),
        "mode": [row["mode"] for row in rows],
        "pos": np.column_stack([column(rows, "x"), column(rows, "y")]),
        "waypoint": np.column_stack([column(rows, "waypoint_x"), column(rows, "waypoint_y")]),
        "goal": np.array([[float(row["goal_x"] or "nan"), float(row["goal_y"] or "nan")] for row in rows]),
    }


def find_switches(modes):
    """Indices of the steps where the mode turns from follow to reacquire."""
    return [i for i in range(1, len(modes)) if modes[i - 1] == "follow" and modes[i] == "reacquire"]


def windowed_rate(t, values, window_s=VELOCITY_WINDOW_S):
    """Rate of change of values (one row per step, 1D or 2D) over the last window_s seconds.

    The first steps (less than window_s of history) use whatever history there is; step 0 is zero.
    """
    values = np.asarray(values, dtype=float)
    start = np.searchsorted(t, t - window_s, side="left")
    dt = t - t[start]
    rate = np.zeros_like(values)
    moving = dt > 0
    rate[moving] = ((values[moving] - values[start[moving]]).T / dt[moving]).T
    return rate


def angle_deg(u, v):
    """Unsigned angle between two 2D vectors, 0-180 degrees (0 if either is zero)."""
    if not np.any(u) or not np.any(v):
        return 0.0
    return abs(math.degrees(math.atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1])))


def replanned_index(t, modes, i, delay_s):
    """First step at least delay_s after step i, without leaving the reacquire stretch that starts at i."""
    k = i
    while k + 1 < len(t) and modes[k + 1] == "reacquire" and t[k] < t[i] + delay_s:
        k += 1
    return k


def off_course_time(t, vel, pos, waypoint, start, end, limit_deg=OFF_COURSE_DEG):
    """Seconds between steps start and end (inclusive) in which the velocity points more than
    limit_deg away from the direction to the current waypoint."""
    total = 0.0
    for k in range(start, min(end + 1, len(t) - 1)):   # the last step has no length
        if angle_deg(vel[k], waypoint[k] - pos[k]) > limit_deg:
            total += t[k + 1] - t[k]
    return total


def closing_speeds(t, distance, window_s=VELOCITY_WINDOW_S):
    """Speed of approach to the nearest building at every step, in m/s: -d(distance)/dt over the
    last window_s seconds (negative while moving away; 0 at step 0)."""
    return -windowed_rate(t, distance, window_s)


# ---------- reading the runs ----------

def analyse_run(folder, robustness_row, waypoint_choice):
    """Per-switch rows and per-run facts for one run folder.

    robustness_row is the run's row of robustness.csv. The layout ('road' or 'city') and the
    planner's replan period are read from the run's own scene.json.
    """
    scene = read_json(folder / "scene.json")
    layout = scene["params"].get("layout", "city")
    replan_s = scene["follow_settings"]["replan_period_s"]
    ctrl = controller_arrays(read_csv_rows(folder / "controller.csv"))
    t, modes, pos = ctrl["t"], ctrl["mode"], ctrl["pos"]
    vel = windowed_rate(t, pos)
    trace = walking_rows(folder)
    walk_t, d_o = column(trace, "walk_time"), column(trace, "dist_nearest_building")
    switches = []
    for i in find_switches(modes):
        k = replanned_index(t, modes, i, replan_s)
        target = ctrl["waypoint"][k] if waypoint_choice == "replanned" else ctrl["waypoint"][i]
        switches.append({
            "run": folder.name, "seed": robustness_row["seed"], "layout": layout,
            "failed_parts": robustness_row["failed_parts"], "index": i,
            "walk_time_s": float(t[i]),
            "turn_deg": angle_deg(vel[i], target - pos[i]),
            "setpoint_jump_m": float(np.linalg.norm(ctrl["goal"][k] - ctrl["goal"][i - 1])),
        })
    closest_t = float(walk_t[np.argmin(d_o)])
    closing = closing_speeds(walk_t, d_o)
    after_switch = np.zeros(len(walk_t), dtype=bool)
    for s in switches:
        after_switch |= (walk_t >= s["walk_time_s"]) & (walk_t <= s["walk_time_s"] + AFTER_SWITCH_S)
    # The last switch before the closest approach to a building (none: both values stay nan).
    before = [s for s in switches if s["walk_time_s"] <= closest_t]
    closest_after_switch_s = off_course_s = math.nan
    if before:
        last = before[-1]
        closest_after_switch_s = closest_t - last["walk_time_s"]
        off_course_s = off_course_time(t, vel, pos, ctrl["waypoint"], last["index"],
                                       int(np.searchsorted(t, closest_t)))
    return {
        "run": folder.name, "layout": layout, "row": robustness_row,
        "satisfied": as_bool(robustness_row["satisfied"]),
        "failed_parts": robustness_row["failed_parts"].split("+"),
        "switches": switches,
        "mean_d_h": float(np.mean(column(trace, "dist_horizontal_to_person"))),
        "max_closing_mps": float(closing.max()),
        "max_closing_after_switch_mps": float(closing[after_switch].max()) if after_switch.any() else 0.0,
        "speed_mps": scene["walk_speed_mps"],
        "closest_after_switch_s": closest_after_switch_s,
        "off_course_s": off_course_s,
    }


def touched_building(folder):
    """Did Webots report a contact between the drone and a building during the walk?

    The recorder (drone/tracking_log.py) counts these steps in summary.json, walking steps only."""
    return read_json(folder / "summary.json").get("touch_steps", 0) > 0


# ---------- the Section 5 numbers ----------

def span(values, digits=1):
    """'low-high' of the values; nan values are left out and counted."""
    values = list(values)
    kept = [v for v in values if not math.isnan(v)]
    text = f"{min(kept):.{digits}f}-{max(kept):.{digits}f}" if kept else "none"
    missing = len(values) - len(kept)
    return text + (f" ({missing} without a value)" if missing else "")


def n_failed(runs):
    return sum(not run["satisfied"] for run in runs)


def turns_needed(runs):
    """Turn needed (degrees) at every switch of the given runs."""
    return [s["turn_deg"] for run in runs for s in run["switches"]]


def section5_numbers(base, contacts, waypoint_choice):
    """[(claim, report value, recomputed value)] plus the per-run results of analyse_run."""
    runs = [analyse_run(base / "runs" / row["run"], row, waypoint_choice)
            for row in read_csv_rows(base / "robustness.csv")]
    rob = [run["row"] for run in runs]
    road = [run for run in runs if run["layout"] == "road"]
    city = [run for run in runs if run["layout"] == "city"]
    failed = [run for run in runs if not run["satisfied"]]
    parts = ("safety", "near", "seen")
    violating = {p: [run for run in runs if p in run["failed_parts"]] for p in parts}
    safety_runs = violating["safety"]
    road_turns, city_turns, safety_turns = (turns_needed(group) for group in (road, city, safety_runs))
    city_fail_rate = n_failed(city) / len(city)
    logged = [run for run in safety_runs if (contacts / "runs" / run["run"]).exists()]
    contact_runs = [run["run"] for run in logged if touched_building(contacts / "runs" / run["run"])]
    no_contact = [run["row"] for run in logged if run["run"] not in contact_runs]
    rerun = {r["run"]: r["robustness"] for r in read_csv_rows(contacts / "robustness.csv")}
    same = sum(rerun.get(r["run"]) == r["robustness"] for r in rob if r["run"] in rerun)
    lost = max(rob, key=lambda r: float(r["longest_hidden_s"]))   # the report's run 9
    claims = [
        ("Runs satisfying phi", "26 of 40", f"{len(runs) - len(failed)} of {len(runs)}"),
        ("Mean computing time per run", "about 32 s", f"{np.mean([float(r['wall_clock_s']) for r in rob]):.1f} s"),
        ("Runs where the target was hidden at some point", "39 of 40",
         f"{sum(float(r['hidden_fraction']) > 0 for r in rob)} of {len(rob)}"),
        ("First 30 scenes re-flown: identical robustness", "30 of 30", f"{same} of {len(rerun)}"),
        ("Table 2: runs violating safety / near / seen", "6 / 9 / 10",
         " / ".join(str(len(violating[p])) for p in parts)),
        ("Table 2: runs violating only that part", "1 / 3 / 2",
         " / ".join(str(sum(run["failed_parts"] == [p] for run in runs)) for p in parts)),
        ("Table 2: worst safety / near / seen", "0.15 m / 44.2 m / 39.0 s",
         f"{min(float(r['closest_building_m']) for r in rob):.2f} m / "
         f"{max(float(r['farthest_from_person_m']) for r in rob):.1f} m / "
         f"{float(lost['longest_hidden_s']):.1f} s"),
        ("Table 2: runs violating any part; worst rho", "14; -29.2",
         f"{len(failed)}; {min(float(r['robustness']) for r in rob):.1f}"),
        ("Safety runs: closest approach after the last switch", "0.3-3.6 s",
         span(run["closest_after_switch_s"] for run in safety_runs) + " s"),
        ("Safety runs: setpoint jump at a switch", "5.7-6.1 m",
         span((s["setpoint_jump_m"] for run in safety_runs for s in run["switches"]), 2) + " m"),
        (f"Safety runs: time > {OFF_COURSE_DEG:.0f} deg off the waypoint, switch to closest approach",
         "0.5-1.9 s", span(run["off_course_s"] for run in safety_runs) + " s"),
        ("Safety runs with a Webots contact", "5 of 6",
         f"{len(contact_runs)} of {len(logged)} logged, {len(safety_runs)} in all ({', '.join(contact_runs)})"),
        ("Closest approach of the safety run without contact", "0.35 m",
         ", ".join(f"{r['run']} {float(r['closest_building_m']):.2f} m" for r in no_contact) or "none"),
        ("Run 9 (longest hidden): longest hidden / farthest", "39.0 s / 44.2 m",
         f"{lost['run']}: {float(lost['longest_hidden_s']):.1f} s / {float(lost['farthest_from_person_m']):.1f} m"),
        ("Runs failing only 'near': by how much", "0.8-1.7 m",
         span(-float(run["row"]["near"]) for run in runs if run["failed_parts"] == ["near"]) + " m"),
        ("Passing runs: mean distance to the target", "8.9 m",
         f"{np.mean([run['mean_d_h'] for run in runs if run['satisfied']]):.1f} m (mean of per-run means)"),
        ("Road runs failing", "0 of 10", f"{n_failed(road)} of {len(road)}"),
        ("P(all 10 road runs pass at the city failure rate)", "0.002",
         f"{(1 - city_fail_rate) ** len(road):.4f} (city rate {city_fail_rate:.3f})"),
        ("Switches per run, road vs city", "2.3 vs 1.2",
         f"{len(road_turns) / len(road):.1f} vs {len(city_turns) / len(city):.1f} "
         f"({len(road_turns)} and {len(city_turns)} switches)"),
        ("Mean target speed, road vs city", "similar",
         f"{np.mean([run['speed_mps'] for run in road]):.2f} vs "
         f"{np.mean([run['speed_mps'] for run in city]):.2f} m/s"),
        ("Road switches: turn needed, max (median)", "33 (15) deg",
         f"{max(road_turns):.1f} ({np.median(road_turns):.1f}) deg"),
        ("Road runs: fastest approach to a wall, whole walk / 2 s after a switch", "<= 0.4 m/s",
         f"{max(run['max_closing_mps'] for run in road):.2f} / "
         f"{max(run['max_closing_after_switch_mps'] for run in road):.2f} m/s"),
        ("City switches needing > 90 deg", "32% of 37",
         f"{100 * np.mean(np.array(city_turns) > 90):.0f}% of {len(city_turns)}"),
        ("Safety runs: median turn needed", "84 deg",
         f"{np.median(safety_turns):.1f} deg ({len(safety_turns)} switches)"),
        ("Road runs: longest hidden", "<= 4.0 s",
         f"{max(float(run['row']['longest_hidden_s']) for run in road):.1f} s"),
    ]
    return claims, runs


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--waypoint", choices=("replanned", "switch_row"), default="replanned")
    args = parser.parse_args()
    tracking = default_config()["results"] / "tracking"
    base, contacts = tracking / "baseline", tracking / "baseline_contacts"
    claims, runs = section5_numbers(base, contacts, args.waypoint)
    switches = [s for run in runs for s in run["switches"]]
    columns = ["run", "seed", "layout", "failed_parts", "walk_time_s", "turn_deg", "setpoint_jump_m"]
    write_csv_rows(base / "switches.csv",
                   [{**s, "walk_time_s": f"{s['walk_time_s']:.3f}", "turn_deg": f"{s['turn_deg']:.1f}",
                     "setpoint_jump_m": f"{s['setpoint_jump_m']:.2f}"} for s in switches], columns)
    print(f"Turn measured toward the waypoint: {args.waypoint}. Wrote {base / 'switches.csv'}\n")
    width = max(len(claim) for claim, _, _ in claims)
    print(f"{'Claim':<{width}}  {'Report':<26}  Recomputed")
    for claim, report, ours in claims:
        print(f"{claim:<{width}}  {report:<26}  {ours}")


if __name__ == "__main__":
    main()
