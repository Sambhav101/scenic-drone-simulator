"""Checkpoint 4: how well did the autopilot track? Reads the controller's own GPS trace.

Run:  venv/bin/python checkpoints/cp4_autopilot/analyse_trace.py TRACE.csv GOAL_X GOAL_Y GOAL_Z
"""

import csv
import json
import math
import sys


def number(row, key):
    return float(row[key])


def horizontal_distance(row, goal):
    return math.hypot(number(row, "x") - goal[0], number(row, "y") - goal[1])


def analyse(rows, goal):
    report = {"goal": goal, "rows": len(rows), "log_duration_s": number(rows[-1], "sim_time")}

    phase_starts = {}
    for row in rows:
        phase_starts.setdefault(row["phase"], number(row, "sim_time"))
    report["phase_start_times_s"] = phase_starts

    report["max_altitude_m"] = max(number(row, "z") for row in rows)
    report["max_abs_roll_rad"] = max(abs(number(row, "roll")) for row in rows)
    report["max_abs_pitch_rad"] = max(abs(number(row, "pitch")) for row in rows)

    climb = [row for row in rows if row["phase"] == "climb"]
    report["climb_sideways_drift_m"] = max(
        math.hypot(number(row, "x") - number(climb[0], "x"), number(row, "y") - number(climb[0], "y")) for row in climb)

    cruise = [row for row in rows if row["phase"] == "cruise"]
    if cruise:
        # speed from positions 25 steps (1/5 s) apart
        speeds = [math.hypot(number(b, "x") - number(a, "x"), number(b, "y") - number(a, "y")) / 0.2
                  for a, b in zip(cruise[::25], cruise[25::25])]
        report["cruise_max_speed_mps"] = max(speeds)
        report["cruise_altitude_min_m"] = min(number(row, "z") for row in cruise)
        report["cruise_altitude_max_m"] = max(number(row, "z") for row in cruise)
        # how far past the goal (along the direction of travel) the drone went
        start_x, start_y = number(cruise[0], "x"), number(cruise[0], "y")
        leg = math.hypot(goal[0] - start_x, goal[1] - start_y)
        progress = [((number(row, "x") - start_x) * (goal[0] - start_x)
                     + (number(row, "y") - start_y) * (goal[1] - start_y)) / leg
                    for row in rows if row["phase"] != "climb"]
        report["cruise_leg_length_m"] = leg
        report["horizontal_overshoot_past_goal_m"] = max(progress) - leg

    lower = [row for row in rows if row["phase"] in ("descend", "final")]
    if lower:
        report["lowest_altitude_after_cruise_m"] = min(number(row, "z") for row in lower)
        report["altitude_undershoot_below_goal_m"] = goal[2] - report["lowest_altitude_after_cruise_m"]
        report["max_horizontal_error_while_descending_m"] = max(horizontal_distance(row, goal) for row in lower)

    inside = [row for row in rows if number(row, "dist_goal") <= 1.0]
    report["first_time_within_1m_s"] = number(inside[0], "sim_time") if inside else None
    report["min_distance_to_goal_m"] = min(number(row, "dist_goal") for row in rows)
    if inside:
        after_arrival = [row for row in rows if number(row, "sim_time") >= number(inside[0], "sim_time")]
        report["max_distance_to_goal_after_arrival_m"] = max(number(row, "dist_goal") for row in after_arrival)
        report["left_the_1m_radius_after_arrival"] = report["max_distance_to_goal_after_arrival_m"] > 1.0
    last = [row for row in rows if number(row, "sim_time") >= report["log_duration_s"] - 10]
    report["last_10s_mean_distance_to_goal_m"] = sum(number(row, "dist_goal") for row in last) / len(last)
    report["last_10s_max_distance_to_goal_m"] = max(number(row, "dist_goal") for row in last)
    report["final_position"] = [number(rows[-1], "x"), number(rows[-1], "y"), number(rows[-1], "z")]
    report["final_phase"] = rows[-1]["phase"]
    return report


def main():
    trace_path = sys.argv[1]
    goal = [float(value) for value in sys.argv[2:5]]
    with open(trace_path) as handle:
        rows = list(csv.DictReader(handle))
    print(json.dumps(analyse(rows, goal), indent=2))


main()
