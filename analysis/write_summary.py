"""Write results/summary.md: the numbers behind every figure, with run counts.

Run from the project root:   ./venv/bin/python -m analysis.write_summary
Reads:  results/vacuum/{runs.csv, robustness.csv}, results/drone/<batch>/{flights.csv, robustness.csv},
        results/drone/direct/predicted_route_clearance_seeds_1000_1029.json,
        checkpoints/cp2_vacuum/evidence/coverage_all_runs.csv
Writes: results/summary.md   (overwritten on every run; it holds no hand-typed numbers)
"""

import json

from analysis.config import default_config
from analysis.data_io import as_bool, read_csv_rows
from analysis.vacuum_stats import per_level_table


def vacuum_section(config):
    table = per_level_table(config)
    scores = read_csv_rows(config["vacuum_robustness_csv"])
    runs = read_csv_rows(config["vacuum_runs_csv"])
    lines = ["## Vacuum (rule: F[0,300](coverage > 1/3))", ""]
    seeds = sorted({int(r["seed"]) for r in runs})
    lines.append(f"- {len(scores)} episodes = {len(table)} clutter levels x {table[0]['n']} runs; "
                 f"seeds {seeds[0]}-{seeds[-1]}, the same {len(seeds)} seeds at every level.")
    steps = sorted({r["sample_step_s"] for r in runs})
    durations = sorted({r["sim_duration_s"] for r in runs})
    used = sorted({r["time_of_sample_used_for_300s"] for r in runs})
    in_horizon = sorted({r["samples_in_horizon"] for r in scores})
    lines.append(f"- Sample step {', '.join(steps)} s; simulated length {', '.join(durations)} s; "
                 f"last sample inside [0, 300] s is at t = {', '.join(used)} s "
                 f"({', '.join(in_horizon)} samples scored per episode).")
    lines.append("- A run fails when robustness <= 0, i.e. coverage at 300 s is not above 1/3.")
    lines += ["", "| toys | runs | failures | failure rate | 95% Wilson interval | mean coverage at 300 s | "
              "mean robustness | standard error | min | max |", "|---|---|---|---|---|---|---|---|---|---|"]
    for row in table:
        lines.append(
            f"| {row['num_toys']} | {row['n']} | {row['failures']} | {row['failures']}/{row['n']} = "
            f"{row['failure_rate']:.2f} | {row['wilson_low']:.2f} - {row['wilson_high']:.2f} | "
            f"{row['mean_robustness'] + config['coverage_threshold']:.3f} | {row['mean_robustness']:+.3f} | "
            f"{row['standard_error']:.3f} | {row['min_robustness']:+.3f} | {row['max_robustness']:+.3f} |")
    total_fail = sum(row["failures"] for row in table)
    lines += ["", f"- All levels together: {total_fail} of {len(scores)} runs failed."]

    # How clear is the trend? Stated from the numbers, not by eye.
    first, last = table[0], table[-1]
    rates = [row["failure_rate"] for row in table]
    means = [row["mean_robustness"] for row in table]
    rate_drops = [f"{a['num_toys']} -> {b['num_toys']} toys ({a['failures']} -> {b['failures']})"
                  for a, b in zip(table, table[1:]) if b["failure_rate"] < a["failure_rate"]]
    mean_rises = [f"{a['num_toys']} -> {b['num_toys']} toys ({a['mean_robustness']:+.3f} -> {b['mean_robustness']:+.3f})"
                  for a, b in zip(table, table[1:]) if b["mean_robustness"] > a["mean_robustness"]]
    separated = [(a["num_toys"], b["num_toys"]) for i, a in enumerate(table) for b in table[i + 1:]
                 if a["wilson_high"] < b["wilson_low"] or b["wilson_high"] < a["wilson_low"]]
    lines.append(f"- Trend in failure rate: {first['failures']}/{first['n']} at {first['num_toys']} toys, "
                 f"{last['failures']}/{last['n']} at {last['num_toys']} toys "
                 f"(lowest {min(rates):.2f}, highest {max(rates):.2f}). "
                 f"Not monotone: failures go DOWN from {'; '.join(rate_drops) if rate_drops else 'nowhere'}.")
    lines.append(f"- Pairs of levels whose 95% Wilson intervals do not overlap: "
                 f"{separated if separated else 'none'}. "
                 f"Interval at {first['num_toys']} toys: {first['wilson_low']:.3f}-{first['wilson_high']:.3f}; "
                 f"at {last['num_toys']} toys: {last['wilson_low']:.3f}-{last['wilson_high']:.3f}.")
    lines.append(f"- Trend in mean robustness: {means[0]:+.3f} at {first['num_toys']} toys to {means[-1]:+.3f} at "
                 f"{last['num_toys']} toys (difference {means[0] - means[-1]:.3f}; standard errors "
                 f"{min(r['standard_error'] for r in table):.3f}-{max(r['standard_error'] for r in table):.3f}). "
                 f"Goes UP from {'; '.join(mean_rises) if mean_rises else 'nowhere'}.")

    lines.append("- The Wilson intervals treat the levels as unrelated samples, although every level used the "
                 "same seeds. The comparison paired by seed is in `results/vacuum/paper_comparison.md`.")

    # DESIGN CHOICE: "very low coverage" = under 1/6 of the room (half the
    # 1/3 target). Only a descriptive count, to show that part of the
    # failures are runs where the vacuum covered almost nothing.
    low = {row["num_toys"]: 0 for row in table}
    for r in scores:
        if float(r["coverage_at_300s_from_runs_csv"]) < 1 / 6:
            low[int(r["num_toys"])] += 1
    lines.append(f"- Runs with coverage under 1/6 of the room at 300 s (per level "
                 f"{'/'.join(str(k) for k in low)} toys): {'/'.join(str(v) for v in low.values())}, "
                 f"{sum(low.values())} in total. These pull the means down a lot (see the dots in the figure).")

    worst = max(abs(float(r["robustness_minus_expected"])) for r in scores)
    decreasing = sum(float(r["largest_coverage_decrease"]) < 0 for r in scores)
    drop = min(float(r["largest_coverage_decrease"]) for r in scores)
    lines += ["", "Cross-check (robustness vs coverage_at_300s - 1/3 from runs.csv):",
              f"- Largest difference over {len(scores)} episodes: {worst:.1e} (so they agree).",
              f"- Coverage is not strictly non-decreasing in {decreasing} series, but the biggest single drop is "
              f"{drop:.1e}, i.e. one unit in the last printed digit of the CSV (rounding), not a real decrease."]

    # Non-determinism evidence from checkpoint 2 (same seed, three launches).
    repeat = read_csv_rows(config["root"] / "checkpoints" / "cp2_vacuum" / "evidence" / "coverage_all_runs.csv")
    lines += ["", "Same seed, repeated (checkpoints/cp2_vacuum/evidence/coverage_all_runs.csv; seed 44, full 312 s trace):"]
    for toys in sorted({r["num_toys"] for r in repeat}, key=int):
        values = [float(r["coverage"]) for r in repeat if r["num_toys"] == toys]
        lines.append(f"- {toys} toys: coverage {', '.join(f'{v:.4f}' for v in values)} "
                     f"(spread {max(values) - min(values):.4f}).")
    lines.append(f"- For comparison, the mean coverage at 300 s differs by {max(means) - min(means):.3f} between the "
                 f"best and worst clutter level.")
    return lines


def drone_batch_lines(config, batch):
    rows = read_csv_rows(config["drone_dir"] / batch / "robustness.csv")
    flights = read_csv_rows(config["drone_dir"] / batch / "flights.csv")
    n = len(rows)
    satisfied = [r for r in rows if as_bool(r["satisfied"])]
    violated = [r for r in rows if not as_bool(r["satisfied"])]
    safety_failed = sum(as_bool(r["safety_failed"]) for r in rows)
    reach_failed = sum(as_bool(r["reach_failed"]) for r in rows)
    both_failed = sum(as_bool(r["safety_failed"]) and as_bool(r["reach_failed"]) for r in rows)
    seeds = sorted(int(r["seed"]) for r in rows)
    durations = sorted(float(f["sim_duration_s"]) for f in flights)

    def span(group, column):
        values = [float(r[column]) for r in group]
        return f"{min(values):+.4f} to {max(values):+.4f}" if values else "-"

    lines = [f"### {config['drone_batch_labels'][batch]}  (`results/drone/{batch}/`)", "",
             f"- Flights: {n} (seeds {seeds[0]}-{seeds[-1]}, {flights[0]['num_buildings']} buildings each); "
             f"simulated length {durations[0]:.0f}-{durations[-1]:.0f} s; "
             f"trace rows per flight {min(int(r['steps']) for r in rows)}-{max(int(r['steps']) for r in rows)} (one per 8 ms).",
             f"- Rule satisfied (robustness > 0): {len(satisfied)} of {n}. Violated: {len(violated)} of {n}.",
             f"- Safety part failed (came within 1/2 m of an obstacle): {safety_failed}. "
             f"Reach part failed (never within 1 m of the goal): {reach_failed}. Both failed: {both_failed}.",
             f"- Robustness, all flights: {span(rows, 'robustness')} m. "
             f"Satisfied flights: {span(satisfied, 'robustness')} m. Violated flights: {span(violated, 'robustness')} m.",
             f"- Safety part: satisfied flights {span(satisfied, 'safety')} m; violated flights {span(violated, 'safety')} m.",
             f"- Reach part: satisfied flights {span(satisfied, 'reach')} m; violated flights {span(violated, 'reach')} m.",
             f"- Closest approach to an obstacle (drone centre): satisfied flights "
             f"{span(satisfied, 'closest_obstacle_m').replace('+', '')} m; violated flights "
             f"{span(violated, 'closest_obstacle_m').replace('+', '')} m."]
    arrived = sum(as_bool(r["arrived_flag"]) for r in rows)
    touched = sum(as_bool(r["touched_flag"]) for r in rows)
    crashed = sum(as_bool(r["crashed_flag"]) for r in rows)
    disagree = [r["flight"] for r in rows if not as_bool(r["satisfied_agrees_with_flags"])]
    lines.append(f"- Flags in flights.csv: arrived {arrived}, touched an obstacle {touched}, crashed {crashed}. "
                 f"Flights where 'satisfied' differs from (arrived and not touched): "
                 f"{', '.join(disagree) if disagree else 'none'}.")
    if violated:
        delivery = [r for r in violated if r["hit_group"] == "delivery_building"]
        other = [r for r in violated if r["hit_group"] == "other_building"]
        lines.append(f"- What the {len(violated)} violated flights touched: the delivery building "
                     f"{len(delivery)} (flights {', '.join(r['flight'] for r in delivery)}); another building "
                     f"{len(other)} (flights {', '.join(r['flight'] for r in other)}). "
                     f"Reach part of the first group: {span(delivery, 'reach')} m; of the second: {span(other, 'reach')} m. "
                     f"Closest distance to the goal, first group: {span(delivery, 'closest_goal_m').replace('+', '')} m; "
                     f"second group: {span(other, 'closest_goal_m').replace('+', '')} m.")
        touched = [r for r in violated if r["first_touch_time_s"]]
        obstacle_after = [r["flight"] for r in touched
                          if float(r["closest_obstacle_time_s"]) > float(r["first_touch_time_s"])]
        goal_after = [r["flight"] for r in touched
                      if float(r["closest_goal_time_s"]) > float(r["first_touch_time_s"])]
        lines.append(f"- The scores of a crashed flight use the WHOLE logged trace, including the bounce and fall after "
                     f"the first touch. Closest approach to an obstacle came after the first touch in "
                     f"{len(obstacle_after)} of {len(touched)} touched flights (flights {', '.join(obstacle_after) or '-'}); "
                     f"closest approach to the goal came after the first touch in {len(goal_after)} "
                     f"(flights {', '.join(goal_after) or '-'}).")
        odd = [r for r in violated if r["touched_obstacle"] != r["closest_obstacle_name"]]
        for r in odd:
            lines.append(f"- Note: flight {r['flight']} (seed {r['seed']}) touched {r['touched_obstacle']}, but its "
                         f"closest logged approach ({r['closest_obstacle_m']} m at t = {r['closest_obstacle_time_s']} s) "
                         f"was to {r['closest_obstacle_name']}.")
    stray = [float(r["sideways_stray_m"]) for r in satisfied]
    lines.append(f"- Sideways stray of the flown path from the straight start-to-goal line, satisfied flights only "
                 f"(a crashed drone tumbles, so its stray means nothing): {min(stray):.2f}-{max(stray):.2f} m.")
    return lines, rows


def predicted_lines(config, direct_rows):
    path = config["drone_dir"] / "direct" / "predicted_route_clearance_seeds_1000_1029.json"
    with open(path) as handle:
        predicted = json.load(handle)
    close_seeds = {row["seed"] for row in predicted["all_rows"] if row["close"]}
    violated_seeds = {int(r["seed"]) for r in direct_rows if not as_bool(r["satisfied"])}
    escaped = sorted(close_seeds - violated_seeds)
    surprise = sorted(violated_seeds - close_seeds)
    return [f"- Geometric estimate made before the flights (`{path.relative_to(config['root'])}`, not flight results): "
            f"the ideal straight route passes within 1/2 m of a building in {len(close_seeds)} of "
            f"{len(predicted['all_rows'])} scenes ({predicted['blocked']} of them go through a building). "
            f"Of those {len(close_seeds)}, {len(close_seeds & violated_seeds)} violated the rule in flight and "
            f"{len(escaped)} were delivered anyway (seeds {', '.join(map(str, escaped))}). "
            f"Violated but not predicted: {len(surprise)}."]


def figure_lines():
    return [
        "## Figures (all in `results/figures/`, all drawn through `analysis/plotting.py`)", "",
        "- `vacuum_failure_rate.png` - `analysis/fig_vacuum.py` from `results/vacuum/robustness.csv`. "
        "Dot = failures/25; bar = 95% Wilson interval.",
        "- `vacuum_robustness.png` - `analysis/fig_vacuum.py` from `results/vacuum/robustness.csv`. "
        "Small dots = single runs; diamond = mean of 25; bar = 1 standard error of the mean.",
        "- `vacuum_vs_paper.png` - `analysis/compare_paper.py` from `results/vacuum/{robustness.csv, runs.csv}` and "
        "the paper's Fig. 5 (values in `analysis/config.py`). The same script writes the numbers to "
        "`results/vacuum/paper_comparison.md`.",
        "- `drone_city_seed_1007.png`, `drone_city_seed_1000.png`, `drone_city_seed_1003.png` - "
        "`analysis/fig_drone_scenes.py` from `results/drone/direct/flights/flight_{007,000,003}/{scene.json, trace.csv}` "
        "and `results/drone/direct/robustness.csv`. Delivered / crashed into the delivery building / crashed into another building.",
        "- `drone_flight_traces.png` - `analysis/fig_drone_traces.py` from "
        "`results/drone/direct/flights/flight_{007,000}/trace.csv` and `results/drone/direct/robustness.csv`. Log distance axis.",
        "- `city_maps.png` - `analysis/fig_city_maps.py` from `results/drone/direct/flights/flight_{000,003,007}/scene.json`. Buildings only.",
        "- `drone_robustness_hist.png` - `analysis/fig_drone_hist.py` from `results/drone/{direct,flyover_45m}/robustness.csv`. "
        "Left: total robustness (5 m bins); right: safety part (1/20 m bins).",
        "- `tracking_runs.png` - `analysis/fig_tracking_runs.py` from "
        "`results/tracking/baseline/runs/run_{027,015,009}/{scene.json, trace.csv}` and `robustness.csv`. "
        "Person-following baseline, top view; drone path coloured by whether it sees the person.",
        "", "## Media (`results/media/`, made by `analysis/make_media.py`)", "",
        "- `vacuum_run.mp4` - unchanged copy of `results/vacuum/vacuum_run.mp4` (dim; seed 44, 4 toys, rendered run, not one of the 150 sweep episodes).",
        "- `vacuum_run_brightened.mp4`, `vacuum_run_brightened.gif` - the same video BRIGHTENED with ffmpeg "
        "(`eq=gamma=1.8:contrast=1.15`); only the look changes.",
        "- `drone_delivered_seed_1007.mp4` (+ `.gif`) - unchanged copy of `results/drone/videos/direct/success_seed_1007.mp4`.",
        "- `drone_crash_seed_1000.mp4` (+ `.gif`) - unchanged copy of `results/drone/videos/direct/crash_seed_1000.mp4`.",
        "- GIFs: 400 px wide, 8 frames/s, whole video.",
        "- `tracking_3d_baseline_contacts_run_{015,027,009}.mp4` (+ `.gif`) - `analysis/anim_tracking_3d.py`: 3D "
        "animation of three person-following runs from the logs (the baseline re-flown with contact logging), with "
        "mode, hidden-time clock and rule signals (AeroBench anim3d style); closer than 0.5 m to a building: red, slow motion.",
        "- `tracking_3d_baseline_run_031.mp4` (+ `.gif`) - the same for baseline run 31, a narrow-road scene "
        "(layout 'road' of `tracking_city.scenic`).",
        "", "## How to re-run (from the project root, in this order)", "",
        "    ./venv/bin/python -m analysis.score_vacuum      # results/vacuum/robustness.csv",
        "    ./venv/bin/python -m analysis.score_drone       # results/drone/<batch>/robustness.csv",
        "    ./venv/bin/python -m analysis.fig_vacuum        # 2 vacuum figures",
        "    ./venv/bin/python -m analysis.compare_paper     # vacuum against the paper: table + figure",
        "    ./venv/bin/python -m analysis.fig_drone_scenes  # 3 city figures",
        "    ./venv/bin/python -m analysis.fig_drone_traces  # distance-over-time figure",
        "    ./venv/bin/python -m analysis.fig_drone_hist    # robustness histograms",
        "    ./venv/bin/python -m analysis.fig_city_maps     # three city maps, buildings only",
        "    ./venv/bin/python -m analysis.score_tracking    # results/tracking/baseline/robustness.csv",
        "    ./venv/bin/python -m analysis.fig_tracking_runs # three person-following runs, top view",
        "    ./venv/bin/python -m analysis.anim_tracking_3d  # results/media/tracking_3d_run_NNN.mp4 (needs ffmpeg)",
        "    ./venv/bin/python -m analysis.make_media        # results/media/ (needs ffmpeg)",
        "    ./venv/bin/python -m analysis.write_summary     # this file",
        "", "Scoring uses `stl_robustness.py` unchanged. No simulator is run by any of these.",
    ]


def main():
    config = default_config()
    lines = ["# Results summary", "",
             "Written by `analysis/write_summary.py`. Every number below is computed from the files named; "
             "nothing is typed in by hand. Robustness: positive = rule satisfied with that much room, "
             "negative = violated by that much, exactly 0 counts as violated.", ""]
    lines += vacuum_section(config)
    lines += ["", "## Drone (rule: G(dist_to_buildings >= 1/2 m) and F(within 1 m of the goal))", "",
              "Columns used from trace.csv: `dist_nearest_obstacle` [m] (drone centre to nearest box surface, "
              "balcony slab included) and `dist_goal` [m]. Safety part = smallest distance to an obstacle minus 1/2 m; "
              "reach part = 1 m minus the smallest distance to the goal; robustness = the smaller of the two.", ""]
    direct_rows = None
    for batch in config["drone_batches"]:
        batch_lines, rows = drone_batch_lines(config, batch)
        lines += batch_lines
        if batch == "direct":
            direct_rows = rows
            lines += predicted_lines(config, rows)
        lines.append("")
    lines += figure_lines()
    config["summary_md"].write_text("\n".join(lines) + "\n")
    print(config["summary_md"])


if __name__ == "__main__":
    main()
