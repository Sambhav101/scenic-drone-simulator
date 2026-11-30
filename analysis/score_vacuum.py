"""Score every vacuum coverage series with stl_robustness.vacuum_robustness.

Run from the project root:   ./venv/bin/python -m analysis.score_vacuum
Reads:  results/vacuum/runs.csv, results/vacuum/coverage_series/*.csv
Writes: results/vacuum/robustness.csv
"""

import numpy as np

import stl_robustness
from analysis.config import default_config
from analysis.data_io import load_coverage_series, read_csv_rows, write_csv_rows


def score_episode(config, run_row):
    """One row of robustness.csv for one episode of runs.csv."""
    times, coverage = load_coverage_series(config["vacuum_dir"] / run_row["coverage_series_file"])
    robustness = stl_robustness.vacuum_robustness(times, coverage)
    inside = times <= config["vacuum_horizon_s"]
    steps = np.diff(coverage)
    # Cross-check: if coverage never decreases, the best value in [0, 300] s
    # is the last one, so robustness must equal coverage_at_300s - 1/3.
    expected = float(run_row["coverage_at_300s"]) - config["coverage_threshold"]
    return {
        "num_toys": int(run_row["num_toys"]),
        "iteration": int(run_row["iteration"]),
        "seed": int(run_row["seed"]),
        "coverage_series_file": run_row["coverage_series_file"],
        "samples_in_horizon": int(inside.sum()),
        "last_sample_time_in_horizon_s": f"{times[inside][-1]:.2f}",
        "coverage_at_300s_from_runs_csv": run_row["coverage_at_300s"],
        "robustness": f"{robustness:.6f}",
        "satisfied": stl_robustness.is_satisfied(robustness),
        "robustness_minus_expected": f"{robustness - expected:.2e}",
        "largest_coverage_decrease": f"{min(float(steps.min()), 0.0):.2e}",
    }


def score_all(config):
    """Score all episodes, write the CSV, return the rows."""
    rows = [score_episode(config, run_row) for run_row in read_csv_rows(config["vacuum_runs_csv"])]
    write_csv_rows(config["vacuum_robustness_csv"], rows, list(rows[0].keys()))
    return rows


def main():
    config = default_config()
    rows = score_all(config)
    worst = max(abs(float(r["robustness_minus_expected"])) for r in rows)
    decreasing = [r for r in rows if float(r["largest_coverage_decrease"]) < 0]
    biggest_drop = min(float(r["largest_coverage_decrease"]) for r in rows)
    print(f"scored {len(rows)} episodes -> {config['vacuum_robustness_csv']}")
    print(f"cross-check: largest |robustness - (coverage_at_300s - 1/3)| = {worst:.2e}")
    print(f"coverage decreases somewhere in {len(decreasing)} series; biggest single drop {biggest_drop:.2e}")


if __name__ == "__main__":
    main()
