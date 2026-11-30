"""Score every tracking run with stl_robustness.tracking_robustness.

Run from the project root:   ./venv/bin/python -m analysis.score_tracking [out_dir]
Reads:  <out_dir>/runs/run_NNN/{trace.csv, summary.json, controller.csv}   (default results/tracking/baseline)
Writes: <out_dir>/robustness.csv, and prints a short summary.

Only rows after the walk began (walking = 1) are scored. Signals: dist_nearest_building
(drone centre to nearest building surface), dist_horizontal_to_person, drone_margin (the
visibility margin s of the real drone).
"""

import collections
import sys
from pathlib import Path

import numpy as np

import stl_robustness
from analysis.data_io import column, read_csv_rows, walking_rows, write_csv_rows
from analysis.stats import longest_true_stretch
from drone.scene_io import read_json


def score_run(folder):
    summary = read_json(folder / "summary.json")
    if "error" in summary:
        return {"run": folder.name, "error": summary["error"]}
    rows = walking_rows(folder)
    times = column(rows, "walk_time")
    d_o, d_h, s = (column(rows, name) for name in ("dist_nearest_building", "dist_horizontal_to_person",
                                                   "drone_margin"))
    result = stl_robustness.tracking_robustness(times, d_o, d_h, s)
    controller = read_csv_rows(folder / "controller.csv")
    modes = collections.Counter(row["mode"] for row in controller if float(row["walk_time"]) > 0)
    total = sum(modes.values()) or 1
    return {
        "run": folder.name,
        "seed": summary["seed"],
        "walk_start_s": f"{summary['walk_start_s']:.2f}",
        "takeoff_timed_out": summary["takeoff_timed_out"],
        "safety": f"{result['safety']:.4f}",
        "near": f"{result['near']:.4f}",
        "seen": f"{result['seen']:.4f}",
        "robustness": f"{result['robustness']:.4f}",
        "satisfied": result["satisfied"],
        "failed_parts": "+".join(part for part in ("safety", "near", "seen")
                                 if not stl_robustness.is_satisfied(result[part])) or "none",
        "closest_building_m": f"{d_o.min():.3f}",
        "farthest_from_person_m": f"{d_h.max():.3f}",
        "longest_hidden_s": f"{longest_true_stretch(s <= 0, times):.3f}",
        "hidden_fraction": f"{np.mean(s <= 0):.3f}",
        "reacquire_fraction": f"{modes['reacquire'] / total:.3f}",
        "wall_clock_s": summary["wall_clock_s"],
    }


def main():
    out_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("results/tracking/baseline")
    rows = [score_run(folder) for folder in sorted((out_dir / "runs").glob("run_*"))
            if (folder / "summary.json").exists()]
    scored = [row for row in rows if "error" not in row]
    errors = [row for row in rows if "error" in row]
    if scored:
        write_csv_rows(out_dir / "robustness.csv", scored, list(scored[0].keys()))
    print(f"{len(scored)} runs scored, {len(errors)} without a walk; "
          f"satisfied {sum(row['satisfied'] for row in scored)} of {len(scored)}")
    print("failed parts:", dict(collections.Counter(row["failed_parts"] for row in scored)))
    for row in scored:
        print(f"  {row['run']} seed {row['seed']}: rho {row['robustness']:>9} ({row['failed_parts']}); "
              f"closest building {row['closest_building_m']} m, farthest {row['farthest_from_person_m']} m, "
              f"longest hidden {row['longest_hidden_s']} s, reacquire {row['reacquire_fraction']}")


if __name__ == "__main__":
    main()
