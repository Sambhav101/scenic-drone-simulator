"""Turn the raw vacuum traces into runs.csv and per-episode coverage-over-time CSVs.

Usage:
    venv/bin/python vacuum/analyze_traces.py results/vacuum [--workers 3]

Reads   results/vacuum/traces/vacuum_dDD_tTTT_iII.json  (position trace, stock layout)
        results/vacuum/episode_meta/<same name>.meta.json (seed, wall-clock, real step times)
Writes  results/vacuum/runs.csv                          (one row per episode)
        results/vacuum/coverage_series/<same name>.csv   (columns time_s, coverage)

Coverage is the example's own summary.py method: keep every 2nd position, join them into a
line, buffer it by the vacuum radius (0.335/2 m), divide the buffered area by 25 m^2. It is
not clipped to the floor and not reduced for furniture. No STL robustness is computed here.
"""

import argparse
import csv
import json
import math
from multiprocessing import Pool
from pathlib import Path
import re

from shapely.geometry import LineString, Point


def default_config() -> dict:
    return {
        "keep_every": 2,  # summary.py: "Keep one of every 2 points"
        "vacuum_radius_m": 0.335 / 2,  # summary.py: vacuum_radius
        "floor_area_m2": 25.0,  # summary.py: box(-2.5, -2.5, 2.5, 2.5).area
        "horizon_s": 300.0,
        # Used only if an episode has no meta file with measured step times.
        "fallback_step_s": 0.26,
        # DESIGN CHOICE: points less than 1 mm from the last point used are skipped before
        # the area is computed. A vacuum jammed against furniture jitters by micrometres,
        # and buffering that tangle took hours for one episode (t002_i03). Skipping them
        # changes the cleaned area by far less than 1 mm x the vacuum width.
        "min_move_m": 1 / 1000,
    }


def drop_jitter(points: list, min_move_m: float) -> list:
    """Keep a point only if it is at least `min_move_m` from the last point kept."""
    kept = [points[0]]
    for point in points[1:]:
        if math.dist(point, kept[-1]) >= min_move_m:
            kept.append(point)
    return kept


def coverage_of_prefix(positions: list, last_index: int, config: dict) -> float:
    """summary.py coverage of the trace cut after sample `last_index` (inclusive)."""
    kept = positions[: last_index + 1 : config["keep_every"]]
    kept = drop_jitter(kept, config["min_move_m"])
    if len(kept) == 1:
        # DESIGN CHOICE: summary.py cannot score a one-point trace (LineString needs two
        # points). At the very first sample the cleaned area is taken as the vacuum's own
        # disc, which is what the buffered line tends to as the path length goes to zero.
        shape = Point(kept[0]).buffer(config["vacuum_radius_m"])
    else:
        shape = LineString(kept).buffer(config["vacuum_radius_m"])
    return shape.area / config["floor_area_m2"]


def sample_times(num_samples: int, meta: dict, config: dict) -> tuple:
    """Simulated time of every sample, and where those times came from."""
    # Scenic records sample k BEFORE making step k+1, so sample 0 is at t = 0 and sample k
    # is at the simulated time reached after k supervisor steps.
    after_step = (meta or {}).get("sim_time_after_each_step_s")
    if after_step and len(after_step) >= num_samples - 1:
        return [0.0] + [float(t) for t in after_step[: num_samples - 1]], "measured"
    return [k * config["fallback_step_s"] for k in range(num_samples)], "assumed"


def coverage_series(positions: list, config: dict) -> list:
    """Coverage after each sample. With keep_every=2 an odd-numbered last sample is dropped by
    summary.py's subsampling, so the value only changes on even sample numbers."""
    series = []
    value = None
    for k in range(len(positions)):
        if k % config["keep_every"] == 0:
            value = coverage_of_prefix(positions, k, config)
        series.append(value)
    return series


def analyze_episode(job: dict) -> dict:
    """Score one trace file; write its coverage series; return its runs.csv row."""
    config = job["config"]
    trace_path = Path(job["trace"])
    obj = json.loads(trace_path.read_text())
    records = obj["results"]["VacuumPosition"]
    positions = [tuple(r[1]) for r in records]
    meta_path = Path(job["meta_dir"]) / (trace_path.stem + ".meta.json")
    meta = json.loads(meta_path.read_text()) if meta_path.is_file() else None

    times, time_source = sample_times(len(positions), meta, config)
    series = coverage_series(positions, config)
    series_path = Path(job["series_dir"]) / (trace_path.stem + ".csv")
    with series_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "coverage"])
        for t, c in zip(times, series):
            # DESIGN CHOICE: nothing is truncated; samples after 300 s stay in the file and
            # the reader decides the horizon from the explicit time column.
            writer.writerow([f"{t:.2f}", f"{c:.6f}"])

    # DESIGN CHOICE: "coverage at t = 300 s" uses the last sample taken at or before 300 s.
    # No sample falls exactly on 300 s (samples are 0.26 s apart), and using a later sample
    # would count cleaning done after the 5-minute horizon.
    index_300 = max(k for k, t in enumerate(times) if t <= config["horizon_s"] + 1e-9)
    steps = sorted({round(b - a, 6) for a, b in zip(times, times[1:])})
    match = re.match(r"vacuum_d(\d+)_t(\d+)_i(\d+)", trace_path.stem)
    meta = meta or {}
    wall = None
    if "generate_wall_s" in meta:
        wall = meta["generate_wall_s"] + meta["simulate_wall_s"]
    return {
        "num_toys": obj["params"]["numToys"],
        "iteration": int(match.group(3)),
        "seed": meta.get("seed", ""),
        "trace_file": f"traces/{trace_path.name}",
        "coverage_series_file": f"coverage_series/{series_path.name}",
        "num_samples": len(positions),
        "sample_step_s": "|".join(str(s) for s in steps),
        "time_source": time_source,
        "sim_duration_s": f"{times[-1]:.2f}",
        "wall_clock_s": "" if wall is None else f"{wall:.2f}",
        "generate_wall_s": f"{meta['generate_wall_s']:.2f}" if "generate_wall_s" in meta else "",
        "simulate_wall_s": f"{meta['simulate_wall_s']:.2f}" if "simulate_wall_s" in meta else "",
        "generate_iterations": meta.get("generate_iterations", ""),
        "time_of_sample_used_for_300s": f"{times[index_300]:.2f}",
        "coverage_at_300s": f"{series[index_300]:.6f}",
        "coverage_full_trace": f"{series[-1]:.6f}",
        "scene_sha256": meta.get("scene", {}).get("sha256", ""),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("results_dir")
    parser.add_argument("--workers", type=int, default=3)
    args = parser.parse_args()
    results_dir = Path(args.results_dir)
    series_dir = results_dir / "coverage_series"
    series_dir.mkdir(parents=True, exist_ok=True)
    config = default_config()
    jobs = [
        {
            "trace": str(p),
            "meta_dir": str(results_dir / "episode_meta"),
            "series_dir": str(series_dir),
            "config": config,
        }
        for p in sorted((results_dir / "traces").glob("vacuum_*.json"))
    ]
    with Pool(args.workers) as pool:
        rows = pool.map(analyze_episode, jobs)
    rows.sort(key=lambda r: (r["num_toys"], r["iteration"]))
    with (results_dir / "runs.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    print(f"wrote {len(rows)} rows to {results_dir / 'runs.csv'}")


if __name__ == "__main__":
    main()
