"""Scenic-only check: compile vacuum.scenic and sample scenes WITHOUT Webots.

This does NOT run a simulation; it only proves the Scenic half of checkpoint 2.
"""
import argparse
import json
import random
import time
from importlib.metadata import version
from pathlib import Path

import numpy
import scenic


def sample(scenic_file, num_toys, seed, duration_min):
    # DESIGN CHOICE: seed both `random` and `numpy.random`, exactly as the stock
    # scenic_supervisor.py does, so seeds here mean the same thing as in Webots runs.
    random.seed(seed)
    numpy.random.seed(seed)
    start = time.perf_counter()
    scenario = scenic.scenarioFromFile(
        str(scenic_file), params={"numToys": num_toys, "duration": duration_min}
    )
    compiled = time.perf_counter()
    scene, iterations = scenario.generate(maxIterations=float("inf"))
    done = time.perf_counter()
    counts = {}
    for obj in scene.objects:
        counts[type(obj).__name__] = counts.get(type(obj).__name__, 0) + 1
    ego = scene.egoObject
    return {
        "scenic_version": version("scenic"),
        "num_toys": num_toys,
        "seed": seed,
        "compile_seconds": round(compiled - start, 3),
        "sample_seconds": round(done - compiled, 3),
        "rejection_iterations": iterations,
        "object_counts": counts,
        "ego_position": [round(float(c), 4) for c in ego.position],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scenic_file", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--toys", type=int, nargs="+", default=[0, 4, 16])
    parser.add_argument("--seed", type=int, default=44)
    args = parser.parse_args()
    rows = [sample(args.scenic_file, n, args.seed, 5) for n in args.toys]
    # Same seed twice must give the same ego position (reproducibility check).
    repeat = sample(args.scenic_file, args.toys[0], args.seed, 5)
    result = {"runs": rows, "seed_repeat_matches": repeat["ego_position"] == rows[0]["ego_position"]}
    args.out.write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
