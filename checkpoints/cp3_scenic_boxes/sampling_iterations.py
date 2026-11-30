"""How many rejection-sampling tries does city_drone.scenic need? (No Webots needed.)

Run:  venv/bin/python checkpoints/cp3_scenic_boxes/sampling_iterations.py OUT.json
"""

import json
import pathlib
import statistics
import sys

import scenic


def main():
    project_root = pathlib.Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(project_root))
    from drone.scene_io import sample_scene

    out_path = pathlib.Path(sys.argv[1])
    seeds = list(range(20))          # DESIGN CHOICE: 20 seeds (0-19) per building count
    report = {"scenario": "city_drone.scenic", "seeds": seeds, "max_iterations": 20000, "results": {}}
    for num_buildings in (4, 6, 10):
        scenario = scenic.scenarioFromFile(str(project_root / "city_drone.scenic"),
                                           params={"numBuildings": num_buildings})
        iterations, seconds = [], []
        for seed in seeds:
            _, tries, elapsed = sample_scene(scenario, seed, report["max_iterations"])
            iterations.append(tries)
            seconds.append(round(elapsed, 2))
        report["results"][str(num_buildings)] = {
            "iterations": iterations,
            "iterations_median": statistics.median(iterations),
            "iterations_max": max(iterations),
            "seconds_median": statistics.median(seconds),
            "seconds_max": max(seconds),
        }
        print(num_buildings, report["results"][str(num_buildings)], flush=True)
    out_path.write_text(json.dumps(report, indent=2) + "\n")


main()
