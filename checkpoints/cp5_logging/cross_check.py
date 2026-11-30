"""Checkpoint 5: check logged distances against two independent calculations.

For a handful of rows of a flight's trace.csv, recompute "distance to the
nearest obstacle" without using drone/geometry.py:

  A. trimesh: build each obstacle as a triangle mesh box from scene.json and
     ask trimesh for the closest point on its surface.
  B. Scenic: re-sample the same scene from its seed and ask Scenic's own
     geometry (object.occupiedSpace.distanceTo) - this does not even use
     scene.json, so it also checks that scene.json matches the sampled scene.

Run:  venv/bin/python checkpoints/cp5_logging/cross_check.py FLIGHT_FOLDER OUT.json
"""

import csv
import json
import pathlib
import sys

import numpy
import scenic
import trimesh
from scenic.core.vectors import Vector


def mesh_from_box(box):
    """Triangle mesh of one obstacle box, placed in the world."""
    turn = trimesh.transformations.rotation_matrix(box["yaw"], [0, 0, 1])
    move = trimesh.transformations.translation_matrix(box["centre"])
    return trimesh.creation.box(extents=box["size"], transform=move @ turn)


def trimesh_distance(point, meshes):
    """Smallest distance from the point to any mesh surface (point assumed outside)."""
    best = None
    for mesh in meshes:
        _, distances, _ = trimesh.proximity.closest_point(mesh, numpy.array([point]))
        if best is None or distances[0] < best:
            best = float(distances[0])
    return best


def scenic_distance(point, scenic_obstacles):
    return min(float(obstacle.occupiedSpace.distanceTo(Vector(*point))) for obstacle in scenic_obstacles)


def main():
    project_root = pathlib.Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(project_root))
    from drone.scene_io import sample_scene

    flight_folder = pathlib.Path(sys.argv[1])
    out_path = pathlib.Path(sys.argv[2])
    scene_data = json.loads((flight_folder / "scene.json").read_text())
    meshes = [mesh_from_box(box) for box in scene_data["obstacles"]]

    scenario = scenic.scenarioFromFile(str(project_root / scene_data["scenario"]), params=scene_data["params"])
    scene, _, _ = sample_scene(scenario, scene_data["seed"], 20000)
    scenic_obstacles = [obj for obj in scene.objects if obj.webotsAdhoc is not None]

    with open(flight_folder / "trace.csv") as handle:
        rows = list(csv.DictReader(handle))
    # DESIGN CHOICE: check 12 rows spread evenly over the flight, plus the row with the smallest logged distance.
    picked = rows[::max(1, len(rows) // 12)]
    picked.append(min(rows, key=lambda row: float(row["dist_nearest_obstacle"])))

    results = []
    for row in picked:
        point = [float(row["x"]), float(row["y"]), float(row["z"])]
        logged = float(row["dist_nearest_obstacle"])
        by_trimesh = trimesh_distance(point, meshes)
        by_scenic = scenic_distance(point, scenic_obstacles)
        results.append({
            "sim_time": float(row["sim_time"]), "point": point, "logged": logged,
            "trimesh": by_trimesh, "scenic": by_scenic,
            "logged_minus_trimesh": logged - by_trimesh, "logged_minus_scenic": logged - by_scenic,
        })
    report = {
        "flight_folder": str(flight_folder),
        "rows_checked": len(results),
        "max_abs_difference_trimesh_m": max(abs(r["logged_minus_trimesh"]) for r in results),
        "max_abs_difference_scenic_m": max(abs(r["logged_minus_scenic"]) for r in results),
        "note": "trace.csv stores positions and distances rounded to 4 decimals (1/10 mm)",
        "rows": results,
    }
    out_path.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "rows"}, indent=2))
    for r in results:
        print(f'{r["sim_time"]:8.3f}  logged {r["logged"]:.4f}  trimesh {r["trimesh"]:.4f}  scenic {r["scenic"]:.4f}')


main()
