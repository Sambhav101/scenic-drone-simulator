"""Reading the raw result files. Nothing in here writes to the raw data."""

import csv
import json

import numpy as np


def read_csv_rows(path):
    """A CSV file as a list of dicts (all values are strings)."""
    with open(path, newline="") as handle:
        return list(csv.DictReader(handle))


def column(rows, name):
    """One numeric column of read_csv_rows output, as a float array."""
    return np.array([float(row[name]) for row in rows])


def walking_rows(run_folder):
    """A tracking run's trace.csv rows from the moment the walk began (walking = 1)."""
    return [row for row in read_csv_rows(run_folder / "trace.csv") if row["walking"] == "1"]


def write_csv_rows(path, rows, columns):
    """Write a list of dicts as CSV with the given column order."""
    with open(path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            writer.writerow({name: row[name] for name in columns})


def as_bool(text):
    """'True'/'False' from a CSV cell -> bool. Anything else is an error."""
    if text == "True":
        return True
    if text == "False":
        return False
    raise ValueError(f"expected True or False, got {text!r}")


def load_coverage_series(path):
    """One vacuum episode: (time_s, coverage as a fraction 0-1), both arrays."""
    data = np.loadtxt(path, delimiter=",", skiprows=1)
    return data[:, 0], data[:, 1]


def flight_dir(config, batch, flight):
    """Folder of one flight, e.g. results/drone/direct/flights/flight_007."""
    return config["drone_dir"] / batch / "flights" / f"flight_{int(flight):03d}"


def load_trace(config, batch, flight):
    """One flight trace as a dict of arrays (one entry per 8 ms step).

    Columns (see checkpoints/cp5_logging/STATUS.md): sim_time [s]; x, y, z [m];
    dist_nearest_obstacle [m] (drone centre to nearest box surface, balcony
    included); nearest_obstacle (name); dist_goal [m]; contact_points;
    touching_obstacle (0/1).
    """
    rows = read_csv_rows(flight_dir(config, batch, flight) / "trace.csv")
    numeric = ["sim_time", "x", "y", "z", "dist_nearest_obstacle", "dist_goal"]
    trace = {name: np.array([float(row[name]) for row in rows]) for name in numeric}
    trace["nearest_obstacle"] = [row["nearest_obstacle"] for row in rows]
    trace["touching_obstacle"] = np.array([int(row["touching_obstacle"]) for row in rows])
    return trace


def load_scene(config, batch, flight):
    """scene.json of one flight (obstacle boxes, goal, drone start, seed)."""
    with open(flight_dir(config, batch, flight) / "scene.json") as handle:
        return json.load(handle)


def load_flights_table(config, batch):
    """flights.csv of one batch as a list of dicts."""
    return read_csv_rows(config["drone_dir"] / batch / "flights.csv")
