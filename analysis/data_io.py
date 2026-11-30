"""Reading the raw result files. Nothing in here writes to the raw data."""

import csv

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
