"""Small helpers shared by the test files."""

import csv


def make_box(name="box", centre=(0, 0, 0), size=(2, 2, 2), yaw=0.0):
    """A box in the format of drone/geometry.py (default: the cube [-1, 1]^3)."""
    return {"name": name, "centre": list(centre), "size": list(size), "yaw": yaw}


def write_csv(path, columns, rows):
    """Write a header row and data rows to a CSV file."""
    with open(path, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(columns)
        writer.writerows(rows)
