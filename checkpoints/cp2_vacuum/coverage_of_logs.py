"""Coverage of vacuum log JSONs in any folder, using the same formula as the example's summary.py.

Usage: python coverage_of_logs.py LOG_DIR [LOG_DIR ...]
"""

import json
from pathlib import Path
import sys

from shapely.geometry import LineString


def coverage_of_file(path, config):
    """Return (numToys, coverage fraction, path length in m, record count) for one log file."""
    obj = json.loads(Path(path).read_text())
    records = obj["results"]["VacuumPosition"]
    # DESIGN CHOICE: keep every 2nd point, buffer by the vacuum radius and divide by the 5x5 m
    # floor area without clipping, exactly as summary.py does, so numbers are comparable with it.
    positions = [tuple(r[1]) for r in records[:: config["keep_every"]]]
    line = LineString(positions)
    cleaned_area = line.buffer(config["vacuum_radius_m"]).area
    return obj["params"]["numToys"], cleaned_area / config["floor_area_m2"], line.length, len(records)


def main(argv):
    config = {"keep_every": 2, "vacuum_radius_m": 0.335 / 2, "floor_area_m2": 25.0}
    print("folder,file,num_toys,records,path_length_m,coverage")
    for folder in argv[1:]:
        for path in sorted(Path(folder).glob("vacuum_*.json")):
            toys, cov, length, n = coverage_of_file(path, config)
            print(f"{folder},{path.name},{toys},{n},{length:.3f},{cov:.4f}")


if __name__ == "__main__":
    main(sys.argv)
