"""Table of every tracking batch under results/: runs, failing scenes, wall hits, settings, job file.

Run:  python -m analysis.experiment_index      (writes results/tracking/INDEX.md and prints it)
Reads each batch's robustness.csv (written by analysis.score_tracking) and, when it exists, the job file
drone/jobs/tracking_<batch>.json (or the job whose "out_dir" names the batch) for the settings it flew with.
"""

import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"


def job_for(batch_dir):
    """The job file whose out_dir is this batch (or None) and its walk/follow settings."""
    rel = batch_dir.relative_to(ROOT).as_posix()
    for path in sorted((ROOT / "drone" / "jobs").glob("*.json")):
        try:
            job = json.loads(path.read_text())
        except json.JSONDecodeError:
            continue
        if job.get("out_dir", "").rstrip("/") == rel:
            return path.name, job
    return None, None


def row(batch_dir):
    with open(batch_dir / "robustness.csv") as f:
        data = list(csv.DictReader(f))
    n = len(data)
    fails = sum(r["satisfied"] == "False" for r in data)
    walls = sum("safety" in r["failed_parts"] for r in data)
    rho = sum(float(r["robustness"]) for r in data) / n if n else float("nan")
    name, job = job_for(batch_dir)
    settings = ""
    if job:
        settings = "; ".join(f"{k}={v}" for k, v in {**job.get("walk", {}), **job.get("follow", {})}.items())
    return (batch_dir.relative_to(RESULTS).as_posix(), n, fails, walls, rho, settings or "default", name or "-")


def main():
    batches = sorted(p.parent for p in RESULTS.glob("**/robustness.csv") if "tracking" in p.parts or "adversary" in p.parts)
    lines = ["| batch | runs | failing | wall hits | mean robustness | walk / follow settings | job file |",
             "|---|---:|---:|---:|---:|---|---|"]
    for b in batches:
        name, n, fails, walls, rho, settings, job = row(b)
        lines.append(f"| {name} | {n} | {fails} | {walls} | {rho:.2f} | {settings} | {job} |")
    text = "\n".join(lines) + "\n"
    (RESULTS / "tracking" / "INDEX.md").write_text(text)
    print(text)


if __name__ == "__main__":
    main()
