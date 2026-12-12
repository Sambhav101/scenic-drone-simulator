"""Failing scenes and wall hits per scene family and controller, from results/tracking/*/robustness.csv.

Run:  python -m analysis.family_table      (prints the table of the final report)
"""

import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TRACKING = ROOT / "results" / "tracking"
# (label, baseline batch, lead-3.0 batch, seeds to count: a range, or None for all). The narrow batch
# flies 10 scenes per road width at base seeds 8300 (3.5 m), 8400 (3.0 m) and 8500 (2.5 m).
FAMILIES = [
    ("original design (40)", "baseline", "L30", None),
    ("original unseen (40)", "baseline_new", "L30_new", None),
    ("U-turn walks", "fam_uturn_base", "fam_uturn_L30", None),
    ("zigzag walks", "fam_zigzag_base", "fam_zigzag_L30", None),
    ("curved walks", "fam_curved_base", "fam_curved_L30", None),
    ("low buildings", "fam_low_base", "fam_low_L30", None),
    ("unselected walks", "fam_free_base", "fam_free_L30", None),     # no occlusion filter
    ("narrow road 3.5 m", "fam_narrow_base", "fam_narrow_L30", range(8300, 8310)),
    ("narrow road 3.0 m", "fam_narrow_base", "fam_narrow_L30", range(8400, 8410)),
    ("narrow road 2.5 m", "fam_narrow_base", "fam_narrow_L30", range(8500, 8510)),
]


def count(batch, seeds=None):
    """(n, failing scenes, scenes violating safety) of a batch's robustness.csv (optionally only some seeds)."""
    with open(TRACKING / batch / "robustness.csv") as f:
        data = [r for r in csv.DictReader(f) if seeds is None or int(r["seed"]) in seeds]
    return len(data), sum(r["satisfied"] == "False" for r in data), sum("safety" in r["failed_parts"] for r in data)


def main():
    print(f"{'family':<24}{'n':>4}   baseline fail (wall)   lead 3.0 s fail (wall)")
    for label, base, lead, seeds in FAMILIES:
        n, bf, bw = count(base, seeds)
        _, lf, lw = count(lead, seeds)
        print(f"{label:<24}{n:>4}   {bf:>8} ({bw})           {lf:>8} ({lw})")


if __name__ == "__main__":
    main()
