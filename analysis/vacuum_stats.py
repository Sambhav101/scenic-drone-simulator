"""Per-clutter-level numbers for the vacuum study (used by the figure and the summary)."""

from analysis.data_io import as_bool, read_csv_rows
from analysis.stats import mean_and_standard_error, wilson_interval


def per_level_table(config):
    """One dict per toy count: n, failures, failure rate + Wilson interval,
    mean robustness + standard error, min, max, and the per-episode values.

    A run FAILS when its robustness is <= 0 (coverage at 300 s not above 1/3).
    """
    rows = read_csv_rows(config["vacuum_robustness_csv"])
    levels = sorted({int(r["num_toys"]) for r in rows})
    table = []
    for level in levels:
        mine = [r for r in rows if int(r["num_toys"]) == level]
        values = [float(r["robustness"]) for r in mine]
        failures = sum(not as_bool(r["satisfied"]) for r in mine)
        low, high = wilson_interval(failures, len(mine), config["wilson_z"])
        mean, standard_error = mean_and_standard_error(values)
        table.append({
            "num_toys": level, "n": len(mine), "failures": failures,
            "failure_rate": failures / len(mine), "wilson_low": low, "wilson_high": high,
            "mean_robustness": mean, "standard_error": standard_error,
            "min_robustness": min(values), "max_robustness": max(values),
            "values": values,
        })
    return table
