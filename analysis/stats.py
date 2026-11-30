"""Small statistics helpers (plain Python + numpy)."""

import math

import numpy as np


def wilson_interval(successes, n, z):
    """Wilson score interval for a proportion: (low, high).

    DESIGN CHOICE: Wilson instead of the textbook "p +- z*sqrt(p(1-p)/n)"
    because with n = 25 and rates near 0 the textbook one can go below 0.
    """
    if n == 0:
        raise ValueError("no runs: cannot give an interval")
    p = successes / n
    denom = 1 + z * z / n
    centre = (p + z * z / (2 * n)) / denom
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / denom
    return centre - half, centre + half


def mean_and_standard_error(values):
    """Mean and standard error of the mean (sample std / sqrt(n))."""
    values = np.asarray(values, dtype=float)
    return float(values.mean()), float(values.std(ddof=1) / math.sqrt(len(values)))


def longest_true_stretch(flags, times):
    """Longest unbroken time during which flags is True, from its first to its last sample.

    A stretch still running at the end of the trace counts up to the last sample.
    """
    best, start, previous = 0.0, None, None
    for flag, t in zip(flags, times):
        if flag and start is None:
            start = t
        elif not flag and start is not None:
            best, start = max(best, previous - start), None
        previous = t
    if start is not None:
        best = max(best, previous - start)
    return float(best)
