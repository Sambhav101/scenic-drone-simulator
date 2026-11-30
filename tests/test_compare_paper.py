"""Hand-checkable tests for analysis/compare_paper.py (no result files needed)."""

import pytest

from analysis.compare_paper import paired_clutter_effect, paper_means, scoring_variants
from analysis.config import default_config


def rows(level, values):
    return [{"num_toys": str(level), "seed": str(seed), "robustness": str(v)} for seed, v in enumerate(values)]


def test_paper_means_are_scaled_between_the_two_grid_lines():
    config = {"paper_fig5_grid_y": {0: 400, 0.15: 100}, "paper_fig5_marker_y": {0: 100, 1: 250, 2: 400}}
    assert paper_means(config) == pytest.approx({0: 0.15, 1: 0.075, 2: 0})


def test_paper_means_from_the_real_figure_decline_from_1_toy_on():
    means = paper_means(default_config())
    assert means[0] == pytest.approx(0.121, abs=0.0005)
    assert means[16] == pytest.approx(0.006, abs=0.0005)
    from_one_toy = [means[k] for k in (1, 2, 4, 8, 16)]
    assert from_one_toy == sorted(from_one_toy, reverse=True)
    assert means[1] > means[0]


def test_scoring_variants_threshold_changes_pass_and_fail():
    # coverage 0.332 passes against 0.33 and fails against 1/3.
    data = [{"num_toys": "0", "seed": "1", "coverage_at_300s": "0.332", "coverage_full_trace": "0.432"}]
    variants = {v["name"]: v for v in scoring_variants(default_config(), data, {0: 0.1})}
    assert variants["first 300 s, threshold 1/3"]["failures"] == {0: 1}
    assert variants["first 300 s, threshold 0.33"]["failures"] == {0: 0}
    assert variants["whole trace, threshold 0.33"]["means"][0] == pytest.approx(0.102)
    assert variants["whole trace, threshold 0.33"]["largest_gap"] == pytest.approx(0.002)


def test_paired_effect_counts_discordant_seeds():
    data = rows(0, [0.2, 0.3, 0.1, -0.1]) + rows(16, [-0.1, 0.1, -0.2, -0.1])
    effect = paired_clutter_effect(data, 0, 16)
    assert effect["mean_drop"] == pytest.approx(0.2)
    assert (effect["fail_only_low"], effect["fail_only_high"]) == (0, 2)
    # two discordant seeds, both one way: two-sided exact p = 2 * (1/2)^2.
    assert effect["mcnemar_p"] == pytest.approx(0.5)
    # drops 0.3, 0.2, 0.3, 0: of the 16 sign flips, only those keeping or
    # flipping all three non-zero drops are as extreme, 4 of 16.
    assert effect["permutation_p"] == pytest.approx(0.25)


def test_paired_effect_needs_the_same_seeds():
    with pytest.raises(ValueError):
        paired_clutter_effect(rows(0, [0.1, 0.2]) + rows(16, [0.1]), 0, 16)
