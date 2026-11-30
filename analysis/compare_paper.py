"""Our vacuum sweep against the paper's (Vin et al., CAV 2023, Section 3.1).

Run from the project root:   ./venv/bin/python -m analysis.compare_paper
Reads:  results/vacuum/{robustness.csv, runs.csv}, paper values in analysis/config.py
Writes: results/vacuum/paper_comparison.md, results/figures/vacuum_vs_paper.png

The paper gives per-level means only (no spread, seeds or single runs), so the
gap between the two studies cannot be tested for significance; it is only set
next to our own standard errors.
"""

import numpy as np
from scipy import stats

from stl_robustness import is_satisfied

from analysis import plotting
from analysis.config import default_config
from analysis.data_io import read_csv_rows
from analysis.fig_vacuum import label_level_axis
from analysis.vacuum_stats import per_level_table


def paper_means(config):
    """{toy count: mean robustness} read off the paper's Fig. 5."""
    (low_value, low_y), (high_value, high_y) = sorted(config["paper_fig5_grid_y"].items())
    scale = (high_value - low_value) / (high_y - low_y)
    return {level: low_value + (y - low_y) * scale for level, y in config["paper_fig5_marker_y"].items()}


def by_seed(rows, level, column):
    """{seed: value of one column} for the runs at one toy count."""
    return {int(r["seed"]): float(r[column]) for r in rows if int(r["num_toys"]) == level}


def scoring_variants(config, rows, paper):
    """Our means under each reasonable way of scoring the same traces.

    The paper's rule says 1/3 within 300 s; the example's summary.py scores the
    whole 312 s trace against 0.33. Neither is known to be what made Fig. 5.
    """
    spans = (("coverage_at_300s", f"first {config['vacuum_horizon_s']} s"),
             ("coverage_full_trace", "whole trace"))
    thresholds = ((config["coverage_threshold"], "1/3"),
                  (config["example_script_threshold"], str(config["example_script_threshold"])))
    variants = []
    for column, span in spans:
        for threshold, name in thresholds:
            means, failures = {}, {}
            for level in paper:
                robustness = [v - threshold for v in by_seed(rows, level, column).values()]
                means[level] = sum(robustness) / len(robustness)
                failures[level] = sum(not is_satisfied(r) for r in robustness)
            gap = max(abs(means[level] - paper[level]) for level in paper)
            variants.append({"name": f"{span}, threshold {name}", "means": means,
                             "failures": failures, "largest_gap": gap})
    return variants


def paired_clutter_effect(rows, low, high):
    """Same seeds at two toy counts: does the larger count do worse?

    DESIGN CHOICE: the comparison is paired by seed (the sweep reused the same
    seeds at every level, so the levels are not independent samples). The
    robustness values fall into two clumps, so the paired t-test is shown next
    to two tests that do not assume a normal spread (Wilcoxon signed-rank and
    a sign-flip permutation test); pass/fail gets an exact McNemar test.
    """
    a, b = by_seed(rows, low, "robustness"), by_seed(rows, high, "robustness")
    if a.keys() != b.keys():
        raise ValueError(f"levels {low} and {high} were not run with the same seeds")
    first = [a[seed] for seed in sorted(a)]
    second = [b[seed] for seed in sorted(a)]
    test = stats.ttest_rel(first, second)
    interval = test.confidence_interval(0.95)
    drops = np.subtract(first, second)
    # Fixed random seed so the report is the same on every run.
    permutation = stats.permutation_test((drops,), np.mean, permutation_type="samples",
                                         n_resamples=200_000, rng=0)
    passed = [(is_satisfied(x), is_satisfied(y)) for x, y in zip(first, second)]
    only_low = sum(not x and y for x, y in passed)
    only_high = sum(x and not y for x, y in passed)
    discordant = only_low + only_high
    return {
        "mean_drop": (sum(first) - sum(second)) / len(first),
        "interval": (interval.low, interval.high),
        "t_p": test.pvalue,
        "wilcoxon_p": stats.wilcoxon(drops).pvalue,
        "permutation_p": permutation.pvalue,
        "fail_only_low": only_low,
        "fail_only_high": only_high,
        "mcnemar_p": stats.binomtest(only_low, discordant).pvalue if discordant else 1.0,
    }


def report(config, table, paper, runs, scores):
    """The comparison as Markdown text.

    runs: rows of runs.csv; scores: rows of robustness.csv.
    """
    horizon = config["vacuum_horizon_s"]
    lines = [
        "# Vacuum: our results against the paper",
        "",
        "Written by `analysis/compare_paper.py`. Paper: Vin et al., arXiv 2307.03325v1, Section 3.1.",
        f"Paper means are measured from the dots of Fig. 5; ours score the first {horizon} s against 1/3.",
        "",
        "| toys | paper mean robustness | our mean robustness | ours - paper | our standard error | our failures |",
        "|---|---|---|---|---|---|",
    ]
    for row in table:
        level = row["num_toys"]
        lines.append(f"| {level} | {paper[level]:.3f} | {row['mean_robustness']:.3f} | "
                     f"{row['mean_robustness'] - paper[level]:+.3f} | {row['standard_error']:.3f} | "
                     f"{row['failures']}/{row['n']} |")
    first, last = table[0], table[-1]
    low, high = first["num_toys"], last["num_toys"]
    lines += [
        "",
        f"- Drop in mean robustness from {low} to {high} toys: paper {paper[low] - paper[high]:.3f}, "
        f"ours {first['mean_robustness'] - last['mean_robustness']:.3f}.",
    ]
    ours = {row["num_toys"]: row["failure_rate"] for row in table}
    lines += [f"- Failure rate at {level} toys: paper {rate:.0%}, ours {ours[level]:.0%}. "
              "The paper states no other failure rate."
              for level, rate in config["paper_failure_rate"].items()]
    levels = ", ".join(str(row["num_toys"]) for row in table)
    lines += [
        "",
        "## Does the way of scoring explain the gap?",
        "",
        f"| scoring | our means ({levels} toys) | our failures | largest gap to paper |",
        "|---|---|---|---|",
    ]
    for v in scoring_variants(config, runs, paper):
        lines.append(f"| {v['name']} | {', '.join(f'{m:.3f}' for m in v['means'].values())} | "
                     f"{', '.join(str(f) for f in v['failures'].values())} | {v['largest_gap']:.3f} |")
    effect = paired_clutter_effect(scores, low, high)
    lines += [
        "",
        f"## Our clutter effect, {low} against {high} toys, paired by seed",
        "",
        "Chosen after the sweep was seen, so read it as exploratory. Only the two end levels are compared.",
        "",
        f"- Mean drop in robustness {effect['mean_drop']:.3f}, 95% interval "
        f"{effect['interval'][0]:.3f} to {effect['interval'][1]:.3f} (the interval assumes a normal spread).",
        f"- p-values for that drop: paired t-test {effect['t_p']:.3f}, sign-flip permutation "
        f"{effect['permutation_p']:.3f}, Wilcoxon signed-rank {effect['wilcoxon_p']:.3f}.",
        f"- Seeds that failed only at {low} toys: {effect['fail_only_low']}; only at {high} toys: "
        f"{effect['fail_only_high']} (exact McNemar p = {effect['mcnemar_p']:.3f}).",
        "",
    ]
    return "\n".join(lines)


def figure(config, table, paper):
    fig, ax, s = plotting.new_figure(size=(7, 4.4))
    xs = label_level_axis(ax, table)
    ax.errorbar(xs, [row["mean_robustness"] for row in table],
                yerr=[row["standard_error"] for row in table], fmt="D-", color=s["ok"], capsize=4,
                markersize=7, zorder=3, label="ours, bar = 1 standard error")
    ax.plot(xs, [paper[row["num_toys"]] for row in table], "o--", color=s["fail"], markersize=7,
            zorder=4, label="paper, Fig. 5 (no spread given)")
    plotting.threshold_line(ax, 0, "robustness 0", s, label_at="left")
    ax.set_ylim(-0.02, 0.17)
    ax.legend(loc="upper right")
    plotting.label_axes(ax, None,
                        f"mean robustness over {table[0]['n']} runs\n(fraction of the room)",
                        "Vacuum: our sweep against the paper")
    return plotting.save(fig, config, "vacuum_vs_paper.png", s)


def main():
    config = default_config()
    table = per_level_table(config)
    paper = paper_means(config)
    out = config["vacuum_dir"] / "paper_comparison.md"
    runs = read_csv_rows(config["vacuum_runs_csv"])
    scores = read_csv_rows(config["vacuum_robustness_csv"])
    out.write_text(report(config, table, paper, runs, scores))
    print(out)
    print(figure(config, table, paper))


if __name__ == "__main__":
    main()
