"""Vacuum figures: failure rate vs clutter, and mean robustness vs clutter.

Run from the project root:   ./venv/bin/python -m analysis.fig_vacuum
Reads:  results/vacuum/robustness.csv  (made by analysis.score_vacuum)
Writes: results/figures/vacuum_failure_rate.png, results/figures/vacuum_robustness.png
"""

from analysis import plotting
from analysis.config import default_config
from analysis.vacuum_stats import per_level_table


def level_positions(table):
    """x position and tick label for each toy count.

    DESIGN CHOICE: the levels 0, 1, 2, 4, 8, 16 are drawn evenly spaced
    (as categories). On a true number axis 0, 1 and 2 would sit on top of
    each other.
    """
    return list(range(len(table))), [str(row["num_toys"]) for row in table]


def label_level_axis(ax, table):
    """Ticks and x label for the toy-count axis. Returns the x positions."""
    xs, labels = level_positions(table)
    ax.set_xticks(xs, labels)
    ax.set_xlabel("number of toys in the room (clutter level)")
    return xs


def failure_rate_figure(config, table):
    fig, ax, s = plotting.new_figure(size=(7, 4.4))
    xs = label_level_axis(ax, table)
    rates = [row["failure_rate"] for row in table]
    lower = [row["failure_rate"] - row["wilson_low"] for row in table]
    upper = [row["wilson_high"] - row["failure_rate"] for row in table]
    ax.errorbar(xs, rates, yerr=[lower, upper], fmt="o", color=s["fail"], ecolor=s["ink_soft"],
                elinewidth=1.2, capsize=4, markersize=8, zorder=3)
    for x, row in zip(xs, table):
        ax.annotate(f"{row['failures']}/{row['n']}", xy=(x, row["failure_rate"]), xytext=(9, 0),
                    textcoords="offset points", va="center", fontsize=s["font_size"] - 1, color=s["ink"])
    ax.set_xlim(-0.5, len(xs) - 0.3)
    ax.set_ylim(0, 0.8)
    ax.set_yticks([0, 0.2, 0.4, 0.6, 0.8], ["0", "1/5", "2/5", "3/5", "4/5"])
    plotting.label_axes(ax, None,
                        "fraction of runs that failed",
                        "Vacuum: failure rate against clutter (25 runs per level)")
    plotting.note(fig, "Failed = coverage at 300 s not above 1/3 of the room (robustness <= 0). "
                       "Bars: 95% Wilson interval.", s)
    return plotting.save(fig, config, "vacuum_failure_rate.png", s, bottom_space=0.04)


def spread_offsets(count, width):
    """Fixed left-right offsets so 25 dots at one level do not hide each other.

    DESIGN CHOICE: a fixed, evenly spaced pattern in file order, not random
    jitter, so the figure is identical on every run.
    """
    return [width * (i / (count - 1) - 1 / 2) for i in range(count)]


def robustness_figure(config, table):
    fig, ax, s = plotting.new_figure(size=(7, 4.6))
    xs = label_level_axis(ax, table)
    for x, row in zip(xs, table):
        offsets = spread_offsets(row["n"], 0.5)
        for offset, value in zip(offsets, row["values"]):
            ax.plot(x + offset, value, "o", markersize=3.5, alpha=0.55, markeredgewidth=0,
                    color=s["ok"] if value > 0 else s["fail"], zorder=2)
    means = [row["mean_robustness"] for row in table]
    errors = [row["standard_error"] for row in table]
    ax.errorbar(xs, means, yerr=errors, fmt="D", color=s["ink"], ecolor=s["ink"], elinewidth=1.6,
                capsize=5, markersize=7, zorder=4, label="mean of 25 runs, bar = 1 standard error")
    ax.plot([], [], "o", color=s["ok"], markersize=4, label="one run, passed")
    ax.plot([], [], "o", color=s["fail"], markersize=4, label="one run, failed")
    plotting.threshold_line(ax, 0, "robustness 0 (coverage exactly 1/3)", s, label_at="legend")
    ax.set_ylim(-0.4, 0.47)
    ax.legend(loc="upper right", fontsize=s["font_size"] - 2, ncol=2, columnspacing=1.5)
    plotting.label_axes(ax, None,
                        "robustness = coverage at 300 s minus 1/3\n(fraction of the room)",
                        "Vacuum: robustness against clutter")
    return plotting.save(fig, config, "vacuum_robustness.png", s)


def main():
    config = default_config()
    table = per_level_table(config)
    print(failure_rate_figure(config, table))
    print(robustness_figure(config, table))


if __name__ == "__main__":
    main()
