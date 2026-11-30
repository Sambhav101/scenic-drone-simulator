"""Histograms of drone robustness: direct batch (baseline) and fly-over batch.

Run from the project root:   ./venv/bin/python -m analysis.fig_drone_hist
Reads:  results/drone/direct/robustness.csv, results/drone/flyover_45m/robustness.csv
Writes: results/figures/drone_robustness_hist.png
"""

import numpy as np

from analysis import plotting
from analysis.config import default_config
from analysis.data_io import as_bool, read_csv_rows


def histogram_panel(ax, rows, column, bins, s):
    """Stacked counts of satisfied / violated flights for one score column."""
    ok = [float(r[column]) for r in rows if as_bool(r["satisfied"])]
    bad = [float(r[column]) for r in rows if not as_bool(r["satisfied"])]
    ax.hist([bad, ok], bins=bins, stacked=True, color=[s["fail"], s["ok"]],
            edgecolor=s["surface"], linewidth=1.0,
            label=[f"rule violated ({len(bad)})", f"rule satisfied ({len(ok)})"])
    ax.legend(loc="upper left", fontsize=s["font_size"] - 2)


def main():
    config = default_config()
    # DESIGN CHOICE: two columns instead of one. The total score of a crashed
    # flight is its "reach" part (how many metres short of the goal it
    # stopped, -4 to -65 m), which hides the safety part (always within
    # 1/2 m of 0). Showing the safety part next to the total keeps both
    # readable. Same bins in both rows so the batches can be compared.
    fig, axes, s = plotting.new_figure(2, 2, size=(9.5, 6), sharex="col", sharey="col")
    # DESIGN CHOICE: 5 m bins for the total score, 1/20 m bins for the safety
    # part; both chosen so that 0 is a bin edge (a bin never mixes pass and fail).
    bins = {"robustness": np.arange(-70, 5.01, 5), "safety": np.arange(-0.5, 0.3501, 0.05)}
    short_names = {"direct": "Direct route (baseline)", "flyover_45m": "Fly-over at 45 m"}
    titles = {"robustness": "total robustness", "safety": "safety part only"}
    x_labels = {
        "robustness": "robustness = min(safety part, reach part)  [m]",
        "safety": "closest distance to an obstacle minus 1/2 m  [m]",
    }
    for row_index, batch in enumerate(config["drone_batches"]):
        rows = read_csv_rows(config["drone_dir"] / batch / "robustness.csv")
        for col_index, column in enumerate(["robustness", "safety"]):
            ax = axes[row_index][col_index]
            histogram_panel(ax, rows, column, bins[column], s)
            plotting.threshold_line(ax, 0, "0 = rule boundary", s, orientation="vertical")
            ax.set_ylim(0, 34)
            plotting.label_axes(
                ax,
                x_labels[column] if row_index == 1 else None,
                "number of flights (of 30)",
                f"{short_names[batch]}: {titles[column]}",
            )
    for ax in axes.flat:
        ax.title.set_fontsize(s["font_size"])
    print(plotting.save(fig, config, "drone_robustness_hist.png", s))


if __name__ == "__main__":
    main()
