"""The same scene flown by the baseline and by the pursuit lead, from above, in the same frame.

Run from the project root:   ./venv/bin/python -m analysis.fig_before_after
Reads:  results/tracking/{baseline,L30}/robustness.csv and runs/run_015/{scene.json, trace.csv}
Writes: results/figures/before_after.png
"""

from analysis import plotting
from analysis.config import default_config
from analysis.data_io import read_csv_rows
from analysis.fig_tracking_runs import draw_run
from drone.scene_io import read_json

RUN = "run_015"
# (batch folder, panel title, the rule parts it must violate for that title to be true)
PANELS = (("baseline", "Baseline: hits the wall", "safety+seen"), ("L30", "Lead 3 s: passes", "none"))


def check_same_scene(folders):
    """Both flights must have the same buildings and the same target walk."""
    first, second = (read_json(folder / "scene.json") for folder in folders)
    for key in ("obstacles", "walk"):
        if first[key] != second[key]:
            raise ValueError(f"the two flights differ in {key!r}")


def main():
    config = default_config()
    tracking = config["results"] / "tracking"
    folders = [tracking / batch / "runs" / RUN for batch, _, _ in PANELS]
    check_same_scene(folders)
    fig, axes, s = plotting.new_figure(1, len(PANELS), size=(5.2, 2.75))
    for ax, folder, (batch, title, failed_parts) in zip(axes, folders, PANELS):
        score = next(r for r in read_csv_rows(tracking / batch / "robustness.csv") if r["run"] == RUN)
        if score["failed_parts"] != failed_parts:
            raise ValueError(f"{batch} {RUN} now fails {score['failed_parts']!r}, title expects {failed_parts!r}")
        draw_run(ax, folder, score, None, s, title=f"{title}\nrho = {float(score['robustness']):.2f}")
    low_x, high_x = min(ax.get_xlim()[0] for ax in axes), max(ax.get_xlim()[1] for ax in axes)
    low_y, high_y = min(ax.get_ylim()[0] for ax in axes), max(ax.get_ylim()[1] for ax in axes)
    for ax in axes:
        ax.set(xlim=(low_x, high_x + 5), ylim=(low_y, high_y - 4))  # room for the wall label, less empty top
        ax.set_xticks([-30, -15, 0])
    axes[0].set_ylabel("y (north) [m]")
    print(plotting.save(fig, config, "before_after.png", s))


if __name__ == "__main__":
    main()
