"""Distance to nearest obstacle and distance to goal over time, for two flights.

Run from the project root:   ./venv/bin/python -m analysis.fig_drone_traces
Reads:  results/drone/direct/flights/flight_{007,000}/trace.csv, results/drone/direct/robustness.csv
Writes: results/figures/drone_flight_traces.png
"""

import numpy as np

from analysis import plotting
from analysis.config import default_config
from analysis.data_io import as_bool, load_trace, read_csv_rows


def distance_panel(ax, times, distances, colour, s):
    """One distance signal on a log axis.

    DESIGN CHOICE: logarithmic distance axis. The distances run from about
    90 m down to a few centimetres; on a plain axis the 1/2 m and 1 m
    thresholds would be squeezed onto the bottom line.
    DESIGN CHOICE: values below 1 cm are drawn at 1 cm (a log axis cannot
    show 0). This affects the drawing only, not any score.
    """
    ax.plot(times, np.maximum(distances, 0.01), color=colour)
    ax.set_yscale("log")
    ax.set_ylim(0.01, 200)
    ax.set_yticks([0.01, 0.1, 1, 10, 100], ["0.01", "0.1", "1", "10", "100"])
    ax.minorticks_off()


def main():
    config = default_config()
    batch = "direct"
    scores = {int(r["flight"]): r for r in read_csv_rows(config["drone_dir"] / batch / "robustness.csv")}
    flights = config["trace_flights"]
    fig, axes, s = plotting.new_figure(2, len(flights), size=(10, 6.2), sharex="col", sharey="row")
    for col, flight in enumerate(flights):
        trace = load_trace(config, batch, flight)
        score = scores[flight]
        satisfied = as_bool(score["satisfied"])
        colour = s["ok"] if satisfied else s["fail"]
        outcome = "delivered" if satisfied else "crashed"
        top, bottom = axes[0][col], axes[1][col]

        distance_panel(top, trace["sim_time"], trace["dist_nearest_obstacle"], colour, s)
        plotting.threshold_line(top, config["safe_margin_m"], "safety margin 1/2 m", s, label_at="left")
        plotting.label_axes(top, None, "distance to nearest obstacle [m]" if col == 0 else None,
                            f"Seed {score['seed']} ({outcome})\nclosest to an obstacle {float(score['closest_obstacle_m']):.2f} m, "
                            f"safety part {float(score['safety']):+.2f} m")

        distance_panel(bottom, trace["sim_time"], trace["dist_goal"], colour, s)
        plotting.threshold_line(bottom, config["arrival_radius_m"], "arrival radius 1 m", s, label_at="left")
        plotting.label_axes(bottom, "simulated time [s]", "distance to goal [m]" if col == 0 else None,
                            f"closest to goal {float(score['closest_goal_m']):.2f} m, "
                            f"reach part {float(score['reach']):+.2f} m")

        touch = np.flatnonzero(trace["touching_obstacle"])
        if len(touch):
            t_touch = trace["sim_time"][touch[0]]
            for ax in (top, bottom):
                ax.axvline(t_touch, color=s["muted"], linewidth=1, zorder=1)
            top.annotate(f"first touch, t = {t_touch:.1f} s", xy=(t_touch, 60), xytext=(-5, 0),
                         textcoords="offset points", ha="right", va="center",
                         fontsize=s["font_size"] - 1, color=s["ink_soft"])
    for ax in axes.flat:
        ax.title.set_fontsize(s["font_size"])
    plotting.note(fig, "Direct-route batch. Distances are from the drone's centre, one sample every 8 ms. "
                       "Log distance axis; values under 0.01 m are drawn at 0.01 m.", s)
    print(plotting.save(fig, config, "drone_flight_traces.png", s, bottom_space=0.03))


if __name__ == "__main__":
    main()
