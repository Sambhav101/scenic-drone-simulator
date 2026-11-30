"""Settings shared by every analysis script (paths, thresholds, sample picks).

Nothing here is a module-level variable: scripts call default_config() and
pass the dict on, so a test or a re-run can change one value in one place.
"""

from pathlib import Path


def project_root():
    """The project folder (the parent of analysis/)."""
    return Path(__file__).resolve().parent.parent


def default_config():
    """Every path and number the analysis uses, in one dict."""
    root = project_root()
    results = root / "results"
    return {
        "root": root,
        "results": results,
        "vacuum_dir": results / "vacuum",
        "vacuum_runs_csv": results / "vacuum" / "runs.csv",
        "vacuum_robustness_csv": results / "vacuum" / "robustness.csv",
        "drone_dir": results / "drone",
        # DESIGN CHOICE: "direct" is listed first because it is the baseline
        # (main result); "flyover_45m" is the comparison route.
        "drone_batches": ["direct", "flyover_45m"],
        "drone_batch_labels": {
            "direct": "direct route (baseline)",
            "flyover_45m": "fly-over route at 45 m (comparison)",
        },
        "figures_dir": results / "figures",
        "media_dir": results / "media",
        "summary_md": results / "summary.md",
        # Rule thresholds. These repeat the defaults of stl_robustness.py and
        # are only used for drawing lines and for the cross-checks; the
        # scoring itself calls stl_robustness with its own defaults.
        "coverage_threshold": 1 / 3,
        "vacuum_horizon_s": 300,
        "safe_margin_m": 1 / 2,
        "arrival_radius_m": 1,
        # DESIGN CHOICE: 95% is the usual level for an uncertainty interval.
        # 1.959964 is the matching normal quantile used by the Wilson formula.
        "wilson_z": 1.959964,
        # DESIGN CHOICE: the three sample flights (direct batch). 1007 and
        # 1000 are the two flights that also have videos (one delivered, one
        # crashed into the delivery building); 1003 is the first flight of the
        # batch that crashed into a building other than the delivery building.
        "sample_flights": [7, 0, 3],
        # DESIGN CHOICE: the two flights for the distance-over-time figure are
        # the two with videos, so figure and video show the same flights.
        "trace_flights": [7, 0],
        # DESIGN CHOICE: animated 3D flights: delivered (1007), crashed into the
        # delivery building (1000), and 1001, where the straight line hits a building
        # but the curved flown path missed it and delivered.
        "animation_flights": [7, 0, 1],
        # The paper's vacuum results (Vin et al., arXiv 2307.03325v1, page 9).
        # Fig. 5 prints no numbers, so these are the positions of its six dots
        # and of its 0 and 0.15 grid lines, in PDF points, read from the
        # figure's vector drawing with pymupdf.
        "paper_fig5_marker_y": {0: 376.876, 1: 373.875, 2: 408.081, 4: 413.482, 8: 430.284, 16: 445.887},
        "paper_fig5_grid_y": {0: 449.387, 0.15: 359.475},
        # Section 3.1 text: "up to 44% with 16 toys" ({toy count: failure rate}).
        "paper_failure_rate": {16: 0.44},
        # The paper's example script summary.py subtracts this, not 1/3.
        "example_script_threshold": 0.33,
        "media_sources": {
            "vacuum_run": results / "vacuum" / "vacuum_run.mp4",
            "drone_delivered_seed_1007": results / "drone" / "videos" / "direct" / "success_seed_1007.mp4",
            "drone_crash_seed_1000": results / "drone" / "videos" / "direct" / "crash_seed_1000.mp4",
        },
    }
