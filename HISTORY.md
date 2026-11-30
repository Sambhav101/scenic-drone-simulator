# History

Areas: scenario `city_drone.scenic`, `drone/`; vacuum `vacuum/`; scoring `stl_robustness.py`;
analysis `analysis/`; results `results/`; tests `tests/`. Detail: `DECISIONS.md`, `PROBLEMS.md`.
No commits exist yet.

| date (UTC) | what | paths |
|---|---|---|
| 2026-11-21 | Setup, vacuum sweep, drone scenario and baseline, scoring, midterm draft (earlier detail in DECISIONS.md) | whole project |
| 2026-11-29 | Picture-only changes to the worlds; 3D animations drawn from logs | `drone/looks.py`, `analysis/anim_drone_3d.py` |
| 2026-11-29 | Vacuum compared with paper Fig. 5: largest per-level gap 0.031; 0 vs 16 toys paired by seed differs (exploratory) | `analysis/compare_paper.py`, `results/vacuum/paper_comparison.md` |
| 2026-11-29 | Paper comparison added to the midterm draft; stale lines fixed (not yet compared, test count) | `report_draft.md` |
| 2026-11-29 | Progress-update PDF (6 pages) written in LaTeX; fixed an overlapping label in the paper figure | `progress_update/`, `analysis/compare_paper.py` |
| 2026-11-29 | Decided: reachability reports safe starting boxes, one or two scenes first | `DECISIONS.md`, `progress_update/` |
| 2026-11-29 | Progress update: added the too-easy-test limitation and the plan fix -> wind -> search (climb-over replaces open-side example) | `progress_update/`, `DECISIONS.md` |
| 2026-11-29 | Sam switched the drone extension from delivery to tracking a person or car; design choices pending | `DECISIONS.md` |
| 2026-11-29 | Tracking design written; progress-update PDF rewritten (7 pages), delivery version kept | `DESIGN.md`, `progress_update/` |
| 2026-11-29 | Report reachability put back among the buildings (Sam rejected the open-ground version) | `progress_update/`, `DESIGN.md` |
| 2026-11-29 | Report: controller as hybrid automaton, visibility margin via shadows, hybrid zonotope reachability for all three rule parts (8 pages) | `progress_update/`, `DESIGN.md` |
| 2026-11-29 | Progress update rewritten as a 4-page paper; new buildings-only city figure | `progress_update/`, `analysis/fig_city_maps.py`, `tests/test_analysis.py` |
| 2026-11-29 | Built and Webots-checked the moving person, walks, visibility margin and drone messaging; shared batch runner (drone/batch.py) and city classes (drone/city_lib.scenic); delivery re-check: same scene and outcome | `drone/`, `tracking_city.scenic`, `analysis/check_tracking_probe.py`, `tests/` |
| 2026-11-29 | Follow controller, planner, tracking scoring, shared flight core built and trial-flown (2/3 pass); research message recorded in PROGRESS.md; 30-run baseline started | `drone/`, `stl_robustness.py`, `analysis/score_tracking.py`, `PROGRESS.md` |
| 2026-11-29 | Tracking baseline: 16/30 satisfy (seen 10, near 9, safety 6 failures); safety failures = momentum into walls after the reacquire goal jumps at corners; probe_v2 clean | `results/tracking/baseline/`, `results/tracking/probe_v2/`, `PROGRESS.md` |
| 2026-11-29 | Review fixes: planner wait mode before first sighting (+test); scene_check exit re-run in Webots, readback matches checkpoint 3 | `drone/follow_planner.py`, `tests/test_follow_planner.py`, `results/scene_check_recheck/` |
| 2026-11-29 | Midterm report: baseline results section + top-view and Webots/3D figures (6 pages); review fixes (planner wait mode, scene_check exit checked); far broadcast camera for Webots videos; AeroBench-style 3D animations; Webots drone re-flights not bit-repeatable (PROBLEMS D10); repo prepared (.gitignore, README) | `progress_update/`, `drone/video.py`, `analysis/anim_tracking_3d.py`, `analysis/fig_tracking_*.py`, `results/tracking/videos/` |
| 2026-11-29 | Contact logging in tracking runs; baseline re-flown 30/30 identical, 5 wall hits (report updated); narrow-road scenario tracking_alley.scenic + alley walk (10/10 pass); 3D animation shows wall approaches (red, slow motion, X); review fixes (shared frame transform, rule-limit constants) | `drone/tracking_log.py`, `drone/walk.py`, `tracking_alley.scenic`, `analysis/anim_tracking_3d.py`, `results/tracking/{baseline_contacts,alley}/` |
| 2026-11-29 | Report: narrow-road runs merged into one 40-scene baseline (26 pass); explained why they pass (turn needed at the mode switch: median 15 deg vs 84 deg in safety failures); figures slightly smaller to stay at 6 pages | `progress_update/`, `PROGRESS.md` |
| 2026-11-29 | One scenario: narrow road became layout "road" of tracking_city.scenic (tracking_alley.scenic removed); baseline job has two seed groups; all 40 scenes re-sample exactly; runs 30-39 re-flown into results/tracking/baseline match the first flights | `tracking_city.scenic`, `drone/tracking_batch.py`, `drone/jobs/tracking_baseline.json`, `results/tracking/baseline/` |
