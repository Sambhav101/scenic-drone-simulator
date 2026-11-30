# Results summary

Written by `analysis/write_summary.py`. Every number below is computed from the files named; nothing is typed in by hand. Robustness: positive = rule satisfied with that much room, negative = violated by that much, exactly 0 counts as violated.

## Vacuum (rule: F[0,300](coverage > 1/3))

- 150 episodes = 6 clutter levels x 25 runs; seeds 44-68, the same 25 seeds at every level.
- Sample step 0.26 s; simulated length 312.00 s; last sample inside [0, 300] s is at t = 299.78 s (1154 samples scored per episode).
- A run fails when robustness <= 0, i.e. coverage at 300 s is not above 1/3.

| toys | runs | failures | failure rate | 95% Wilson interval | mean coverage at 300 s | mean robustness | standard error | min | max |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 25 | 3 | 3/25 = 0.12 | 0.04 - 0.30 | 0.445 | +0.112 | 0.027 | -0.328 | +0.249 |
| 1 | 25 | 3 | 3/25 = 0.12 | 0.04 - 0.30 | 0.428 | +0.095 | 0.031 | -0.328 | +0.277 |
| 2 | 25 | 6 | 6/25 = 0.24 | 0.11 - 0.43 | 0.412 | +0.079 | 0.033 | -0.298 | +0.257 |
| 4 | 25 | 7 | 7/25 = 0.28 | 0.14 - 0.48 | 0.383 | +0.050 | 0.028 | -0.310 | +0.239 |
| 8 | 25 | 5 | 5/25 = 0.20 | 0.09 - 0.39 | 0.386 | +0.053 | 0.027 | -0.309 | +0.223 |
| 16 | 25 | 11 | 11/25 = 0.44 | 0.27 - 0.63 | 0.361 | +0.028 | 0.024 | -0.267 | +0.189 |

- All levels together: 35 of 150 runs failed.
- Trend in failure rate: 3/25 at 0 toys, 11/25 at 16 toys (lowest 0.12, highest 0.44). Not monotone: failures go DOWN from 4 -> 8 toys (7 -> 5).
- Pairs of levels whose 95% Wilson intervals do not overlap: none. Interval at 0 toys: 0.042-0.300; at 16 toys: 0.267-0.629.
- Trend in mean robustness: +0.112 at 0 toys to +0.028 at 16 toys (difference 0.084; standard errors 0.024-0.033). Goes UP from 4 -> 8 toys (+0.050 -> +0.053).
- The Wilson intervals treat the levels as unrelated samples, although every level used the same seeds. The comparison paired by seed is in `results/vacuum/paper_comparison.md`.
- Runs with coverage under 1/6 of the room at 300 s (per level 0/1/2/4/8/16 toys): 2/2/4/3/3/2, 16 in total. These pull the means down a lot (see the dots in the figure).

Cross-check (robustness vs coverage_at_300s - 1/3 from runs.csv):
- Largest difference over 150 episodes: 0.0e+00 (so they agree).
- Coverage is not strictly non-decreasing in 51 series, but the biggest single drop is -1.0e-06, i.e. one unit in the last printed digit of the CSV (rounding), not a real decrease.

Same seed, repeated (checkpoints/cp2_vacuum/evidence/coverage_all_runs.csv; seed 44, full 312 s trace):
- 0 toys: coverage 0.5651, 0.4722, 0.5651 (spread 0.0929).
- 4 toys: coverage 0.5149, 0.4491, 0.5149 (spread 0.0658).
- For comparison, the mean coverage at 300 s differs by 0.084 between the best and worst clutter level.

## Drone (rule: G(dist_to_buildings >= 1/2 m) and F(within 1 m of the goal))

Columns used from trace.csv: `dist_nearest_obstacle` [m] (drone centre to nearest box surface, balcony slab included) and `dist_goal` [m]. Safety part = smallest distance to an obstacle minus 1/2 m; reach part = 1 m minus the smallest distance to the goal; robustness = the smaller of the two.

### direct route (baseline)  (`results/drone/direct/`)

- Flights: 30 (seeds 1000-1029, 6 buildings each); simulated length 30-101 s; trace rows per flight 3748-12649 (one per 8 ms).
- Rule satisfied (robustness > 0): 13 of 30. Violated: 17 of 30.
- Safety part failed (came within 1/2 m of an obstacle): 17. Reach part failed (never within 1 m of the goal): 17. Both failed: 17.
- Robustness, all flights: -64.5642 to +0.2924 m. Satisfied flights: +0.0849 to +0.2924 m. Violated flights: -64.5642 to -3.6415 m.
- Safety part: satisfied flights +0.0849 to +0.2924 m; violated flights -0.4840 to -0.2888 m.
- Reach part: satisfied flights +0.8914 to +0.8934 m; violated flights -64.5642 to -3.6415 m.
- Closest approach to an obstacle (drone centre): satisfied flights 0.5849 to 0.7924 m; violated flights 0.0160 to 0.2112 m.
- Flags in flights.csv: arrived 13, touched an obstacle 17, crashed 17. Flights where 'satisfied' differs from (arrived and not touched): none.
- What the 17 violated flights touched: the delivery building 10 (flights 0, 2, 4, 5, 6, 8, 12, 18, 19, 27); another building 7 (flights 3, 13, 17, 20, 22, 24, 28). Reach part of the first group: -9.9794 to -3.6415 m; of the second: -64.5642 to -14.0972 m. Closest distance to the goal, first group: 4.6415 to 10.9794 m; second group: 15.0972 to 65.5642 m.
- The scores of a crashed flight use the WHOLE logged trace, including the bounce and fall after the first touch. Closest approach to an obstacle came after the first touch in 10 of 17 touched flights (flights 2, 4, 5, 13, 17, 18, 20, 22, 24, 27); closest approach to the goal came after the first touch in 14 (flights 0, 2, 4, 5, 6, 12, 13, 17, 18, 19, 20, 22, 24, 27).
- Note: flight 13 (seed 1013) touched building_5, but its closest logged approach (0.1424 m at t = 37.512 s) was to building_4.
- Sideways stray of the flown path from the straight start-to-goal line, satisfied flights only (a crashed drone tumbles, so its stray means nothing): 0.68-5.95 m.
- Geometric estimate made before the flights (`results/drone/direct/predicted_route_clearance_seeds_1000_1029.json`, not flight results): the ideal straight route passes within 1/2 m of a building in 20 of 30 scenes (19 of them go through a building). Of those 20, 17 violated the rule in flight and 3 were delivered anyway (seeds 1001, 1014, 1021). Violated but not predicted: 0.

### fly-over route at 45 m (comparison)  (`results/drone/flyover_45m/`)

- Flights: 30 (seeds 1000-1029, 6 buildings each); simulated length 97-135 s; trace rows per flight 12137-16837 (one per 8 ms).
- Rule satisfied (robustness > 0): 30 of 30. Violated: 0 of 30.
- Safety part failed (came within 1/2 m of an obstacle): 0. Reach part failed (never within 1 m of the goal): 0. Both failed: 0.
- Robustness, all flights: +0.2586 to +0.2959 m. Satisfied flights: +0.2586 to +0.2959 m. Violated flights: - m.
- Safety part: satisfied flights +0.2586 to +0.2959 m; violated flights - m.
- Reach part: satisfied flights +0.8922 to +0.8923 m; violated flights - m.
- Closest approach to an obstacle (drone centre): satisfied flights 0.7586 to 0.7959 m; violated flights - m.
- Flags in flights.csv: arrived 30, touched an obstacle 0, crashed 0. Flights where 'satisfied' differs from (arrived and not touched): none.
- Sideways stray of the flown path from the straight start-to-goal line, satisfied flights only (a crashed drone tumbles, so its stray means nothing): 0.30-6.92 m.

## Figures (all in `results/figures/`, all drawn through `analysis/plotting.py`)

- `vacuum_failure_rate.png` - `analysis/fig_vacuum.py` from `results/vacuum/robustness.csv`. Dot = failures/25; bar = 95% Wilson interval.
- `vacuum_robustness.png` - `analysis/fig_vacuum.py` from `results/vacuum/robustness.csv`. Small dots = single runs; diamond = mean of 25; bar = 1 standard error of the mean.
- `vacuum_vs_paper.png` - `analysis/compare_paper.py` from `results/vacuum/{robustness.csv, runs.csv}` and the paper's Fig. 5 (values in `analysis/config.py`). The same script writes the numbers to `results/vacuum/paper_comparison.md`.
- `drone_city_seed_1007.png`, `drone_city_seed_1000.png`, `drone_city_seed_1003.png` - `analysis/fig_drone_scenes.py` from `results/drone/direct/flights/flight_{007,000,003}/{scene.json, trace.csv}` and `results/drone/direct/robustness.csv`. Delivered / crashed into the delivery building / crashed into another building.
- `drone_flight_traces.png` - `analysis/fig_drone_traces.py` from `results/drone/direct/flights/flight_{007,000}/trace.csv` and `results/drone/direct/robustness.csv`. Log distance axis.
- `city_maps.png` - `analysis/fig_city_maps.py` from `results/drone/direct/flights/flight_{000,003,007}/scene.json`. Buildings only.
- `drone_robustness_hist.png` - `analysis/fig_drone_hist.py` from `results/drone/{direct,flyover_45m}/robustness.csv`. Left: total robustness (5 m bins); right: safety part (1/20 m bins).
- `tracking_runs.png` - `analysis/fig_tracking_runs.py` from `results/tracking/baseline/runs/run_{027,015,009}/{scene.json, trace.csv}` and `robustness.csv`. Person-following baseline, top view; drone path coloured by whether it sees the person.

## Media (`results/media/`, made by `analysis/make_media.py`)

- `vacuum_run.mp4` - unchanged copy of `results/vacuum/vacuum_run.mp4` (dim; seed 44, 4 toys, rendered run, not one of the 150 sweep episodes).
- `vacuum_run_brightened.mp4`, `vacuum_run_brightened.gif` - the same video BRIGHTENED with ffmpeg (`eq=gamma=1.8:contrast=1.15`); only the look changes.
- `drone_delivered_seed_1007.mp4` (+ `.gif`) - unchanged copy of `results/drone/videos/direct/success_seed_1007.mp4`.
- `drone_crash_seed_1000.mp4` (+ `.gif`) - unchanged copy of `results/drone/videos/direct/crash_seed_1000.mp4`.
- GIFs: 400 px wide, 8 frames/s, whole video.
- `tracking_3d_baseline_contacts_run_{015,027,009}.mp4` (+ `.gif`) - `analysis/anim_tracking_3d.py`: 3D animation of three person-following runs from the logs (the baseline re-flown with contact logging), with mode, hidden-time clock and rule signals (AeroBench anim3d style); closer than 0.5 m to a building: red, slow motion.
- `tracking_3d_baseline_run_031.mp4` (+ `.gif`) - the same for baseline run 31, a narrow-road scene (layout 'road' of `tracking_city.scenic`).

## How to re-run (from the project root, in this order)

    ./venv/bin/python -m analysis.score_vacuum      # results/vacuum/robustness.csv
    ./venv/bin/python -m analysis.score_drone       # results/drone/<batch>/robustness.csv
    ./venv/bin/python -m analysis.fig_vacuum        # 2 vacuum figures
    ./venv/bin/python -m analysis.compare_paper     # vacuum against the paper: table + figure
    ./venv/bin/python -m analysis.fig_drone_scenes  # 3 city figures
    ./venv/bin/python -m analysis.fig_drone_traces  # distance-over-time figure
    ./venv/bin/python -m analysis.fig_drone_hist    # robustness histograms
    ./venv/bin/python -m analysis.fig_city_maps     # three city maps, buildings only
    ./venv/bin/python -m analysis.score_tracking    # results/tracking/baseline/robustness.csv
    ./venv/bin/python -m analysis.fig_tracking_runs # three person-following runs, top view
    ./venv/bin/python -m analysis.anim_tracking_3d  # results/media/tracking_3d_run_NNN.mp4 (needs ffmpeg)
    ./venv/bin/python -m analysis.make_media        # results/media/ (needs ffmpeg)
    ./venv/bin/python -m analysis.write_summary     # this file

Scoring uses `stl_robustness.py` unchanged. No simulator is run by any of these.
