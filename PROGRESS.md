# Progress (CSE 510 project: Scenic falsification, vacuum replication and person-following drone)

## Done
- Stage 1: vacuum sweep, 150 runs; compared with the paper (`results/vacuum/paper_comparison.md`).
- Stage 2: drone scenario, baseline autopilot, 30 direct + 30 fly-over flights (`results/summary.md`).
- Midterm report draft (`report_draft.md`), now with the paper comparison; not yet rewritten by Sam.
  Copy from before that edit: `report_draft.backup-2026-11-29.md`.

## In flight
- Progress update (5%), **due 2026-12-01**: now a 4-page paper (abstract, background, vacuum
  replication, drone design, plan); no delivery, no AI-use section (Sam's call). Overleaf zip beside it.
  Waiting on Sam to read, reword and submit. Earlier versions: `progress_update.*-version.*`, `before-paper-format.*`.
  Delivery version kept as `progress_update.delivery-version.*`. `report_draft.md` is out of date.
- Topic switched to following a walking person (2026-11-29, DECISIONS.md). Design: `DESIGN.md`.
  Built and checked in Webots (2026-11-29): moving person (Pedestrian added at run time to city.wbt),
  walk generator (drone/walk.py), line of sight + visibility margin (drone/visibility.py), per-step
  message to the drone (drone/tracking_message.py). Then (same day): tracking-rule scoring
  (stl_robustness.tracking_robustness; only complete 5 s windows judged), shared flight core
  (drone/flight_core.py; delivery re-flight bit-identical), follow planner (drone/follow_planner.py:
  climb / follow 6 m behind / reacquire at last sighting; corner visibility graph, 1.5 m margin),
  follow controller (drone/controllers/follow_controller), take-off phase (walk starts when the drone
  is up and sees the person). Job mode is now "tracking". 3 trial runs: 2 of 3 pass; run 0 fell 15.8 m
  behind; mean distance 8-9 m (target 6). 87 tests pass. /simplify + /code-review done.
- **Baseline done (30 runs, seeds 3000-3029, `results/tracking/baseline/robustness.csv`): 16/30 satisfy
  the rule.** Failed parts (a run can fail several): seen 10, near 9, safety 6. No take-off time-outs;
  walk starts at 11.38 s in every run; ~33 s wall clock per run. Probe re-run (`probe_v2`): 0 sign
  mismatches, every message 0.008 s late, 11251/11251 seen flags match.
  - Safety failures (0.15-0.18 m from a wall in 5 runs): all in reacquire, right after the person
    turned a corner. The goal jumps, the drone keeps its momentum and moves 85-117 degrees away from
    its waypoint direction for 1-2 s into the wall. The planned legs were clear; the planner assumes
    the drone goes where it is told (a dynamics gap, not a geometry bug).
  - run_009: drone parked at the last-seen point, person never seen again (hidden 39 s, 44 m away):
    the baseline's reacquire only waits at the last sighting.
- Review fixes applied after the baseline: planner "wait" mode (holds over the start point until the
  first sighting; tested, 88 tests pass); scene_check re-run in Webots (`results/scene_check_recheck`):
  quits by itself in 5 s, readback matches checkpoint 3 except temp mesh paths. The baseline was flown
  before the wait mode; take-off waits for line of sight, and in all 30 runs the person was seen before the climb ended, so the wait mode never applies there.
  Old probe results (`probe`, `probe_after_review`) use the old message format; the check script no longer reads them.
- Instructor not told (as far as recorded).

- **In flight (2026-11-29): midterm report + repo push + Webots pictures.**
  - Report: baseline results section, top-view figure (`analysis/fig_tracking_runs.py`) added;
    backup `progress_update/progress_update.before-baseline-results.*`. Still needs two Webots
    frames (`figures/webots_follow.png`, `webots_wall.png`) and a rebuild (scratchpad build2.py).
  - Videos done: job `drone/jobs/tracking_videos.json` (runs 27, 15, 9), far "broadcast" camera
    (`camera: fixed` in drone/video.py: place chosen by line of sight, turns and zooms) ->
    `results/tracking/videos/tracking_run_NNN.mp4`. Earlier camera trials kept locally in
    `results/tracking/videos_try*` (git-ignored). Sam liked the asphalt look; floor unchanged.
  - 3D animations (AeroBench anim3d style): `analysis/anim_tracking_3d.py` ->
    `results/media/tracking_3d_run_NNN.mp4`; fixed view, drone purple, person green.
  - Report now 6 pages (Sam asked for "a little" more than 4); offered cuts to reach 5.
  - Contact logging added to the tracking log (trace columns nearest_building, contact_points,
    touching_building; summary first_touch_*). Baseline re-flown with it:
    `results/tracking/baseline_contacts` = all 30 robustness values identical; Webots contact
    (a hit) in 5 runs (6, 13, 15, 20, 25); run 14 got to 0.35 m without touching. In the report.
  - Narrow road is now the "road" layout of `tracking_city.scenic` (one scenario; the walk route
    follows the layout). `drone/jobs/tracking_baseline.json` has two seed groups: runs 0-29 city
    (3000-3029), runs 30-39 road (5000-5009). Merged file re-samples all 40 flown scenes exactly;
    runs 30-39 re-flown through it match the first flights (`results/tracking/alley`, kept as the
    record) to every robustness digit. Baseline folder: 40 runs, 26 pass.
    In the report as part of ONE baseline (40 scenes, 26 pass; Sam: no separate cases). Why they
    pass (measured at every Follow->Reacquire switch): the new waypoint is nearly straight ahead
    (23 switches, turn <= 33 deg, median 15; never closing on a wall > 0.4 m/s), while 32% of the
    37 random-city switches need > 90 deg (median 84 in the 6 safety-failure runs). P(0 of 10 by
    chance at the 14/30 rate) = 0.002. So the hard case is a sharp turn at the switch, not a road.
  - 3D animations: `python -m analysis.anim_tracking_3d [batch] [runs]`; wall approaches shown
    red with slow motion and an X (no banner, per Sam).
  - Repo: `.gitignore`, `README.md`, `.env.example` written; nothing committed or pushed yet.
  - Video-world runs reproduce baseline robustness exactly; delivery re-flights drift (PROBLEMS D10).

## Next
- **Final graded on (2026-12-15):** (1) clarity + visuals + what we built on vs what is ours;
  (2) link to CSE 510 hybrid-systems topics; (3) difficulty/novelty/excitement. Plan against it,
  riskiest first:
  1. Hybrid reachability for one corner (the core CSE 510 piece, not started, highest risk):
     fit A, B, W from flights; zonotopes per mode with the hidden clock; check against the hit runs.
  2. Improved controller aimed at the measured cause (sharp turn at the mode switch, waiting at
     the last sighting, lag); re-fly the 40 scenes + 40 new; before/after table.
  3. Guided search vs random (flights to first failure), steering toward large turns at a switch.
  4. Clarity: explicit "built on" section (Scenic 3, Vin et al. vacuum, Webots Mavic/Pedestrian,
     STL robustness, S-TaLiRo/VerifAI, zonotopes, AeroBench-style animation) vs ours (visibility
     margin as shadow distance, follow automaton, falsification pipeline, switch-turn finding);
     a pipeline diagram; automaton figure with all four implemented modes (climb, wait, follow,
     reacquire); videos for the presentation.
- Final deadline **2026-12-15**.
- Sam: tell the instructor; check the AI-use policy.
- Group baseline failures (first look done, see above); improved controller; re-fly same 30 + 30 new scenes;
  guided search; hybrid reachability (one corner first). A car, wind and sensor noise only if time.

## Message of the research (agreed framing, 2026-11-29; items 6-8 depend on results not yet in)
Supported now:
1. Vacuum: the paper's main result holds on independent re-run (decline with clutter, 44% at 16 toys),
   but the decline is smaller (0.084 vs 0.115) and the simulator is not repeatable run to run.
2. Falsification only pays where failures depend on timing/behaviour: the delivery crashes were all
   predicted by straight-line geometry.
3. Losing sight is geometrically rare: from 6 m behind a corner hides the person only if passed within
   ~1.5 m; an ideal follower was hidden at most 3.5 s. Random sampling rarely hits hard cases, which
   motivates guided search.
Planned contribution:
4. Occlusion makes tracking a hybrid systems problem (visibility switches modes, a clock bounds hidden
   time); visibility as distance to building shadows gives one STL spec and one geometry for both
   falsification and reachability.
5. Falsification and reachability cross-check: a failure starting in a proven box exposes a model error.
Depends on results: 6. which failure dominates; 7. whether the improved controller fixes it (on new
scenes too); 8. whether guided search beats random sampling.
Limits: perfect sensing, no wind, no camera (line of sight only), box buildings, proofs for the
simplified model only.
One-line message: treating occlusion as a mode switch with a timer lets one geometry drive both
simulated stress-testing and formal proof for a drone following someone through a city, and shows
where each method catches what the other misses.

## Known issues
- Ideal follower (6 m behind on the path, 8 m up) is hidden at most 3.5 s in 6 probe walks, under
  the 5 s rule: failures must come from the real controller's lag. A corner hides the person only if
  passed closer than ~1.5 m, so walks deliberately round corners at 1-2 m (drone/walk.py).
- Same seed can give different vacuum trajectories (PROBLEMS.md P7).
- Drone level leg curves (PROBLEMS.md D9).
- Nothing is committed to git; there is no `.gitignore`.
- `tools/make_new_videos.sh` has not produced the new-look Webots videos.

## How to run
- Tests: `./venv/bin/python -m pytest tests -q`
- PDF: in `progress_update/`, run `pdflatex progress_update.tex` twice. Figures there are copies of
  `results/figures/`; copy again after regenerating them.
- Analysis: command list at the end of `results/summary.md`.
