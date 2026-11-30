# DECISIONS

- Python 3.11 venv at `./venv` created with `uv` (system python 3.15 is too new for Scenic 3.1.1).
- Scenic pinned to exactly 3.1.1 from PyPI; the reference checkout in `third_party/Scenic` is the matching git tag `v3.1.1` (shallow clone, commit a8f3bce). The venv uses the PyPI wheel, not an editable install of the checkout.
- `requirements.lock.txt` is produced with `uv pip freeze` (the venv has no `pip` module because `uv venv` does not seed one).
- Webots: stopped at the disabled Homebrew cask instead of hand-installing the DMG past Gatekeeper (see PROBLEMS.md P1); that needs the user's decision.
- `checkpoints/cp2_vacuum/sample_scene_no_webots.py` seeds `random` and `numpy.random` together, the same way the stock `scenic_supervisor.py` does, so a seed means the same thing with and without Webots.
- No simulator substitution and no stand-in "evidence" for the two checkpoints: they are recorded as not run.

## Drone scenario and scoring (main session, 2026-11-21)

- **Arrival radius = 1 m** (approved by Sam). The drone has "arrived" when its centre is within 1 m of the goal point. Why: it is twice the 1/2 m safety margin, so arriving never forces a safety violation, and it is smaller than the 2 m x 3 m balcony, so "arrived" still means over the balcony.
- **Goal point = 1 m above the centre of the balcony slab**, which is also 1 m out from the wall. Why: the goal itself keeps the 1/2 m margin from both slab and wall.
- **The balcony slab counts as an obstacle** in the 1/2 m safety rule. Why: one rule for everything solid; feasible because of the goal placement above.
- **1 cm gap between balcony slab and wall** in `city_drone.scenic`. Why: Scenic rejects scenes with overlapping objects, and touching faces may count as overlap.
- **`numBuildings` is a Scenic parameter (default 6).** Why: lets later runs sweep clutter like the vacuum study sweeps toys.
- **Block is 70 m x 70 m; buildings 8-16 m on a side, 10-40 m tall.** Open issue: sampling fails at 10 buildings (no scene in 5000 tries), see PROBLEMS.md.
- **Drone starts at least 20 m (straight-line) from the balcony.** Why: every flight must cross part of the block.
- **No guaranteed clear approach to the balcony.** Why: hard scenes are what falsification looks for; cost: some scenes may be undeliverable.
- (pass 2) Unattended runs go through `tools/run_webots.sh` (bash): background start, PID file, enforced timeout, signals only its own PID. Flags `--batch --mode=fast --no-rendering --minimize --stdout --stderr`.
- (pass 2) Venv Python for controllers: default is `venv/bin` first on PATH when launching Webots (what the Scenic README recommends); the vacuum supervisor copy additionally has a `runtime.ini` with the absolute venv path so it also works when PATH is not set. The Webots "Python command" preference was left untouched.
- (pass 2) Checkpoint 1 was run two ways: the stock world with its stock C controller (targets 1.0 m, so it only just clears "about 1 m"), and a world variant using the stock `mavic2pro_patrol.py` (climbs to 15 m and exercises the Python path). No stock world uses the patrol controller, so the variant world is the only added file.
- (pass 2) Checkpoint 2 ran `NUM_TOYS_LIST = [0, 4]`, `ITERATION = 1` (two episodes) to also exercise `worldReload()` between episodes and the final `simulationQuit(0)`.
- (pass 2) In the vacuum copy, mesh paths in `vacuum_lib.scenic` point at `third_party/Scenic/assets/meshes` instead of copying the meshes, so there is one copy of the assets.
- (pass 2) Timing is written to `cp2_timing.jsonl` by the supervisor, not printed, because Webots dropped that stdout (PROBLEMS.md P6).
- (pass 2) `coverage_of_logs.py` repeats summary.py's formula (every 2nd point, buffer 0.1675 m, / 25 m^2, no clipping) so archived runs in other folders can be scored; it was checked against summary.py's own output on run2 and run3 (same percentages).
- (pass 2) Speed-up factor is reported against the 312 s Webots actually simulated; the nominal-300 s figure is given alongside (PROBLEMS.md P8).
- (pass 2) Old logs are moved into `evidence/runN_*/` rather than deleted before a re-run.

## Robustness module (stl_robustness.py, 2026-11-21)

- DESIGN CHOICE: discrete-time semantics. G = min and F = max over the recorded samples only; a violation between two samples is missed.
- DESIGN CHOICE: robustness == 0 is reported as NOT satisfied (`satisfied` = robustness > 0). Exact for the strict rule F(coverage > 1/3); conservative for G(dist >= 1/2 m), where a closest approach of exactly 1/2 m technically satisfies the rule but is reported as failed.
- DESIGN CHOICE: arrival radius 1 m (already approved above) is the default `arrival_radius=1` of `drone_robustness`; reach part = max over time of (1 - dist_to_goal).
- DESIGN CHOICE: time bounds include both ends (t0 <= t <= t1), and an interval with no samples is an error, not a silent pass/fail.
- `vacuum_robustness` returns one number; `drone_robustness` returns a dict (safety, reach, robustness, satisfied) so failure analysis can tell which part failed.
- No module-level variables: thresholds (1/3, 300 s, 1/2 m, 1 m) are function-argument defaults.
- Tests: `./venv/bin/python -m pytest tests/test_stl_robustness.py -v` (16 passed). pytest 9.2.0 was installed into the venv only; it is not yet in requirements.lock.txt.

## Drone sim (objectives 5-8: Scenic city in Webots, autopilot, logging), 2026-11-21

- **Block is now 100 m x 100 m (was 70 m).** Why: 10 buildings could not be placed at 70 m; cost: longer flights. Footprints (8-16 m) and heights (10-40 m) unchanged.
- **Building centres are sampled 14 m inside the block edge** (`buildingArea` in `city_drone.scenic`). Why: 14 m is half the diagonal of the largest footprint plus the 2 m balcony, so nothing can stick out of the block; before, about half of all buildings poked over the edge and each one threw the whole scene away.
- **The `color` lines were removed from `city_drone.scenic`.** Why: the `ScenicObject` PROTO Scenic uses for created boxes has no colour field, so the property did nothing.
- **The goal reaches the drone's controller through the Webots `customData` field** (`with customData goalMessage(goal.position)` on the drone in `city_drone.scenic`). Why: Scenic's Webots interface already copies this property into the field and then starts the controller, so the goal travels with the sampled scene; no extra file.
- **The controller is told the goal point only, not the buildings.** Why: it is the baseline whose failures are searched for later.
- **`param goalPosition = goal.position` in the scenario.** Why: makes the sampled goal available to the supervisor for `scene.json`.
- **`droneController` is a scenario parameter (default `delivery_autopilot`).** Why: the scene check loads the same city with the drone switched off (`<none>`).
- **Per-step code runs through one Scenic monitor, `StepHook` (`drone/step_hook.scenic`), which calls a Python function every step.** Why: Scenic owns the simulation loop; one shared monitor instead of logging code inside each scenario.
- **One supervisor controller (`drone/controllers/scenic_supervisor`) driven by a JSON job file named in the environment variable `DRONE_JOB_FILE`.** Why: the same world serves the scene check and the flight batch without editing the world file.
- **World `drone/worlds/city.wbt`: empty 400 m floor, default ENU axes, `basicTimeStep 8`, damping 1/2.** Why: time step and damping are what the stock Mavic controllers require; ENU is what Scenic uses.
- **Scenic steps Webots 8 ms at a time (`timestep` = `basicTimeStep`).** Why: one log row per control step of the autopilot.
- **One flight per world load; the supervisor reloads the world after each flight.** Why: every flight starts from the same clean state (same as the vacuum example).
- **Seed of flight i = base seed + i (batch: base 1000).** Why: any single flight can be re-sampled on its own.
- **A flight is "done" when its `summary.json` exists; done flights are skipped; `flights.csv` is rebuilt from the summaries.** Why: an interrupted batch can simply be started again and the table cannot disagree with the per-flight files.
- **Logged position is the true position Webots reports for the Mavic node (supervisor), not the controller's GPS.** Why: the log must not depend on what the drone believes.
- **Distances are measured from the drone's centre** to the nearest box surface. Why: simple and exact; the airframe is about 1/3 m across, so the real gap is smaller by up to about 1/6 m (more at the propeller tips).
- **A point inside a box has distance 0 (no negative depths).** Why: "0 = touching or worse" is all the safety rule needs.
- **"Crashed" = Webots reports a contact point on the drone that lies within 5 cm of an obstacle box.** Why: uses the physics engine's own contact; contacts with the ground (take-off) are farther than 5 cm from any building so they do not count.
- **Second crash indicator kept alongside: centre within 1/6 m of an obstacle (`within_airframe_radius`).** Why: a distance-only check for comparison with the contact one.
- **Logging continues 15 s after the first arrival, then the flight ends (`end_reason` = arrived).** Why: the drone enters the 1 m radius while still sinking; 5 s cut the log before it had settled.
- **Logging continues 2 s after the first touch, then the flight ends (`end_reason` = touched_obstacle).** Why: shows the crash, then stops.
- **Per-flight limit: 240 simulated seconds.** Why: measured flights take 97-130 s; the longest possible route (48.5 s climb + 140 m at 3.3 m/s + 40 m down) is about 150 s.
- **Autopilot route: straight up to 45 m, straight line at 45 m to above the goal, straight down, slow last 2 m, hover.** Why: buildings are at most 40 m, so this is the least that makes deliveries possible; details and every gain in `drone/AUTOPILOT.md`.
- **Autopilot keeps the stock stabilisation and motor mixing, adds a position-hold law and a limit on how fast the tilt command changes.** Why: the stock patrol cannot stop over a point; without the change limit the drone flipped.
- **Videos are made from saved frames (`exportImage`) joined by ffmpeg, in `drone/worlds/city_video.wbt`** (same world without the Mavic camera). Why: screenshots were already proven to work; the camera's black overlay would cover the picture.
- **The scene for the failure video is picked by `tools/find_blocked_seed.py`, not by random sampling.** Why: the random batch may contain no failure; the batch itself stays purely random.
- (Drone sim, correction to the line above on the 240 s limit) Measured batch flights lasted 97-135 simulated seconds including the 15 s hover window, not 97-130.
- (Drone sim) The video option (`"video"` / `"only_flights"` job keys in `drone/flight_batch.py`) was added after the 30-flight batch had finished; jobs without those keys run the same code path as before.

## Drone sim: baseline route changed to "direct" (Sam's decision, relayed by the coordinator), 2026-11-21

- **The baseline no longer climbs to 45 m.** New route: straight up over the start point to (goal height + 3 m), level in a straight line to the point above the goal, then down onto the goal as before. No obstacle avoidance; the controller still knows only the goal point. Why: the 45 m route passed over every building and could not fail (30 of 30 delivered), so there was nothing for a failure search to find.
- **"+3 m" above the goal height is a DESIGN CHOICE.** Why: enough to come down onto the balcony from above; low enough that any building on the line taller than the balcony is a hazard.
- **The route is a controller setting `route_mode` ("direct" or "flyover"), set by the Scenic parameter `routeMode` in the job file and sent to the controller with the goal.** Why: both routes stay runnable from the same code; the 45 m route is kept as the comparison.
- **The 30 fly-over flights were moved, unchanged, to `results/drone/flyover_45m/`; direct-route flights are in `results/drone/direct/`; videos in `results/drone/videos/{flyover_45m,direct}/`.** Why: keep the comparison; nothing deleted.
- **A touch no longer ends a flight.** `touched` = a contact point on an obstacle at any time; a flight that clips a wall and still arrives is recorded as touched = yes, arrived = yes. Why: record what happened. (In the fly-over batch's files the same fact is called `crashed`; it is False in all 30.)
- **`crashed` = touched, did not arrive, and then "stuck" (moved less than 1/4 m in 5 s) or "grounded" (below 1 m height for 10 s in a row).** Why: stop a wrecked drone early instead of simulating it to the 240 s limit, without stopping one that recovers; both thresholds are DESIGN CHOICES.
- **End reasons are now `arrived` (reached the goal, then 15 s hover window), `crashed`, `time_limit`.** The earlier "2 s after the first touch" rule is gone.
- **`tools/find_blocked_seed.py` now takes the route mode and reports all three legs for every seed.** Why: gives a geometric (no-flight) estimate of how often the planned route meets a building.

## Vacuum sweep (vacuum agent, 2026-11-21)

- Working copy is `vacuum/` (from the pristine `third_party` example); every edit is in `vacuum/EDITS.md`. `vacuum.scenic`, the world, the protos and the C controller source are unchanged.
- Sweep settings are the stock/paper values: toys [0, 1, 2, 4, 8, 16], 25 episodes each, 5 minutes, seed 44 + i, the same seeds at every toy count, Scenic timestep 0.25.
- Settings live in a JSON config (`vacuum/sweep_config.json`) passed by environment variable, not in constants. Why: sweep, repeatability tests and the movie run use the same supervisor file.
- One Webots launch per toy count, with a 30 min launch timeout and a 240 s no-new-trace stall timeout; only the PID the driver started is signalled. Why: resumable chunks, and a hung launch costs 4 minutes instead of the whole sweep.
- An episode that fails twice in a row would be put on a skip list (kept in memory and logged), never fixed by changing the scenario. It was not needed.
- Traces are written to a `.part` file and renamed. Why: an existing trace means "done"; a kill must not leave a half file that is then skipped forever.
- Non-determinism was NOT fixed (cause not found, PROBLEMS.md). The sweep keeps one run per (seed, toy count), as the paper's script does; no re-runs or picking between variants.
- Sample times are measured (`supervisor.getTime()` after every step, stored in `episode_meta/`), not assumed. Sample k is at 0.26*k s.
- "Coverage at 300 s" = coverage of the trace up to the last sample at or before 300 s (sample 1153, t = 299.78 s). Why: no sample is exactly at 300 s, and a later sample would count cleaning after the horizon. The full-trace (312 s) value is kept in a separate column.
- Coverage series keep all 1201 samples including the 300-312 s tail, with an explicit `time_s` column. Because summary.py keeps every 2nd point, the value only changes on even samples.
- Coverage at the first sample (one point, which summary.py cannot score) is the vacuum's own disc area / 25.
- `min_move_m = 1/1000` in `analyze_traces.py` (added by the main session): points closer than 1 mm to the last kept point are dropped before buffering. Why: a jammed, jittering vacuum made shapely's buffer take hours. Cost: no longer exactly summary.py's formula; size of the difference not measured.
- Video uses Webots' own movie recorder from the supervisor (acceleration 15) rather than exported frames; the file is the unedited Webots output.

## Analysis

- DESIGN CHOICE: all figures go through one helper, `analysis/plotting.py` (figure creation, style, axis labels, threshold lines, saving); settings (paths, thresholds, which flights to show) come from `analysis/config.py: default_config()`, not from module-level variables.
- DESIGN CHOICE: scoring calls `stl_robustness.py` unchanged with its default thresholds; the analysis only reads `time_s`/`coverage` (vacuum) and `sim_time`/`dist_nearest_obstacle`/`dist_goal` (drone, metres) and writes `robustness.csv` next to the raw tables.
- DESIGN CHOICE: a drone flight is scored on its WHOLE logged trace, including the bounce and fall after a touch (no cut at the first touch). Why: the rule is "always", so there is no reason in the rule to stop looking; cost: the safety and reach numbers of crashed flights partly describe the tumble.
- DESIGN CHOICE: uncertainty of a failure rate = 95% Wilson interval (z = 1.959964). Why: with 25 runs and rates near 0 the simple "plus/minus" formula can go below 0.
- DESIGN CHOICE: spread shown with the mean robustness = 1 standard error of the mean (sample standard deviation / 5 for 25 runs), and every single run is also drawn as a dot so the two clumps (passes; very low coverage) are visible.
- DESIGN CHOICE: clutter levels 0, 1, 2, 4, 8, 16 are drawn evenly spaced (as categories), not on a number axis where 0, 1, 2 would overlap.
- DESIGN CHOICE: the dots of single runs are spread sideways in a fixed pattern (file order), not random jitter, so the figure is the same on every run.
- DESIGN CHOICE: "very low coverage" in `results/summary.md` means under 1/6 of the room (half the 1/3 target); a descriptive count only.
- DESIGN CHOICE: two colours only: blue = rule satisfied / delivered, orange = rule violated / crashed; checked with a colour-blindness separation script; every use also has a label or marker.
- DESIGN CHOICE: figures are PNG at 170 dpi.
- DESIGN CHOICE: sample flights for the city figures are flight 7 (seed 1007, delivered) and flight 0 (seed 1000, crashed into the delivery building) because those two have videos, plus flight 3 (seed 1003), the first flight that crashed into a different building. The distance-over-time figure uses flights 7 and 0.
- DESIGN CHOICE: city figures always show the whole block (-55 to 55 m) with true proportions in 3D; the 3D camera looks side-on to the start-to-goal line.
- DESIGN CHOICE: distance-over-time plots use a logarithmic distance axis (values under 1 cm drawn at 1 cm). Why: distances go from about 90 m to centimetres, and the 1/2 m and 1 m lines must stay readable.
- DESIGN CHOICE: the robustness histogram has two columns, total robustness (5 m bins) and the safety part alone (1/20 m bins), with 0 as a bin edge. Why: a crashed flight's total is its reach part (metres short of the goal), which hides the safety part.
- DESIGN CHOICE: "delivery building" = the building whose footprint is nearest the balcony centre (worked out from `scene.json`; it is `building_0` in all 30 scenes); failure group = `touched_obstacle` from `flights.csv` equal to it or not.
- DESIGN CHOICE: the vacuum video is copied unchanged and a second, brightened copy is made with ffmpeg `eq=gamma=1.8:contrast=1.15` (file name says "brightened"); GIFs are 400 px wide at 8 frames/s; the vacuum GIF is made from the brightened copy.
- DESIGN CHOICE: `results/summary.md` is written by `analysis/write_summary.py` on every run (no hand-typed numbers); `report_draft.md` takes its numbers from that file.
- Tests for the analysis helpers: `tests/test_analysis.py` (Wilson interval, standard error, box footprints, delivery building); `./venv/bin/python -m pytest tests -q` -> 36 passed.

## Corrections after review (main session, 2026-11-22)

Earlier entries in this file that are now out of date (the later entries are the current ones):
- "Webots is not installed / checkpoints not run" (top of file): superseded. Webots R2025a is installed from the official Cyberbotics release and checkpoints 1-5 ran.
- "Block is 70 m x 70 m": superseded. The block is 100 m x 100 m with building centres 14 m inside the edge.
- "Route: straight up to 45 m": superseded. The baseline is the direct route (goal height + 3 m), approved by Sam; 45 m is kept as the `flyover` comparison mode.
- "Crashed = contact within 5 cm" and "logging continues 2 s after first touch": superseded. `touched` = a Webots contact point on the drone within 5 cm of an obstacle; `crashed` = touched, did not arrive, then stuck (moved < 1/4 m in 5 s) or grounded (below 1 m for 10 s).
- "16 passed": that is the robustness tests alone; the whole suite is 36 (`./venv/bin/python -m pytest tests -q`).
- "Effect of the 1 mm jitter filter not measured": now measured by the reviewer on all 150 episodes; largest coverage change 8e-6, no pass/fail flips.
- **Curved level leg left uncorrected for the midterm** (`roll_push_scale` = 1). Why: both batches were flown that way; fixing it belongs to the stage 3 controller fix.

Design choices flagged in code that were not yet listed here:
- Autopilot (`drone/controllers/delivery_autopilot/delivery_autopilot.py`, details in `drone/AUTOPILOT.md`): climb counts as done 1 m below cruise altitude; cruise leg ends within 1/2 m and under 1/2 m/s; position-hold gains 1.5 and 2.2; maximum tilt command 8; tilt command may change by at most 2 per second (added after the first version flipped); heading held fixed.
- `city_drone.scenic`: buildings and balcony have no physics (fixed obstacles); the drone's Scenic box is 1/2 x 1/2 x 1/5 m (larger than the airframe, room for propellers).
- `tools/find_blocked_seed.py`: a scene is "close" if the ideal route passes within 1/2 m of a building and "blocked" if it passes through one.
- `drone/video.py`: one frame every 25 steps; camera 12 m from the drone, 35 degrees down.
- `drone/three_boxes.scenic`: `dropTest` parameter drops the drone onto a roof to test collisions.
- `vacuum/run_sweep.py` and the vacuum supervisor: config paths are absolute and a missing config is an error (after a path bug silently used defaults); other supervisor edits are in `vacuum/EDITS.md`.
- `analysis/plotting.py`: non-interactive Agg backend (figures are saved, never shown); `analysis/config.py`: batch order direct then fly-over.
- Checkpoint scripts: 12 rows per flight in the distance cross-check; 20 seeds for the sampling-iteration count.

## Looks of the worlds (2026-11-29, after the midterm draft)

Picture-only changes; no result in `results/` was re-run or changed by them.
- DESIGN CHOICE: drone worlds (`city.wbt`, `city_video.wbt`, `empty_fixed_goal.wbt`) use an `Asphalt` floor instead of the checkerboard. The Mavic's control uses no sensor that sees the floor.
- DESIGN CHOICE: buildings and balcony are drawn by `drone/looks.py` as coloured Webots boxes with dark edge bars, inside `Pose` nodes (not Solids: no collisions, no contact points). `drone/protos/ScenicObject.proto` keeps the same mesh as its collision shape but draws nothing. Why: the mesh was drawn as a white lump with smooth shading, so boxes did not look like boxes. Test: `tests/test_looks.py`.
- DESIGN CHOICE: the vacuum's `create.wbt` is NOT changed. The Create's four cliff sensors are infra-red and read the floor colour, so a new floor could change how the vacuum drives. A copy, `vacuum/worlds/create_video.wbt` (wooden `Parquetry` floor), is for videos only: `vacuum/run_sweep.py --world vacuum/worlds/create_video.wbt`. Default world is still `create.wbt`.

## Reachability scope (Sam's decision, 2026-11-29)

- Stage 4 finds which boxes of starting positions are provably safe (as in the proposal), first for one or two scenes. A safety result holds for the simplified linear model only, not for the Webots drone. This replaces the narrower "check along the route" wording in `report_draft.md`.

## Stage 3 plan (approved by Sam for the progress update, 2026-11-29)

- Fix first (climb above the buildings on the route, using a building map; fix the curved leg), then add a bounded wind force and vary the number of buildings, then guided against random search. Why: a geometry check made before the flights predicted all 17 baseline failures, so the simulator had added nothing geometry did not know, and random sampling already fails more than half the time.
- Evidence for choosing climb-over rather than an open-side approach is a geometry-only scratch check on the 30 flown scenes (not flown, script not kept in the project): climb-over cleared all 17 failed scenes, the open-side approach at 8 m cleared 7.

## Topic switch: tracking instead of delivery (Sam's decision, 2026-11-29)

- The drone extension changes from delivery to tracking a moving person or car in the city. The Tuesday report covers the vacuum replication plus the design of the tracking controller and city map. Claude advised keeping delivery (approved proposal, finished flights, due date); window delivery was also offered. Sam chose tracking. Delivery code and results stay on disk. The instructor has not been told yet (as far as this record knows).
- Design choices so far (Sam, 2026-11-29): track a walking person first, a car later as a stretch goal; the drone knows the building map and sees the person only with line of sight; delivery flights get one short paragraph in the report. Height: Sam asked for something versatile and how real tracking works; proposed a configurable follow height and ceiling, not yet confirmed.
- Height confirmed (Sam, "Yes, write it", 2026-11-29): adjustable follow height 8 m and ceiling 20 m; starting values chosen by Claude.
- Written into the draft by Claude, NOT yet confirmed by Sam: the rule thresholds (0.5 m, 15 m, 5 s), walk speed 0.8-1.8 m/s, 6 m follow distance, and reachability narrowed to the drone-to-target error on open ground (error below 9 m).
- Reachability corrected (Sam, 2026-11-29: the buildings must not be dropped): safety among the buildings for one or two scenes with a fixed walk and fixed target path; replaces the open-ground drone-to-target bound above.
- Reachability made hybrid (Sam, 2026-11-29: "we need a robust project that is directly tied to hybrid systems"): Follow/Reacquire automaton with a hidden-time clock and last-seen point; zonotope reachability checks buildings, the 15 m distance and hidden <= 5 s, with splitting and per-branch clocks; visibility becomes a real-valued signal (distance to building shadows) so all rule parts use standard STL robustness. Replaces the buildings-only version (kept as progress_update.buildings-only-version.*).
- Report format (Sam, 2026-11-29): research-paper structure, 3-4 pages, delivery removed, "Use of tools" (AI) section removed at Sam's request; Claude noted the course AI policy is unchecked.

## Moving person and visibility (built 2026-11-29)

- DESIGN CHOICE: the supervisor moves a Pedestrian node (no controller, no limb animation) every step along a walk built in Python from (buildings, drone start, Scenic-sampled walkSpeed and walkSeed). Why: the walk must keep 1 m from every building along every leg and must make an ideal follower lose sight at least once, which is awkward as Scenic requirements.
- DESIGN CHOICE: half of the walk's moves round a building corner at 1-2 m from the walls. Why: measured with the ideal follower, a corner hides the person only if passed closer than about 1.5 m; random legs almost never do (0 of 200 walks in one city).
- DESIGN CHOICE: drone start at least 3 m from every building (Scenic require).
- Probe results (3 + 3 Webots runs): the person node follows the walk exactly one step later; every message reached the drone's controller exactly one 8 ms step later, none lost; visibility margin sign agreed with line of sight at every step; ~30 s wall clock per 60 s walk.
