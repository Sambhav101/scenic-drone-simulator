# PROBLEMS

## P1 (RESOLVED outside this job) — Webots could not be installed: Homebrew cask is disabled

Update: Webots R2025a was later placed at `/Applications/Webots.app` from the official GitHub
release DMG by the user/main session. The text below is the original record.

Date: 2026-11-21. Homebrew 7.0.13, macOS 26.5 (25F71), arm64.

Command:

    HOMEBREW_NO_AUTO_UPDATE=1 brew install --cask webots

Exit code 1. Error text (verbatim):

    Error: webots: Cask 'webots' has been disabled because it does not pass the macOS Gatekeeper check! It was disabled on 2026-09-01.

`brew info --cask webots` reports: `webots ... R2025a (auto_updates)`, "Disabled because it does
not pass the macOS Gatekeeper check! It was disabled on 2026-09-01.", "Not installed".
Ran it twice (second run with HOMEBREW_NO_INSTALL_CLEANUP=1 to capture clean output); same error.
`/Applications/Webots.app` still does not exist.

What I did NOT do, on purpose:
- Did not download the DMG from the Cyberbotics GitHub releases page. The setup brief said to
  report a brew failure rather than look for another build, and the reason brew gives is a
  Gatekeeper failure: installing it by hand would mean overriding a macOS security check
  (right-click > Open / removing the quarantine attribute), which is the machine owner's call.
- Did not switch simulators.

Consequences: tasks 3 (unattended command line), 4 (checkpoint 1) and 5 (checkpoint 2) all need
a Webots binary and were NOT run. Nothing about Webots flags, the Python-command mechanism or
the Mavic files was verified on this machine.

Side effect to know about: the first `brew install` run triggered Homebrew's automatic cleanup,
which removed old versions/caches of unrelated formulae (certifi, cffi, deno 2.9.5, jpeg-turbo,
libpng, little-cms2, lz4, pycparser, readline, sqlite, xz — old Cellar versions) and cached
downloads including `Caches/Homebrew/Cask/blender--5.2.2.dmg` (346 MB). This is standard
`brew cleanup` behaviour (only superseded versions and download caches), but it did touch
things outside the project folder. Full list: see brew output; nothing currently-installed was
removed as far as the output shows, but I did not audit each formula.

## P2 (minor) — `scenic.__version__` does not exist

`python -c "import scenic; scenic.__version__"` -> `AttributeError: module 'scenic' has no
attribute '__version__'`. Use `importlib.metadata.version("scenic")` instead (gives 3.1.1).

## P3 (note) — homebrew tap-trust warning

Brew prints "The following taps are not trusted: randomplum/gtkwave, riscv-software-src/riscv".
Unrelated to this project; left untouched.

## city_drone.scenic cannot sample 10 buildings (2026-11-21)

Sampling with `numBuildings` = 4 took 86 tries, 6 took 955 tries, 10 failed: `RejectionException: failed to generate scenario in 5000 iterations`. The 70 m block is too tight for the building sizes. Not fixed yet; options are a bigger block or smaller footprints.

## P4 (transient, self-healed) — 107 asset downloads failed on the very first world load

First launch of `checkpoints/cp1_mavic/worlds/mavic_2_pro.wbt` (log:
`checkpoints/cp1_mavic/logs/first_launch.stderr.log`): 107 lines of the form

    WARNING: Mavic2Pro "Mavic 2 PRO" > ... > Mesh "": Cannot download 'https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/dji/mavic/protos/Mavic2Pro/meshes/helix_a.obj', error code: 301: GOAWAY received, cannot start a request
    WARNING: TexturedBackground : Cannot download '.../mountains_right.jpg', error code: 2: Connection closed

plus 180 lines `Warning: stream N finished with error: "Server is unable to maintain the header
compression context for the connection"`. The simulation still started. On the second launch the
missing files were fetched and there were 0 download warnings (cache: `~/Library/Caches/Cyberbotics`,
55 MB). Consequence: the first load of any new world on a fresh cache may be missing meshes or
textures; load it once and discard that run. The vacuum world's first load had no download errors.

## P5 — C controller `make` fails with the README's `WEBOTS_HOME` on macOS R2025a

    WEBOTS_HOME=/Applications/Webots.app make
    -> Makefile:25: /Applications/Webots.app/resources/Makefile.include: No such file or directory
       make: *** No rule to make target `/Applications/Webots.app/resources/Makefile.include'.  Stop.

    WEBOTS_HOME=/Applications/Webots.app/Contents make
    -> mavic2pro.c:30:10: fatal error: 'webots/robot.h' file not found

The controller Makefile includes `$(WEBOTS_HOME_PATH)/resources/Makefile.include` (the file is in
`Webots.app/Contents/Resources/`), while `Makefile.include` itself uses
`$(WEBOTS_HOME)/Contents/include/...`. Fix that works, with no file edits:

    WEBOTS_HOME=/Applications/Webots.app WEBOTS_HOME_PATH=/Applications/Webots.app/Contents make

Builds a universal (x86_64 + arm64) binary with Apple clang 21.

## P6 — Webots drops the Scenic supervisor's stdout after "Starting simulation"

With `--stdout`, the supervisor's prints before the episode appear, but nothing printed after
`  Starting simulation 1...` reached the terminal log: neither Scenic's own `verbosity=2`
end-of-simulation lines nor a `print` added right after `simulator.simulate(...)` (run1). The
JSON written a few lines later proves that code ran. Cause not investigated. Workaround used:
write timing to a file (`cp2_timing.jsonl`). Do not rely on controller stdout for results.

At quit, stderr always shows (harmless so far, exit code still 0):

    WARNING: scenic_supervisor: Forced termination (because process didn't terminate itself after 1 second).
    Warning: QProcess: Destroyed while process ("python3") is still running.
    Warning: QObject::disconnect: Unexpected nullptr parameter
    Warning: QObject::connect(WbProtoManager, Unknown): invalid nullptr parameter

No leftover python process was found afterwards.

## P7 — Same seed does not always give the same trajectory

Three runs of the same two episodes (seed 44). Scenic's sampled scene is identical each time
(same start position to 16 digits), but the vacuum's trace is not always the same: run1 and run3
are identical to each other, run2 differs from record 1 onward (difference ~1e-16 at first, metres
later). Coverage, 0 toys: 56.51% / 47.22% / 56.51%; 4 toys: 51.49% / 44.91% / 51.49%
(`checkpoints/cp2_vacuum/evidence/coverage_all_runs.csv`). Cause NOT determined (candidates I did
not test: multi-threaded physics, `General.numberOfThreads = 8`; start-up ordering between the two
controllers). Matters for the reproduction: a seed fixes the room, not the outcome.

## P8 — An episode is 312 simulated seconds, not 300

`supervisor.getTime()` right after `simulate()` returned 312.0 in all 4 timed episodes, with 1201
records. Scenic steps with `supervisor.step(round(1000 * 0.25)) = step(250)` while the world's
`basicTimeStep` is 20 ms; 1200 x 0.26 s = 312 s matches Webots rounding each 250 ms step up to
260 ms. That explanation is an inference from the numbers, not something I tested directly, and I
do not know whether R2023a did the same. Nothing was changed.

## P9 (note) — Webots start-up warning about the GPU

    WARNING: System below the minimal requirements.
    Webots has detected that your GPU vendor is 'Apple'. A recent NVIDIA or AMD graphics adapter is highly recommended to run Webots smoothly.
     - Shadows have been deactivated. - Anti-aliasing has been deactivated.
     - Main 3D view global ambient occlusion has been de-activated. - Texture quality has been reduced.

Printed on first launch only. Also one line per run:
`UNSUPPORTED (log once): POSSIBLE ISSUE: unit 2 GLD_TEXTURE_INDEX_2D is unloadable ...`.
The vacuum runs print ~300 `WARNING: Contact joints between materials 'default' and 'default'
will only be created for the 10 deepest contact points instead of all the 16 contact points.`

## P10 (note) — R2023a world in R2025a: no complaint, no conversion

`create.wbt` (`#VRML_SIM R2023a utf8`, PROTO URLs pinned to the R2023a branch) loaded in R2025a
with no version warning in stdout/stderr and the file was not rewritten. `--batch` suppresses
pop-ups, so a dialog that the GUI might show when opening it by hand was not observed.

## Robustness module (open points for whoever feeds traces in, 2026-11-21)

- `vacuum_robustness` expects coverage as a FRACTION of the room (0 to 1), not a percentage. summary.py / coverage_of_logs.py print percentages, so divide by 100 first, or every run will "pass" by a huge margin.
- The vacuum bound is [0, 300] s of simulated time. Webots actually simulated 312 s (P8), so samples after t = 300 are ignored on purpose. If the trace only has one final coverage value stamped t = 312, the interval is empty and the scorer raises an error rather than guessing.
- `drone_robustness` expects `dist_to_buildings` to already be the distance to the NEAREST obstacle at each sample (balcony slab included, per DECISIONS.md), and both distance lists to have one value per time step.

## Vacuum sweep — P7 follow-up: same seed gives one of TWO trajectories; cause NOT found, NOT fixed

Bounded investigation (about 35 min, 2026-11-21). Evidence: `results/vacuum/nondeterminism/`.

What is established (measured):
- The sampled room is identical on every repeat (sha256 over every object's class, position,
  orientation, size, shape: same hash each time), and the C controller prints the same
  `Robot controller seed is: 3248912683` each time. So Scenic and the controller's `rand()` are
  not the source. `create_avoid_obstacles.c` does NOT seed from the clock: it calls
  `srand(atoi(wb_robot_get_custom_data()))`, and that value is sampled by Scenic from the seed.
- Across 41 launches of seed 44 / 0 toys there were only ever two distinct traces (per episode
  length), never a third. Condition A, five 5-minute launches: 4 x variant 1, 1 x variant 2 (the
  two md5s are the same two that setup saw in cp2 run1/run3 vs run2). 4 toys, five launches:
  also exactly two variants, 4:1, and the odd one out was a different launch than for 0 toys.
- The two variants differ from the first recorded step (0.26 s, vacuum still standing still) by
  ~1e-16 m, stay at 1e-15 until the first bump (record 5, ~1.3 s), then jump to 1e-4 m, 1e-3 m by
  record 10 and ~0.2 m by record 320. I.e. a floating-point-rounding-level difference inside
  Webots' physics that the bump-and-turn-randomly controller amplifies. Coverage at 312 s for
  0 toys: 56.51% vs 47.22%; for 4 toys: 44.91% vs 51.49%.
- Nothing visible distinguishes the variants: same stdout line order, same number of stderr
  lines, no relation to generate/simulate wall-clock.

What was tested and did NOT remove it (1-minute episodes, 12 separate launches each):
- B, stock: 8 / 4 split between the two variants.
- D, `QT_HASH_SEED=0` in Webots' environment (idea: Qt hash-order randomisation per process):
  3 / 9. I did not verify that the bundled Qt honours the variable, only that it was in the
  process environment.
- C, supervisor sleeps 2 s of wall-clock before building the scene (idea: start-up race between
  the C controller and the Python supervisor): 5 / 7.

Checked by reading, not by experiment:
- `WorldInfo.optimalThreadCount` defaults to 1 and the world does not set it, so physics should
  already be single-threaded even though the preference `General.numberOfThreads` is 8. I did
  not change the preference (it is global and the drone agent was using Webots at the time).
- `WorldInfo.randomSeed` defaults to 0 (= fixed seed).
- Simulated time is 0 when the supervisor starts and exactly 0.26 s after its first step in
  every run, so the simulation does not run ahead while Python is starting.

Not tested (candidates left): result depending on memory layout (address/alignment-dependent
ordering or vectorised arithmetic inside the physics engine, which would fit "exactly two
outcomes, chosen per process"); order in which Webots handles the two controllers' messages
inside one step; rendering on vs off; the x86_64 vs arm64 build. The supervisor copy has an
unused test knob `basic_steps_before_setup` that was never run.

Consequence for the sweep: no fix applied. Each (seed, toy count) episode in
`results/vacuum/traces/` is ONE draw from (at least) two possible trajectories for that room.
Re-running the sweep will reproduce the rooms exactly but only some of the trajectories, so
per-episode coverage and the per-toy-count means will not match digit for digit. The spread
between the two variants seen here (up to 9 percentage points for one episode) is the same
order as the differences between toy counts, so small differences between means should not be
over-read.

## Vacuum sweep — P8 confirmed by measurement: samples are 0.26 s apart, episode = 312 s

The supervisor copy logs `supervisor.getTime()` after every `supervisor.step(250)` Scenic makes.
In every episode checked: 0.26, 0.52, 0.78, ... with a single distinct increment of 0.26 s, 1200
steps, end time 312.0 s, 1201 records, termination "reached time limit (1200 steps)". Scenic
asks for 250 ms; Webots rounds up to a multiple of `basicTimeStep` (20 ms) = 260 ms. Scenic
itself believes a step is 0.25 s, so `terminate after 300 seconds` becomes 1200 steps. Sample k
(Scenic records before stepping) is at t = 0.26*k s; sample 0 is at t = 0. No sample falls on
300 s exactly: sample 1153 is at 299.78 s, sample 1154 at 300.04 s. Whether the paper's R2023a
runs had the same 312 s is not known.

## Drone sim (objectives 5-8), 2026-11-21

### Drone sim D1 (FIXED) - 10 buildings could not be sampled

Cause found: `new Building on ground` samples the building's centre anywhere on the block, and
any building that then pokes over the block edge makes Scenic throw the whole scene away. With
70 m and footprints up to 16 m that happened to roughly half the buildings. Fix in
`city_drone.scenic`: centres are sampled 14 m inside the edge, and the block is 100 m.
With the centre fix alone at 70 m, 10 buildings still failed (5 seeds, 20000 tries each: no
scene); at 90 m they needed 809-6401 tries. Final version, 20 seeds each
(`checkpoints/cp3_scenic_boxes/evidence/sampling_iterations.json`): 4 buildings 1-5 tries;
6 buildings 1-19 tries (median 5.5); 10 buildings 7-1729 tries (median 456, at most 7 s).

### Drone sim D2 - a `None` Scenic parameter read lazily raises KeyError

`param stepCallback = None` followed by `require monitor StepHook(globalParameters.stepCallback)`:

    File ".../city_drone.scenic", line 125, in <lambda>
        require monitor StepHook(globalParameters.stepCallback)
    KeyError: 'stepCallback'

Raised at `scenario.generate`, not at compile time. Workaround: read it once at compile time
(`stepCallback = globalParameters.stepCallback`) and pass the variable. Cause in Scenic not
investigated.

### Drone sim D3 - before the first step Webots reports the last-created node at the origin

In the first scene check the readback ran before any physics step. Two of three boxes read
back correctly; the box created last read position (0, 0, 0) and rotation 0 (Scenic had asked
for (10.218, -11.798, 6.650), yaw -2.591). After one 8 ms step all nodes read back exactly
right, so the check now reads after one step. My guess is that the supervisor's "move" request
for the last node had not been applied when the position was asked for; I did not test whether
the node is physically at the origin during that first step.

### Drone sim D4 - first autopilot version flipped the drone

With the tilt command limited to 8 per axis and applied at once, the drone tumbled when the
cruise leg began (t = 48.6 s, 44 m up) and hit the ground about 7 s later
(`checkpoints/cp4_autopilot/evidence/trace_flipped_no_change_limit.csv`). The stock
stabilisation is tuned for commands of 1-2. Fix: limit the combined command to 8 and let it
change by at most 2 per second. Not tested: larger values, wind.

### Drone sim D5 - the hover sits 0.11 m off the goal, always the same way

Every flight (2 empty-world, 30 batch, 5 others) settles 0.108-0.113 m from the goal point. In
the empty-world flights the offset is +0.10 m in x and -0.04 m in y. The position law has no
term to remove a constant offset. Cause of the offset not investigated.

### Drone sim D6 - the baseline almost never fails on random scenes

30 of 30 random flights arrived with at least 0.759 m clearance. An offline check of 10000 more
seeds predicts a pass within 1/2 m of a building in 55 of them (all right after take-off, next
to a wall, never closer than 0.28 m) and none on the descent. Three of those were flown: closest
0.24-0.30 m, no contact. No crash has been produced by any scene. Consequences: (a) random
sampling alone gives almost nothing for a failure study with this route; (b) the crash
detector (contact point on an obstacle) has only been seen working in the checkpoint 3 drop
test, never in a flight. Details: `drone/AUTOPILOT.md`. No change was made in response.

### Drone sim D7 - flights are slow under the Scenic supervisor

A flight of 97-135 simulated seconds took 45-83 s of wall-clock (median 68 s; 2120 s for the
whole batch of 30 including world reloads), with another Webots running on the machine. The
same autopilot alone (no supervisor) simulated 150 s in about 8 s. The time goes to the
supervisor side (Scenic stepping every 8 ms plus the per-step log); which part dominates was
not measured.

### Drone sim D8 (note) - things that do nothing or disappear

- Scenic's `color` property has no effect on created boxes (the `ScenicObject` PROTO has no
  colour field); all buildings are the same grey.
- Webots stops reporting contact points once the drone lies still (drop test: 8-12 contact
  points while bouncing, 0 from about 3.9 s on while resting on the roof).
- Every launch while the other agent's Webots is running prints
  `WARNING: Could not listen to extern controllers and robot windows on port 1234. Port 1234 is already in use. Using port 1235 instead.`
  Harmless here (no extern controllers).
- Rendering works with `--minimize` (no `--no-rendering`); a Webots window may appear on screen.
- (Drone sim, correction to D5) Precisely: the closest approach to the goal is 0.1077-0.1078 m in all 39 Scenic flights (30 batch, 2 checkpoint-5, 3 near-wall, 2 video, and the 2 video ones repeat batch/near-wall seeds); the steady hover distance of 0.112-0.113 m was measured only in the 2 empty-world flights.
- (Drone sim, arithmetic fix to the line above) That is 37 Scenic flights, not 39: 30 + 2 + 3 + 2.

## Drone sim: direct-route batch, 2026-11-21

### Drone sim D9 - the "straight" level leg is a curve (up to 6 m off the line)

Found when 3 scenes predicted blocked were delivered anyway. In the 13 delivered direct-route
flights the path strays 0.7-6.0 m sideways from the start-to-goal line. Cause tested in the
empty world: the position law gives equal pushes to both axes, but the stock roll gain (50) is
larger than the stock pitch gain (30), so the drone leans less sideways. With `roll_push_scale`
= 5/3 the stray on a 65 m leg drops from 4.04 m to 0.62 m. NOT fixed in the flown batches
(value left at 1); both batches (fly-over and direct) have this flaw. Fixing it needs a re-fly.

### Drone sim D10 - the direct route fails in most scenes

17 of 30 random scenes crashed; a geometric estimate on 1000 other seeds says the ideal route
comes within 1/2 m of a building in 67% (not flight results; overestimates somewhat because of
D9). The fly-over route failed in 0 of 30. So the two routes sit at opposite ends; random
sampling alone now finds failures easily.

### Drone sim D11 (note) - stop rules not all exercised

All 17 crashes ended by the "stuck" rule. The "grounded" rule, the 240 s limit and
"touched but still arrived" did not occur in any flight, so they are untested in flight.
D6's statement that the crash detector had never fired in a flight is no longer true: it fired
in 17 flights; the first one is described in `results/drone/direct/STATUS.md`.

## Vacuum sweep — sweep run record: 150/150 episodes; one aborted start, one hung launch

- Result: 25 trace files for each of 0, 1, 2, 4, 8, 16 toys in `results/vacuum/traces/`
  (150 total). No episode was skipped; Scenic sampled every 16-toy room.
- Aborted first start (my bug, fixed): `run_sweep.py` put a RELATIVE config path in
  `VACUUM_SWEEP_CONFIG`; the supervisor runs with its controller folder as working directory,
  did not find the file and silently used its built-in defaults (the same paper values, but
  output folder `vacuum/logs`). The driver, watching `results/vacuum/traces`, saw no progress
  and stopped Webots at the 240 s stall timeout, then started one more launch before I stopped
  the driver. 12 complete episodes (0 toys, i01-i12) had been written; they were MOVED unchanged
  into `results/vacuum/traces` + `episode_meta` and kept. Paths are now made absolute and the
  supervisor raises `FileNotFoundError` if a requested config is missing. Record:
  `results/vacuum/sweep_logs/aborted_first_start/NOTE.txt`.
- Hung launch: the first launch for 1 toy (Webots PID 56531, 17:34) never loaded the world:
  empty stdout, no controller processes, main thread idle in the Cocoa event loop
  (`sample` output). The driver stopped it after 250 s (`"reason": "stall_timeout"`,
  SIGTERM was ignored, SIGKILL used, returncode -9) and the next launch worked. Cause not
  known; the drone agent's Webots was running at the same time. Line 2 of
  `results/vacuum/sweep_logs/launches.jsonl`.
- Wall-clock: 17:22:46 to 18:41:23 = 78.6 min from the first start, including the ~4.4 min
  aborted start and the 250 s hung launch. Per-launch times for 25 episodes grew from 329 s
  (0 toys, 13 episodes) to 579 / 648 / 679 / 732 / 1135 s (1 / 2 / 4 / 8 / 16 toys). The machine
  was shared with the drone experiments (load average 7-9 on 8 cores), so these are noisy.
- Correction to the P8 entry above: the termination text Scenic reports is exactly
  `reached time limit`; "(1200 steps)" was my addition, not part of the message.

## Vacuum sweep — analysis hang on a jammed-vacuum trace (found and patched by the main session)

My first two runs of `vacuum/analyze_traces.py` did not finish: the first was cut off by a
10-minute tool limit, the second ran for hours and was killed by the main session. Cause as
diagnosed by the main session (I did not reproduce it myself): in `vacuum_d05_t002_i03` the
vacuum jams at about 32 s and then jitters by micrometres (692 of 1200 steps move < 1e-6 m);
shapely's `buffer` on that tangled line gets slower and slower for each longer prefix. The
main session patched `analyze_traces.py` with `min_move_m = 1/1000` and `drop_jitter()`, which
drops points closer than 1 mm to the last kept point before buffering, and is re-running it.
Consequences: coverage values are no longer bit-for-bit the stock `summary.py` formula (the
effect of dropping sub-millimetre moves on a 0.1675 m buffer should be tiny, but I have not
measured it); and for a short time a second copy of the analysis started by me ran alongside
the main session's run before I stopped it, so `runs.csv` and `coverage_series/` should be
taken only from the main session's completed run. My earlier timing test (2 episodes in 5 s)
did not include a jammed trace, which is why this was not caught before the sweep.

## Vacuum sweep — video: recorded, but dark; a third trajectory variant appeared with rendering on

`results/vacuum/vacuum_run.mp4` (800x600, h264, 20.7 s, 518 frames) was recorded by the
supervisor with `movieStartRecording(..., acceleration=15)` in one rendered episode (seed 44,
4 toys, fast mode, rendering on, no `--minimize`); `movieIsReady()` true, `movieFailed()` false.
The picture is dim: the stock world has no light node and the background texture did not load
(`GLD_TEXTURE_INDEX_2D is unloadable` warning), so the room is visible but dark. Not edited.
The trace of this rendered episode (md5 c99d1b34...) matches NEITHER of the two variants seen
for seed 44 / 4 toys without rendering, so rendering on/off changes the trajectory too (one
run; not investigated further).

## Analysis

Scoring and figures, 2026-11-21. No simulator was run; no raw file was changed. Numbers: `results/summary.md`.

- **No bug found in `stl_robustness.py`.** Cross-checks: vacuum robustness equals `coverage_at_300s - 1/3` from `runs.csv` in all 150 episodes (largest difference 0). Drone `satisfied` equals "arrived and never touched" from `flights.csv` in all 60 flights (13 + 30 satisfied).
- **Coverage series are not strictly non-decreasing** in 51 of 150 files, but the largest single drop is 1e-6 = one unit of the last printed digit in the CSV. Rounding, not a real decrease; no effect on any score.
- **The scores of a crashed flight include the tumble after the impact.** The trace is logged until the "stuck" rule ends the flight (5-21 s after the first touch), and min/max are taken over all of it. In 10 of the 17 crashed flights the closest logged approach to an obstacle came after the first touch, and in 14 of 17 the closest approach to the goal did. Example: flight 13 (seed 1013) touched `building_5` at 25.2 s; its closest approach (0.142 m) is to `building_4` at 37.5 s, while falling. So `min_dist_obstacle_name` is not always the building that was hit (use `touched_obstacle`), and the size of a crashed flight's robustness is not a clean "how bad was the approach" number. The sign (pass/fail) is not affected in any flight. Not changed; an option for stage 3 is to score only up to the first touch.
- **For every failed drone flight the total robustness is the reach part** (-3.6 to -64.6 m: how far from the goal the drone got), because it is always smaller than the safety part (-0.29 to -0.48 m). A robustness-guided search would therefore be steered by "distance left to the goal", not by "how close to a wall". Something to decide before stage 3 (e.g. search on the safety part, or scale the two parts).
- **Drone robustness is nearly two-valued for successes.** 10 of the 13 delivered direct flights have the same closest approach, 0.792 m to the balcony slab during the final hover (29 of 30 fly-over flights: 0.796 m), so positive scores carry almost no information about the route; they measure the hover offset.
- **Vacuum trend is noisy.** Failures per level 3/3/6/7/5/11 of 25; no pair of levels has non-overlapping 95% Wilson intervals (0 toys: 0.04-0.30, 16 toys: 0.27-0.63). 16 of the 35 failures are runs with coverage under 1/6 of the room (2/2/4/3/3/2 per level), i.e. the vacuum got stuck early; these runs dominate the means. Together with the same-seed non-determinism above (0.09 difference in coverage for one episode vs 0.084 between the best and worst level means), only the 0-versus-16 difference should be read as a trend, and loosely.
- **The same 25 seeds are used at every clutter level**, and at least seed 46 has very low coverage at 0, 1 and 2 toys (0.005, 0.005, 0.064), so the six levels are not independent samples of rooms.
- **Videos were not watched end to end by the analysis either.** One frame of the brightened vacuum video and one frame of the crash GIF were looked at. The vacuum video is a separate rendered run (seed 44, 4 toys), not one of the 150 sweep episodes.
- Minor: `analysis/geometry.py` re-derives box footprints for drawing (it does not import `drone/geometry.py`); it was checked only against the balcony position (centre = building centre + R(yaw) * (width/2 + 1, 0)) and by eye in the figures. Scores do not use it; only the figures and the "delivery building" label do.

## D10 — Drone runs are not always bit-repeatable either (like P7), 2026-11-29

Delivery flight 0 (seed 1000) re-flown four times with the same code and world: one re-flight
(19:03) matched the original trace exactly; three later ones match it up to row 3905 (31.23 s)
and then differ (z 27.0038 vs 27.0037, growing to 0.8 m), and two of those three also differ from
each other from row 5135. No contact at the split point. The outcome is the same in all (crash
"stuck" into building_0 at 58.52 s, closest distance 0.2111862 m to 7 digits). Evidence:
`results/drone/recheck_after_video_refactor/` (flights/, repeat_2/, repeat_3/). The tracking runs
re-flown for the videos (runs 9, 15, 27, three recordings each) gave the baseline robustness to
4 decimals every time. Cause NOT determined (same candidates as P7). Consequence: compare
re-flights by outcome and robustness, not by trace bytes. Later (same day): all 30 tracking baseline
runs re-flown with contact logging (`results/tracking/baseline_contacts/`) gave every robustness
value exactly.
