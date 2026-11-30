# SETUP

Status on 2026-11-21 (second pass): Scenic installed; Webots R2025a installed at
`/Applications/Webots.app`; unattended running works; **checkpoint 1 PASS, checkpoint 2 PASS**
(see `checkpoints/*/STATUS.md`). Sections below marked "first pass" are the earlier record, kept
for history; where they say Webots is missing, that is no longer true.

## Versions

| Item | Version |
|---|---|
| macOS | 26.5 (25F71), arm64 |
| Homebrew | 7.0.13 |
| uv | 0.13.1 |
| Python (venv) | CPython 3.11.17 |
| Scenic | 3.1.1 (PyPI) ; checkout tag v3.1.1, commit a8f3bce31c0c28caebda58206f8700ab95277b54 |
| Key deps | see `requirements.lock.txt` (33 packages; e.g. scipy 1.17.1, shapely 2.2.0, trimesh 4.12.2, python-fcl 0.7.0.11) |
| Webots | R2025a, `/Applications/Webots.app` (from the Cyberbotics GitHub release DMG, installed by the user/main session; `webots --version` -> `Webots version: R2025a`) |
| matplotlib | 3.11.2 (already in the venv when this pass ran `uv pip install matplotlib`: "Checked 1 package") |
| C compiler | Apple clang 21.0.0 (`/usr/bin/cc`), `/usr/bin/make` |

## Commands run, in order (first pass)

    cd /Users/sambhav/projects/scenic-drone-simulator
    git init                                   # no commits made
    brew info --cask webots
    HOMEBREW_NO_AUTO_UPDATE=1 brew install --cask webots      # FAILED, exit 1 (PROBLEMS.md P1)
    uv venv --python 3.11 venv
    uv pip install --python venv/bin/python "scenic==3.1.1"
    git clone --depth 1 --branch v3.1.1 https://github.com/BerkeleyLearnVerify/Scenic.git third_party/Scenic
    uv pip freeze --python venv/bin/python > requirements.lock.txt
    venv/bin/python checkpoints/cp2_vacuum/sample_scene_no_webots.py \
        third_party/Scenic/examples/webots/vacuum/vacuum.scenic \
        --out checkpoints/cp2_vacuum/scenic_only_sampling.json

## (first pass, superseded below) Unattended run command line — NOT DETERMINED

`webots --help` could not be run (no binary). No flag list, no working command and no
controller-Python mechanism was verified. The only relevant statement I have a source for is in
`third_party/Scenic/examples/webots/README.md`: "either install Scenic in the version of Python
used by Webots or launch Webots from inside a virtual environment where Scenic is installed (the
latter works as of Webots R2023a)". That is the Scenic authors' claim, untested here. Whoever
installs Webots must still check `--help`, the "Python command" preference and `runtime.ini`.

## Vacuum example: what the source says (read from the v3.1.1 checkout, not executed in Webots)

Folder: `third_party/Scenic/examples/webots/vacuum`

- Launch: open `worlds/create.wbt` (header `#VRML_SIM R2023a`, `basicTimeStep 20`) in Webots and
  press run/fast. The world's Supervisor robot has `controller "scenic_supervisor"` and
  `customData "../../vacuum.scenic"`; the supervisor reads that path and runs Scenic inside Webots.
- Build step first: the vacuum's own controller is C (`controllers/create_avoid_obstacles/create_avoid_obstacles.c`);
  README says `export WEBOTS_HOME=...` then `make` in that folder. Its Makefile includes
  `$(WEBOTS_HOME)/resources/Makefile.include`.
- The world pulls two PROTOs from raw.githubusercontent.com (R2023a) -> first load needs network.
- Clutter count: module constant `NUM_TOYS_LIST = [0, 1, 2, 4, 8, 16]` in
  `controllers/scenic_supervisor/scenic_supervisor.py`, passed as Scenic param `numToys`
  (`param numToys = 0` in `vacuum_lib.scenic`; `for _ in range(globalParameters.numToys): new Toy on floor`).
- Seed: constant `SEED = 44`; iteration i uses `SEED + i`, applied via `random.seed` and
  `numpy.random.seed` right before `scenario.generate`.
- Episodes: `ITERATION = 25` per toy count, `DURATION = 5` (minutes; `terminate after duration * 60 seconds`),
  `timestep=0.25`. Full stock run = 6 x 25 = 150 episodes x 5 simulated minutes. To run one
  episode, edit these constants in a copy of the controller.
- Output: one JSON per episode in `vacuum/logs/vacuum_d05_tNNN_iNN.json` =
  `{"params": {...}, "results": {"VacuumPosition": [[step, [x, y]], ...]}}` (from
  `record (ego.x, ego.y) as VacuumPosition`). Existing files are skipped, so runs resume.
  After each episode the supervisor calls `worldReload()`; at the end `simulationQuit(0)`.
- Coverage: computed offline by `summary.py`: takes every 2nd position, builds a LineString,
  buffers by vacuum radius 0.1675 m, coverage = buffered area / 25 m^2 (5x5 floor box). Not
  clipped to the floor and not reduced for obstacles. Prints mean/median/stdev per toy count and
  "mean robustness" = mean - 0.33. `summary.py` needs matplotlib, which is NOT in the venv.

Scenic-only numbers (seed 44, `checkpoints/cp2_vacuum/scenic_only_sampling.json`): scene
sampling took 0.43 s / 1.10 s / 1.91 s for 0 / 4 / 16 toys (29 / 51 / 78 rejection iterations);
same seed reproduced the same ego position.

## Re-running (first pass, superseded below)

- Scenic-only check: the last command in the list above.
- Checkpoint 1 and 2: cannot be re-run until Webots is installed; no procedure has been validated.

---

# Second pass: Webots R2025a, unattended running, checkpoints

No `brew`, no `sudo`, no `xattr`/`spctl` were used. Nothing inside `/Applications/Webots.app` or
`third_party/Scenic` was modified (`git -C third_party/Scenic status` is clean).

## `webots --help` flags (R2025a, verbatim list)

`--help`, `--version`, `--sysinfo`, `--mode=<pause|realtime|fast>`, `--no-rendering`,
`--fullscreen`, `--minimize`, `--batch` ("Prevent Webots from creating blocking pop-up windows"),
`--clear-cache`, `--stdout`, `--stderr` (controller output to the terminal), `--port`,
`--stream[=<w3d|mjpeg>]`, `--extern-urls`, `--heartbeat[=<ms>]`,
`--log-performance=<file>[,<steps>]`, and the `convert` sub-command (PROTO -> URDF).
`--sysinfo`: Darwin 25.5.0 arm64, Apple M1 Pro, 8 cores, OpenGL 2.1 Metal - 90.5.

## The working unattended command

    PATH="$PWD/venv/bin:$PATH" /Applications/Webots.app/Contents/MacOS/webots \
        --batch --mode=fast --no-rendering --minimize --stdout --stderr WORLD.wbt \
        > out.log 2> err.log &

Wrapped in `tools/run_webots.sh WORLD.wbt TIMEOUT_SECONDS LOG_PREFIX [DONE_FILE]`, which starts
Webots in the background, writes its PID to `LOG_PREFIX.pid`, enforces the timeout, and signals
only that PID (SIGTERM, then SIGKILL after 10 s; SIGKILL was never needed).

- First ever GUI launch (pref `Internal.firstLaunch` went 1 -> 0) needed **no clicks**: the
  controllers started on their own. I had no view of the screen, so I cannot say whether a
  non-blocking window or macOS prompt was shown; nothing blocked.
- Stopping: a supervisor calling `simulationQuit(0)` makes Webots exit with code 0 (vacuum
  example does this). Worlds without a supervisor (Mavic) run forever and are stopped by the
  runner's SIGTERM at the timeout; Webots exits within 1 s.
- First load of a world downloads PROTOs/meshes/textures from raw.githubusercontent.com into
  `~/Library/Caches/Cyberbotics` (55 MB now). The first load had 107 failed downloads
  (PROBLEMS.md P4); later loads had none.

## How Python controllers get the venv Python 3.11 (both verified on R2025a)

Webots starts a Python controller as `<python command> -u <controller>.py`. The command comes
from, in priority order as observed:

1. `runtime.ini` in the controller's folder:

       [python]
       COMMAND = /Users/sambhav/projects/scenic-drone-simulator/venv/bin/python3

   Verified in cp2 run3 with the venv NOT on PATH (plain `python3` = Homebrew 3.15.2, no Scenic):
   Webots logged `Starting controller: /Users/.../venv/bin/python3 -u scenic_supervisor.py` and
   `import scenic` worked. This file is in place for the vacuum supervisor copy. It is an
   absolute path, so it is specific to this machine/folder.
2. The preference "Python command" (`General.pythonCommand` in
   `~/Library/Preferences/com.cyberbotics.Webots-R2025a.plist`), default `python3`, resolved
   through the PATH Webots inherits. Launching Webots from a shell with `venv/bin` first on PATH
   therefore uses the venv. Verified in cp1 (patrol controller) and cp2 run1/run2:
   `sys.executable` = `.../venv/bin/python3`, Scenic imported from `venv/lib/python3.11/site-packages`.
   The preference itself was left at `python3` (not edited).

Not tested: extern controllers (`webots-controller`), and launching Webots from Finder/Dock
(there PATH would not include the venv, so only `runtime.ini` or the preference would work).
The `controller` module needs no install: Webots puts its own
`Contents/lib/controller/python` on the controller's path.

## Building C controllers on macOS (differs from the example README)

The README's `export WEBOTS_HOME=...; make` is not enough on macOS R2025a. Working command:

    WEBOTS_HOME=/Applications/Webots.app WEBOTS_HOME_PATH=/Applications/Webots.app/Contents make

(run inside the controller folder). Reason and error texts: PROBLEMS.md P5.

## Commands run in this pass, in order

    /Applications/Webots.app/Contents/MacOS/webots --help
    /Applications/Webots.app/Contents/MacOS/webots --sysinfo
    # --- checkpoint 1
    cp -R /Applications/Webots.app/Contents/projects/robots/dji/mavic/{worlds,controllers} checkpoints/cp1_mavic/
    tools/run_webots.sh checkpoints/cp1_mavic/worlds/mavic_2_pro.wbt 60 checkpoints/cp1_mavic/logs/first_launch   # unedited copy
    # (edits to the copied controllers + new world variant, listed below)
    (cd checkpoints/cp1_mavic/controllers/mavic2pro && WEBOTS_HOME=/Applications/Webots.app WEBOTS_HOME_PATH=/Applications/Webots.app/Contents make)
    tools/run_webots.sh checkpoints/cp1_mavic/worlds/mavic_2_pro.wbt 45 checkpoints/cp1_mavic/logs/run_stock_c
    tools/run_webots.sh checkpoints/cp1_mavic/worlds/mavic_2_pro_patrol.wbt 45 checkpoints/cp1_mavic/logs/run_patrol_py
    # --- checkpoint 2
    cp -R third_party/Scenic/examples/webots/vacuum checkpoints/cp2_vacuum/vacuum_run
    (cd checkpoints/cp2_vacuum/vacuum_run/controllers/create_avoid_obstacles && WEBOTS_HOME=/Applications/Webots.app WEBOTS_HOME_PATH=/Applications/Webots.app/Contents make)
    tools/run_webots.sh checkpoints/cp2_vacuum/vacuum_run/worlds/create.wbt 420 checkpoints/cp2_vacuum/logs_webots/run1
    tools/run_webots.sh checkpoints/cp2_vacuum/vacuum_run/worlds/create.wbt 420 checkpoints/cp2_vacuum/logs_webots/run2
    WEBOTS_USE_VENV_PATH=0 tools/run_webots.sh checkpoints/cp2_vacuum/vacuum_run/worlds/create.wbt 420 checkpoints/cp2_vacuum/logs_webots/run3
    uv pip install --python venv/bin/python matplotlib        # already satisfied
    uv pip freeze --python venv/bin/python > requirements.lock.txt   # 33 lines, matplotlib==3.11.2
    (cd checkpoints/cp2_vacuum/vacuum_run && MPLBACKEND=Agg ../../../venv/bin/python -c "import summary; summary.main(debug=True)")
    (cd checkpoints/cp2_vacuum && ../../venv/bin/python coverage_of_logs.py evidence/run1_no_timing evidence/run2_venv_on_path evidence/run3_runtime_ini)

Between cp2 runs the JSON logs were moved (not deleted) from `vacuum_run/logs/` into
`checkpoints/cp2_vacuum/evidence/runN_*/`, because the supervisor skips episodes whose file exists.

Webots PIDs started (all exited; `pgrep` finds no Webots/controller process now): 48533, 48957,
49104 (cp1); 49445, 49618, 49813 (cp2).

## Every edit made to copied files

Checkpoint 1 (`checkpoints/cp1_mavic/`, copied from `Contents/projects/robots/dji/mavic/`):
- `controllers/mavic2pro/mavic2pro.c`: before the main loop, open
  `../../evidence/altitude_stock_c.csv` and write a header; inside the loop after the GPS read,
  write `sim_time,altitude` every 25 steps (0.2 s) with `fflush`. 11 added lines marked
  `CP1 EDIT`. The binary `mavic2pro` was rebuilt from it; `build/` was created by make.
- `controllers/mavic2pro_patrol/mavic2pro_patrol.py`: same logging to
  `../../evidence/altitude_patrol_py.csv` (header also records `sys.executable`). 10 added lines
  marked `CP1 EDIT`.
- `worlds/mavic_2_pro.wbt`: unchanged copy. `worlds/mavic_2_pro_patrol.wbt`: NEW file = that
  world plus one line `controller "mavic2pro_patrol"` in the `Mavic2Pro { }` node.

Checkpoint 2 (`checkpoints/cp2_vacuum/vacuum_run/`, copied from `third_party/Scenic/examples/webots/vacuum`):
- `controllers/scenic_supervisor/scenic_supervisor.py`: `ITERATION = 25` -> `1`;
  `NUM_TOYS_LIST = [0, 1, 2, 4, 8, 16]` -> `[0, 4]`; `import sys`; one `print` of
  `sys.executable` and `scenic.__file__`; `time.time()` around `scenario.generate` and
  `simulator.simulate`; append one JSON line per episode to `vacuum_run/cp2_timing.jsonl`.
  All marked `CP2 EDIT`. `SEED = 44`, `DURATION = 5`, `timestep=0.25` unchanged.
- `vacuum_lib.scenic`: the four mesh paths `"../../../assets/meshes/..."` ->
  `"../../../third_party/Scenic/assets/meshes/..."` (the relative path no longer reached the
  Scenic checkout from the copy's location). Nothing else.
- `controllers/scenic_supervisor/runtime.ini`: NEW (2 lines, shown above).
- `controllers/create_avoid_obstacles/`: source unchanged; `create_avoid_obstacles` binary and
  `build/` created by make.
- `worlds/create.wbt`: unchanged, still `#VRML_SIM R2023a utf8` (Webots did not rewrite it).
  Webots created `worlds/.create.wbproj`.

New files written by this pass: `tools/run_webots.sh`, `checkpoints/cp2_vacuum/coverage_of_logs.py`.

## Re-running each checkpoint

Checkpoint 1 (about 45 s each; CSVs are overwritten):

    tools/run_webots.sh checkpoints/cp1_mavic/worlds/mavic_2_pro.wbt 45 checkpoints/cp1_mavic/logs/run_stock_c
    tools/run_webots.sh checkpoints/cp1_mavic/worlds/mavic_2_pro_patrol.wbt 45 checkpoints/cp1_mavic/logs/run_patrol_py

Exit code 124 (= stopped by timeout) is the expected result for these two.

Checkpoint 2 (about 45-50 s for the two episodes; Webots quits by itself, exit code 0):

    mkdir -p checkpoints/cp2_vacuum/evidence/runN && mv checkpoints/cp2_vacuum/vacuum_run/logs/*.json checkpoints/cp2_vacuum/evidence/runN/
    tools/run_webots.sh checkpoints/cp2_vacuum/vacuum_run/worlds/create.wbt 420 checkpoints/cp2_vacuum/logs_webots/runN
    (cd checkpoints/cp2_vacuum/vacuum_run && MPLBACKEND=Agg ../../../venv/bin/python -c "import summary; summary.main(debug=True)")

Timing per episode is appended to `checkpoints/cp2_vacuum/vacuum_run/cp2_timing.jsonl`.
