# Edits to the copied vacuum example

`vacuum/` is a copy of `third_party/Scenic/examples/webots/vacuum` (Scenic tag v3.1.1, commit
a8f3bce), made with `cp -R`. `third_party/` is untouched. Check with:

    diff -r third_party/Scenic/examples/webots/vacuum vacuum

## Changed files

1. `vacuum_lib.scenic` — the four mesh paths `"../../../assets/meshes/X.obj.bz2"` became
   `"../third_party/Scenic/assets/meshes/X.obj.bz2"` (dining_table, dining_chair, couch,
   coffee_table). Needed only because the copy sits somewhere else than the original; the
   meshes themselves are the originals. Nothing else in the file changed.

2. `controllers/scenic_supervisor/scenic_supervisor.py` — rewritten into functions. What it
   does per episode is the same as the stock file: `random.seed(SEED+i)` and
   `numpy.random.seed(SEED+i)`, `scenario.generate(maxIterations=inf)`,
   `simulator.simulate(scene, timestep=0.25, verbosity=2)`, write
   `{"params": ..., "results": records}` with `indent=4` under the stock file name, sleep 1 s,
   `worldReload()`, and `simulationQuit(0)` when nothing is left. Differences:
   - The constants `SEED`, `ITERATION`, `DURATION`, `NUM_TOYS_LIST` and the output folder are
     read from a JSON file (path in environment variable `VACUUM_SWEEP_CONFIG`, default
     `vacuum/sweep_config.json`). The defaults in the code are the stock values
     (44, 25, 5, [0, 1, 2, 4, 8, 16], timestep 0.25).
   - `WebotsSimulator(supervisor)` is created inside the episode function, before seeding, as
     in the stock loop; the scenario is compiled only for toy counts that still have missing
     episodes (stock compiles it for every toy count on every controller start).
   - A `skip` list in the config lets the driver give up on an episode that keeps hanging.
   - An extra "meta" JSON per episode (`episode_meta/<name>.meta.json`): seed, wall-clock of
     generate and simulate, number of rejection iterations, a fingerprint of the sampled room
     (every object's class/position/orientation/size/shape + sha256), and the simulated time
     after every `supervisor.step()` call. For the last item `supervisor.step` is wrapped on
     the instance; Scenic itself is not modified.
   - Trace and meta files are written to `<name>.part` then renamed, so a file cut off by a
     kill cannot be mistaken for a finished episode.
   - If `supervisor.step()` returns -1 (Webots is ending the controller) the script exits at
     once; after `worldReload()` it steps until that happens instead of starting the next
     episode and being killed part-way (stock behaviour).
   - Optional movie recording (`movie` in the config; off in the sweep).
   - Two test knobs used only in the repeatability investigation, both 0 (= stock) in the
     sweep: `sleep_before_setup_s`, `basic_steps_before_setup`.

## New files

- `controllers/scenic_supervisor/runtime.ini` — tells Webots to run the supervisor with the
  venv Python (`[python] COMMAND = <project>/venv/bin/python3`, absolute path, machine-specific).
- `controllers/create_avoid_obstacles/create_avoid_obstacles` and `build/` — the C controller
  built from the UNCHANGED source with
  `WEBOTS_HOME=/Applications/Webots.app WEBOTS_HOME_PATH=/Applications/Webots.app/Contents make`.
- `sweep_config.json` — the sweep settings (paper values) and output folders.
- `run_sweep.py` — driver: one Webots launch per toy count, launch/stall timeouts, resume.
- `analyze_traces.py` — writes `results/vacuum/runs.csv` and `coverage_series/*.csv`.
- `EDITS.md` — this file.
- `worlds/.create.wbproj` — created by Webots itself.

## Unchanged

`vacuum.scenic`, `vacuum_simple.scenic`, `worlds/create.wbt`, `protos/`, `summary.py`,
`plot.py`, `README.md`, `controllers/Makefile`, `controllers/create_avoid_obstacles/*.c`, `Makefile`.
