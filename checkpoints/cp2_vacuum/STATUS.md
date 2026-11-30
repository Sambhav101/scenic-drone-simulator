# Checkpoint 2 (Scenic vacuum example through Webots): PASS

Run on 2026-11-21, Webots R2025a + Scenic 3.1.1 (venv Python 3.11.17), fast mode, no rendering,
no clicks. Copy in `vacuum_run/`, supervisor reduced to `NUM_TOYS_LIST = [0, 4]`, `ITERATION = 1`
(`SEED = 44`, `DURATION = 5` unchanged). Each launch: Scenic generates the room, the vacuum runs
for one episode, a JSON log is written, the world reloads, the second episode runs, Webots quits
by itself with exit code 0. Three launches, six complete episodes.

| Run | Episode | Records | Path length | Coverage (summary.py formula) | simulate wall-clock | Speed-up (312 sim s / wall) |
|---|---|---|---|---|---|---|
| run1 | 0 toys | 1201 | 100.1 m | 56.51% | not captured (P6) | - |
| run1 | 4 toys | 1201 | 87.9 m | 51.49% | not captured | - |
| run2 | 0 toys | 1201 | 96.2 m | 47.22% | 13.45 s | 23.2x |
| run2 | 4 toys | 1201 | 103.1 m | 44.91% | 17.73 s | 17.6x |
| run3 | 0 toys | 1201 | 100.1 m | 56.51% | 13.02 s | 24.0x |
| run3 | 4 toys | 1201 | 87.9 m | 51.49% | 22.09 s | 14.1x |

- One nominal 5-minute episode takes 13-22 s of wall-clock. Webots actually simulated 312 s per
  episode (PROBLEMS.md P8); against the nominal 300 s the factors are 22.3x, 16.9x, 23.0x, 13.6x.
  Scene generation adds 0.6-1.1 s. A whole launch (start Webots, 2 episodes, 2 reloads, quit) took
  45, 45 and 49 s. Four timings on one machine: treat as a rough range, not a benchmark.
- Coverage is `summary.py`'s number: buffered path area / 25 m^2, not clipped to the floor and not
  reduced for furniture. With one sample per toy count there is no mean/stdev worth reading, and
  these single episodes say nothing about the paper's 0-vs-16-toys trend.
- Same seed, different result: run1 and run3 are identical, run2 is not (PROBLEMS.md P7).
- Python used: `.../venv/bin/python3` in all runs; run1/run2 via venv on PATH, run3 via
  `runtime.ini` with the venv off PATH.
- R2023a world in R2025a: loaded with no version warning and was not rewritten (PROBLEMS.md P10).
  Differences from the example README: the `make` command (P5) and the mesh-path edit needed only
  because the example was copied out of the Scenic tree.
- Not checked: the room visually (rendering off; `plot.py` not run); the full 150-episode sweep.

Evidence (all under `checkpoints/cp2_vacuum/`):
- `evidence/run1_no_timing/`, `evidence/run2_venv_on_path/`, `evidence/run3_runtime_ini/`: the
  episode JSONs (`vacuum_d05_t000_i01.json`, `vacuum_d05_t004_i01.json`), Webots stdout/stderr,
  `cp2_timing.jsonl` (run2, run3), `summary_output.txt` (run2, run3).
- `evidence/coverage_all_runs.csv` from `coverage_of_logs.py`.
- `vacuum_run/logs/` currently holds run3's JSONs; `vacuum_run/cp2_timing.jsonl` is run3's timing.
- Older Scenic-only files from the first pass: `scenic_only_sampling.json`, `sample_scene_no_webots.py`.
