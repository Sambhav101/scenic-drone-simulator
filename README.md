# Falsification and Hybrid Reachability with Scenic

CSE 510 (Hybrid Systems) course project. Two parts:

1. **Replication.** The robot-vacuum falsification case study of Vin et al. (Scenic 3.0,
   CAV 2023), re-run with Scenic 3.1.1 and Webots R2025a and scored with signal temporal
   logic (STL) robustness.
2. **Extension.** A DJI Mavic 2 Pro drone that follows a walking person through a city of
   box buildings. The drone must stay clear of buildings, stay within 15 m of the person,
   and never lose sight of them for more than 5 s. Scenic samples the city, the person's
   walk and the drone's start. Each run is scored against that rule. The controller is
   designed as a hybrid automaton (follow / reacquire, with a hidden-time clock) for later
   reachability analysis.

The midterm report is `progress_update/progress_update.pdf`.

## Layout

| Path | What it holds |
|---|---|
| `vacuum/` | Vacuum scenarios, Webots world and controllers, sweep runner (`run_sweep.py`) |
| `drone/` | Drone scenarios' shared code: batch runner, flight core, follow planner, walk generator, visibility margin, loggers, Webots worlds, controllers and job files (`drone/jobs/`) |
| `tracking_city.scenic`, `city_drone.scenic` | Scenic scenarios: person tracking, delivery |
| `stl_robustness.py` | STL robustness for the vacuum, delivery and tracking rules |
| `analysis/` | Scoring, statistics and figures |
| `tests/` | Unit tests (`./venv/bin/python -m pytest tests -q`) |
| `tools/` | Unattended Webots runner, frames-to-video |
| `checkpoints/` | Evidence that each piece works in Webots (scene read-back, autopilot, logging) |
| `results/` | Score tables, figures, summaries, videos (raw per-step traces are not committed) |
| `progress_update/` | Midterm report (LaTeX source, figures, PDF) |
| `DESIGN.md`, `DECISIONS.md`, `PROBLEMS.md` | Design of the tracking study, decisions taken, problems met |
| `SETUP.md` | Exact versions and install steps |
| `PROGRESS.md`, `HISTORY.md` | Current state, and a dated log |

## Running

Requirements: macOS or Linux, Python 3.11, Webots R2025a.

```bash
python3.11 -m venv venv
./venv/bin/pip install -r requirements.lock.txt pytest==9.2.0
./venv/bin/python -m pytest tests -q
```

A batch of tracking runs (Webots runs unattended, one scene per world load):

```bash
DRONE_JOB_FILE=drone/jobs/tracking_baseline.json tools/run_webots.sh drone/worlds/city.wbt 3000 results/tracking/baseline/logs/baseline
./venv/bin/python -m analysis.score_tracking results/tracking/baseline
```

The vacuum sweep and the delivery batches are described in `SETUP.md` and `results/summary.md`.
