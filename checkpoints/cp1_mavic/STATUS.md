# Checkpoint 1 (Mavic demo flies): PASS

Run on 2026-11-21, Webots R2025a, `--batch --mode=fast --no-rendering --minimize`, no clicks.

| Run | World (copy) | Controller | Evidence CSV | Max altitude | First > 1.0 m | End of log |
|---|---|---|---|---|---|---|
| stock | `worlds/mavic_2_pro.wbt` (unchanged) | `mavic2pro` (C, rebuilt with logging) | `evidence/altitude_stock_c.csv` (1451 rows) | 1.396 m at t = 7.216 s | t = 5.616 s | 0.9999 m at t = 291.0 s (hover at its 1.0 m target) |
| patrol | `worlds/mavic_2_pro_patrol.wbt` (stock + `controller "mavic2pro_patrol"`) | `mavic2pro_patrol.py` (Python, venv 3.11) | `evidence/altitude_patrol_py.csv` (2020 rows) | 15.686 m at t = 21.208 s | t = 4.408 s | 14.993 m at t = 403.8 s (holds its 15 m target) |

Times are simulated seconds; altitude is GPS z. Start altitude on the ground: 0.086 m.
The patrol CSV header records `python_executable=.../venv/bin/python3`.
Each run was stopped by the runner's 45 s wall-clock timeout (291 and 404 simulated seconds were
reached in that time, including world load), not by the simulation.

- `mavic2pro_patrol.py` in the install:
  `/Applications/Webots.app/Contents/projects/robots/dji/mavic/controllers/mavic2pro_patrol/mavic2pro_patrol.py`
- Which world uses it: **none**. The only world in that project is `worlds/mavic_2_pro.wbt`, whose
  `Mavic2Pro` node sets no controller (so the default C `mavic2pro` runs), and
  `grep -rl mavic2pro_patrol /Applications/Webots.app/Contents/projects` finds no world or PROTO.
  You select it by setting the robot's `controller` field, as the variant world here does.
- Not checked: whether the drone actually visits the patrol waypoints (only altitude was logged);
  what the 3D view looks like (rendering was off).
- Logs: `logs/first_launch.*` (unedited copy, first launch, 107 failed downloads — PROBLEMS.md P4),
  `logs/run_stock_c.*`, `logs/run_patrol_py.*`.
- Re-run commands and the list of edits: `SETUP.md`.
