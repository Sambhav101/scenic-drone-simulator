# Checkpoint 4 (the drone flies to a given x, y, z): PASS

Run on 2026-11-21, Webots R2025a, world `drone/worlds/empty_fixed_goal.wbt` (floor + Mavic, no
Scenic, no supervisor), controller `drone/controllers/delivery_autopilot/delivery_autopilot.py`.
The goal is in the Mavic's `customData`: `{"goal": [30, 20, 15], ...}`. Evidence is the GPS
trace the controller writes itself, one row per 8 ms control step.

| Flight | Goal | First within 1 m | Closest | Hover, last 10 s | Left the 1 m radius again? |
|---|---|---|---|---|---|
| `trace_fixed_goal.csv` | (30, 20, 15) | 93.2 s | 0.108 m | 0.113 m, steady | no |
| `trace_far.csv` | (-60, 45, 30) | 97.0 s | 0.108 m | 0.112 m, steady | no |

Both get within 1 m and stay there until the log ends at 150 s / 180 s. Full numbers (overshoot,
speed, height error) are in `evidence/analysis_*.json`, made by `analyse_trace.py`, and discussed
in `drone/AUTOPILOT.md`. Short version: 48.5 s to climb to 44 m at about 1 m/s; cruise at up to
3.3 m/s; overshoots the goal horizontally by 0.06 m; dips 0.10 m below the goal height; settles
0.11 m from the goal and stays there (a constant offset, cause not investigated).

How the goal reaches the controller in the real runs: Scenic sets the drone's `customData`
from the sampled scene (`city_drone.scenic`), then starts the controller. Checked in the cp5
flights: `scene.json` field `message_to_controller` equals the `goal` field.

What went wrong on the way (kept as evidence):

- `trace_flipped_no_change_limit.csv`: first version. Full tilt command applied at once on two
  axes; the drone tumbled at the start of the cruise (t = 48.6 s, height 44 m) and was on the
  ground 7 s later. Fix: limit the combined command and how fast it may change.
- `trace_t8_s2.csv` / `analysis_t8_s2_no_ramp.json`: no slow final approach; dips 0.41 m below
  the goal height. `trace_t4_s2.csv`: half the tilt limit; 1.7 m/s, arrives 10 s later.
  `trace_ramp.csv`: same settings as `trace_fixed_goal.csv`, given through `DRONE_MISSION`.

Not checked: wind, sensor noise, goals above 45 m, starting anywhere but flat ground, what the
flight looks like (rendering was off).

Re-run (about 10 s; stopped by the done-file, exit code 0):

    E=checkpoints/cp4_autopilot/evidence
    tools/run_webots.sh drone/worlds/empty_fixed_goal.wbt 180 checkpoints/cp4_autopilot/logs/fixed_goal $PWD/$E/trace_fixed_goal.csv.done
    rm $E/trace_fixed_goal.csv.done
    venv/bin/python checkpoints/cp4_autopilot/analyse_trace.py $E/trace_fixed_goal.csv 30 20 15
