# Checkpoint 5 (distance to the nearest building logged every step): PASS

Run on 2026-11-21. Code: `drone/geometry.py` (distance), `drone/flight_log.py` (per-step log and
end-of-flight facts), `drone/flight_batch.py` (one flight per sampled scene), all called from the
supervisor `drone/controllers/scenic_supervisor` through the `StepHook` monitor in
`city_drone.scenic`. Test run: 2 flights, seeds 1 and 2, 6 buildings (`jobs/two_flights.json`),
output in `evidence/`.

What is logged, one row per 8 ms simulation step (`flights/flight_NNN/trace.csv`):

| Column | Meaning |
|---|---|
| `sim_time` | seconds since the flight started |
| `x`, `y`, `z` | drone centre (Webots' true position of the Mavic node) |
| `dist_nearest_obstacle` | exact distance from the drone **centre** to the nearest box surface, minimum over all buildings and the balcony slab |
| `nearest_obstacle` | which one (`building_0` ... `balcony_0`, names as in `scene.json`) |
| `dist_goal` | distance from the drone centre to the goal point |
| `contact_points` | number of contact points Webots reports on the drone |
| `touching_obstacle` | 1 if one of those contact points lies within 5 cm of an obstacle box |

End of flight (`summary.json`, one row in `flights.csv`): `arrived` (within 1 m of the goal at
any time), `crashed` (a contact point on an obstacle at any time), `within_airframe_radius`
(centre ever within 1/6 m of an obstacle - a second, distance-only crash test), minimum
distances, duration, `end_reason` (`arrived` / `touched_obstacle` / `time_limit`).

Evidence:

- **Unit tests:** `tests/test_geometry.py`, 12 hand-checkable cases (face, roof, edge 3-4-5,
  corner, inside, off-origin box, box turned 90 and 45 degrees, turning direction, nearest of
  two). `venv/bin/python -m pytest tests/test_geometry.py` -> 12 passed.
- **Independent cross-check:** `cross_check.py` recomputed 14 logged rows of flight 0 (12 spread
  over the flight plus the closest one) two other ways: trimesh closest-point on boxes built
  from `scene.json`, and Scenic's own geometry on the scene re-sampled from its seed. Largest
  difference from the logged value: 0.00008 m for both (the log is rounded to 0.0001 m).
  Output: `evidence/cross_check_flight_000.json`. Example: at t = 87.120 s logged 0.9737 m,
  trimesh 0.9737 m, Scenic 0.9737 m.
- **Every step is logged:** flight 0 has 13074 rows for 104.584 s = one per 0.008 s.
- **The two test flights:** both arrived (99.6 s and 110.4 s), no contact with an obstacle,
  closest approach 0.825 m (to the balcony slab), closest to goal 0.108 m.
- **Goal handed over correctly:** `message_to_controller` in `scene.json` equals `goal`.

Flagged:

- **Distances are from the drone's centre.** The airframe is about 1/3 m across, so the gap
  between airframe and wall is smaller than the logged number by up to about 1/6 m.
- **The crash test has not been seen to fire in a flight.** Contact points on a Scenic box were
  seen and matched to the right box only in the checkpoint 3 drop test (drone dropped on a
  roof). No flight here touched anything.
- **Contact points vanish when the drone lies still** (checkpoint 3), so `touching_obstacle` marks
  the moment of touching, not how long it lasts.
- **These two test flights logged only 5 s after arrival** and ended while the drone was still
  sinking the last few centimetres (closest approach is the last row). The window was then
  raised to 15 s for the batch.
- Wall-clock: 70 s and 64 s per flight (105 and 115 simulated seconds), while another Webots was
  running on the machine. The same autopilot without the Scenic supervisor ran 150 simulated
  seconds in about 8 s, so most of the time is spent on the supervisor side (Scenic's per-step
  bookkeeping plus this log). Which of the two dominates was not measured. Not optimised.

Re-run (about 2 1/2 minutes; move `evidence/flights` aside first, finished flights are skipped):

    C=checkpoints/cp5_logging
    DRONE_JOB_FILE=$PWD/$C/jobs/two_flights.json tools/run_webots.sh drone/worlds/city.wbt 400 $C/logs/two_flights
    venv/bin/python $C/cross_check.py $C/evidence/flights/flight_000 $C/evidence/cross_check_flight_000.json

## Update after the route change (later on 2026-11-21)

- End-of-flight facts changed: `touched` (contact point on an obstacle at any time), `crashed`
  (touched, did not arrive, then stuck or grounded), `end_reason` = `arrived` / `crashed` /
  `time_limit`. A touch no longer ends the flight by itself. The evidence in this folder was
  made with the earlier rules (`crashed` = touched; flight would have ended 2 s after a touch)
  and the fly-over route; `jobs/two_flights.json` now says `routeMode: flyover` so a re-run
  flies the same route.
- **The crash detector has now been seen firing in real flights** (direct-route batch):
  see `results/drone/direct/STATUS.md`, "First crash".
