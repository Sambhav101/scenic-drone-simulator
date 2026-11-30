# Direct-route batch (the baseline): 30 of 30 flown, 13 delivered, 17 crashed

Run on 2026-11-21, Webots R2025a + Scenic 3.1.1, fast mode, no rendering. Random sampling only.
Job: `drone/jobs/batch_direct.json` (scenario `city_drone.scenic`, `numBuildings` 6,
`routeMode` direct, seeds 1000-1029 = 1000 + flight number - the same scenes as the fly-over
batch in `results/drone/flyover_45m/`). One Webots launch, 1194 s wall-clock in total, Webots
quit by itself with exit code 0.

Counts, straight from `flights.csv`:

| | |
|---|---|
| Flights | 30 |
| Arrived (within 1 m of the goal at any time) | 13 |
| Touched an obstacle (contact point on it at any time) | 17 |
| Crashed (touched, did not arrive, then stuck or grounded) | 17, all by the "stuck" rule |
| Touched and still arrived | 0 |
| Came within 1/2 m of an obstacle (centre distance) | 17 - the same 17 that touched |
| Centre within 1/6 m of an obstacle | 10 |
| Reached the 240 s time limit | 0 |
| End reason | `arrived` 13, `crashed` 17 |
| Closest approach, crashed flights | 0.016 - 0.211 m |
| Closest approach, arrived flights | 0.585, 0.721, 0.759 m, and 0.792 m in the other 10 |
| What was hit | delivery building (`building_0`) 10 times, another building 7 times |
| Simulated duration | 30 - 101 s (median 58 s) |
| Wall-clock per flight | 17 - 60 s (median 37 s); no other Webots was running |

No flight lies between "touched" and "clear": nothing passed between 0.21 m and 0.58 m.

## First crash (flight 0, seed 1000) - what the data shows

Level leg at 31.7 m, flying about 3.5 m/s toward the goal, straight at a wall of the delivery
building (roof at 37.6 m, so the line is 6 m below the roof). In `trace.csv` the centre distance
to `building_0` falls by 0.022 m per step: 0.546 m at t = 58.400 s ... 0.233 m at 58.512 s. At
t = 58.520 s, distance 0.211 m, Webots reports 3 contact points and one lies on `building_0`:
`touching_obstacle` = 1, for exactly this one step. The next rows show a bounce (the motion
along y stops, the distance grows again to 0.35 m, no contact points), then the drone tumbles:
28.95 m at 60 s, 20.9 m at 61 s, 9.97 m at 62 s, on the ground at 63 s, and from 65 s it lies
still at z = 0.015 m (lower than the 0.066 m upright resting height, i.e. not on its feet; the
video frame shows it upside down) with 3-4 ground contact points that do not count as touching.
The "stuck" rule ended the flight at 69.072 s, 10.6 s after the touch, 6.1 m short of the goal
at its closest. So: the detector fired on the step of impact, at a centre distance consistent
with the airframe's reach, named the right building, and ground contacts were not mistaken
for it.

Across all 17 crashes: the touch flag was up for 1 to 577 steps (a bounce, or a drone pushing
along a wall); the flight ended 5.0 - 21.3 s after the first touch.

## Stop rules used (DESIGN CHOICES, `drone/flight_log.py`)

- Arrived: 15 s of logging after first coming within 1 m, then stop.
- A touch alone does not stop the flight. After a touch (and no arrival) it stops as `crashed`
  when "stuck" (moved less than 1/4 m in 5 s) or "grounded" (below 1 m for 10 s in a row).
- Otherwise the 240 s limit. Not needed in this batch.
- Not seen in this batch, so untested in flight: the "grounded" rule, the time limit, and a
  flight that touches and still arrives.

## Things to know before using these numbers

- **The "straight" level leg is not straight.** In the 13 arrived flights the drone strayed
  0.7 - 6.0 m sideways from the start-to-goal line. Cause (tested in the empty world): the stock
  roll gain is larger than the stock pitch gain, so the same push leans the drone less
  sideways than forwards. With the config value `roll_push_scale` = 5/3 the stray drops from
  4.0 m to 0.6 m on a 65 m leg. **The batch was flown without that correction** (value 1); see
  `drone/AUTOPILOT.md`. Whether to correct it and re-fly is an open decision.
- **Geometric estimate vs flights** (`predicted_route_clearance_seeds_1000_1029.json`, made
  before the flights by `tools/find_blocked_seed.py`): the ideal straight route passes within
  1/2 m of a building in 20 of these 30 scenes. 17 really failed; all 17 were among the 20. The
  3 others (flights 1, 14, 21) were predicted blocked or close but flew clear, because of the
  curved path above.
- **Geometric estimate for 1000 other seeds (2000-2999), NOT flight results**
  (`predicted_route_clearance_seeds_2000_2999.json`): ideal route within 1/2 m of a building in
  668 (67%), through a building in 632 (63%); 667 on the level leg, 4 on the climb, 0 on the
  descent. Going by the 30 flown scenes this overestimates somewhat (20 predicted, 17 flown).
- A seed fixes the scene; the same seed gave the same flight both times it was repeated here
  (flights 0 and 7 re-flown for the videos: identical numbers), but that is two cases.

## Files

- `flights.csv` - one row per flight. Columns new since the fly-over batch: `route_mode`,
  `touched`, `crash_rule`, `touch_steps`; `crashed` now means "ended as a crash".
- `flights/flight_NNN/{scene.json, trace.csv, summary.json}` - as in the fly-over batch;
  the trace is saved for crashed flights too.
- `predicted_route_clearance_seeds_*.json` - the geometric estimates.
- `logs/batch_run1.*` - Webots output.

Re-run / extend (finished flights are skipped):

    DRONE_JOB_FILE=$PWD/drone/jobs/batch_direct.json tools/run_webots.sh drone/worlds/city.wbt 5400 results/drone/direct/logs/batch_run2

## Videos (`results/drone/videos/direct/`)

Made as before (frames every 1/5 s, 4x speed, camera following the drone), both scenes taken
from this batch and re-flown with rendering on; both repeats gave the batch's numbers exactly.

- `success_seed_1007.mp4` (15 s) - flight 7, delivered.
- `crash_seed_1000.mp4` (17 s) - flight 0, the crash described above. This is the failure video.
- The earlier clips are in `results/drone/videos/flyover_45m/` (`success_seed_1004.mp4`,
  `margin_violation_seed_2089.mp4` - a hand-picked near-miss, not a crash).

Not checked: nobody watched the videos from start to end (two frames of the crash video were
looked at: drone at the wall; drone upside down on the ground). ffmpeg printed "mjpeg overread"
warnings for some frames of the success video; the finished file decodes without errors.
