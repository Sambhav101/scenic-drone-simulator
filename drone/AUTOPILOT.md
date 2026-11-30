# Baseline delivery autopilot

Code: `drone/controllers/delivery_autopilot/delivery_autopilot.py` (one file, about 250 lines).
Started from Webots' stock `mavic2pro_patrol.py`. This is the **baseline**: it knows the goal
point and nothing else. It does not know where buildings are and never steers around anything.

## What it is told

One piece of text in the robot's Webots `customData` field:
`{"goal": [x, y, z], "config": {"route_mode": "direct"}}` - the goal point and which of its two
routes to fly. The route mode is a setting of the controller (Scenic parameter `routeMode`,
set in the job file), not information about the scene.
The Scenic scenario writes it (`with customData goalMessage(goal.position)` in
`city_drone.scenic`); Scenic's Webots interface copies it into the field and then starts the
controller, which reads it once. **DESIGN CHOICE:** customData rather than a file or controller
arguments, because Scenic's Webots interface already supports it and the goal then travels with
the sampled scene (no second file that could get out of step).

## Route, in plain words

The height of the level leg ("cruise height") depends on the route mode:

- **`direct` - the baseline (Sam's decision, 2026-11-21).** Cruise height = goal height + 3 m.
  **DESIGN CHOICE:** 3 m is enough to come down onto the balcony from above, and low enough
  that any building on the straight line that is taller than the balcony is in the way.
  This route can fail, and often does (see below).
- **`flyover` - kept for comparison.** Cruise height = 45 m, above every possible building.
  This route almost never fails.

Everything else is the same in both modes:

1. **Climb.** Straight up over the start point to the cruise height (holds the start x, y).
   Finished when the height is within 1 m of it.
2. **Cruise.** Level, in a straight line, to the point directly above the goal. Finished when
   the drone is within 1/2 m (horizontally) of that point and slower than 1/2 m/s.
3. **Descend.** Straight down, holding the goal's x, y, to 2 m above the goal height.
4. **Final.** The height setpoint is lowered slowly (1/4 m/s) for the last 2 m, then stays at
   the goal height: the drone hovers at the goal point.

The drone keeps the heading it had on the ground for the whole flight (it never turns to face
where it is going).

What this route does **not** do: look for buildings, check that the straight line to the goal
is free (in `direct` mode it often goes through a building - including the delivery building
itself when the balcony is on its far side), check that the column above the goal is
free, check that the start point has free sky above it, or approach the balcony from the open
side. A neighbouring building that covers or crowds the goal column, or a wall right next to
the start point, is not handled.

## Control laws

- **Stabilisation and motor mixing: stock, unchanged.** Roll and pitch are held level by
  `50 * roll + roll_rate` and `30 * pitch + pitch_rate`; height by `3 * clamp(error + 0.6, -1, 1)^3`
  added to the lift-off propeller speed 68.5. These five numbers are the stock constants.
- **Position hold: new.** For the forward axis and the left axis of the drone:
  `push = 1.5 * (distance to target) - 2.2 * (speed)`. The combined push is limited to 8 and may
  change by at most 2 per second. The push is fed into the stock stabilisation as its
  "disturbance" input (the same input the stock patrol and keyboard controllers use).
- **Heading hold: new.** `0.5 * (start heading - heading)`, limited to the stock 0.4.

## Design choices (each is marked `# DESIGN CHOICE:` in the code)

| Value | Choice | Why |
|---|---|---|
| Route mode | `direct` is the baseline | Sam's decision: the fly-over route could not fail, so there was nothing to search for. |
| Cruise height, `direct` | goal height + 3 m | Come down onto the balcony from above; low enough that taller buildings on the line are hazards. |
| Cruise height, `flyover` | 45 m | Buildings are at most 40 m, so 5 m above the tallest possible roof. |
| Climb finished | 1 m below cruise altitude | Stock patrol rule. |
| End of cruise | within 1/2 m and below 1/2 m/s | Start the descent from a near-standstill above the goal. |
| Final approach | last 2 m at 1/4 m/s | Arriving at full descent rate, the stock height law dipped 0.41 m below the goal (measured); the goal is only 1 m above the slab. With the slow final it dips 0.10 m. |
| Position gains | 1.5 and 2.2 | From a simple model (a push of 1 gives about 1/3 m/s^2; Webots damping 1/2), then checked in the empty-world flights. Not optimised. |
| Largest push | 8 | About 13 degrees of lean and 3.3 m/s (measured). Stock patrol uses 1. |
| Push change limit | 2 per second | Without it, a sudden full push flipped the drone and it fell from 44 m (first test, trace kept). |
| Heading | keep start heading | Position hold needs no turning; the camera is not used. |
| Velocity source | `gps.getSpeedVector()` | Ready-made in Webots; no noise is configured on the Mavic's sensors. |

## How well it tracks (empty world, measured)

The table is for the `flyover` mode. The `direct` mode was checked on the first goal
(`analysis_recheck_direct.json`): cruise height 18 m (flew 17.0-18.6 m), first within 1 m at
48.4 s instead of 93.2 s, same 0.06 m overshoot, dips 0.11 m below the goal height, hovers
0.11 m from the goal. Re-running `flyover` after the change gave a trace identical, byte for
byte, to the original one.

Evidence: `checkpoints/cp4_autopilot/evidence/` (GPS traces written by the controller itself,
one row per 8 ms control step, and `analysis_*.json` made by `checkpoints/cp4_autopilot/analyse_trace.py`).

| | goal (30, 20, 15), 36 m away | goal (-60, 45, 30), 75 m away |
|---|---|---|
| Climb to 44 m | 48.5 s (about 1 m/s, stock height law) | 48.5 s |
| Cruise | 18.6 s, top speed 3.3 m/s | 32.8 s, top speed 3.2 m/s |
| Height during cruise | 44.0 - 45.6 m (target 45) | 44.0 - 45.6 m |
| Horizontal overshoot past the goal | 0.06 m | none (stops 0.10 m short) |
| First within 1 m of the goal | 93.2 s | 97.0 s |
| Lowest point below goal height | 0.10 m | 0.10 m |
| Distance to goal while hovering (last 10 s) | 0.11 m, steady | 0.11 m, steady |
| Stayed within 1 m after arriving | yes | yes |

Honest notes:

- **It never sits exactly on the goal.** The hover settles about 0.11 m away (0.10 m in x,
  0.04 m in y, in both flights). The position law has no term that removes a constant offset.
  The cause of the offset was not investigated.
- **During the climb the drone drifts 0.11 m sideways** from its start point and stays there.
- **Slow climb:** about half of every flight is the 45 m climb at 1 m/s. The stock height law
  was left alone.
- **Without the slow final approach** (same flight, `analysis_t8_s2_no_ramp.json`): arrives 4.6 s
  sooner but dips 0.41 m below the goal height.
- **The first version flipped.** With the push limited per axis and no limit on how fast it
  changes, the drone tumbled at the start of the cruise and fell to the ground
  (`trace_flipped_no_change_limit.csv`). That trace has no roll/pitch columns (added afterwards).
- These are two flights in still air with perfect sensors. Nothing here says how the law
  behaves with wind or sensor noise.
- Wind, battery, propeller wash and sensor noise are not modelled.

## What the fly-over batch showed (30 scenes, seeds 1000-1029, 6 buildings, `flyover` mode)

All 30 flights arrived; none touched anything; none came within 1/2 m of an obstacle. Closest
approach was 0.796 m in 29 flights (to the balcony slab, while hovering 0.1 m low and 0.11 m
off the goal) and 0.759 m in one (a building wall). Arrival after 82-120 s.
Table: `results/drone/flyover_45m/flights.csv`.

**This baseline almost never fails on randomly sampled scenes, and the reason is the route.**
The level leg is above every building, so only the two vertical legs can meet one. Checked
without Webots on 10000 other seeds (`tools/find_blocked_seed.py`, seeds 2000-11999): 55 scenes
(about 1 in 180) have a building within 1/2 m of the climb leg, never closer than 0.28 m,
because Scenic will not start the 1/2 m drone box overlapping a building; 0 scenes have another
building within 1/2 m of the descent leg (closest: 3.8 m). Three of the 55 were flown
(seeds 2089, 2261, 3192): the drone passed 0.24-0.30 m (centre) from the wall while climbing,
did not touch it, and delivered. So with this scenario and this route the only failure seen is
"passes too close to a wall right after take-off", and no crash was seen at all.
This is why the baseline was changed to the `direct` route. Results of the same 30 seeds flown
`direct`: `results/drone/direct/STATUS.md`.

## What the direct batch showed (same 30 scenes, `direct` mode - the baseline)

13 delivered, 17 hit a building and crashed (10 of them the delivery building itself), none
ran out of time, none touched and still delivered. Details, including what the first crash
looks like in the log: `results/drone/direct/STATUS.md`.

**The level leg is flown as a curve, not a straight line.** In the 13 delivered flights the
drone strayed 0.7-6.0 m sideways from the start-to-goal line. Cause, tested in the empty world
(goal (60, 25, 15), `trace_curve_scale_*.csv` in `checkpoints/cp4_autopilot/evidence/`): the
stock roll gain (50) is larger than the stock pitch gain (30), so the same push leans the drone
less sideways than forwards and it does not accelerate exactly toward the target. Stray on that
65 m leg: 4.0 m as flown; 0.6 m with the config value `roll_push_scale` set to 5/3. The value
is left at 1 (flaw present) because every batch was flown that way; changing it means
re-flying. It matters for results: 3 of the 30 scenes whose straight line is blocked or close
were delivered anyway because the curve missed the building.

## Tuning hooks (tests only)

`customData` may also contain `"trace_file"`, `"stop_after_s"` and `"config": {...}` (replaces
values of `default_config()`); the environment variable `DRONE_MISSION` replaces the whole
text. The flight batch uses none of these: it sends only the goal.
