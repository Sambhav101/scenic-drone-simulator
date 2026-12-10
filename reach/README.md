# reach: hybrid zonotope reachability of the Follow/Reacquire controller

Report plan: midterm report, Remaining Work item 2. Pure numpy (+ scipy through
`drone/visibility.py` for the shadow hulls, + matplotlib for the figure).

| File | What |
|---|---|
| `model_fit.py` | Fits x_{k+1} = A x_k + B u_k + w_k, w_k in W, from the 40 baseline flight logs; diagnostics (`python -m reach.model_fit`). |
| `zonotope.py` | Zonotope class (linear map, Minkowski sum, support, interval hull, split, Girard reduction, hull enclosure, 2D vertices) and exact 2D tests against convex polygons (visible / hidden / straddling, distance). |
| `corner.py` | Reachability for one building-corner scenario, the validation on real baseline runs and the low-pass variant (`python -m reach.corner`, writes `results/reach/corner.{png,json}`). |

## Method

1. **Model.** State per axis: position, velocity and acceleration, all backward differences
   of the logged positions at dt = 0.096 s (12 log rows; the planner replans every 0.1 s).
   The acceleration state stands in for the tilt command, which the logs do not record;
   it is needed: held-out open-loop error after 1 s is 0.045 m RMS with it and 0.13 m
   without (`model_fit.report()`). Least squares fits the position row in error coordinates
   (p_{k+1} - p_k against u - p, v, a), the other rows follow exactly. The residual is one
   2-vector per step, so W is a 2-generator zonotope in the 6-D state space.
2. **W is empirical**: (1 + 20 %) x the largest one-step residual over all usable steps of
   all 40 runs. Wall contact (and 1 s of bounce after it) and run 25's fall are excluded.
   A "proof" below is a proof **for the model with this W**, not for Webots.
3. **Hybrid reachability** (corner.py): per step, each branch (mode, clock c, last-seen l)
   is classified against the shadow polygons (the 3-D shadows of `drone/visibility.py`
   sliced at 8 m); straddling sets are split (depth 4) and pieces still straddling go to
   both modes; branches with the same (mode, switch step) are merged by a hull
   enclosure; then the mode's linear map and W are applied. Checks: exact distance from
   the position set **bloated by one step of maximum motion** (dt x the set's max |v|,
   plus the largest 8 ms chord deviation) to each building footprint, >= 0.5 m; largest
   distance to the target <= 15 m; clock <= 5 s.
4. **Verdict**: PROVEN SAFE (model) if no check fails on the over-approximation;
   UNSAFE-REACHABLE if a sampled concrete trajectory of the same model (initial state in
   the box, disturbances at vertices of W, exact switching) violates the spec; else UNKNOWN.

## Controller variants (the setpoint is a function of the mode)

`corner.Config(reacquire=...)` picks the Reacquire rule; `CornerAnalysis.dynamics` returns
the mode's linear map (M, b), so a new rule is a new branch there as long as it is linear
in the state:

* `baseline`: u = nearest free point to l, routed through the planner's corner graph.
* `lowpass`: the same raw setpoint through a first-order filter u_f' = alpha (u - u_f)
  (Euler step, alpha dt <= 1). u_f is part of the state (8-D state), holds the last Follow
  setpoint at the switch, so the 6 m jump becomes a ramp.

## Limits (read before quoting any result)

* W comes from data and has no guarantee; the drone's nonlinear tilt clamp and rate limit
  enter only through it. Contact dynamics are outside the model.
* Setpoint routing depends on the drone's position; it is evaluated at each set's centre.
  The table column `amb` counts steps where the set's vertices would route differently:
  for those steps the analysis is not sound even for the model.
* Altitude is fixed at 8 m for the shadow slice (flown: 7.0-8.7 m).
* Validation scenarios use the logged Follow waypoints as the Follow setpoint while the
  real run was in Follow (a known time function), the planner's rule otherwise.
* Sampling continuous time at 0.096 s: covered by the bloat, which uses the 8 ms logs'
  chord deviation (empirical as well).
