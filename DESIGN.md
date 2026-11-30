# Design: person-following drone (extension of the vacuum replication)

Living document. The submitted version of this design, with formulas and diagrams, is
`progress_update/progress_update.tex`. Nothing here is built yet unless it says "exists".

## Problem and goals
Find the situations where a drone following a walking person between buildings loses them, falls
behind or comes too close to a building; fix the controller; measure the change. The closed loop is a
hybrid system (Follow / Reacquire modes, switched by visibility, with a hidden-time clock), and the
reachability is hybrid zonotope reachability against all three parts of the rule (buildings, 15 m,
hidden <= 5 s), one corner first, then one or two full walks with a fixed walk.
Sam's standing requirement (2026-11-29): the project must be directly tied to hybrid systems; do not
cut the hard parts (buildings, visibility) out of the analysis to make it easier.

## Non-goals
Image recognition, building a map from sensors, real hardware, wind and sensor noise (only if time),
a car target (stretch goal), delivery (kept on disk, no further work).

## Requirements and constraints
- Pass rule: G(d_o >= 0.5) and G(d_h <= 15) and G(s <= 0 -> F[0,5] s > 0), where s = visibility
  margin (distance to the nearest building shadow seen from the person; negative = depth inside).
  Robustness in metres: rho_seen = min_t max_{[t,t+5]} s. Overlapping shadows: sign exact, size approximate.
- Measured top speed of the existing autopilot 3.3 m/s; walk speeds 0.8 to 1.8 m/s.
- Progress update due 2026-12-01. Final deadline 2026-12-15 (from Sam).

## Architecture
```mermaid
flowchart LR
  S[Scenic scenario<br/>city + walk] --> W[Webots]
  W --> P[Supervisor: moves person,<br/>tests line of sight, logs]
  P -- person position, only when visible --> C[Follow controller]
  M[building map] --> C
  C --> F[existing stabilisation + position hold] --> W
  P --> R[trace] --> Q[scoring + plots]
```
| Part | Why it exists | State |
|---|---|---|
| City generator | random scenes to falsify over | exists (`city_drone.scenic`), needs walk instead of balcony |
| Moving person | the thing to follow | new, untried |
| Line-of-sight test | what the drone may know; the "seen" score | new (segment against boxes) |
| Follow planner | choose a point, get there around buildings | new |
| Stabilisation, position hold | flies to a point | exists; set `roll_push_scale` 5/3 |
| Logging, scoring, plots | evidence | exists, new rule needed |
| Shadows and visibility margin `s` | makes "seen" a real-valued STL signal; same shapes used by reachability | new (convex hull of box + corners pushed away from the person) |
| Linear model A, B and disturbance box W | the model reachability runs on | new; fitted to empty-world flights, W from worst mismatch + margin (estimate, not proof) |
| Hybrid reachability | proofs for starting boxes | new; zonotopes, classify each set visible / hidden / straddling, split, branch per mode + clock + last-seen point, merge, bloat by one step of motion; also checks its own assumptions (tilt limit, straight path clear) and reports "not proven" if they fail |

## Decisions (Sam, 2026-11-29; see DECISIONS.md)
Walking person first, car later. Building map plus line of sight. Adjustable height: follow height
8 m, ceiling 20 m (starting values, not from any product). Delivery flights get one paragraph.

## Stack
Unchanged: Python 3.11, Scenic 3.1.1, Webots R2025a, LaTeX. Why: already working here.

## Alternatives rejected
- Keep delivery (outcomes were predictable from geometry; Claude advised keeping it for the proposal
  and finished work, Sam chose tracking).
- Window delivery. No map at all (crashes for obvious reasons). Always knowing the person's position
  (nothing to lose). Unlimited height (looking down from above makes it too easy).

## Risks
- Losing sight may be rare with 6 buildings in 100 m x 100 m: check by geometry before flying.
- Moving person and per-step messages to the controller are untried in Webots.
- Tilt command takes 4 s from zero to full: overshoot at corners.
- Tilt-change limit may be active often; then model it as extra modes, not leave it out.
- Splitting at shadow edges may explode; fallback one corner, coarser boxes, reported as such.
- W fitted from data may be too small (a falsification failure inside a proven box would show it).
- Instructor has not approved the change (as far as recorded).

## Rollout
1 person, visibility, scores (with tests) -> 2 geometry check -> 3 baseline flights -> 4 group
failures -> 5 improved controller -> 6 guided search -> 7 reachability -> report and videos.

## Open questions
Model time step for reachability. Minimum set size before branching. Whether to
implement zonotopes in Python ourselves (planned) or use an existing toolbox.
