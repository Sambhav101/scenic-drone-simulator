# Robustness: worked examples

Robustness is one number per run. Positive means the rule held, with that
much room to spare. Negative means it was broken, by that much.

The four rules used (code: `stl_robustness.py`, tests: `tests/test_stl_robustness.py`):

| Formula | Robustness | In words |
|---|---|---|
| `x > c` | `x − c` | how far above the threshold |
| `G φ` (always) | min over time | the worst moment |
| `F φ` (eventually) | max over time | the best moment |
| `φ ∧ ψ` (and) | min of the two | the weaker part |

Min and max are taken over the recorded samples only (discrete time).

## Example 1: vacuum reaches its coverage in time

Rule: `F[0,300](coverage > 1/3)`: at some moment in the first 300 s, more
than 1/3 of the room is covered.

| t (s) | 0 | 100 | 200 | 300 |
|---|---|---|---|---|
| coverage | 0 | 1/10 | 1/4 | 2/5 |
| coverage − 1/3 | −1/3 | −7/30 | −1/12 | **1/15** |

1. Predicate: subtract 1/3 from every sample (third row).
2. Time bound: all four samples have t ≤ 300, so all are kept.
3. Eventually: take the largest value: 2/5 − 1/3 = 6/15 − 5/15 = **1/15**.

Robustness = +1/15, so the run **passes**: the vacuum beat the target by
1/15 of the room.

## Example 2: the time bound matters

Same rule, slower vacuum:

| t (s) | 0 | 100 | 200 | 300 | 400 |
|---|---|---|---|---|---|
| coverage | 0 | 1/10 | 1/5 | 3/10 | 2/5 |
| coverage − 1/3 | −1/3 | −7/30 | −2/15 | **−1/30** | ~~1/15~~ |

1. Predicate: subtract 1/3 from every sample.
2. Time bound: the sample at t = 400 is outside [0, 300], so it is dropped.
3. Eventually: the largest remaining value is 3/10 − 1/3 = 9/30 − 10/30 = **−1/30**.

Robustness = −1/30, so the run **fails**: at the deadline the vacuum was
1/30 of the room short. Without the time bound the answer would have been
+1/15 (a pass), so the bound changes the verdict.

## Example 3: drone arrives, but passes too close to a wall

Rule: `G(dist_to_buildings ≥ 1/2) ∧ F(at_goal)`, where "at goal" means
within 1 m of the goal: always stay at least 1/2 m from every building,
and at some moment arrive.

| t (s) | 0 | 1 | 2 | 3 |
|---|---|---|---|---|
| dist to buildings (m) | 3 | 3/10 | 2 | 2 |
| dist − 1/2 | 5/2 | **−1/5** | 3/2 | 3/2 |
| dist to goal (m) | 10 | 6 | 3 | 1/2 |
| 1 − dist to goal | −9 | −5 | −2 | **1/2** |

1. Safety part (always = worst moment): smallest value of `dist − 1/2` is
   3/10 − 1/2 = 3/10 − 5/10 = **−1/5**.
2. Reach part (eventually = best moment): largest value of
   `1 − dist to goal` is 1 − 1/2 = **+1/2**.
3. And (the weaker part): min(−1/5, +1/2) = **−1/5**.

Robustness = −1/5, so the run **fails**, even though the drone arrived.
The two parts tell us why: reach is positive (it arrived with 1/2 m to
spare), safety is negative (it came 1/5 m closer to a wall than allowed).

## Two things to say honestly in the report

- **Discrete time.** Only the recorded samples are checked. If the drone
  clips a wall between two samples, this number does not see it.
- **Exactly zero.** A robustness of exactly 0 is reported as "not
  satisfied". That is exact for `coverage > 1/3`. For the drone's
  `dist ≥ 1/2` it is slightly strict: a closest approach of exactly 1/2 m
  technically satisfies the rule but is reported as a fail.
