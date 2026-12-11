# reach: reachability of the baseline controller around Follow->Reacquire switches

Report plan: midterm report, Remaining Work item 2. numpy (+ matplotlib for the figure, scipy only
through `drone/` imports).

| File | What |
|---|---|
| `model_fit.py` | Fits x_{k+1} = A x_k + B u_k + D e_k from the 40 baseline flight logs; residual statistics (one-step W, 6 s window means); diagnostics (`python -m reach.model_fit`). |
| `zonotope.py` | Zonotope class and exact 2D tests against convex polygons (distance, separation). |
| `switches.py` | Safety-only analysis (building clearance >= 0.5 m) around every Follow->Reacquire switch of the baseline runs, validation table, repaired-setpoint comparison (`python -m reach.switches`, ~35 s, writes `results/reach/switch_table.txt` and `switch_bounds.png`). |

Round 1 (`corner.py`: shadow classification, routing at the set centre, several rules) was removed:
its routing was unsound and its sets did not discriminate anything.

## Method (switches.py)

1. **Model**: order-3 linear model per axis [p, v, a], dt = 0.096 s, least squares on one-step
   residuals (`model_fit.py`). Residual e = one 2-vector per step entering as D e.
2. **Setpoint schedule = given time function** (assumption, stated): Follow uses the real run's
   logged waypoint; Reacquire (baseline) holds the logged goal l. The real baseline routes towards l
   round corners (waypoint up to ~1.5 m from l); the analysis uses l itself. Repairs act on the
   schedule in Reacquire only: filter u_f += (dt/tau)(u - u_f), or a slew (rate) limit; both are
   exact here because their input is a known time function.
3. **Initial set**: real state 2.0 s before the switch +- (0.2 m, 0.3 m/s, 0.3 m/s^2).
   **Switch time**: 7 branches, switch moved by -3..+3 steps (+-0.29 s).
4. **Disturbance**: `corr` = e constant over the window, |e| <= 1.5 x max |6 s window mean residual|
   (2 generators in total); `ind` = e independent per step in the round-1 W (2 generators per step).
   Each branch is affine, so its reach set is an exact zonotope (no reduction).
5. **Check**: clearance lower bound = exact distance from the position set bloated by one step of
   motion (dt x max |v| of the next set + 8 ms chord deviation) to the building footprints, from the
   earliest branch's switch to switch + 4 s. Verdict PROVEN / UNSAFE-REACHABLE (a concrete model
   trajectory, a support point in one of 64 directions, is < 0.5 m) / UNKNOWN.
6. **Diagnostic, not a proof**: empirical open-loop error tube (max x 1.2, and 99 / 95 % quantiles)
   around the nominal model path from the real state at the earliest branch step.

## Results (54 switches; 6 of the 60 in switches.csv lack 2 s before / 4 s after in the log)

* Both zonotope variants: lb = 0 and a model witness < 0.5 m for **all 54** cases (UNSAFE-REACHABLE
  for the model): flagged 54/54, 7 real violations, 47 false alarms. They contain the real
  trajectory at 100 % of the usable steps. No discrimination.
* Why: the fitted model is nearly marginally stable (|eig| 0.97-0.99) and its setpoint gain is tiny
  (B[0,0] ~ 1e-4), so it is close to a triple integrator: a constant residual of 0.0006 m/step
  (the `corr` bound) spreads the set by ~0.9 m in 2 s and ~10 m in 6 s; the initial a-box
  (+-0.3 m/s^2) alone gives ~0.9 m after 4 s. Real open-loop prediction error with the real
  setpoints, from a real state: tube max x 1.2 = 0.20 / 1.17 / 2.75 / 5.34 m at 1 / 2 / 3 / 4.3 s
  (95 % quantile 0.09 / 0.50 / 1.15 / 2.15 m), larger than typical clearances (~2 m). A refit
  minimising the 3 s simulation error (same structure) did not change this (q95 at 3 s: 1.00 vs
  1.11 m held-out), so it is a limit of the model class, not of the fit.
* Tube 95 % (statistical, 12.5 % of held-out windows leave it): flags 34/54, catches all 7
  violations, 20 safe cases cleared, 27 false alarms. Tube max: flags 54/54.
* Repair (7 violating switches): no verdict changes. The filter / slew raise the tube-max bound in 5
  of 7 cases (e.g. run 13: -5.23 -> -3.93 m at tau = 2 s), never above 0.5 m; run 20 gets worse,
  run 25 at 40.9 s is unchanged.

## Limits (read before quoting any result)

* W, w_corr and the tube are empirical; nothing guarantees Webots stays inside them. Contact
  dynamics are outside the model. Proofs (none were obtained) would be for the model only.
* The setpoint schedule is the logged one (Follow) and the fixed goal (Reacquire): the planner's
  dependence on the drone's position is not modelled. For later-switch branches the last Follow
  waypoint is held; for earlier ones the goal logged at the real switch is used.
* "Real violation" counts run 25's switch at 9.0 s (closest approach 0.4996 m) as violating.
