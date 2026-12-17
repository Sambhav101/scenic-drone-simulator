# reach: reachability of the baseline controller around Follow->Reacquire switches

Report plan: midterm report, Remaining Work item 2. numpy (+ matplotlib for the figure, scipy only
through `drone/` imports).

| File | What |
|---|---|
| `greybox.py` | **Round 3 model.** Known position-hold law (flight_core.py) replayed from the logs + identified plant (tilt command -> acceleration); held-out prediction error; W (`python -m reach.greybox`, ~20 s, writes `results/reach/greybox_model.txt`, `greybox.npz`). |
| `greybox_reach.py` | **Round 3 analysis.** Sound zonotope reachability of the grey-box closed loop (clamp + rate limiter relaxed soundly), empirical tube, validation and repair tables for two setpoint schedules (`python -m reach.greybox_reach`, ~10 min, writes `results/reach/greybox_table.txt`, `greybox_bounds.png`). |
| `fig_sets.py` | Figure: four snapshots of the sound position set (zonotope, with W) after one switch (`python -m reach.fig_sets [run walk_time]`, writes `results/figures/reach_zonotope_sets.png`). |
| `split.py` | **Set splitting** of the sound switch analysis: the start box cut into k^4 cells, worst cell decides (see 'Set splitting'). |
| `lead.py` | Pursuit lead: Follow-lag reachability G(d_h <= 15) and the switch analysis on any run batch (see 'Pursuit lead'). |
| `model_fit.py` | Round 2 black-box model x_{k+1} = A x_k + B u_k + D e_k (kept as the comparison baseline). |
| `zonotope.py` | Zonotope class and exact 2D tests against convex polygons (distance, separation). |
| `switches.py` | Round 2 analysis with the black-box model; its case loading, setpoint `schedule` (now with `dt` and `routed` options) and polygon helpers are reused by round 3 (`python -m reach.switches`, ~35 s). |

Round 1 (`corner.py`) was removed: its routing was unsound and its sets did not discriminate anything.

## Round 3: grey-box model (greybox.py, greybox_reach.py)

**Model.** The controller is known exactly, so only the plant is identified. Per 8 ms step, in the
drone's (forward, left) frame (yaw = scene.json's start yaw, held by the controller):
push = 1.5 (u - p) - 2.2 v, norm-clamped to 8, roll axis x 50/30, then the tilt command tau moves
towards it by at most 2/s x 8 ms (rate limiter). tau is replayed for every logged row from the logged
positions/waypoints (tau = 0 at the first logged row; v = forward difference, used identically in the
model). Plant: l+ = l + alpha (tau - l), a = R G l - c v + b + e, fitted by least squares on 96 ms
moving means (per-row accelerations are 1e-4 m quantisation noise / dt^2). Fit (all runs):
G = diag(0.321, 0.194) (cross terms < 0.002; 0.194 x 50/30 = 0.32, so the axes match), drag
c = 0.68 1/s, lag T = 0.018 s; delays 0/4/8 steps indistinguishable. Yaw check: refitting with
+-2..10 deg offsets never beats the start yaw (10 runs).

**Data mask (a change from round 2):** rows after a run's FIRST wall contact are dropped (round 2
dropped 1 s after each contact). After a hit the heading is unknown and the drone scrapes the wall:
run 20 at 31.2 s holds tilt command (6.4, -8) but moves at 0.26 m/s. Contact already breaks the
rule, so the model is never needed after it. One case (run 20 at 54.1 s) is excluded for this; 53
cases remain (round 2: 54).

**Prediction (held-out: fit runs 0-19, test runs 20-39; closed-loop model from the real state, logged
setpoints, no disturbance)**, error at 1 / 2 / 3 / 4.3 s:

| | max x 1.2 | q95 |
|---|---|---|
| grey-box | 0.07 / 0.22 / 0.36 / 0.49 m | 0.03 / 0.08 / 0.14 / 0.20 m |
| round 2 black-box, same rows (fit on all 40, so favoured) | 0.18 / 1.05 / 2.46 / 5.00 m | 0.09 / 0.51 / 1.14 / 2.14 m |

**W:** acceleration residual e constant over the window, |e| <= 1.5 x max |6 s window mean|
= (0.115, 0.123) m/s^2 (all runs). Held-out: fit on 0-19, no 6 s window of runs 20-39 exceeds it
(0.39 % exceed it without the 1.5 margin).

**Sound reachability.** 10-state zonotope [p, v, l, tau_prev, e] at 8 ms. Affine parts exact.
Norm clamp: identity inside the disc; first-order Taylor + Lagrange remainder box outside;
identity + box (max|push| - 8) when straddling. Rate limiter: exact when the whole set is in one
mode (rate-limited up / down / linear), DeepZ chord relaxation (1 generator) when it straddles a
corner. Girard reduction to 60 generators above 90. No splitting; the 7 switch-time branches
(+-0.29 s) share the Follow prefix. Tests: relaxations checked on samples; concrete nonlinear model
trajectories stay inside the sets (unit tests, and 100 % of 9 cases x 2 branches x 64 trajectories
in the run); the real path lies inside the W set at 100 % of rows (logged setpoints).

**Results (53 switches, 7 real violations; `results/reach/greybox_table.txt`)**, flagged = bound < 0.5 m:

| method (soundness) | schedule `goal` (round 2) | schedule `routed` |
|---|---|---|
| zonotope with W (sound for the model) | 50 flagged: 7 TP, 43 FP, 3 proven | 49: 7 TP, 42 FP, 4 proven |
| zonotope e = 0 (sound for the model without disturbance) | 28: 7 TP, 21 FP, 25 proven | 14: 7 TP, 7 FP, 39 proven |
| closest of 64 sampled model trajectories with W (inner estimate) | 16: 7 TP, 9 FP | 11: 7 TP, 4 FP |
| empirical tube max x 1.2 around the nominal grey-box path (not a proof) | 16: 7 TP, 9 FP | 10: 7 TP, 3 FP |

No violation is ever missed. Round 2 for comparison: zonotopes 54/54 flagged, tube max 54/54,
tube q95 34/54. The 3 remaining tube false alarms (routed) are near misses: real 0.59, 0.63, 0.67 m.

* **Schedule matters more than expected.** `goal` = Reacquire setpoint is the logged goal (round 2's
  assumption); `routed` = the logged Reacquire waypoint (the baseline's routing round corners). The
  two differ by up to 12.4 m inside the check window (round 2 said ~1.5 m: wrong). With `goal`, the
  model flies straight at the goal through buildings the real drone routed round: 6 of the 9 tube
  false alarms disappear with `routed`. Switch-time branches add nothing here (shift 0 alone flags the
  same 16).
* **Why the sound W zonotope still does not discriminate.** Two reasons, measured: (1) W itself: a
  constant 0.12 m/s^2 in the worst direction moves the sampled model trajectories by up to ~2 m in
  6 s (e.g. run 4 at 42.2 s: real 2.75 m, closest sampled trajectory 0.57 m), because during long
  rate-limited phases the loop is open and e integrates twice. Even an exact reach set would leave
  those cases UNKNOWN. (2) Wrapping at the rate limiter: r = 0.016 per step is far smaller than the
  spread of push across the set (~0.1), so the set straddles a corner almost every step and the
  relaxation adds ~r of fresh width per step (the zonotope forgets that each trajectory is
  consistent); tau's width grows to ~1.4 within 2 s even with e = 0 (run 4). Hence e = 0 zonotope
  28 flagged vs 16 for samples.
* **Repairs (7 violating switches, filter tau 0.5/1/2 s, slew 1/2/3 m/s):** nothing is proven safe and
  no tube bound reaches 0.5 m. Only run 14 improves (tube lb -0.46 -> 0.27 m with slew 1 m/s, goal;
  0.12 -> 0.27 routed) and run 25 at 9.0 s (0.23 -> 0.49 m with filter 2 s, goal). For 5 of 7 the
  model hits the building under every repair: smoothing the Reacquire setpoint does not prevent
  these crashes in the model.

**Limits (round 3).** W and the tube are empirical (fit data = test domain; 40 runs). The `routed`
schedule replays the real run's waypoints, so it does not cover other routings; the planner's
dependence on the drone state is not modelled. Proofs (3-4 cases) are for the model only. Yaw is
assumed constant at its start value (checked, not measured). Contact dynamics are outside the model.

## Set splitting (split.py, 2026-12-14)

**Why.** The single sound zonotope proves 4 of 53 baseline switches. Measured on three switches (runs 6, 28, 39), its
position half-width 4 s after the switch is 2.3 to 5.3 m while 512 sampled model trajectories spread 0.5 to 1.0 m: the
set is sound but padded. The padding comes from the relaxations of the push clamp and the tilt rate limiter, which add
fresh width whenever the set straddles them and compound (pushed through 30 s of logged setpoints from the first Follow
row, run 28: half-width 0.29 m at 2 s, 15 m at 10 s, 452 m at 30 s; sampled spread below 1 m). A smaller set straddles
the limits less often.

**Method.** The start box (state +- HALF0, e in W) is cut into k pieces along four of its generators (velocity x, y and
model error x, y; `SPLIT_COLUMNS`), k^4 cells. Each cell goes through `greybox_reach.zono_bound`, the same code path as
the unsplit analysis (same model, W, routed schedule, 7 switch-time branches). The cells cover the box exactly
(`grid_cells`), so the minimum bound over the cells is a sound bound for the whole box. k = 1, 2, 3, 4 is tried in turn,
stopping at the first k that proves the switch; within one k the search stops at the first failing cell, so a stored
bound below 0.5 m is an upper estimate of that k's minimum, not the minimum.

**Results** (`python -m reach.split run BATCH [BEFORE_S]`, `python -m reach.split table`, `results/reach/split_table.txt`):

| batch | start before the switch | switches | proven with 1 / 16 / 81 / 256 cells | real violations (proven safe) |
|---|---|---|---|---|
| baseline | 2.0 s (the report's) | 53 | 4 / 21 / 34 / 38 | 7 (0) |
| L30 | 2.0 s | 28 | 3 / 8 / 11 / 17 | 0 (0) |
| baseline | 1.0 s | 53 | 27 / 39 / 40 / 42 | 7 (0) |
| L30 | 1.0 s | 28 | 9 / 18 / 23 / 27 | 0 (0) |
| baseline | 3.0 s | 53 | 0 / 4 / 20 / 28 | 7 (0) |
| L30 | 3.0 s | 28 | 0 / 4 / 5 / 11 | 0 (0) |

Checks: the 1-cell bounds equal `lead_switches_<batch>.json` (routed, lb_w) on all 53 baseline switches; no proven bound
exceeds the real closest approach or the closest stored sampled model trajectory.

**Limits.** (1) Eight safe baseline switches stay unproven at 256 cells (real clearance 0.59 to 2.52 m), and on two
trial switches the bound levelled off below 0.5 m at 1296 cells: a cell is small at the start but still grows and
straddles the limits later, and W alone moves trajectories by up to ~2 m in 6 s. (2) The counts depend on the start
time (table): an earlier start covers more ways of arriving at the switch and proves less. (3) Splitting does not stop
the growth on long windows. (4) Only the switch property is split; the Follow-lag property G(d_h <= 15) and the
family and unseen batches are not. (5) As before: proofs hold for the model with W and the logged setpoints.

## Pursuit lead (lead.py; lead_s = 3.0 vs baseline)

`python -m reach.lead predcheck`, `follow BATCH`, `switches BATCH` (BATCH = baseline, L30,
baseline_new, L30_new; unseen baseline_new is read from ../scenic-run-v1), then `table`. Writes
`results/reach/lead_*.json`, `lead_table.txt`, `lead_follow.png`. Runtime (parallel, 4 cores busy):
predcheck 47 s, follow 80-90 s per batch, switches 160-290 s per batch. The model is the round-3
grey-box (`greybox.npz`, fitted on the 40 BASELINE runs only, same W); the lead runs are out-of-sample.

**Model transfer.** Closed-loop prediction error (real state, logged setpoints, e = 0) at 4.3 s:
max 0.38 / 0.40 / 0.44 / 0.33 m, q95 0.19 / 0.15 / 0.21 / 0.15 m (baseline / L30 / baseline_new /
L30_new; baseline is in-sample). Starts whose 8 s error leaves the Follow tube: 0 / 0.01 / 0 / 0.01 %.

**Why the baseline lags (model, not just data).** At constant speed v the PD hold needs
kp e = kd v + tilt, and holding v against drag needs tilt = (c/G_f) v, so the standing error behind
the setpoint is (kd + c/G_f)/kp x v = (2.2 + 0.678/0.321)/1.5 = **2.88 s x v**, not kd/kp = 1.47 s
(drag doubles it; drone/follow_planner.py's comment says 1.47 s). Logged baseline Follow windows:
mean |setpoint - drone| = 3.06 s x v + 0.43 m (fit over 181 windows). This is why lead_s ~ 3 s, not
1.5 s, removes the lag. (L30's fit, 2.24 s x v + 1.42 m, is not a clean steady-state test: its
setpoint moves on the target's heading x speed, which changes with the target.)

**A) Follow lag, G(d_h <= 15 m).** Windows of 8 s every 10 s inside Follow stretches (pre-contact,
follow height). Inputs: the REAL logged waypoint schedule and the REAL target path (a known time
function; the target is not modelled). Sound bound: zonotope from the real state +- HALF0, e in the
W box, upper d_h = farthest vertex of the position set from the target + dt max|v| + target step
(continuous-time between 8 ms samples, target linear between samples).

| | baseline | L30 | baseline_new | L30_new |
|---|---|---|---|---|
| windows / real max d_h > 15 | 181 / 8 | 216 / 0 | 185 / 4 | 217 / 1 |
| mean d_h real / model | 8.97 / 8.96 | 6.05 / 6.04 | 8.86 / 8.85 | 5.93 / 5.92 |
| \|model - real d_h\| mean / q95 of max / max | 0.05 / 0.19 / 0.42 | 0.05 / 0.16 / 0.24 | 0.05 / 0.18 / 0.33 | 0.05 / 0.18 / 0.29 |
| PROVEN, sound zonotope with W | 6 (3 %) | 49 (23 %) | 13 (7 %) | 53 (24 %) |
| PROVEN, sound zonotope e = 0 | 88 (49 %) | 166 (77 %) | 96 (52 %) | 166 (76 %) |
| empirical tube <= 15 (not a proof) | 173 | 215 | 180 | 216 |
| median time the W bound stays <= 15 m | 6.4 s | 7.4 s | 6.5 s | 7.4 s |

The tube never clears a window whose real max exceeds 15 m (0 misses), and flags 0 / 1 / 1 / 0
windows that stay below 15 m. The real path is inside the W set at 100 % of rows in every window.
* The model reproduces the 9 m vs 6 m lag to 0.05 m on average (it is driven by the real setpoints
  from the real state, so this checks the dynamics, not the planner).
* **The sound W bound mostly does not prove the 8 s property** (3 % baseline, 23 % lead). Reason,
  measured on baseline run 3 at 11.4 s: the y-axis tilt command is rate-limited at 99.5 % of Follow
  rows (x: 67 %), so the set straddles a rate-limiter corner almost every step and the relaxation adds
  width each step. Bound at 2 / 4 / 6 / 8 s: 7.0 / 10.3 / 18.1 / 31.8 m (W), 6.7 / 8.5 / 11.9 / 18.1 m
  (e = 0), 6.5 / 7.0 / 8.4 / 9.9 m with e = 0 and the initial box shrunk 100x (nominal 9.85 m). So the
  looseness is wrapping of the initial + disturbance set through the limiter, not W alone. W was not
  tuned. What IS shown soundly: the lead raises the proven fraction 3.5-8x (W) / ~1.5x (e = 0) and
  lengthens the median proven horizon by ~1 s (capped at the 8 s window), because it starts ~3 m further from the 15 m limit.

**B) Switches (same analysis as round 3, switches from the logged mode: reproduces the 60 rows of
baseline/switches.csv and the round-3 table exactly).** Flagged = bound < 0.5 m; zero violations are missed
in every batch.

| | baseline | L30 | baseline_new | L30_new |
|---|---|---|---|---|
| switches / analysable / real < 0.5 m | 60 / 53 / 7 | 30 / 28 / 0 | 53 / 46 / 2 | 31 / 27 / 0 |
| min real clearance | 0.15 m | 1.11 m | 0.07 m | 0.85 m |
| flagged, tube (routed) | 10 (7 TP) | **0** | 6 (2 TP) | **0** |
| flagged, sampled model trajectories (routed) | 11 (7 TP) | 0 | 7 (2 TP) | 1 |
| flagged, zonotope e = 0 (routed) | 14 | 11 | 11 | 11 |
| flagged, zonotope W (routed) | 49 | 25 | 40 | 25 |
| flagged, tube / samples (`goal` schedule) | 16 / 16 | 10 / 9 | 11 / 14 | 10 / 10 |

The lead halves the number of switches (60 -> 30) and the tube and sampled-model analysis agree it
removed the dangerous ones (0 flagged with the routed schedule). The sound W zonotope still does not
discriminate (flags 25 of 28 safe L30 switches; proves 3); with `goal` the model flies straight
through buildings the real drone routed round, as in round 3.

**Limits.** Same as round 3 (W and tube empirical, fit on baseline; yaw constant; contact outside the
model). The target path and the setpoint schedule are replayed from each run, so nothing here covers
other target paths or the planner's reaction to the drone; "proven" means for the model, given that
schedule, from the logged state +- HALF0. Follow windows start every 10 s of Follow-mode time (Follow
implies the target is seen), at most 8 s long; the property is not checked across Reacquire.
No analysable L30 / L30_new switch comes within 0.5 m of a building; the 3/40 flight failures of each
lead batch are not analysed here (2 + 4 lead switches are skipped: log too short).

## Round 2 method (switches.py, black-box; superseded by round 3)

1. **Model**: order-3 linear model per axis [p, v, a], dt = 0.096 s, least squares on one-step
   residuals (`model_fit.py`). Residual e = one 2-vector per step entering as D e.
2. **Setpoint schedule = given time function** (assumption, stated): Follow uses the real run's
   logged waypoint; Reacquire (baseline) holds the logged goal l. The real baseline routes towards l
   round corners (round 2 said the waypoint is up to ~1.5 m from l: wrong, up to 12.4 m, see round 3). Repairs act on the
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

## Round 2 results (54 switches; 6 of the 60 in switches.csv lack 2 s before / 4 s after in the log)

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

## Round 2 limits (read before quoting any result)

* W, w_corr and the tube are empirical; nothing guarantees Webots stays inside them. Contact
  dynamics are outside the model. Proofs (none were obtained) would be for the model only.
* The setpoint schedule is the logged one (Follow) and the fixed goal (Reacquire): the planner's
  dependence on the drone's position is not modelled. For later-switch branches the last Follow
  waypoint is held; for earlier ones the goal logged at the real switch is used.
* "Real violation" counts run 25's switch at 9.0 s (closest approach 0.4996 m) as violating.

## Review notes (2026-12-10, independent read of the code; no soundness bug found)

* The tube's "held-out" figure uses a model fitted on all 40 runs, so runs 20-39 are training data for
  it, and the tube used to score the 53 cases is in-sample. Read it as in-sample, not as held-out.
* "No 6 s window of runs 20-39 exceeds W" was measured for W fitted on runs 0-19, (0.107, 0.130);
  the analysis uses W fitted on all runs, (0.1146, 0.1227), which was not validated held-out.
* The tube was measured with the logged waypoints as input but is applied around the `goal` schedule;
  its `goal` numbers are outside what was validated (the `routed` ones match).
* The clamp relaxation's Lagrange term is about 5x looser than necessary (3 M r^2 / n^2 against about
  0.58 M r^2 / n^2); that adds to the over-approximation. Not tightened.
* Cached model files (`greybox.npz`, `model.npz`) are loaded without checking the data or the code:
  delete them after changing either. `delays 0/4/8 steps`, `shift 0 flags the same 16` and
  `tau width ~1.4 within 2 s` were observed interactively and are not produced by an entry point.
* `SCALE = [1, 50/30]` repeats the follow controller's `roll_push_scale`.
* Several zonotope helpers (`classify_polygon`, `split`, `hull_enclosure`, ...) are used only by tests.

## Scene families (2026-12-12)

`python -m reach.lead follow|switches fam_<family>_<base|L30>` and `python -m reach.lead predcheck fam_...` run the same analysis, with the model unchanged (fitted on the first 40 baseline flights), on the five scene-family batches of `analysis/family_table.py`; `python -m reach.lead families` writes `results/reach/lead_family_table.txt`. Pooled over the five families: the sound zonotope proves G(d_h <= 15) in 7% of 671 baseline windows and 24% of 792 lead windows; the empirical tube never misses a real violation; 30 of 184 baseline and 7 of 94 lead switches end within 0.5 m of a wall (tube flags all 37 with 6 false alarms). Same limits as above: proofs hold for the model, not Webots; the tube and W are empirical.
