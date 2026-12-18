"""Safety-only reachability around one Follow->Reacquire switch, for every switch of the baseline runs.

Question: after the switch, does the drone keep >= 0.5 m from every building?  (No other rule.)

Model and assumptions (see reach/README.md, "Limits"):
  * Dynamics: the fitted order-3 linear model x_{k+1} = A x_k + B u_k + D e_k (reach/model_fit.py),
    x = [p, v, a] per axis, step 0.096 s.
  * SETPOINT SCHEDULE IS A GIVEN TIME FUNCTION (no routing inside the analysis). The target's path
    is given, so the planner's Follow output is treated as a function of time: in Follow u_k is the
    real run's logged waypoint; in Reacquire the baseline holds the fixed goal l logged by the real
    run (goal_x/goal_y). The real baseline routes towards l round corners (its waypoint differs
    from l by up to 12.4 m inside the check window; an earlier note wrongly said ~1.5 m); the analysis uses l
    itself (greybox_reach.py also offers `routed`: the logged Reacquire waypoint).
  * Repaired variants act on that schedule during Reacquire only (in Follow u_f = u):
      filter: u_f <- u_f + (dt/tau)(u - u_f), starting from the last Follow setpoint;
      slew:   u_f moves towards u by at most rate*dt per step.
    Because u is a known time function, both outputs are known time functions too, so the slew's
    nonlinearity costs nothing here (it would if the setpoint depended on the state).
  * Initial set: the real state 2 s (21 steps) before the logged switch, +- (0.2 m, 0.3 m/s,
    0.3 m/s^2) per axis.
  * Switch time: branches with the first switch moved by -3..+3 steps (+-0.29 s). Earlier: the
    goal logged at the real switch is used from the earlier step. Later: the last Follow waypoint
    is held until the later step (the Follow planner's output after the real switch is not logged).
  * Disturbance e (residual of the position row, metres per step), two options:
      'corr': e constant over the window, |e_i| <= w_corr (2 generators for the whole window),
              w_corr = 1.5 x the largest |mean residual| over all 6 s windows of the 40 runs;
      'ind':  e_k independent per step in |e_i| <= w_half (the first version; 2 generators per step).
  * Diagnostic (not part of the zonotope analysis): an EMPIRICAL ERROR TUBE. Per horizon step,
    the open-loop position error of the model from a real state with the logged setpoints, over
    every window of the 40 runs: 'max' x 1.2 (an empirical bound in the same sense as W) and the
    99% / 95% quantiles (statistical, NOT bounds). Bound = clearance of the nominal model path from
    the real state at the earliest branch step, minus the radius (can be negative).
  * Every branch is affine in (initial state, e), so its reach set is an exact zonotope (no order
    reduction, no splitting). Clearance lower bound per step = exact distance from the position set,
    bloated by dt x the set's max |v| at the next step plus the largest 8 ms chord deviation, to
    each building footprint. Checked from the earliest branch's switch step to the horizon
    (switch + 4 s).
  * Verdict: PROVEN (model) if the bound is >= 0.5 m at every checked step of every branch;
    UNSAFE-REACHABLE if a concrete trajectory of the same model (a support point of the set in
    one of 64 directions = initial state and disturbances at vertices) has a sampled position
    < 0.5 m from a building; otherwise UNKNOWN.

Run:  python -m reach.switches   (prints the tables, writes results/reach/switch_table.txt and
switch_bounds.png)
"""

import csv
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from drone.geometry import footprint_corners
from reach import model_fit as mf
from reach.zonotope import Zonotope, polygon_distance

CLEAR_MIN_M = 0.5
BEFORE_STEPS, AFTER_S = 21, 4.0             # initial set 21 steps (2.0 s) before the switch; horizon 4 s after
SHIFTS = range(-3, 4)                       # switch-time branches, in model steps (+-0.29 s)
HALF0 = np.array([0.2, 0.2, 0.3, 0.3, 0.3, 0.3])
WINDOW_S, CORR_MARGIN = 6.0, 0.5            # w_corr = (1 + 0.5) x max |6 s window mean residual|
CHORD_M = 0.0013 * 1.2                      # largest 8 ms deviation from the chord between steps (model_fit.report) + 20%
N_DIRS = 64
RESULTS = Path(__file__).resolve().parent.parent / "results" / "reach"
SWITCHES_CSV = mf.RUNS_DIR.parent / "switches.csv"
REPAIR_CSV = mf.RUNS_DIR.parent.parent / "v1b_filter" / "robustness.csv"


def finite_min(current, value):
    """min() that refuses NaN: a NaN bound must not turn into a PROVEN verdict."""
    assert np.isfinite(value), "non-finite clearance bound"
    return min(current, value)


@dataclass
class Case:
    run: int
    walk_time: float
    feet: list                 # building footprints (4, 2)
    x0: np.ndarray             # real 6-state at the first grid step
    u: np.ndarray              # (N, 2) logged waypoint per step
    goal: np.ndarray           # (N, 2) logged Reacquire goal per step (NaN in Follow)
    reacq: np.ndarray          # (N,) real mode is Reacquire at the step
    j_sw: int                  # grid step of the logged switch
    real_p: np.ndarray         # (N+1, 2) real positions on the grid
    real_ok: np.ndarray        # (N+1,) usable for model validation (no wall contact, at height)
    real_min: float            # real closest approach to a building, 8 ms rows, same window as the check
    x_early: np.ndarray        # real 6-state at the earliest branch's switch step (tube analysis)

    @property
    def n(self):
        return len(self.u)


def load_case(r, k_sw, walk_time):
    s = mf.STRIDE
    n = BEFORE_STEPS + int(round(AFTER_S / mf.STRIDE / mf.LOG_STEP_S))
    k0 = k_sw - BEFORE_STEPS * s
    idx = k0 + s * np.arange(n + 1)
    if k0 < 2 * s or idx[-1] >= len(r["t"]):
        return None
    lo = k_sw + min(SHIFTS) * s
    return Case(r["run"], walk_time, [np.array(footprint_corners(b)) for b in r["boxes"]],
                mf.state_at(r["p"], k0, 3), r["u"][idx[:-1]], r["goal"][idx[:-1]],
                r["mode"][idx[:-1]] == "reacquire", BEFORE_STEPS, r["p"][idx], mf.usable(r)[idx],
                float(np.nanmin(r["d_o"][lo:idx[-1] + 1])), mf.state_at(r["p"], lo, 3))


def load_cases():
    """Every Follow->Reacquire switch listed in switches.csv, matched to the controller log by walk time."""
    with open(SWITCHES_CSV) as f:
        rows = list(csv.DictReader(f))
    cases, runs = [], {}
    for row in rows:
        run = int(row["run"].split("_")[1])
        r = runs.setdefault(run, mf.load_run(run))
        sw = mf.switch_indices(r["mode"])
        k = sw[np.argmin(np.abs(r["walk"][sw] - float(row["walk_time_s"])))]
        c = load_case(r, k, float(row["walk_time_s"]))
        if c is not None:
            cases.append(c)
    return cases


# ---------------------------------------------------------------- setpoint schedules

def schedule(case, shift=0, repair=None, dt=mf.STRIDE * mf.LOG_STEP_S, routed=False):
    """Setpoint per step (N, 2) with the first switch moved by `shift` steps of length dt.

    repair: None (baseline), ('filter', tau_s) or ('slew', rate_m_per_s); applied in Reacquire only.
    routed: in Reacquire use the real run's logged waypoint (the baseline's routing round corners
    towards the goal) instead of the goal itself.
    """
    j = case.j_sw
    reacq = case.reacq.copy()
    src = case.u if routed else case.goal
    u = np.where(reacq[:, None], src, case.u)
    if shift < 0:
        reacq[j + shift:j] = True
        u[j + shift:j] = src[j]
    elif shift > 0:
        reacq[j:j + shift] = False
        u[j:j + shift] = case.u[j - 1]
    if repair is None:
        return u
    kind, par = repair
    out, uf = u.copy(), u[0].copy()
    for k in range(len(u)):
        if not reacq[k]:
            uf = u[k].copy()
        elif kind == "filter":
            a = dt / par
            assert 0 < a <= 1
            uf = uf + a * (u[k] - uf)
        elif kind == "slew":
            d = u[k] - uf
            uf = uf + d * min(1.0, par * dt / max(np.linalg.norm(d), 1e-12))
        else:
            raise ValueError(kind)
        out[k] = uf
    return out


# ---------------------------------------------------------------- reach sets (exact zonotopes)

def reach(model, x0, half, U, w_corr=None, w_ind=None):
    """Centres (N+1, 6) and generators (N+1, 6, m) of x_{k+1} = A x_k + B u_k + D e_k.

    Coefficient layout (all in [-1, 1]): 6 for the initial box, 2 for the constant
    disturbance (|e| <= w_corr), then 2 per step for the independent one (|e_k| <= w_ind).
    """
    n = len(U)
    m = 6 + 2 + 2 * n
    A, B, D = model.A, model.B, model.D
    c = np.zeros((n + 1, 6))
    G = np.zeros((n + 1, 6, m))
    c[0], G[0, :, :6] = x0, np.diag(half)
    Dc = D @ np.diag(np.zeros(2) if w_corr is None else w_corr)
    Di = D @ np.diag(np.zeros(2) if w_ind is None else w_ind)
    for k in range(n):
        c[k + 1] = A @ c[k] + B @ U[k]
        G[k + 1] = A @ G[k]
        G[k + 1, :, 6:8] += Dc
        G[k + 1, :, 8 + 2 * k:10 + 2 * k] += Di
    return c, G


def simulate(model, x0, U, E):
    """Concrete model trajectory with disturbances E (N, 2); returns states (N+1, 6)."""
    X = [np.asarray(x0, float)]
    for k in range(len(U)):
        X.append(model.step(X[-1], U[k], E[k]))
    return np.array(X)


def coefficients_to_inputs(a, x0, half, n, w_corr=None, w_ind=None):
    """The concrete initial state and disturbance sequence that coefficient vector a stands for."""
    E = np.zeros((n, 2))
    if w_corr is not None:
        E += w_corr * a[6:8]
    if w_ind is not None:
        E += w_ind * a[8:8 + 2 * n].reshape(n, 2)
    return x0 + half * a[:6], E


def near_feet(lo, hi, feet, reach_m):
    """Footprints whose bounding box is within reach_m of the box [lo, hi] (others are farther)."""
    F = np.asarray(feet)
    gap = np.maximum(np.maximum(F.min(axis=1) - hi, lo - F.max(axis=1)), 0)
    return F[np.linalg.norm(gap, axis=1) <= reach_m]


def points_polygon_distance(P, F):
    """Distance of each point in P (m, 2) to the convex polygon F (vertex array), 0 inside."""
    a, ab = F, np.roll(F, -1, axis=0) - F
    t = np.clip(((P[:, None] - a[None]) * ab[None]).sum(axis=2) / (ab ** 2).sum(axis=1), 0.0, 1.0)
    d = np.linalg.norm(a[None] + t[..., None] * ab[None] - P[:, None], axis=2).min(axis=1)
    cross = ab[None, :, 0] * (P[:, None, 1] - a[None, :, 1]) - ab[None, :, 1] * (P[:, None, 0] - a[None, :, 0])
    inside = np.all(cross >= 0, axis=1) | np.all(cross <= 0, axis=1)
    return np.where(inside, 0.0, d)


def clearance_lb(cp, Gp, bloat, feet):
    """Lower bound on the building distance of every point within `bloat` (per axis) of the
    position zonotope (cp, Gp)."""
    P = Zonotope(cp, np.hstack([Gp, np.diag(bloat)])).vertices_2d()
    lo, hi = P.min(axis=0), P.max(axis=0)
    near = near_feet(lo, hi, feet, 5.0)
    return min([polygon_distance(P, F) for F in near], default=5.0)


def witness(cp, Gp, feet):
    """(smallest point clearance, coefficients) over the support points of the position set in N_DIRS directions."""
    ang = np.linspace(0, 2 * np.pi, N_DIRS, endpoint=False)
    a = np.sign(Gp.T @ np.vstack([np.cos(ang), np.sin(ang)]))       # (m, N_DIRS)
    pts = cp[:, None] + Gp @ a
    near = near_feet(pts.min(axis=1), pts.max(axis=1), feet, 5.0)
    if len(near) == 0:
        return 5.0, a[:, 0]
    d = np.min([points_polygon_distance(pts.T, F) for F in near], axis=0)
    i = int(np.argmin(d))
    return float(d[i]), a[:, i]


@dataclass
class Result:
    verdict: str
    lb: float                  # min over checked steps and branches of the clearance lower bound
    wit: float                 # smallest clearance of a concrete model trajectory found
    witness_inputs: tuple      # (shift, x0, E, step) of that trajectory
    runtime_s: float


def analyse(model, case, w_corr=None, w_ind=None, repair=None, shifts=SHIFTS):
    t0 = time.time()
    dt = model.dt
    first = case.j_sw + min(shifts)
    lb, wit, best = np.inf, np.inf, None
    for s in shifts:
        U = schedule(case, s, repair)
        c, G = reach(model, case.x0, HALF0, U, w_corr, w_ind)
        for k in range(first, case.n):
            vabs = np.abs(c[k + 1, 2:4]) + np.abs(G[k + 1, 2:4]).sum(axis=1)
            lb = finite_min(lb, clearance_lb(c[k, :2], G[k, :2], dt * vabs + CHORD_M, case.feet))
            d, a = witness(c[k, :2], G[k, :2], case.feet)
            if d < wit:
                wit, best = d, (s, *coefficients_to_inputs(a, case.x0, HALF0, case.n, w_corr, w_ind), k)
    verdict = "PROVEN" if lb >= CLEAR_MIN_M else ("UNSAFE-REACHABLE" if wit < CLEAR_MIN_M else "UNKNOWN")
    return Result(verdict, float(lb), float(wit), best, time.time() - t0)


def containment(model, case, w_corr=None, w_ind=None):
    """Fraction of usable grid steps at which the real position lies in the reach set computed with
    the real run's own logged waypoints as the setpoint (tests the disturbance model, not the rule).
    Stops at the first unusable step (wall contact)."""
    c, G = reach(model, case.x0, HALF0, case.u, w_corr, w_ind)
    inside = []
    for k in range(case.n + 1):
        if not case.real_ok[k]:
            break
        inside.append(point_in(Zonotope(c[k, :2], G[k, :2]).vertices_2d(), case.real_p[k]))
    return float(np.mean(inside)) if inside else float("nan"), len(inside)


def point_in(V, p, tol=1e-9):
    if len(V) < 3:
        return False
    e = np.roll(V, -1, axis=0) - V
    cross = e[:, 0] * (p[1] - V[:, 1]) - e[:, 1] * (p[0] - V[:, 0])
    return bool(np.all(cross >= -tol))


# ---------------------------------------------------------------- disturbance bound

def corr_bound(model, loaded, margin=CORR_MARGIN):
    return (1 + margin) * np.abs(mf.all_window_means(model, loaded, WINDOW_S)).max(axis=0)


def heldout_check(loaded, margin=CORR_MARGIN):
    """Fit model and w_corr on runs 0-19; fraction of 6 s windows of runs 20-39 whose mean residual
    exceeds the bound (with and without the margin)."""
    m_tr, _, _ = mf.fit_baseline(range(20))
    tr = mf.all_window_means(m_tr, [loaded[r] for r in range(20)], WINDOW_S)
    te = mf.all_window_means(m_tr, [loaded[r] for r in range(20, 40)], WINDOW_S)
    b = np.abs(tr).max(axis=0)
    out = lambda bb: float(np.mean(np.any(np.abs(te) > bb, axis=1)))  # noqa: E731
    return {"bound_train": b * (1 + margin), "outside_with_margin": out(b * (1 + margin)),
            "outside_no_margin": out(b), "n_test_windows": len(te)}


# ---------------------------------------------------------------- empirical error tube (diagnostic)

def open_loop_errors(model, r, n, stride=mf.STRIDE):
    """|model - real| position error (starts, n+1) of open-loop predictions over n steps, from the
    real state at every usable grid row (all phase offsets), driven by the logged setpoints."""
    active = mf.usable(r)
    bad = np.concatenate([[0], np.cumsum(~active)])
    out = []
    for o in range(stride):
        ks = np.arange(2 * stride + o, len(r["t"]) - n * stride - 1, stride)
        ks = ks[bad[ks + n * stride + 1] - bad[ks - 2 * stride] == 0]
        if len(ks) == 0:
            continue
        X = np.array([mf.state_at(r["p"], k, model.order, stride, model.dt) for k in ks])
        err = [np.zeros(len(ks))]
        for j in range(n):
            X = X @ model.A.T + r["u"][ks + j * stride] @ model.B.T
            err.append(np.linalg.norm(X[:, :2] - r["p"][ks + (j + 1) * stride], axis=1))
        out.append(np.column_stack(err))
    return np.vstack(out) if out else np.zeros((0, n + 1))


def tube_check(model, loaded, n, margin=0.2, quantiles=(0.99, 0.95)):
    """Tubes per step from the open-loop errors of all 40 runs: 'max' = (1 + margin) x the largest
    error (an empirical bound, like W), 'q99'/'q95' = per-step quantiles (statistical, NOT bounds).
    'outside': fraction of the windows of runs 20-39 that leave the tube fitted on runs 0-19."""
    err = {r: open_loop_errors(model, loaded[r], n) for r in loaded}
    tr = np.vstack([err[r] for r in range(20)])
    te = np.vstack([err[r] for r in range(20, 40)])
    al = np.vstack(list(err.values()))
    tubes = {"max": ((1 + margin) * al.max(axis=0), (1 + margin) * tr.max(axis=0))}
    tubes.update({f"q{round(100 * q)}": (np.quantile(al, q, axis=0), np.quantile(tr, q, axis=0)) for q in quantiles})
    return {name: {"tube": t, "outside": float(np.mean(np.any(te > t_tr, axis=1)))}
            for name, (t, t_tr) in tubes.items()} | {"n_test": len(te)}


def analyse_tube(model, case, tube, repair=None, shifts=SHIFTS):
    """Clearance lower bound with the empirical tube: the nominal model trajectory starts at the real
    state at the earliest branch's switch step; between steps k and k+1 the real drone is within
    max(tube_k, tube_k+1) + chord deviation of the model's segment (convexity of the disc tube)."""
    j0 = case.j_sw + min(shifts)
    lb = np.inf
    for s in shifts:
        U = schedule(case, s, repair)[j0:]
        P = simulate(model, case.x_early, U, np.zeros((len(U), 2)))[:, :2]
        for k in range(len(U)):
            r = max(tube[k], tube[k + 1]) + CHORD_M
            seg = P[k:k + 2]
            near = near_feet(seg.min(axis=0), seg.max(axis=0), case.feet, r + 5.0)
            lb = finite_min(lb, min([polygon_distance(seg, F) for F in near], default=r + 5.0) - r)
    return float(lb)


# ---------------------------------------------------------------- entry point

def confusion(say, name, real, flagged):
    viol = real < CLEAR_MIN_M
    say(f"[{name:<9}] flagged {flagged.sum():>2}/{len(real)}: flagged&violated {(flagged & viol).sum()}, "
        f"flagged&safe {(flagged & ~viol).sum()}, PROVEN&violated {(~flagged & viol).sum()}, "
        f"PROVEN&safe {(~flagged & ~viol).sum()}  (real violations {viol.sum()})")


def main(argv=()):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t_start = time.time()
    model = mf.load_or_fit()
    loaded = {r: mf.load_run(r) for r in range(40)}
    w_corr = corr_bound(model, loaded.values())
    ho = heldout_check(loaded)
    n_tube = int(round(AFTER_S / model.dt)) - min(SHIFTS)
    tubes = tube_check(model, loaded, n_tube)
    cases = load_cases()
    lines = []
    say = lambda s="": (print(s, flush=True), lines.append(s))  # noqa: E731
    say(f"Disturbance per step (m): independent w_half = {np.round(model.w_half, 5)}; correlated (constant over "
        f"the window) w_corr = {np.round(w_corr, 5)} = 1.5 x max |{WINDOW_S:.0f} s window mean| over 40 runs.")
    say(f"  held-out (fit runs 0-19, test 20-39, {ho['n_test_windows']} windows): mean residual outside w_corr "
        f"{100 * ho['outside_with_margin']:.2f}% (no margin: {100 * ho['outside_no_margin']:.2f}%).")
    for name in ("max", "q99", "q95"):
        t = tubes[name]["tube"]
        say(f"  tube '{name}' radius (m) at +1/+2/+3/+{n_tube * model.dt:.1f} s: "
            f"{' / '.join(f'{t[min(int(round(x / model.dt)), n_tube)]:.2f}' for x in (1, 2, 3, 99))}; held-out "
            f"windows leaving the train tube: {100 * tubes[name]['outside']:.1f}% of {tubes['n_test']}")
    say(f"Cases: {len(cases)} Follow->Reacquire switches (of the rows in switches.csv; the rest have no 2 s "
        f"before / 4 s after inside the log). Check window: switch-0.29 s .. switch+4.03 s; real = closest "
        f"approach (8 ms log) in the same window. lb = clearance lower bound (m); wit = closest model witness.")
    say()
    say(f"{'run':>3} {'t_sw':>5} {'real':>5} | {'corr: verdict':<16} {'lb':>5} {'wit':>5} | {'ind: verdict':<16} "
        f"{'lb':>5} | {'tube max':>8} {'q99':>5} {'q95':>5} | {'in_corr':>7} {'in_ind':>6}")
    rows = []
    for c in cases:
        rc = analyse(model, c, w_corr=w_corr)
        ri = analyse(model, c, w_ind=model.w_half)
        tl = {name: analyse_tube(model, c, tubes[name]["tube"]) for name in ("max", "q99", "q95")}
        fc, _ = containment(model, c, w_corr=w_corr)
        fi, _ = containment(model, c, w_ind=model.w_half)
        rows.append((c, rc, ri, tl, fc, fi))
        say(f"{c.run:>3} {c.walk_time:>5.1f} {c.real_min:>5.2f} | {rc.verdict:<16} {rc.lb:>5.2f} {rc.wit:>5.2f} | "
            f"{ri.verdict:<16} {ri.lb:>5.2f} | {tl['max']:>8.2f} {tl['q99']:>5.2f} {tl['q95']:>5.2f} | "
            f"{100 * fc:>6.0f}% {100 * fi:>5.0f}%")
    say()
    real = np.array([r[0].real_min for r in rows])
    confusion(say, "corr", real, np.array([r[1].verdict != "PROVEN" for r in rows]))
    confusion(say, "ind", real, np.array([r[2].verdict != "PROVEN" for r in rows]))
    for name in ("max", "q99", "q95"):
        confusion(say, f"tube {name}", real, np.array([r[3][name] < CLEAR_MIN_M for r in rows]))
    for name, j in (("corr", 1), ("ind", 2)):
        say(f"[{name}] UNSAFE-REACHABLE (model witness) {sum(r[j].verdict == 'UNSAFE-REACHABLE' for r in rows)}, "
            f"UNKNOWN {sum(r[j].verdict == 'UNKNOWN' for r in rows)}")
    say(f"Real trajectory inside the set (logged setpoints, until contact): corr {np.mean([r[4] for r in rows]) * 100:.1f}% "
        f"of steps, ind {np.mean([r[5] for r in rows]) * 100:.1f}%")
    say()
    say("Repair on the switches the real baseline violated: Reacquire setpoint filtered (tau) or slew-limited.")
    say("Entries: corr verdict / corr lb / tube-max lb / tube-q95 lb (m).")
    repairs = [None, ("filter", 0.5), ("filter", 1.0), ("filter", 2.0), ("slew", 1.0), ("slew", 3.0)]
    names = ["baseline", "filter 0.5 s", "filter 1 s", "filter 2 s", "slew 1 m/s", "slew 3 m/s"]
    say(f"{'run':>3} {'t_sw':>5} {'real':>5} | " + " | ".join(f"{n:<21}" for n in names))
    for c, *_ in rows:
        if c.real_min >= CLEAR_MIN_M:
            continue
        cells = []
        for rp in repairs:
            r = analyse(model, c, w_corr=w_corr, repair=rp)
            t_max, t_95 = (analyse_tube(model, c, tubes[nm]["tube"], repair=rp) for nm in ("max", "q95"))
            cells.append(f"{r.verdict[:6]:<6} {r.lb:>4.2f} {t_max:>5.2f} {t_95:>4.2f}")
        say(f"{c.run:>3} {c.walk_time:>5.1f} {c.real_min:>5.2f} | " + " | ".join(f"{x:<21}" for x in cells))
    if REPAIR_CSV.exists():
        say(f"Webots repaired runs ({REPAIR_CSV}):")
        with open(REPAIR_CSV) as f:
            for row in csv.DictReader(f):
                say(f"  {row['run']} closest_building_m {row['closest_building_m']} failed {row['failed_parts']}")
    else:
        say(f"No Webots filter runs to compare with: {REPAIR_CSV.relative_to(RESULTS.parent.parent)} does not exist.")
    say(f"Runtime {time.time() - t_start:.0f} s")
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "switch_table.txt").write_text("\n".join(lines) + "\n")
    fig, ax = plt.subplots(figsize=(6.5, 5))
    series = [("correlated disturbance (zonotope)", "#1f6fb2", "o", [r[1].lb for r in rows]),
              ("independent disturbance (zonotope)", "#c0504d", "x", [r[2].lb for r in rows]),
              ("empirical tube, max x1.2", "#2e8b57", "s", [r[3]["max"] for r in rows]),
              ("empirical tube, 95% (not a bound)", "#8e44ad", "^", [r[3]["q95"] for r in rows])]
    for lab, col, mk, y in series:
        ax.scatter(real, y, c=col, marker=mk, s=20, label=lab, alpha=0.8)
    top = max(real.max(), 1.0) + 0.3
    ax.plot([0, top], [0, top], color="0.5", lw=0.8, label="bound = real")
    ax.axhline(CLEAR_MIN_M, color="k", ls="--", lw=0.8)
    ax.axvline(CLEAR_MIN_M, color="k", ls=":", lw=0.8)
    ax.set_xlabel("real closest approach to a building (m), switch -0.3 s .. +4 s")
    ax.set_ylabel("clearance lower bound (m); tube: distance - radius, can be < 0")
    ax.set_title(f"{len(rows)} Follow->Reacquire switches (baseline). Below dashed line = flagged", fontsize=9)
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(RESULTS / "switch_bounds.png", dpi=150)
    return rows


if __name__ == "__main__":
    main(sys.argv[1:])
