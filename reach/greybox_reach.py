"""Safety-only reachability around every Follow->Reacquire switch with the GREY-BOX model.

Question (as reach/switches.py): after the switch, does the drone keep >= 0.5 m from every building?

Model: reach/greybox.py at the 8 ms controller step. State (10) = [p (2, world), v (2, world),
l (2, lagged tilt), tau_prev (2, last tilt command), e (2, world acceleration disturbance, constant
over the window)]. Per step, with the setpoint u_k a given time function (same schedule as
switches.py: logged waypoint in Follow, logged goal in Reacquire, switch moved by -3..+3 x 96 ms):
    push = R^T (kp (u - p) - kd v)                           affine
    sat  = push * min(1, 8/|push|)                           NONLINEAR (norm clamp)
    tau  = tau_prev + clip(SCALE sat - tau_prev, -r, r)      NONLINEAR (rate limiter)
    a    = R G l - c v + b + e;  l+ = l + alpha (tau - l);  v+ = v + dt a;  p+ = p + dt v

SOUND SET PROPAGATION (zonotopes, generators shared by all state components):
  * Affine parts are exact.
  * Norm clamp (clamp_relax, on the interval hull of push): inside the disc -> identity (exact);
    outside -> first-order Taylor with a Lagrange remainder box; straddling -> identity plus a
    box of half-width max|push| - 8 (2 fresh generators in the last two cases).
  * Rate limiter, per axis: y = clip(d, -r, r) on d in [lo, hi] (interval hull of d). Fully inside
    one linear piece -> exact (identity, or the constant -r / +r: the drone is rate-limited for
    every state in the set). Straddling a corner -> DeepZ-style relaxation: y = lam d + mu + beta eps,
    lam = chord slope, mu and beta from the extreme errors at the breakpoints (1 fresh generator).
  * Girard order reduction (keep 60 generators) when the count exceeds 90: over-approximation.
  These are the mode partition (linear / rate-limited up / down / clamped) handled per step without
  splitting: one set per switch-time branch, modes merged by the relaxation.
  Soundness is tested (tests/test_reach_greybox.py and `soundness` below): concrete trajectories of
  the nonlinear model (sampled initial states and disturbances) stay inside the sets.

Clearance lower bound per step: exact distance from the position zonotope bloated by dt x max|v|
(the straight move to the next step) to each building footprint. Verdict: PROVEN (for the model)
if >= 0.5 m on every step of every branch from the earliest switch to switch + 4.03 s;
UNSAFE-REACHABLE if a sampled concrete model trajectory comes < 0.5 m; else UNKNOWN.

Initial set: the real state 2 s before the logged switch (p, forward-difference v, replayed l and
tau) +- (0.02 m, 0.05 m/s, 0.05, 0.05) per axis, and e in the W box. Cases whose window starts
after the run's first wall contact are excluded (heading unknown, see greybox.usable_rows).

Run: python -m reach.greybox_reach   (~10 min; writes results/reach/greybox_table.txt and
greybox_bounds.png)
"""

import csv
import sys
import time
from dataclasses import dataclass

import numpy as np

from drone.geometry import footprint_corners
from reach import greybox as gb
from reach import model_fit as mf
from reach import switches as sw
from reach.zonotope import Zonotope, polygon_distance

DT = gb.DT
CLEAR_MIN_M = sw.CLEAR_MIN_M
BEFORE_ROWS = 250                                   # initial set 2.0 s before the switch
AFTER_ROWS = 504                                    # horizon 4.03 s after it (as in reach/switches.py)
SHIFTS = tuple(12 * s for s in range(-3, 4))        # switch-time branches in rows (+-0.288 s)
HALF0 = np.array([0.02, 0.02, 0.05, 0.05, 0.05, 0.05, 0.05, 0.05])
MAX_GEN, KEEP_GEN = 90, 60
N_SAMPLES = 64
RESULTS = gb.RESULTS
REPAIRS = [None, ("filter", 0.5), ("filter", 1.0), ("filter", 2.0), ("slew", 1.0), ("slew", 2.0), ("slew", 3.0)]
REPAIR_NAMES = ["baseline", "filter 0.5s", "filter 1s", "filter 2s", "slew 1m/s", "slew 2m/s", "slew 3m/s"]


def finite_min(current, value):
    """min() that refuses NaN: a NaN bound must not turn into a PROVEN verdict."""
    assert np.isfinite(value), "non-finite clearance bound"
    return min(current, value)


@dataclass
class Case:
    run: int
    walk_time: float
    feet: list
    R: np.ndarray               # body -> world rotation (start yaw)
    x0: np.ndarray              # real 8-state [p, v, l, tau_prev] at the first row
    u: np.ndarray               # (N, 2) logged waypoint per row
    goal: np.ndarray            # (N, 2) logged goal per row
    reacq: np.ndarray           # (N,) real mode is Reacquire
    j_sw: int                   # row of the logged switch
    real_p: np.ndarray          # (N+1, 2) real positions
    real_min: float             # real closest approach, switch - 0.288 s .. switch + 4.03 s
    contact_row: int            # first contact row relative to the case start (>= N+1: none)
    x_early: np.ndarray         # real 8-state at the earliest branch's switch row (tube analysis)

    @property
    def n(self):
        return len(self.u)


def load_case(r, tau, model, k_sw, walk_time, before_rows=BEFORE_ROWS):
    k0 = k_sw - before_rows
    n = before_rows + AFTER_ROWS
    if k0 < 2 or k0 + n + 1 >= len(r["t"]):
        return None, "log too short"
    if gb.first_contact(r) <= k0:
        return None, "after an earlier wall contact"
    idx = k0 + np.arange(n + 1)
    lo = k_sw + min(SHIFTS)
    return Case(r["run"], walk_time, [np.array(footprint_corners(b)) for b in r["boxes"]],
                gb.rot(gb.start_yaw(r["run"])), gb.state_from_log(r, tau, model, k0), r["u"][idx[:-1]],
                r["goal"][idx[:-1]], r["mode"][idx[:-1]] == "reacquire", before_rows, r["p"][idx],
                float(np.nanmin(r["d_o"][lo:idx[-1] + 1])), gb.first_contact(r) - k0,
                gb.state_from_log(r, tau, model, lo)), None


def load_cases(model):
    with open(sw.SWITCHES_CSV) as f:
        rows = list(csv.DictReader(f))
    cases, skipped, runs = [], [], {}
    for row in rows:
        run = int(row["run"].split("_")[1])
        if run not in runs:
            r = mf.load_run(run)
            runs[run] = (r, gb.replay(r))
        r, tau = runs[run]
        s = mf.switch_indices(r["mode"])
        k = s[np.argmin(np.abs(r["walk"][s] - float(row["walk_time_s"])))]
        c, why = load_case(r, tau, model, k, float(row["walk_time_s"]))
        (cases.append(c) if c is not None else skipped.append((run, float(row["walk_time_s"]), why)))
    return cases, skipped


# ---------------------------------------------------------------- sound one-step transformer

def clip_relax(lo, hi, r):
    """Sound affine relaxation of clip(d, -r, r) on d in [lo, hi]: (lam, mu, beta) with
    clip(d) in lam d + mu + [-beta, beta] for every d in [lo, hi]."""
    if hi - lo < 1e-12:
        return 0.0, float(np.clip((lo + hi) / 2, -r, r)), float((hi - lo) / 2)
    lam = (np.clip(hi, -r, r) - np.clip(lo, -r, r)) / (hi - lo)
    pts = np.array([x for x in (lo, hi, -r, r) if lo <= x <= hi])
    err = np.clip(pts, -r, r) - lam * pts
    return float(lam), float((err.max() + err.min()) / 2), float((err.max() - err.min()) / 2)


def clamp_relax(c, rad):
    """Sound affine relaxation of sat(x) = x min(1, M/|x|) (M = 8) on the box c +- rad:
    (J, f0, beta) with sat(x) in f0 + J (x - c) + [-beta, beta]^2 for every x in the box.
      * box inside the disc |x| <= M: identity (exact);
      * box outside the disc (|x| >= nmin > M on it): first-order Taylor at c with Lagrange
        remainder; for f = M x/|x|, |h^T Hess f_i h| <= 6 M |h|^2 / |x|^2, so
        beta = 3 M |rad|^2 / nmin^2 (the box is convex, so the segment c..x stays in it);
      * box straddling the circle: sat(x) = x - (x - sat(x)) and |x - sat(x)| = max(0, |x| - M)
        <= nmax - M, so identity with beta = nmax - M."""
    M = gb.MAX_TILT
    lo, hi = c - rad, c + rad
    nmax = float(np.linalg.norm(np.maximum(np.abs(lo), np.abs(hi))))
    nmin = float(np.linalg.norm(np.maximum(0.0, np.maximum(lo, -hi))))
    if nmax <= M:
        return np.eye(2), c.copy(), 0.0
    if nmin > M:
        r = float(np.linalg.norm(c))
        J = M * (np.eye(2) - np.outer(c, c) / r ** 2) / r
        return J, M * c / r, 3 * M * float(rad @ rad) / nmin ** 2
    return np.eye(2), c.copy(), nmax - M


def step_set(model, R, c, G, u):
    """One controller step of the 10-state zonotope (c, G) with setpoint u; returns (c', G')."""
    Rt = R.T
    p, v, l, tp, e = (slice(i, i + 2) for i in (0, 2, 4, 6, 8))
    # push (affine)
    cpush = Rt @ (gb.KP * (u - c[p]) - gb.KD * c[v])
    Gpush = Rt @ (-gb.KP * G[p] - gb.KD * G[v])
    J, csat, beta = clamp_relax(cpush, np.abs(Gpush).sum(axis=1))
    Gsat = J @ Gpush
    if beta > 0:                                          # clamp possible: 2 fresh generators
        G = np.hstack([G, np.zeros((10, 2))])
        Gsat = np.hstack([Gsat, beta * np.eye(2)])
    # rate limiter on d = SCALE sat - tau_prev, per axis
    cd = gb.SCALE * csat - c[tp]
    Gd = gb.SCALE[:, None] * Gsat - G[tp]
    rd = np.abs(Gd).sum(axis=1)
    ctau, Gtau, extra = np.zeros(2), np.zeros((2, G.shape[1])), []
    for i in range(2):
        lam, mu, beta = clip_relax(cd[i] - rd[i], cd[i] + rd[i], gb.RATE)
        ctau[i] = c[tp][i] + lam * cd[i] + mu
        Gtau[i] = G[tp][i] + lam * Gd[i]
        if beta > 0:
            col = np.zeros(2)
            col[i] = beta
            extra.append(col)
    if extra:
        G = np.hstack([G, np.zeros((10, len(extra)))])
        Gtau = np.hstack([Gtau, np.array(extra).T])
    # plant (affine)
    RG = R @ model.G
    c2, G2 = np.empty(10), np.empty_like(G)
    c2[p], G2[p] = c[p] + DT * c[v], G[p] + DT * G[v]
    c2[v] = c[v] + DT * (RG @ c[l] - model.c * c[v] + model.b + c[e])
    G2[v] = G[v] + DT * (RG @ G[l] - model.c * G[v] + G[e])
    c2[l], G2[l] = c[l] + model.alpha * (ctau - c[l]), G[l] + model.alpha * (Gtau - G[l])
    c2[tp], G2[tp] = ctau, Gtau
    c2[e], G2[e] = c[e], G[e]
    if G2.shape[1] > MAX_GEN:
        Z = Zonotope(c2, G2).reduce(KEEP_GEN / 10)
        return Z.c, Z.G
    return c2, G2


def initial_set(case, w):
    c = np.concatenate([case.x0, np.zeros(2)])
    return c, np.diag(np.concatenate([HALF0, w]))


def reach_branch(model, case, c, G, U, k_from):
    """Propagate from row k_from with setpoints U[k_from:]; yields (row, c, G) after every step."""
    for k in range(k_from, len(U)):
        c, G = step_set(model, case.R, c, G, U[k])
        yield k + 1, c, G


# ---------------------------------------------------------------- clearance

def clearance_lb(c, G, feet):
    """Lower bound on the building distance along the move from this step to the next."""
    vmax = np.abs(c[2:4]) + np.abs(G[2:4]).sum(axis=1)
    P = Zonotope(c[:2], np.hstack([G[:2], np.diag(DT * vmax)])).vertices_2d()
    near = sw.near_feet(P.min(axis=0), P.max(axis=0), feet, 5.0)
    return min([polygon_distance(P, F) for F in near], default=5.0)


def samples(case, w, n, rng):
    """Concrete initial states and disturbances: all 4 corners of the e box (with the real x0)
    plus random vertices of the full initial box."""
    a = rng.choice([-1.0, 1.0], size=(n, 10))
    a[:4] = 0
    a[:4, 8:] = [[1, 1], [1, -1], [-1, 1], [-1, -1]]
    half = np.concatenate([HALF0, w])
    X = np.concatenate([case.x0, np.zeros(2)]) + a * half
    return X[:, :8], X[:, 8:]


@dataclass
class Result:
    verdict: str
    lb: float
    wit: float
    runtime_s: float


def schedules(case, shifts, repair=None, routed=False):
    """Setpoint schedule per switch-time branch."""
    return [sw.schedule(case, s, repair, dt=DT, routed=routed) for s in shifts]


def zono_bound(model, case, c, G, schedules, first, stop_below=-np.inf):
    """Sound clearance lower bound (m) of the set (c, G) given at row 0, from row `first` to the end of the
    window, over every setpoint schedule in `schedules` (they must agree before row `first`).
    Returns early, with a value below stop_below, once the bound is below stop_below."""
    for k in range(first):                                                  # shared prefix (Follow, logged waypoints)
        c, G = step_set(model, case.R, c, G, schedules[0][k])
    lb = finite_min(np.inf, clearance_lb(c, G, case.feet))
    for U in schedules:
        assert np.allclose(U[:first], schedules[0][:first])
        for k, ck, Gk in reach_branch(model, case, c, G, U, first):
            if lb < stop_below:
                return lb
            if k < case.n:
                lb = finite_min(lb, clearance_lb(ck, Gk, case.feet))
    return lb


def analyse(model, case, w, repair=None, shifts=SHIFTS, n_samples=N_SAMPLES, seed=0,
            routed=False, zono=True):
    """Zonotope lower bound (skipped if not zono: lb = nan) and closest sampled model trajectory."""
    t0 = time.time()
    first = case.j_sw + min(shifts)
    rng = np.random.default_rng(seed)
    X0, E = samples(case, w, n_samples, rng)
    branches = schedules(case, shifts, repair, routed)
    lb = zono_bound(model, case, *initial_set(case, w), branches, first) if zono else np.nan
    wit = np.inf
    for U in branches:
        P = model.simulate(X0, U, case.R, E)                 # (N+1, n_samples, 2)
        for F in case.feet:
            wit = min(wit, float(sw.points_polygon_distance(P[first:].reshape(-1, 2), F).min()))
    verdict = "PROVEN" if lb >= CLEAR_MIN_M else ("UNSAFE-REACHABLE" if wit < CLEAR_MIN_M else "UNKNOWN")
    return Result(verdict, float(lb), float(wit), time.time() - t0)


def containment(model, case, w):
    """Fraction of rows (until the first contact) where the real position is in the set computed with
    the real run's own logged waypoints."""
    c, G = initial_set(case, w)
    inside = [True]
    for k, ck, Gk in reach_branch(model, case, c, G, case.u, 0):
        if k >= case.contact_row:
            break
        inside.append(sw.point_in(Zonotope(ck[:2], Gk[:2]).vertices_2d(), case.real_p[k], tol=1e-7))
    return float(np.mean(inside))


def soundness(model, case, w, n=64, seed=1, shift=0):
    """Fraction of (sample, row) pairs where a concrete nonlinear-model trajectory is inside the
    position set (must be 1.0)."""
    rng = np.random.default_rng(seed)
    X0, E = samples(case, w, n, rng)
    a = rng.uniform(-1, 1, size=(n, 10))                     # interior points too
    half = np.concatenate([HALF0, w])
    X0 = np.vstack([X0, case.x0 + a[:, :8] * HALF0])
    E = np.vstack([E, a[:, 8:] * half[8:]])
    U = sw.schedule(case, shift, None, dt=DT)
    P = model.simulate(X0, U, case.R, E)
    c, G = initial_set(case, w)
    ok = []
    for k, ck, Gk in reach_branch(model, case, c, G, U, 0):
        V = Zonotope(ck[:2], Gk[:2]).vertices_2d()
        ok.extend(sw.point_in(V, q, tol=1e-7) for q in P[k])
    return float(np.mean(ok))


# ---------------------------------------------------------------- empirical error tube (not a proof)

def tube_fit(model, loaded, taus, n, margin=0.2):
    """Per-row tube radius (n+1,) = (1 + margin) x the largest closed-loop prediction error of the
    grey-box (no disturbance) over all starts of all runs; plus the held-out check: fraction of the
    starts of runs 20-39 leaving the tube built from runs 0-19 (the model is the all-run fit)."""
    err = {r: model_err for r, model_err in
           ((r, gb.prediction_errors(model, loaded[r], taus[r], rows=range(n + 1))) for r in loaded)}
    tr = np.vstack([err[r] for r in range(20)])
    te = np.vstack([err[r] for r in range(20, 40)])
    al = np.vstack(list(err.values()))
    return (1 + margin) * al.max(axis=0), float(np.mean(np.any(te > (1 + margin) * tr.max(axis=0), axis=1))), len(te)


def analyse_tube(model, case, tube, repair=None, shifts=SHIFTS, routed=False):
    """Clearance lower bound with the empirical tube: nominal grey-box trajectory (e = 0) from the
    real state at the earliest branch's switch row, minus the tube radius, per row and branch."""
    j0 = case.j_sw + min(shifts)
    lb = np.inf
    for s in shifts:
        U = sw.schedule(case, s, repair, dt=DT, routed=routed)[j0:]
        P = model.simulate(case.x_early[None], U, case.R)[:, 0]
        d = np.min([sw.points_polygon_distance(P, F) for F in case.feet], axis=0)
        lb = finite_min(lb, float(np.min(d - tube[:len(P)])))
    return lb


# ---------------------------------------------------------------- entry point

def main(argv=()):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t_start = time.time()
    model = gb.load() if (RESULTS / "greybox.npz").exists() else gb.main()
    w = model.w_corr
    cases, skipped = load_cases(model)
    lines = []
    say = lambda s="": (print(s, flush=True), lines.append(s))  # noqa: E731
    say(f"Grey-box model: G = {np.round(model.G, 4).tolist()}, c = {model.c:.4f} 1/s, T = {DT / model.alpha:.3f} s; "
        f"W corr = |e| <= {np.round(w, 4).tolist()} m/s^2 (constant over the window).")
    say(f"Cases: {len(cases)} analysable Follow->Reacquire switches; skipped {len(skipped)}: "
        + "; ".join(f"run {r} {t:.1f} s ({why})" for r, t, why in skipped))
    loaded, taus = gb.load_all()
    n_tube = AFTER_ROWS - min(SHIFTS)
    tube, tube_out, tube_n = tube_fit(model, loaded, taus, n_tube)
    say(f"Empirical tube (grey-box closed-loop prediction error, max x 1.2, all runs) at +1/+2/+3/+4.32 s: "
        f"{' / '.join(f'{tube[min(int(round(x / DT)), n_tube)]:.2f}' for x in (1, 2, 3, 99))} m; starts "
        f"leaving the train tube: {100 * tube_out:.2f}% of {tube_n}")
    sound = np.mean([soundness(model, c, w, n=32, shift=s) for c in cases[::6] for s in (-36, 36)])
    say(f"Soundness check ({len(cases[::6])} cases x 2 branches, 64 concrete model trajectories each, every row): "
        f"inside the sets {100 * sound:.2f}%")
    say("Columns: lb = sound zonotope clearance lower bound (m) over switch-0.29 s .. +4.03 s, 7 switch-time branches, "
        "with W / with e = 0; wit = closest of 64 sampled concrete model trajectories with W (an inner estimate, "
        "not a bound); tube = nominal grey-box path - empirical tube (not a proof); in = real path inside the W set.")
    say("Schedule 'goal': Reacquire setpoint = logged goal (as in reach/switches.py). 'routed': = logged Reacquire waypoint.")
    rows = {}
    for kind in ("goal", "routed"):
        routed = kind == "routed"
        say()
        say(f"== schedule '{kind}'")
        say(f"{'run':>3} {'t_sw':>5} {'real':>5} | {'W: verdict':<16} {'lb':>5} {'wit':>5} | {'e=0: verdict':<16} "
            f"{'lb':>5} | {'tube':>5}" + (f" | {'in':>4}" if not routed else ""))
        out = []
        for c in cases:
            rw = analyse(model, c, w, routed=routed)
            r0 = analyse(model, c, np.zeros(2), n_samples=8, routed=routed)
            tl = analyse_tube(model, c, tube, routed=routed)
            fin = containment(model, c, w) if not routed else np.nan
            out.append((c, rw, r0, fin, tl))
            say(f"{c.run:>3} {c.walk_time:>5.1f} {c.real_min:>5.2f} | {rw.verdict:<16} {rw.lb:>5.2f} {rw.wit:>5.2f} | "
                f"{r0.verdict:<16} {r0.lb:>5.2f} | {tl:>5.2f}" + (f" | {100 * fin:>3.0f}%" if not routed else ""))
        rows[kind] = out
        real = np.array([r[0].real_min for r in out])
        say()
        sw.confusion(say, "zono W", real, np.array([r[1].verdict != "PROVEN" for r in out]))
        sw.confusion(say, "zono e=0", real, np.array([r[2].verdict != "PROVEN" for r in out]))
        sw.confusion(say, "wit<0.5", real, np.array([r[1].wit < CLEAR_MIN_M for r in out]))
        sw.confusion(say, "tube max", real, np.array([r[4] < CLEAR_MIN_M for r in out]))
        say(f"[zono W] UNSAFE-REACHABLE {sum(r[1].verdict == 'UNSAFE-REACHABLE' for r in out)}, "
            f"UNKNOWN {sum(r[1].verdict == 'UNKNOWN' for r in out)}"
            + (f"; real path inside the W set at {100 * np.nanmean([r[3] for r in out]):.1f}% of rows "
               f"(min over cases {100 * np.nanmin([r[3] for r in out]):.1f}%)" if not routed else ""))
    say()
    say("Repair on the switches the real baseline violated (Reacquire setpoint filtered or slew-limited). "
        "Entries: e=0 zonotope verdict and lb / wit (W) / tube lb, m. (The W zonotope gives lb = 0 for all of them.)")
    for kind in ("goal", "routed"):
        say(f"== schedule '{kind}'")
        say(f"{'run':>3} {'t_sw':>5} {'real':>5} | " + " | ".join(f"{n:<22}" for n in REPAIR_NAMES))
        for c, *_ in rows[kind]:
            if c.real_min >= CLEAR_MIN_M:
                continue
            cells = []
            for rp in REPAIRS:
                b = analyse(model, c, np.zeros(2), repair=rp, n_samples=4, routed=kind == "routed")
                a = analyse(model, c, w, repair=rp, n_samples=32, routed=kind == "routed", zono=False)
                t = analyse_tube(model, c, tube, repair=rp, routed=kind == "routed")
                cells.append(f"{b.verdict[:6]:<6} {b.lb:>4.2f} {a.wit:>4.2f} {t:>5.2f}")
            say(f"{c.run:>3} {c.walk_time:>5.1f} {c.real_min:>5.2f} | " + " | ".join(f"{x:<22}" for x in cells))
    say(f"Runtime {time.time() - t_start:.0f} s")
    (RESULTS / "greybox_table.txt").write_text("\n".join(lines) + "\n")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.8), sharey=True)
    for ax, kind in zip(axes, ("goal", "routed")):
        out = rows[kind]
        real = np.array([r[0].real_min for r in out])
        ax.scatter(real, [r[1].lb for r in out], c="#1f6fb2", marker="o", s=22, label="sound zonotope, W")
        ax.scatter(real, [r[2].lb for r in out], c="#2e8b57", marker="x", s=22, label="sound zonotope, e = 0")
        ax.scatter(real, [r[1].wit for r in out], c="#c0504d", marker="^", s=18,
                   label="closest sampled model trajectory, W (not a bound)")
        ax.scatter(real, [r[4] for r in out], c="#8e44ad", marker="s", s=18, label="empirical tube max x1.2 (not a proof)")
        top = max(real.max(), 1.0) + 0.3
        ax.plot([0, top], [0, top], color="0.5", lw=0.8, label="bound = real")
        ax.axhline(CLEAR_MIN_M, color="k", ls="--", lw=0.8)
        ax.axvline(CLEAR_MIN_M, color="k", ls=":", lw=0.8)
        ax.set_xlabel("real closest approach to a building (m), switch -0.3 s .. +4 s")
        ax.set_title(f"{len(out)} switches, grey-box, Reacquire setpoint = "
                     f"{'logged goal' if kind == 'goal' else 'logged routed waypoint'}", fontsize=9)
    axes[0].set_ylabel("clearance bound (m); tube: distance - radius, can be < 0")
    axes[0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(RESULTS / "greybox_bounds.png", dpi=150)
    return rows


if __name__ == "__main__":
    main(sys.argv[1:])
