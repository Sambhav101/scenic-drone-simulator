"""Fit the linear drone model x_{k+1} = A x_k + B u_k + w_k, w_k in W, from the baseline flight logs.

State (per horizontal axis), built from positions only, since the logs have no velocity or tilt:
    p_k                       position
    v_k = (p_k - p_{k-1})/dt  velocity (backward difference)
    a_k = (v_k - v_{k-1})/dt  acceleration (only for order 3; a stand-in for the tilt state)
x = [px, py, vx, vy] (order 2) or [px, py, vx, vy, ax, ay] (order 3); u = setpoint (x, y).
The model order is chosen from held-out multi-step prediction error (see `compare_orders`).

Because v and a are differences of positions, the only new information in x_{k+1} is
p_{k+1}. Least squares fits one row per axis, in error coordinates so the fit is
translation invariant (the drone settles at the setpoint):
    p_{k+1} - p_k = K [u_k - p_k ; v_k ; a_k]          (K: 2 x 2*order, least squares)
and the v and a rows follow exactly. Hence the residual is one 2-vector e = (ex, ey) per step,
and it enters the state as w = D e with D = [I; I/dt; I/dt^2]. W is the image under D of
the box |ex| <= wx, |ey| <= wy: a 2-generator zonotope in the state space, exact for this
structure (a box in all state coordinates would be much looser).

W IS AN EMPIRICAL ESTIMATE: the largest one-step residual seen in the fitting data, times
(1 + margin). Nothing guarantees the real drone (Webots) stays inside it; a reachability
"proof" with this model is a proof for the model with this W, not for Webots.
The real loop is nonlinear (tilt command clamped to 8 and rate-limited to 2/s,
flight_core.py); W is where that mismatch goes, so it is largest right after setpoint jumps.

Data: per-step logs of the 40 baseline flights (8 ms steps), read-only. Only the steps in
mode follow/reacquire at the follow height are used (not climb/wait, not run 25 after it falls),
and steps where the drone is within CONTACT_M of a building or bouncing off it (up to
AFTER_CONTACT_S later) are dropped: wall contact forces are not control dynamics, and the
analysis only needs the model up to the moment the clearance rule is broken.
`report()` also gives the W that results if contact steps are kept.
"""

import csv
import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

RUNS_DIR = Path("/Users/sambhav/projects/scenic-drone-simulator/results/tracking/baseline/runs")
LOG_STEP_S = 0.008
STRIDE = 12                 # DESIGN CHOICE: model step 12 x 8 ms = 0.096 s, close to the 0.1 s replan period
CONTACT_M = 0.35            # drone centre this close to a wall = touching (Mavic 2 half-width ~0.2 m + slack)
ALTITUDE_BAND_M = (7.0, 9.0)  # only steps flown at the follow height (run 25 falls to the ground and keeps logging)
POST_SWITCH_S = 2.0         # "post-switch window": the 2 s after a Follow->Reacquire switch
W_MARGIN = 0.2              # W = (1 + 20%) x largest residual seen


AFTER_CONTACT_S = 1.0       # the bounce off a wall lasts ~0.5 s (run 25 at 53.1 s); drop 1 s after any contact


def in_band(z):
    return (z >= ALTITUDE_BAND_M[0]) & (z <= ALTITUDE_BAND_M[1])


def usable(r, keep_contact=False):
    """Rows usable for fitting: mode follow/reacquire, at the follow height, and (unless
    keep_contact) not touching a wall nor within AFTER_CONTACT_S after touching one."""
    ok = np.isin(r["mode"], ["follow", "reacquire"]) & in_band(r["z"])
    if not keep_contact:
        contact = np.nan_to_num(r["d_o"], nan=np.inf) < CONTACT_M
        after = int(round(AFTER_CONTACT_S / LOG_STEP_S))
        for k in np.flatnonzero(contact):
            contact[k:k + after + 1] = True
        ok &= ~contact
    return ok


def run_dir(run):
    return RUNS_DIR / f"run_{int(run):03d}"


def _csv_columns(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: [r[k] for r in rows] for k in rows[0]}


def load_run(run):
    """One flight at the 8 ms log rate: dict of numpy arrays plus the scene's boxes."""
    c = _csv_columns(run_dir(run) / "controller.csv")
    t = _csv_columns(run_dir(run) / "trace.csv")
    n = min(len(c["x"]), len(t["drone_x"]))
    num = lambda col: np.array([float(v) if v not in ("", None) else np.nan for v in col[:n]])  # noqa: E731
    with open(run_dir(run) / "scene.json") as f:
        boxes = json.load(f)["obstacles"]
    mode = np.array(c["mode"][:n])
    return {
        "run": int(run), "t": num(c["controller_time"]), "walk": num(c["walk_time"]), "mode": mode,
        "p": np.column_stack([num(c["x"]), num(c["y"])]), "z": num(c["z"]),
        "u": np.column_stack([num(c["waypoint_x"]), num(c["waypoint_y"])]),
        "goal": np.column_stack([num(c["goal_x"]), num(c["goal_y"])]),
        "target": np.column_stack([num(t["person_x"]), num(t["person_y"])]),
        "d_o": num(t["dist_nearest_building"]), "s": num(t["drone_margin"]),
        "boxes": boxes,
    }


def switch_indices(mode):
    return np.where((mode[1:] == "reacquire") & (mode[:-1] == "follow"))[0] + 1


def state_at(p, k, order, stride=STRIDE, dt=None):
    """Model state at 8 ms index k from the 8 ms position log p (uses p[k - j*stride])."""
    dt = stride * LOG_STEP_S if dt is None else dt
    p0, p1 = p[k], p[k - stride]
    v0 = (p0 - p1) / dt
    if order == 2:
        return np.concatenate([p0, v0])
    v1 = (p1 - p[k - 2 * stride]) / dt
    return np.concatenate([p0, v0, (v0 - v1) / dt])


def samples(runs, order, stride=STRIDE, offset=0, keep_contact=False):
    """One-step samples (x_k, u_k, p_{k+1}, flags) from the given runs.

    Steps are taken every `stride` log rows starting at `offset`; every phase offset gives
    different (overlapping in time) samples, all valid.
    """
    X, U, P1, post, run_id, d_min = [], [], [], [], [], []
    dt = stride * LOG_STEP_S
    for run in runs:
        r = run if isinstance(run, dict) else load_run(run)
        sw_t = r["t"][switch_indices(r["mode"])]
        active = usable(r, keep_contact)
        for k in range(2 * stride + offset, len(r["t"]) - stride, stride):
            window = slice(k - 2 * stride, k + stride + 1)
            if not active[window].all() or np.isnan(r["u"][k]).any():
                continue
            X.append(state_at(r["p"], k, order, stride, dt))
            U.append(r["u"][k])
            P1.append(r["p"][k + stride])
            since = r["t"][k] - sw_t
            post.append(bool(np.any((since >= -dt) & (since <= POST_SWITCH_S))))
            run_id.append(r["run"])
            d_min.append(np.nanmin(r["d_o"][window]))
    return {"X": np.array(X), "U": np.array(U), "P1": np.array(P1), "post": np.array(post),
            "run": np.array(run_id), "d_min": np.array(d_min), "dt": dt, "order": order}


def regressors(X, U):
    p = X[:, :2]
    return np.hstack([U - p, X[:, 2:]])


def matrices_from_K(K, order, dt):
    """A, B, D (disturbance input) of the full state from the fitted position row K (2 x 2*order)."""
    n = 2 * order
    I2 = np.eye(2)
    Kp, Kx = -K[:, :2], K[:, 2:]          # dp = K_u (u - p) + Kx [v; a] -> coefficient on p is -K_u
    A = np.zeros((n, n))
    B = np.zeros((n, 2))
    A[0:2, 0:2] = I2 + Kp
    A[0:2, 2:] = Kx
    B[0:2] = K[:, :2]
    # v_{k+1} = (p_{k+1} - p_k)/dt
    A[2:4] = (A[0:2] - np.hstack([I2, np.zeros((2, n - 2))])) / dt
    B[2:4] = B[0:2] / dt
    if order == 3:
        A[4:6] = (A[2:4] - np.hstack([np.zeros((2, 2)), I2, np.zeros((2, n - 4))])) / dt
        B[4:6] = B[2:4] / dt
    D = np.vstack([I2, I2 / dt] + ([I2 / dt ** 2] if order == 3 else []))
    return A, B, D


@dataclass
class LinearModel:
    A: np.ndarray
    B: np.ndarray
    D: np.ndarray               # w = D e
    w_half: np.ndarray          # |e_x| <= w_half[0], |e_y| <= w_half[1]
    dt: float
    order: int
    diagnostics: dict = field(default_factory=dict)

    @property
    def W_generators(self):
        """Generators of W in the state space (centre 0)."""
        return self.D @ np.diag(self.w_half)

    def step(self, x, u, e=None):
        x = self.A @ x + self.B @ u
        return x if e is None else x + self.D @ e


def fit_K(S):
    Phi = regressors(S["X"], S["U"])
    Y = S["P1"] - S["X"][:, :2]
    K, *_ = np.linalg.lstsq(Phi, Y, rcond=None)
    return K.T


def residuals(model, S):
    pred = S["X"] @ model.A[0:2].T + S["U"] @ model.B[0:2].T
    return S["P1"] - pred


def fit(S, margin=W_MARGIN):
    """Least-squares A, B and W = (1 + margin) * max |residual| from a sample set."""
    K = fit_K(S)
    A, B, D = matrices_from_K(K, S["order"], S["dt"])
    model = LinearModel(A, B, D, np.zeros(2), S["dt"], S["order"])
    e = residuals(model, S)
    model.w_half = (1 + margin) * np.abs(e).max(axis=0)
    model.diagnostics = {"n_samples": len(e), "rms_residual": np.sqrt((e ** 2).mean(axis=0)),
                         "max_residual": np.abs(e).max(axis=0), "margin": margin,
                         "eig_abs": np.sort(np.abs(np.linalg.eigvals(A)))[::-1]}
    return model


def residual_series(model, r, offset=0, stride=STRIDE):
    """One-step residuals e_k of `model` on run r along the stride grid starting at `offset`
    (rows k = 2*stride + offset, + stride, ...); NaN where the step is not usable."""
    active = usable(r)
    ks = np.arange(2 * stride + offset, len(r["t"]) - stride, stride)
    bad = np.concatenate([[0], np.cumsum(~active)])
    ok = (bad[ks + stride + 1] - bad[ks - 2 * stride] == 0) & ~np.isnan(r["u"][ks]).any(axis=1)
    p, dt = r["p"], model.dt
    v0, v1 = (p[ks] - p[ks - stride]) / dt, (p[ks - stride] - p[ks - 2 * stride]) / dt
    X = np.hstack([p[ks], v0] + ([(v0 - v1) / dt] if model.order == 3 else []))
    E = p[ks + stride] - X @ model.A[0:2].T - r["u"][ks] @ model.B[0:2].T
    E[~ok] = np.nan
    return E


def window_means(E, n):
    """Mean of every run of n consecutive residual rows of E that contains no NaN."""
    ok = ~np.isnan(E).any(axis=1)
    c = np.vstack([np.zeros(2), np.cumsum(np.where(ok[:, None], E, 0.0), axis=0)])
    cnt = np.concatenate([[0], np.cumsum(ok)])
    i = np.arange(max(len(E) - n + 1, 0))
    full = cnt[i + n] - cnt[i] == n
    return ((c[i + n] - c[i]) / n)[full]


def all_window_means(model, runs, seconds):
    """Window means (all phase offsets, sliding by one model step) over the given loaded runs."""
    n = int(round(seconds / model.dt))
    return np.vstack([window_means(residual_series(model, r, o), n) for r in runs for o in range(STRIDE)])


def fraction_outside(model, S, mask=None):
    e = np.abs(residuals(model, S))
    if mask is not None:
        e = e[mask]
    return float(np.mean(np.any(e > model.w_half, axis=1))) if len(e) else float("nan")


def multistep_error(model, runs, horizon_s=2.0, every=25, keep_contact=False):
    """Open-loop model prediction from logged states with logged setpoints, vs the real positions.

    Returns (rms, max) of the position error at the horizon, over all start points.
    """
    stride = int(round(model.dt / LOG_STEP_S))
    steps = int(round(horizon_s / model.dt))
    errs = []
    for run in runs:
        r = run if isinstance(run, dict) else load_run(run)
        active = usable(r, keep_contact)
        for k0 in range(2 * stride, len(r["t"]) - steps * stride - 1, every):
            span = slice(k0 - 2 * stride, k0 + steps * stride + 1)
            if not active[span].all():
                continue
            x = state_at(r["p"], k0, model.order, stride, model.dt)
            for j in range(steps):
                x = model.step(x, r["u"][k0 + j * stride])
            errs.append(np.linalg.norm(x[:2] - r["p"][k0 + steps * stride]))
    errs = np.array(errs)
    return float(np.sqrt((errs ** 2).mean())), float(errs.max()), len(errs)


def chord_deviation(runs, stride=STRIDE, keep_contact=False):
    """Largest distance of an 8 ms position from the straight chord between consecutive model steps.

    Used to bound the motion between steps (reach/corner.py bloats each set by it).
    """
    worst = 0.0
    for run in runs:
        r = run if isinstance(run, dict) else load_run(run)
        active = usable(r, keep_contact)
        p = r["p"]
        for k in range(0, len(p) - stride, stride):
            if not active[k:k + stride + 1].all():
                continue
            a, b = p[k], p[k + stride]
            lam = np.linspace(0, 1, stride + 1)[:, None]
            worst = max(worst, float(np.linalg.norm(p[k:k + stride + 1] - (a + lam * (b - a)), axis=1).max()))
    return worst


def fit_baseline(runs=range(40), order=3, margin=W_MARGIN, all_phases=True):
    """A, B, W fitted on the given runs (all phase offsets of the 12-row stride)."""
    loaded = [load_run(r) for r in runs]
    offsets = range(STRIDE) if all_phases else [0]
    parts = [samples(loaded, order, offset=o) for o in offsets]
    S = {k: np.concatenate([p[k] for p in parts]) for k in ("X", "U", "P1", "post", "run", "d_min")}
    S.update(dt=parts[0]["dt"], order=order)
    model = fit(S, margin)
    model.diagnostics["post_switch_samples"] = int(S["post"].sum())
    model.diagnostics["max_residual_post_switch"] = np.abs(residuals(model, S)[S["post"]]).max(axis=0) \
        if S["post"].any() else None
    return model, S, loaded


def load_or_fit(path=Path(__file__).resolve().parent.parent / "results" / "reach" / "model.npz", refit=False):
    """The final model (order 3, all 40 runs), cached in results/reach/model.npz."""
    if path.exists() and not refit:
        d = np.load(path)
        return LinearModel(d["A"], d["B"], d["D"], d["w_half"], float(d["dt"]), int(d["order"]))
    model, _, _ = fit_baseline(range(40), order=3)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez(path, A=model.A, B=model.B, D=model.D, w_half=model.w_half, dt=model.dt, order=model.order)
    return model


def _subset(S, mask):
    out = {k: S[k][mask] for k in ("X", "U", "P1", "post", "run", "d_min")}
    out.update(dt=S["dt"], order=S["order"])
    return out


def report(order_choices=(2, 3), train=range(20), test=range(20, 40)):
    """Every diagnostic the write-up needs, as a dict (also printed by `python -m reach.model_fit`)."""
    loaded = {r: load_run(r) for r in range(40)}
    out = {}
    for order in order_choices:
        S_tr = samples([loaded[r] for r in train], order)
        S_te = samples([loaded[r] for r in test], order)
        S_all = {k: np.concatenate([S_tr[k], S_te[k]]) for k in ("X", "U", "P1", "post", "run", "d_min")}
        S_all.update(dt=S_tr["dt"], order=order)
        m = fit(S_tr)
        m_quiet = fit(_subset(S_tr, ~S_tr["post"]))      # W from non-switch data only
        e_te = residuals(m, S_te)
        out[f"order{order}"] = {
            "train_rms": m.diagnostics["rms_residual"], "train_max": m.diagnostics["max_residual"],
            "test_rms": np.sqrt((e_te ** 2).mean(axis=0)), "test_max": np.abs(e_te).max(axis=0),
            "test_outside_W(train fit)": fraction_outside(m, S_te),
            "test_post_switch_outside_W(train fit)": fraction_outside(m, S_te, S_te["post"]),
            "W_half_quiet(train, no post-switch)": m_quiet.w_half,
            "post_switch_outside_quietW(all runs)": fraction_outside(m_quiet, S_all, S_all["post"]),
            "test_multistep_1s(rms,max,n)": multistep_error(m, [loaded[r] for r in test], 1.0),
            "test_multistep_2s(rms,max,n)": multistep_error(m, [loaded[r] for r in test], 2.0),
            "n_test": len(e_te), "n_test_post_switch": int(S_te["post"].sum()),
        }
    final, S, _ = fit_baseline(range(40), order=3)
    out["final(order3, all 40 runs, all phases)"] = {
        "A": final.A, "B": final.B, "w_half": final.w_half, **final.diagnostics}
    with_contact = fit(samples(list(loaded.values()), 3, keep_contact=True))
    out["w_half_if_contact_steps_kept"] = with_contact.w_half
    out["chord_deviation_m"] = chord_deviation(loaded.values())
    zs = np.concatenate([r["z"][np.isin(r["mode"], ["follow", "reacquire"])] for r in loaded.values()])
    out["altitude_range_m"] = (float(np.nanmin(zs)), float(np.nanmax(zs)))
    return out


if __name__ == "__main__":
    import pprint
    np.set_printoptions(precision=4, suppress=True)
    pprint.pprint(report(), width=120)
