"""Grey-box model of the baseline drone: the KNOWN position-hold law plus an identified plant.

The controller (drone/flight_core.py, PositionHold.fly_towards with the follow controller's config)
runs every 8 ms step k:
    push_k  = R^T (kp (u_k - p_k) - kd v_k)          drone (forward, left) frame, yaw held constant
    push_k <- push_k * min(1, 8 / |push_k|)           norm clamp (max_tilt_command)
    tau*_k  = (push_f, s push_l), s = 50/30           (pitch command sign flipped; roll_push_scale)
    tau_k   = tau_{k-1} + clip(tau*_k - tau_{k-1}, -r, r),  r = 2/s x 8 ms   (rate limiter)
Only the plant from tilt command to acceleration is unknown. It is identified as
    l_{k+1} = l_k + alpha (tau_{k-d} - l_k)            first-order lag (time constant dt/alpha), delay d
    a_k     = R G l_k - c v_k + b + e_k                G 2x2 gain, c drag, b bias, e residual
    v_{k+1} = v_k + dt a_k,  p_{k+1} = p_k + dt v_k
with v_k = (p_{k+1} - p_k)/dt and a_k = (v_{k+1} - v_k)/dt from the logged positions. tau_k is
REPLAYED from the logs with the exact law (u = logged waypoint, tau_{-1} = 0 at the first logged
row; the controller only starts flying at that row). The replay uses the same forward-difference
velocity as the model, so model and replay apply the identical law (the real controller uses the
GPS velocity; the difference is a fraction of one step and is absorbed by the plant fit).

Yaw: not in the logs; R uses scene.json's drone_start.yaw (the hold keeps the start heading).
`yaw_check` re-fits with a yaw offset per run and reports the offset that fits best (a check that
the start yaw is right, not used by the model).

Hybrid structure: the clamp and the rate limit make the plant input piecewise affine (modes:
linear / rate-limited up / down per axis, norm-clamped); reach/greybox_reach.py over-approximates
these modes soundly.

Disturbance: e is an acceleration residual (world frame). Per-step e is dominated by the 1e-4 m
log quantisation (/dt^2), so W is defined on means: 'corr' = e constant over the analysis window,
|e_i| <= (1 + margin) x the largest |6 s window mean of e| (as in round 2).

Run: python -m reach.greybox   (identification, held-out prediction error, W; writes
results/reach/greybox_model.txt and greybox.npz)
"""

import json
import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from drone.flight_core import default_control_config
from reach import model_fit as mf

DT = mf.LOG_STEP_S
CFG = default_control_config()
KP, KD = CFG["k_position_p"], CFG["k_position_d"]
MAX_TILT = CFG["max_tilt_command"]
RATE = CFG["tilt_change_per_s"] * DT              # largest change of each tilt command per 8 ms step
SCALE = np.array([1.0, 50 / 30])                  # roll_push_scale of the follow controller
HORIZONS_S = (1.0, 2.0, 3.0, 4.3)
ROUND2_TUBE = (0.20, 1.17, 2.75, 5.34)            # round 2 black-box tube max x 1.2 (switch_table.txt)
WINDOW_S, CORR_MARGIN = 6.0, 0.5
SMOOTH = 12                                       # fit on 96 ms moving means (per-row a is quantisation noise)
RESULTS = Path(__file__).resolve().parent.parent / "results" / "reach"


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])             # body (forward, left) -> world


def start_yaw(run):
    with open(mf.run_dir(run) / "scene.json") as f:
        return float(json.load(f)["drone_start"]["yaw"])


def run_yaw(r):
    """Held heading of a loaded run: r["yaw"] if given (synthetic data), else scene.json's start yaw."""
    return float(r["yaw"]) if "yaw" in r else start_yaw(r["run"])


def wanted_tilt(p, v, u, Rt):
    """tau* (..., 2) from world p, v, u (..., 2): push, norm clamp, roll scale."""
    push = (KP * (u - p) - KD * v) @ Rt.T
    size = np.linalg.norm(push, axis=-1, keepdims=True)
    return push * np.minimum(1.0, MAX_TILT / np.maximum(size, 1e-12)) * SCALE


def control_step(tau_prev, p, v, u, Rt):
    return tau_prev + np.clip(wanted_tilt(p, v, u, Rt) - tau_prev, -RATE, RATE)


def velocities(p):
    """Forward-difference velocity v_k = (p_{k+1} - p_k)/dt (last row repeats)."""
    v = np.diff(p, axis=0) / DT
    return np.vstack([v, v[-1:]])


def replay(r, yaw=None):
    """Tilt command tau_k (n, 2) of every logged row, from the logged positions and waypoints."""
    Rt = rot(run_yaw(r) if yaw is None else yaw).T
    p, u = r["p"], r["u"]
    v = velocities(p)
    tau = np.zeros((len(p), 2))
    prev = np.zeros(2)
    for k in range(len(p)):
        if not np.isnan(u[k]).any() and not np.isnan(p[k]).any():
            prev = control_step(prev, p[k], v[k], u[k], Rt)
        tau[k] = prev
    return tau


def lag(tau, alpha, delay):
    """l_{k+1} = l_k + alpha (tau_{k-delay} - l_k), l_0 = 0."""
    src = np.vstack([np.zeros((delay, 2)), tau[:len(tau) - delay]]) if delay else tau
    n = len(src)
    m = 1 if alpha >= 1 else min(n, int(np.ceil(np.log(1e-12) / np.log(1 - alpha))) + 1)
    kern = alpha * (1 - alpha) ** np.arange(m)          # l_k = sum_j alpha (1-alpha)^(k-1-j) src_j
    out = np.zeros_like(src, dtype=float)
    for i in range(2):
        out[1:, i] = np.convolve(src[:, i], kern)[:n - 1]
    return out


@dataclass
class GreyBox:
    G: np.ndarray                 # 2x2 gain: a_body = G l
    c: float                      # drag (1/s)
    b: np.ndarray                 # world bias acceleration
    alpha: float                  # lag factor per step
    delay: int                    # steps of delay before the lag (0 in the final model, see fit)
    w_corr: np.ndarray = field(default_factory=lambda: np.zeros(2))   # |e_i| bound, constant over the window
    diagnostics: dict = field(default_factory=dict)

    def accel(self, l, v, R, e=0.0):
        return l @ (R @ self.G).T - self.c * v + self.b + e

    def simulate(self, x0, U, R, E=None):
        """Closed-loop nonlinear model from states x0 (m, 8) = [p, v, l, tau_prev] with setpoints
        U (n, 2) (or (n, m, 2)) and constant world acceleration disturbance E (m, 2); returns
        positions (n+1, m, 2). Delay must be 0."""
        assert self.delay == 0
        x0 = np.atleast_2d(x0)
        p, v, l, tau = (x0[:, i:i + 2].copy() for i in (0, 2, 4, 6))
        E = np.zeros_like(p) if E is None else np.atleast_2d(E)
        P = [p.copy()]
        for k in range(len(U)):
            tau = control_step(tau, p, v, U[k], R.T)
            a = self.accel(l, v, R, E)
            l = l + self.alpha * (tau - l)
            p, v = p + DT * v, v + DT * a
            P.append(p.copy())
        return np.array(P)


def first_contact(r):
    """First row with the drone centre within CONTACT_M of a building (len(r) if none)."""
    hit = np.flatnonzero(np.nan_to_num(r["d_o"], nan=np.inf) < mf.CONTACT_M)
    return int(hit[0]) if len(hit) else len(r["t"])


def usable_rows(r):
    """mf.usable AND before the run's first wall contact. After a hit the heading is unknown (the
    logs have no yaw; the yaw hold recovers at <= 0.4 command) and the drone scrapes the wall:
    run 20 at 31.2 s (1.2 s after leaving the wall) holds tilt command (6.4, -8) yet moves at
    0.26 m/s; run 13 5-8 s after a 10 s scrape still leaves window-mean residuals of 0.8 m/s^2.
    A contact already breaks the clearance rule, so the safety question never needs the model
    after it."""
    ok = mf.usable(r)
    ok[first_contact(r):] = False
    return ok


def usable_steps(r):
    """Rows k where a_k = (p_{k+2} - 2 p_{k+1} + p_k)/dt^2 uses usable rows only."""
    ok = usable_rows(r) & ~np.isnan(r["u"]).any(axis=1)
    out = ok.copy()
    out[:-2] &= ok[1:-1] & ok[2:]
    out[-2:] = False
    return out


def design(r, tau, alpha, delay, yaw=None, smooth=1):
    """Regression rows for a_k = R G l_k - c v_k + b: features (n, 2, 7) and targets (n, 2).
    smooth > 1: rows are moving means over `smooth` steps (mask: all of them usable)."""
    R = rot(run_yaw(r) if yaw is None else yaw)
    l = lag(tau, alpha, delay)
    v = velocities(r["p"])
    a = np.vstack([np.diff(v, axis=0) / DT, np.zeros((1, 2))])
    n = len(l)
    F = np.zeros((n, 2, 7))
    for i in range(2):                    # body component i of l -> world via R[:, i]
        for j in range(2):                # G[i, j]: a_body_i += G[i, j] l_j
            F[:, :, 2 * i + j] = R[:, i][None, :] * l[:, j:j + 1]
    F[:, :, 4] = -v
    F[:, 0, 5] = 1.0
    F[:, 1, 6] = 1.0
    m = usable_steps(r)
    if smooth > 1:                        # moving mean over `smooth` rows: same linear model, less noise
        ker = np.ones(smooth) / smooth
        F = np.apply_along_axis(lambda x: np.convolve(x, ker, mode="valid"), 0, F)
        a = np.apply_along_axis(lambda x: np.convolve(x, ker, mode="valid"), 0, a)
        m = np.convolve(m.astype(float), np.ones(smooth), mode="valid") == smooth
    return F[m], a[m], m


def solve(parts):
    F = np.concatenate([p[0] for p in parts]).reshape(-1, 7)
    y = np.concatenate([p[1] for p in parts]).reshape(-1)
    theta, *_ = np.linalg.lstsq(F, y, rcond=None)
    return theta, float(np.sqrt(np.mean((F @ theta - y) ** 2)))


def to_model(theta, alpha, delay):
    return GreyBox(theta[:4].reshape(2, 2), float(theta[4]), theta[5:7].copy(), alpha, delay)


def fit(loaded, taus, runs, alphas=np.linspace(0.05, 1.0, 20), delays=(0,)):
    """Least squares for every (alpha, delay) on the grid; keeps the smallest RMS of the 96 ms
    moving-mean acceleration residual. Delays 0 / 4 / 8 steps were tried on runs 0,2,..,18:
    RMS 0.0823 / 0.0825 / 0.0834 m/s^2, indistinguishable, so the final model uses d = 0."""
    best = None
    grid = []
    for d in delays:
        for al in alphas:
            th, rms = solve([design(loaded[r], taus[r], al, d, smooth=SMOOTH)[:2] for r in runs])
            grid.append((al, d, rms))
            if best is None or rms < best[0]:
                best = (rms, th, al, d)
    m = to_model(best[1], best[2], best[3])
    m.diagnostics.update(rms_accel_smoothed=best[0], grid=grid)
    return m


def accel_residuals(model, r, tau):
    """Per-row acceleration residual e_k (world), NaN where unusable."""
    F, a, m = design(r, tau, model.alpha, model.delay)
    th = np.concatenate([model.G.reshape(-1), [model.c], model.b])
    out = np.full((len(m), 2), np.nan)
    out[m] = a - F @ th
    return out


def window_mean_max(model, loaded, taus, runs, seconds=WINDOW_S):
    n = int(round(seconds / DT))
    return np.abs(np.vstack([mf.window_means(accel_residuals(model, loaded[r], taus[r]), n)
                             for r in runs])).max(axis=0)


def state_from_log(r, tau, model, k):
    """Model state [p, v, l, tau_{k-1}] at row k (l from the replayed commands)."""
    l = lag(tau[:k + 1], model.alpha, model.delay)[k]
    v = velocities(r["p"][:k + 2])[k]
    prev = tau[k - 1] if k > 0 else np.zeros(2)
    return np.concatenate([r["p"][k], v, l, prev])


def prediction_errors(model, r, tau, horizons_s=HORIZONS_S, every=12, rows=None):
    """|model - real| position error (starts, len(horizons)) of the closed-loop model run from the
    real state at every `every`-th usable row with the logged setpoints (no disturbance).
    rows: horizons as row offsets instead of seconds."""
    hs = [int(round(h / DT)) for h in horizons_s] if rows is None else list(rows)
    n = max(hs)
    ok = usable_steps(r)
    bad = np.concatenate([[0], np.cumsum(~ok)])
    ks = np.arange(1, len(ok) - n - 2, every)
    ks = ks[bad[ks + n + 1] - bad[ks] == 0]
    if len(ks) == 0:
        return np.zeros((0, len(hs)))
    l = lag(tau, model.alpha, model.delay)
    v = velocities(r["p"])
    x0 = np.hstack([r["p"][ks], v[ks], l[ks], tau[ks - 1]])
    U = np.stack([r["u"][ks + j] for j in range(n)])
    P = model.simulate(x0, U, rot(run_yaw(r)))
    return np.column_stack([np.linalg.norm(P[h] - r["p"][ks + h], axis=1) for h in hs])


def blackbox_errors(loaded, runs=range(20, 40)):
    """Round 2's black-box open-loop errors at HORIZONS_S on the same rows as the grey-box
    (rows after the first contact masked out), for a like-for-like comparison."""
    from reach import switches as sw
    bb = mf.load_or_fit()
    steps = [int(round(h / bb.dt)) for h in HORIZONS_S]
    out = []
    for r in runs:
        rr = dict(loaded[r])
        rr["mode"] = rr["mode"].copy()
        rr["mode"][first_contact(rr):] = "none"
        e = sw.open_loop_errors(bb, rr, max(steps))
        out.append(e[:, steps])
    return np.vstack(out)


def yaw_check(loaded, runs, offsets_deg=(-10, -5, -2, 0, 2, 5, 10), alpha=None, delay=0):
    """Per run, the yaw offset (deg) whose replay + fit gives the smallest one-step RMS."""
    out = {}
    for r in runs:
        y0 = start_yaw(r)
        rms = []
        for o in offsets_deg:
            y = y0 + math.radians(o)
            rms.append(solve([design(loaded[r], replay(loaded[r], y), alpha, delay, y, SMOOTH)[:2]])[1])
        out[r] = offsets_deg[int(np.argmin(rms))]
    return out


def load_all(runs=range(40)):
    loaded = {r: mf.load_run(r) for r in runs}
    return loaded, {r: replay(loaded[r]) for r in runs}


def identify(loaded, taus, runs=range(40)):
    """Final model on the given runs: (alpha, delay) grid, then W = (1 + margin) x max window mean."""
    m = fit(loaded, taus, runs)
    m.w_corr = (1 + CORR_MARGIN) * window_mean_max(m, loaded, taus, runs)
    return m


def save(model, path=RESULTS / "greybox.npz"):
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez(path, G=model.G, c=model.c, b=model.b, alpha=model.alpha, delay=model.delay, w_corr=model.w_corr)


def load(path=RESULTS / "greybox.npz"):
    d = np.load(path)
    return GreyBox(d["G"], float(d["c"]), d["b"], float(d["alpha"]), int(d["delay"]), d["w_corr"])


def main(argv=()):
    t0 = time.time()
    loaded, taus = load_all()
    lines = []
    say = lambda s="": (print(s, flush=True), lines.append(s))  # noqa: E731
    train, test = range(20), range(20, 40)
    m_tr = identify(loaded, taus, train)
    _, rms_te = solve([design(loaded[r], taus[r], m_tr.alpha, m_tr.delay, smooth=SMOOTH)[:2] for r in test])
    say(f"Grey-box fit on runs 0-19: G = {np.round(m_tr.G, 4).tolist()}, drag c = {m_tr.c:.4f} 1/s, "
        f"bias b = {np.round(m_tr.b, 4).tolist()} m/s^2, lag T = {DT / m_tr.alpha:.3f} s (alpha {m_tr.alpha:.3f})")
    say(f"  acceleration residual RMS (96 ms moving means): train "
        f"{m_tr.diagnostics['rms_accel_smoothed']:.3f}, test (train-fit parameters) {rms_te:.3f} m/s^2")
    err_te = np.vstack([prediction_errors(m_tr, loaded[r], taus[r]) for r in test])
    err_tr = np.vstack([prediction_errors(m_tr, loaded[r], taus[r]) for r in train])
    say(f"Held-out closed-loop prediction error (fit 0-19, test 20-39, {len(err_te)} starts, no disturbance), "
        f"horizons {' / '.join(f'{h:g}' for h in HORIZONS_S)} s:")
    for name, f in (("max x 1.2", lambda e: 1.2 * e.max(axis=0)), ("q99", lambda e: np.quantile(e, 0.99, axis=0)),
                    ("q95", lambda e: np.quantile(e, 0.95, axis=0)), ("median", lambda e: np.median(e, axis=0))):
        say(f"  {name:<9}: {' / '.join(f'{x:.2f}' for x in f(err_te))} m   (train runs: "
            f"{' / '.join(f'{x:.2f}' for x in f(err_tr))})")
    say(f"  round 2 black-box tube max x 1.2 (all runs, its own data mask): {' / '.join(f'{x:.2f}' for x in ROUND2_TUBE)} m")
    bb = blackbox_errors(loaded)
    say(f"  round 2 black-box model on THIS data mask (pre-contact rows; runs 20-39, model fit on all 40): "
        f"max x 1.2 {' / '.join(f'{x:.2f}' for x in 1.2 * bb.max(axis=0))}, q95 "
        f"{' / '.join(f'{x:.2f}' for x in np.quantile(bb, 0.95, axis=0))} m ({len(bb)} starts)")
    wm_te = window_mean_max(m_tr, loaded, taus, test)
    say(f"W (corr): |e| <= {np.round(m_tr.w_corr, 4).tolist()} m/s^2 = 1.5 x max |6 s window mean| (train); "
        f"test max |window mean| {np.round(wm_te, 4).tolist()} -> held-out windows outside: "
        f"{'none' if np.all(wm_te <= m_tr.w_corr) else 'SOME'}")
    n = int(round(WINDOW_S / DT))
    te = np.vstack([mf.window_means(accel_residuals(m_tr, loaded[r], taus[r]), n) for r in test])
    say(f"  fraction of the {len(te)} held-out 6 s windows with |mean e| > W: "
        f"{100 * np.mean(np.any(np.abs(te) > m_tr.w_corr, axis=1)):.3f}% "
        f"(> W/1.5: {100 * np.mean(np.any(np.abs(te) > m_tr.w_corr / 1.5, axis=1)):.3f}%)")
    yc = yaw_check(loaded, range(0, 40, 4), alpha=m_tr.alpha)
    say(f"Yaw check (best yaw offset in deg from scene.json's start yaw, runs 0,4,..,36): {yc}")
    final = identify(loaded, taus, range(40))
    save(final)
    say(f"Final model (all 40 runs): G = {np.round(final.G, 4).tolist()}, c = {final.c:.4f}, "
        f"b = {np.round(final.b, 4).tolist()}, T = {DT / final.alpha:.3f} s, W corr = {np.round(final.w_corr, 4).tolist()}")
    say(f"Runtime {time.time() - t0:.0f} s")
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "greybox_model.txt").write_text("\n".join(lines) + "\n")
    return final


if __name__ == "__main__":
    main(sys.argv[1:])
