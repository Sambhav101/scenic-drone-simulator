"""Grey-box model (reach/greybox.py) and its sound set propagation (reach/greybox_reach.py)."""

import numpy as np

from reach import greybox as gb
from reach import greybox_reach as gr

YAW = 0.7


def true_model():
    return gb.GreyBox(np.array([[0.32, 0.0], [0.0, 0.19]]), 0.68, np.zeros(2), 0.5, 0)


def setpoints(n=1500, seed=0):
    """Piecewise-constant setpoints with jumps of several metres (clamp and rate limit active)."""
    rng = np.random.default_rng(seed)
    return np.repeat(rng.uniform(-6, 6, size=(n // 250, 2)), 250, axis=0)


def synthetic_run(model, U, e=np.zeros(2)):
    x0 = np.zeros(8)
    P = model.simulate(x0, U, gb.rot(YAW), e)[:, 0]
    n = len(P)
    return {"run": -1, "yaw": YAW, "t": gb.DT * np.arange(n), "mode": np.array(["follow"] * n),
            "z": np.full(n, 8.0), "d_o": np.full(n, 10.0), "p": P,
            "u": np.vstack([U, U[-1:]])}


def test_replay_and_fit_recover_the_plant():
    m = true_model()
    r = synthetic_run(m, setpoints())
    tau = gb.replay(r)
    assert np.abs(tau).max() > 4                      # the run reaches large tilts
    rate = np.abs(np.diff(tau, axis=0)).max()
    assert rate <= gb.RATE + 1e-12
    fit = gb.fit({0: r}, {0: tau}, [0], alphas=np.array([0.25, 0.5, 0.75]))
    assert fit.alpha == 0.5
    assert np.allclose(fit.G, m.G, atol=2e-3) and abs(fit.c - m.c) < 2e-3


def test_closed_loop_prediction_is_exact_on_model_data():
    m = true_model()
    r = synthetic_run(m, setpoints())
    e = gb.prediction_errors(m, r, gb.replay(r), horizons_s=(0.5, 1.0))
    assert len(e) > 0 and e.max() < 1e-6


def test_clip_relaxation_is_sound():
    rng = np.random.default_rng(0)
    for _ in range(500):
        lo, hi = np.sort(rng.normal(0, 0.05, 2))
        lam, mu, beta = gr.clip_relax(lo, hi, gb.RATE)
        d = np.linspace(lo, hi, 50)
        assert np.all(np.abs(np.clip(d, -gb.RATE, gb.RATE) - lam * d - mu) <= beta + 1e-12)


def test_clamp_relaxation_is_sound():
    rng = np.random.default_rng(1)
    for _ in range(500):
        c = rng.normal(0, 8, 2)
        rad = np.abs(rng.normal(0, 2, 2))
        J, f0, beta = gr.clamp_relax(c, rad)
        x = c + rad * rng.uniform(-1, 1, size=(200, 2))
        sat = x * np.minimum(1, gb.MAX_TILT / np.linalg.norm(x, axis=1))[:, None]
        assert np.all(np.abs(sat - f0 - (x - c) @ J.T) <= beta + 1e-9)


def toy_case(n=600, j_sw=150):
    U = np.vstack([np.zeros((j_sw, 2)), np.tile([6.0, -4.0], (n - j_sw, 1))])
    x0 = np.array([0.0, 0.0, 0.3, -0.2, 0.5, -0.5, 0.6, -0.6])
    feet = [np.array([[3.0, 1.0], [5.0, 1.0], [5.0, 3.0], [3.0, 3.0]])]
    return gr.Case(0, 0.0, feet, gb.rot(YAW), x0, U, np.tile([6.0, -4.0], (n, 1)), np.arange(n) >= j_sw, j_sw,
                   np.zeros((n + 1, 2)), 9.0, n + 1, x0)


def test_sampled_model_trajectories_stay_inside_the_sets():
    m = true_model()
    case = toy_case()
    for w in (np.zeros(2), np.array([0.1, 0.1])):
        assert gr.soundness(m, case, w, n=32) == 1.0


def test_lower_bound_is_below_sampled_trajectories():
    m = true_model()
    case = toy_case()
    res = gr.analyse(m, case, np.array([0.1, 0.1]), shifts=(-12, 0, 12), n_samples=16)
    assert res.lb <= res.wit + 1e-9
    assert res.verdict in ("PROVEN", "UNSAFE-REACHABLE", "UNKNOWN")
