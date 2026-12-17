"""Pure helpers of reach/lead.py (pursuit-lead reachability)."""

import numpy as np

from reach import greybox as gb
from reach import greybox_reach as gr
from reach import lead as ld
from reach import model_fit as mf


def test_stretch_starts_fit_inside_each_stretch():
    ok = np.zeros(40, dtype=bool)
    ok[2:20] = True                     # rows 2..19: starts 2, 7, 12 (start + 5 <= 19 -> start <= 14)
    ok[25:30] = True                    # 5 rows: too short for length 5 (needs 6 rows)
    assert ld.stretch_starts(ok, 5, 5).tolist() == [2, 7, 12]
    assert ld.stretch_starts(np.ones(6, bool), 10, 5).tolist() == [0]
    assert ld.stretch_starts(np.zeros(6, bool), 1, 1).tolist() == []


def test_dh_upper_is_the_farthest_point_of_the_zonotope():
    c, G = np.array([1.0, 0.0]), np.array([[1.0, 0.5], [0.0, 1.0]])
    target = np.array([-3.0, 2.0])
    pts = c + np.random.default_rng(0).uniform(-1, 1, (5000, 2)) @ G.T
    far = np.linalg.norm(pts - target, axis=1).max()
    ub = ld.dh_upper(c, G, target)
    assert ub >= far - 1e-12 and ub - far < 0.05
    assert np.isclose(ld.dh_upper(c, np.zeros((2, 0)), target), np.linalg.norm(c - target))


def test_proven_horizon():
    assert ld.proven_horizon_s([1, 2, 3], limit=5, dt=0.5) == 1.0
    assert ld.proven_horizon_s([1, 6, 3], limit=5, dt=0.5) == 0.5


def test_steady_lag_matches_the_model_in_steady_state():
    """Constant-speed setpoint, no clamp or rate limit: the simulated lag behind the setpoint is
    (kd + c/G)/kp x v along a body axis."""
    m = gb.GreyBox(np.diag([0.32, 0.32 / gb.SCALE[1]]), 0.68, np.zeros(2), 0.4, 0)
    v, n = 0.2, 20000
    U = np.column_stack([v * gb.DT * np.arange(n), np.zeros(n)])
    P = m.simulate(np.zeros(8), U, gb.rot(0.0))[:, 0]
    lag = U[-1, 0] - P[-2, 0]                  # P[k] is the position at setpoint row k
    assert np.isclose(lag, ld.steady_lag_s(gb.KP, gb.KD, 0.68, 0.32) * v, rtol=1e-3)


def test_runs_dir_restores():
    old = mf.RUNS_DIR
    with ld.runs_dir("/nowhere"):
        assert str(mf.run_dir(1)) == "/nowhere/run_001"
    assert mf.RUNS_DIR == old


def test_window_reach_contains_model_trajectories():
    """Sound bound: concrete nonlinear-model trajectories (initial box corners, e box corners) never
    exceed the d_h upper bound."""
    m = gb.GreyBox(np.diag([0.32, 0.19]), 0.68, np.zeros(2), 0.4, 0)
    n = 400
    t = gb.DT * np.arange(n + 1)
    T = np.column_stack([1.2 * t + 6, 0.3 * np.sin(t)])
    U = T[:-1] - [6.0, 0.0]
    x0 = np.zeros(8)
    w = np.array([0.1, 0.1])
    R = gb.rot(0.3)
    ub, _ = ld.window_reach(m, R, x0, U, T, w)
    rng = np.random.default_rng(1)
    s = rng.choice([-1.0, 1.0], size=(32, 10))
    half = np.concatenate([gr.HALF0, w])
    X = np.concatenate([x0, np.zeros(2)]) + s * half
    P = m.simulate(X[:, :8], U, R, X[:, 8:])
    d = np.linalg.norm(P - T[:, None, :], axis=2).max(axis=1)
    assert np.all(d <= ub + 1e-9)
    assert ub.max() < 15


def test_run_ids_count_the_run_folders_of_the_current_batch(tmp_path):
    for n in range(3):
        (tmp_path / f"run_{n:03d}").mkdir()
    (tmp_path / "notes").mkdir()
    with ld.runs_dir(tmp_path):
        assert list(ld.run_ids()) == [0, 1, 2]
