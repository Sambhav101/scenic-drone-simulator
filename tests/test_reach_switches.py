"""reach/switches.py: exact affine reach sets, setpoint schedules, soundness of the clearance bound,
and the residual-window / open-loop-error statistics in reach/model_fit.py."""

import numpy as np

from reach import model_fit as mf
from reach import switches as S
from tests.test_reach_model_fit import synthetic_run

RNG = np.random.default_rng(5)
DT = mf.STRIDE * mf.LOG_STEP_S
K = np.array([[0.004, 0.0, 0.09, 0.0, 0.006, 0.0], [0.0, 0.004, 0.0, 0.09, 0.0, 0.006]])


def toy_model():
    A, B, D = mf.matrices_from_K(K, 3, DT)
    return mf.LinearModel(A, B, D, np.array([1e-3, 1e-3]), DT, 3)


def toy_case(n=30, j_sw=12):
    box = {"name": "b", "centre": [0.0, 5.0, 10.0], "size": [4.0, 4.0, 20.0], "yaw": 0.0}
    u = np.column_stack([np.linspace(0, 3, n), np.zeros(n)])
    goal = np.full((n, 2), np.nan)
    goal[j_sw:] = [5.0, 2.0]
    reacq = np.arange(n) >= j_sw
    x0 = np.array([0.0, 0.0, 0.5, 0.0, 0.0, 0.0])
    return S.Case(0, 0.0, [np.array(S.footprint_corners(box))], x0, u, goal, reacq, j_sw,
                  np.zeros((n + 1, 2)), np.ones(n + 1, bool), 1.0, x0)


def test_reach_set_is_exact_for_the_model():
    m, case = toy_model(), toy_case()
    U = S.schedule(case)
    wc, wi = np.array([2e-4, 3e-4]), np.array([1e-3, 5e-4])
    c, G = S.reach(m, case.x0, S.HALF0, U, w_corr=wc, w_ind=wi)
    for _ in range(5):
        a = RNG.uniform(-1, 1, G.shape[2])
        x0, E = S.coefficients_to_inputs(a, case.x0, S.HALF0, case.n, wc, wi)
        X = S.simulate(m, x0, U, E)
        assert np.allclose(X, c + G @ a, atol=1e-9)


def test_schedule_shifts_and_repairs():
    case = toy_case()
    base = S.schedule(case)
    assert np.allclose(base[:12], case.u[:12]) and np.allclose(base[12:], [5.0, 2.0])
    early = S.schedule(case, -2)
    assert np.allclose(early[10:], [5.0, 2.0]) and np.allclose(early[:10], case.u[:10])
    late = S.schedule(case, 2)
    assert np.allclose(late[12:14], case.u[11]) and np.allclose(late[14:], [5.0, 2.0])
    assert np.allclose(S.schedule(case, 0, ("filter", DT)), base)            # alpha dt = 1: no filtering
    filt = S.schedule(case, 0, ("filter", 1.0))
    d = np.linalg.norm(filt[12:] - [5.0, 2.0], axis=1)
    assert np.all(np.diff(d) < 0) and d[0] < np.linalg.norm(case.u[11] - [5.0, 2.0])
    slew = S.schedule(case, 0, ("slew", 1.0))
    assert np.all(np.linalg.norm(np.diff(slew[11:], axis=0), axis=1) <= 1.0 * DT + 1e-12)
    assert np.allclose(slew[:12], case.u[:12])


def test_clearance_bound_is_below_sampled_points():
    m, case = toy_model(), toy_case()
    U = S.schedule(case)
    c, G = S.reach(m, case.x0, S.HALF0, U, w_ind=m.w_half)
    for k in (5, 15, 29):
        lb = S.clearance_lb(c[k, :2], G[k, :2], np.full(2, 0.05), case.feet)
        d_w, a = S.witness(c[k, :2], G[k, :2], case.feet)
        assert lb <= d_w + 1e-9
        for p in (c[k, :2, None] + G[k, :2] @ RNG.uniform(-1, 1, (G.shape[2], 50))).T:
            assert lb <= S.polygon_distance(p[None], case.feet[0]) + 1e-9
        assert np.isclose(S.polygon_distance((c[k, :2] + G[k, :2] @ a)[None], case.feet[0]), d_w)


def test_analyse_verdicts():
    m, case = toy_model(), toy_case()
    assert S.analyse(m, case, w_corr=np.zeros(2), shifts=[0]).verdict in ("PROVEN", "UNKNOWN", "UNSAFE-REACHABLE")
    far = toy_case()
    far.feet = [f + [100.0, 100.0] for f in far.feet]
    assert S.analyse(m, far, w_corr=np.array([1e-4, 1e-4])).verdict == "PROVEN"
    near = toy_case()
    near.feet = [np.array([[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]])]   # the drone starts inside
    res = S.analyse(m, near, w_corr=np.zeros(2), shifts=[0])
    assert res.verdict == "UNSAFE-REACHABLE" and res.wit == 0.0


def test_window_means():
    E = np.array([[1, 2], [3, 4], [np.nan, 0], [5, 6], [7, 8], [9, 10]], float)
    assert np.allclose(mf.window_means(E, 2), [[2, 3], [6, 7], [8, 9]])
    assert len(mf.window_means(E, 4)) == 0


def test_residuals_and_open_loop_errors_vanish_on_model_data():
    r = synthetic_run(K, 3)
    r["mode"] = np.array(["follow"] * len(r["t"]))
    m = mf.LinearModel(*mf.matrices_from_K(K, 3, DT), np.zeros(2), DT, 3)
    E = mf.residual_series(m, r, 0)
    assert np.nanmax(np.abs(E)) < 1e-9
    err = S.open_loop_errors(m, r, 10)
    n0 = len(np.arange(2 * mf.STRIDE, len(r["t"]) - 10 * mf.STRIDE - 1, mf.STRIDE))
    assert err.shape[1] == 11 and np.abs(err[:n0]).max() < 1e-6


def test_points_polygon_distance_matches_polygon_distance():
    F = np.array([[0.0, 0.0], [3.0, 0.0], [4.0, 2.0], [0.0, 3.0]])
    P = RNG.uniform(-3, 6, (200, 2))
    d = S.points_polygon_distance(P, F)
    assert np.allclose(d, [S.polygon_distance(p[None], F) for p in P])
    assert np.allclose(S.points_polygon_distance(P, F[::-1]), d)


def test_witness_inputs_reproduce_the_witness():
    m, case = toy_model(), toy_case()
    case.feet = [np.array([[0.5, 1.0], [3.0, 1.0], [3.0, 3.0], [0.5, 3.0]])]
    res = S.analyse(m, case, w_corr=np.array([1e-3, 1e-3]))
    shift, x0, E, k = res.witness_inputs
    X = S.simulate(m, x0, S.schedule(case, shift), E)
    assert np.isclose(S.points_polygon_distance(X[k, None, :2], case.feet[0])[0], res.wit)
    assert res.lb <= res.wit + 1e-9
