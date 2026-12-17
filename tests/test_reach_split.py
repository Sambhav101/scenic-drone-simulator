"""Set splitting of the sound switch analysis (reach/split.py)."""

import numpy as np

from reach import greybox_reach as gr
from reach import split as sp
from reach import switches as sw
from tests.test_reach_greybox import toy_case, true_model

W = np.array([0.1, 0.1])


def test_grid_cells_cover_the_zonotope_exactly():
    rng = np.random.default_rng(0)
    c, G = rng.normal(size=4), rng.normal(size=(4, 5))
    columns, k = (1, 3), 3
    cells = list(sp.grid_cells(c, G, columns, k))
    assert len(cells) == k ** len(columns)
    for a in rng.uniform(-1, 1, size=(200, 5)):
        point = c + G @ a
        index = [min(int((a[col] + 1) / 2 * k), k - 1) for col in columns]
        cc, GG = cells[index[0] * k + index[1]]
        b = a.copy()
        for col, j in zip(columns, index):
            b[col] = k * a[col] - (2 * j + 1 - k)            # coefficient inside the cell
        assert np.all(np.abs(b) <= 1 + 1e-12)
        assert np.allclose(cc + GG @ b, point)


def test_one_cell_is_the_whole_set():
    c, G = np.arange(3.0), np.eye(3)
    (cc, GG), = sp.grid_cells(c, G, (0, 2), 1)
    assert np.array_equal(cc, c) and np.array_equal(GG, G)


def test_without_splitting_the_bound_is_the_unsplit_analysis():
    m, case = true_model(), toy_case()
    shifts = (-12, 0, 12)
    whole = gr.analyse(m, case, W, shifts=shifts, n_samples=4, routed=True).lb
    assert sp.split_bound(m, case, W, 1, shifts=shifts, stop_below=-np.inf) == whole


def test_split_bound_is_sound_and_not_looser():
    """Concrete model trajectories from the start box never come closer than the split bound."""
    m, case = true_model(), toy_case()
    shifts = (-12, 0, 12)
    first = case.j_sw + min(shifts)
    X0, E = gr.samples(case, W, 64, np.random.default_rng(3))
    closest = np.inf
    for s in shifts:
        P = m.simulate(X0, sw.schedule(case, s, None, dt=gr.DT, routed=True), case.R, E)
        closest = min(closest, min(float(sw.points_polygon_distance(P[first:].reshape(-1, 2), F).min()) for F in case.feet))
    whole = sp.split_bound(m, case, W, 1, shifts=shifts, stop_below=-np.inf)
    cut = sp.split_bound(m, case, W, 2, shifts=shifts, stop_below=-np.inf)
    assert cut <= closest + 1e-9
    assert cut >= whole - 1e-9


def test_early_stop_returns_a_value_below_the_threshold():
    m, case = true_model(), toy_case()
    full = sp.split_bound(m, case, W, 2, shifts=(0,), stop_below=-np.inf)
    stopped = sp.split_bound(m, case, W, 2, shifts=(0,), stop_below=full + 0.5)
    assert full <= stopped < full + 0.5


def test_prove_stops_at_the_first_k_that_proves(monkeypatch):
    bounds = {1: 0.1, 2: 0.6, 3: 0.9}
    monkeypatch.setattr(sp, "split_bound", lambda model, case, w, k, **options: bounds[k])
    assert sp.prove(None, None, None, k_max=3) == ({1: 0.1, 2: 0.6}, 2)
    assert sp.prove(None, None, None, k_max=1) == ({1: 0.1}, None)


def test_counts_and_contradictions():
    cases = [{"run": 1, "t": 5.0, "real": 2.0, "by_k": {"1": 0.2, "2": 0.9}, "proven_k": 2},
             {"run": 2, "t": 7.0, "real": 0.3, "by_k": {"1": 0.0}, "proven_k": None},
             {"run": 3, "t": 9.0, "real": 0.6, "by_k": {"1": 0.7}, "proven_k": 1}]
    assert sp.proven_counts(cases, 3) == [1, 2, 2]
    stored = [{"run": 1, "t": 5.0, "routed": {"wit": 1.0}}, {"run": 3, "t": 9.0, "routed": {"wit": 0.65}}]
    assert sp.contradicted(cases, stored) == [(3, 9.0)]          # bound 0.7 above the real 0.6 and the sample 0.65
    assert sp.contradicted(cases[:2], stored) == []


def test_start_time_in_rows():
    assert sp.before_rows(2.0) == gr.BEFORE_ROWS
