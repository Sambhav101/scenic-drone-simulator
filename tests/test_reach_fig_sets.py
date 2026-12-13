"""reach/fig_sets.py: the position sets drawn in the figure are the sound sets of the analysis."""

import numpy as np

from reach import fig_sets as fs
from reach import greybox as gb
from reach import greybox_reach as gr
from reach import switches as sw
from tests.test_reach_greybox import toy_case, true_model


def test_set_polygons_hold_the_model_trajectories_at_the_requested_times():
    model, case = true_model(), toy_case()
    w = np.array([0.1, 0.1])
    seconds = (0.0, 0.5, 1.0, 2.0)
    polygons = fs.set_polygons(model, case, w, seconds)
    assert sorted(polygons) == sorted(seconds)
    rng = np.random.default_rng(0)
    X0, E = gr.samples(case, w, 32, rng)
    P = model.simulate(X0, sw.schedule(case, 0, None, dt=gr.DT, routed=True), case.R, E)
    for t, vertices in polygons.items():
        row = case.j_sw + int(round(t / gr.DT))
        assert all(sw.point_in(vertices, q, tol=1e-7) for q in P[row])


def test_no_disturbance_sets_are_inside_the_disturbance_sets():
    model, case = true_model(), toy_case()
    small = fs.set_polygons(model, case, np.zeros(2), (1.0, 2.0))
    large = fs.set_polygons(model, case, np.array([0.1, 0.1]), (1.0, 2.0))
    for t in (1.0, 2.0):
        assert all(sw.point_in(large[t], v, tol=1e-7) for v in small[t])


def test_real_path_ends_at_the_first_contact():
    case = toy_case()
    case.real_p = np.cumsum(np.ones((len(case.real_p), 2)) * 0.01, axis=0)
    case.contact_row = 400
    path, contact = fs.real_path(case)
    assert np.allclose(path[-1], case.real_p[400]) and np.allclose(contact, case.real_p[400])
    assert len(path) == 400 - (case.j_sw - int(fs.SECONDS_BEFORE_SWITCH_SHOWN / gr.DT)) + 1


def test_a_set_far_from_the_building_is_clear_and_a_touching_one_is_not():
    foot = np.array([[3.0, 1.0], [5.0, 1.0], [5.0, 3.0], [3.0, 3.0]])
    far = np.array([[-3.0, -3.0], [-2.0, -3.0], [-2.0, -2.0], [-3.0, -2.0]])
    near = np.array([[2.8, 1.5], [3.3, 1.5], [3.3, 2.0], [2.8, 2.0]])
    assert not fs.reaches_danger_zone(far, foot)
    assert fs.reaches_danger_zone(near, foot)
    assert fs.reaches_danger_zone(np.array([[2.6, 1.5], [2.7, 1.5], [2.7, 2.0], [2.6, 2.0]]), foot)      # 0.3 m away
