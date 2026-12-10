"""reach/corner.py: set operations it adds, shadow slices, and set vs. point propagation."""

from dataclasses import replace

import numpy as np

from drone.visibility import Shadow
from reach import corner
from reach.model_fit import LinearModel, matrices_from_K
from reach.zonotope import Zonotope

RNG = np.random.default_rng(3)
DT = 0.096
K = np.array([[0.004, 0.0, 0.09, 0.0, 0.006, 0.0], [0.0, 0.004, 0.0, 0.09, 0.0, 0.006]])


def toy_model(w=0.0):
    A, B, D = matrices_from_K(K, 3, DT)
    return LinearModel(A, B, D, np.array([w, w]), DT, 3)


def test_restrict_is_the_coefficient_box():
    Z = Zonotope(RNG.normal(size=3), RNG.normal(size=(3, 4)))
    lo, hi = np.array([-1, 0, -0.5, -1]), np.array([1, 1, 0.5, 0])
    R = corner.restrict(Z, lo, hi)
    a = RNG.uniform(lo, hi)
    point = Z.c + Z.G @ a
    for d in RNG.normal(size=(50, 3)):
        assert d @ point <= R.support(d) + 1e-9
        assert R.support(d) <= Z.support(d) + 1e-9


def test_union_enclosure_contains_all():
    base = Zonotope(RNG.normal(size=2), RNG.normal(size=(2, 3)))
    images = [base.linear_map(RNG.normal(size=(2, 2))) + RNG.normal(size=2) for _ in range(3)]
    for aligned in (True, False):
        U = corner.union_enclosure(images, aligned=aligned)
        for d in RNG.normal(size=(50, 2)):
            assert U.support(d) >= max(Z.support(d) for Z in images) - 1e-9
    a = RNG.uniform(-1, 1, 3)        # aligned: same coefficient in every image
    U = corner.union_enclosure(images, aligned=True)
    for Z in images:
        p = Z.c + Z.G @ a
        assert all(d @ p <= U.support(d) + 1e-9 for d in RNG.normal(size=(30, 2)))


def test_shadow_slice_matches_3d_shadow():
    box = {"name": "b", "centre": [0.0, 0.0, 10.0], "size": [12.0, 12.0, 20.0], "yaw": 0.3}
    eye = (9.0, 4.0)
    (normals, offsets, _), = corner.shadow_slices(eye, [box])
    sh = Shadow((eye[0], eye[1], corner.EYE_HEIGHT_M), box)
    for p in RNG.uniform(-25, 25, size=(400, 2)):
        assert np.all(normals @ p <= offsets) == sh.contains((p[0], p[1], corner.FLIGHT_Z_M))


def test_point_set_follows_the_point_simulation():
    """W = 0 and a zero-width initial box: the reach 'set' is the simulated trajectory."""
    sc = corner.synthetic_corner(half=np.zeros(6))
    sc = replace(sc, target=sc.target[:60], logged_u=sc.logged_u[:60])
    a = corner.CornerAnalysis(toy_model(), sc, corner.Config(n_witness=2))
    a.run()
    traj, *_ = a.simulate(sc.x0, np.zeros((a.n, 2)))
    for k, _, Zp in a.history:
        assert np.allclose(Zp.c, traj[k], atol=1e-9)
        assert np.abs(Zp.G).sum() < 1e-9


def test_reach_set_contains_sampled_model_trajectories():
    sc = corner.synthetic_corner()
    sc = replace(sc, target=sc.target[:40], logged_u=sc.logged_u[:40])
    model = toy_model(w=0.001)
    a = corner.CornerAnalysis(model, sc, corner.Config(n_witness=2))
    a.run()
    by_step = {}
    for k, _, Zp in a.history:
        by_step.setdefault(k, []).append(Zp)
    for _ in range(5):
        x0 = sc.x0 + sc.half * RNG.uniform(-1, 1, 6)
        E = model.w_half * RNG.choice([-1, 1], (a.n, 2))
        traj, *_ = a.simulate(x0, E)
        for k in range(a.n):
            assert any(corner.point_in(Zp, traj[k]) for Zp in by_step[k]), k
