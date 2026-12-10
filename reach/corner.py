"""Hybrid zonotope reachability for one building-corner scenario (Follow / Reacquire).

Method (see reach/README.md for the summary and the limits):
  * State z = [px, py, vx, vy, ax, ay, ufx, uly] (8): the fitted order-3 drone model
    (reach/model_fit.py) plus the 2 states of an optional low-pass filter on the setpoint.
  * The target path is given in advance, so the shadow polygons and the Follow setpoints
    are known time functions. Per step k and per branch (mode, clock c, last-seen l):
      1. classify the branch's position set against the shadows of step k
         (visible / hidden / straddling; straddling sets are split along their longest
         position generator up to SPLIT_DEPTH times; pieces still straddling go to BOTH modes);
      2. apply the mode's guard/reset (Follow->Reacquire: l := last seen target, c := 0;
         Reacquire->Follow when visible); merge branches with the same (mode, switch step)
         by a zonotope convex-hull enclosure; reduce order (Girard);
      3. step the linear dynamics of the mode, add W;
      4. check the specification on the set, conservatively:
         wall clearance  = exact distance between the building footprint and the position
                           set BLOATED by one step of maximum motion (dt * the set's own
                           max |v| at k+1, per axis) plus the largest chord deviation seen
                           in the 8 ms logs, so a crossing between two steps is not missed;
         target distance = largest distance from the bloated set to the target (+ its step);
         clock           = c <= 5 s in every Reacquire branch.
  * Verdict per initial box:
      PROVEN SAFE (model)  no check failed on the over-approximation;
      UNSAFE-REACHABLE     a concrete trajectory of the SAME model (sampled initial state and
                           disturbance sequence in W, exact switching) violates the spec;
      UNKNOWN              the over-approximation fails a check but no sampled witness does.
  * "Proof" means proof for the linear model with the empirical W (and the setpoint rule
    below), not for Webots.

Setpoint rules (a function of mode, set by Config):
  Follow     'logged': the waypoint the real controller sent at that time (validation runs,
             where the real run was in Follow); otherwise 'behind': the planner's 6 m behind
             point, routed with the planner's visibility graph from the set's centre.
  Reacquire  'baseline': planner.nearest_free(l), routed from the set's centre;
             'lowpass': the same raw setpoint fed through u_f' = alpha (u - u_f) (Euler,
             exact linear), u_f starts at the last Follow setpoint (no jump at the switch).
  Routing depends on the drone's position; it is evaluated at the set's centre and the
  number of steps where the set's vertices would route differently is reported
  ('route_ambiguous_steps'): a known soundness gap of the setpoint model.

Run:  python -m reach.corner   (prints the table, writes results/reach/corner.png and corner.json)
"""

import json
import math
import sys
import time
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from drone.follow_planner import FollowPlanner
from drone.geometry import footprint_corners
from drone.visibility import Shadow
from reach import model_fit as mf
from reach.zonotope import Zonotope, classify_polygon, polygon_distance, polygon_from_halfspaces

EYE_HEIGHT_M = 1.0          # drone/walk.py eye_height_m
FLIGHT_Z_M = 8.0            # shadows are sliced at the follow height (logs: 7.0-8.7 m flown)
CLEAR_MIN_M, DIST_MAX_M, HIDDEN_MAX_S = 0.5, 15.0, 5.0
RESULTS = Path(__file__).resolve().parent.parent / "results" / "reach"


@dataclass
class Config:
    reacquire: str = "baseline"   # 'baseline' or 'lowpass'
    alpha: float = 1.0            # 1/s, low-pass rate (lowpass only)
    split_depth: int = 4
    max_order: int = 20
    n_witness: int = 60           # sampled concrete model trajectories
    seed: int = 0
    w_scale: float = 1.0          # 1 = the fitted W; anything else is a what-if, NOT a proof for the fitted model


# ---------------------------------------------------------------- scenario

@dataclass
class Scenario:
    name: str
    boxes: list                 # obstacles (shadows, clearance)
    planner_boxes: list         # what the planner knows
    target: np.ndarray          # (n+1, 2) target position per model step
    logged_u: list              # per step: logged Follow waypoint or None
    x0: np.ndarray              # 6-state centre of the initial box
    half: np.ndarray            # 6 half-widths of the initial box
    real_p: np.ndarray = None   # (n+1, 2) real drone positions (validation runs)
    t0: float = 0.0


def shadow_slices(eye_xy, boxes, z=FLIGHT_Z_M):
    """2D half-space form (normals, offsets) of each box's shadow at height z."""
    out = []
    for box in boxes:
        if math.dist(eye_xy, box["centre"][:2]) > 80:
            continue
        sh = Shadow((eye_xy[0], eye_xy[1], EYE_HEIGHT_M), box)
        n2, rhs = sh.normals[:, :2], -(sh.offsets + sh.normals[:, 2] * z)
        flat = np.linalg.norm(n2, axis=1) < 1e-9
        if np.any(flat & (rhs < 0)):
            continue                                    # slice is empty at this height
        n2, rhs = n2[~flat], rhs[~flat]
        scale = np.linalg.norm(n2, axis=1)
        n2, rhs = n2 / scale[:, None], rhs / scale
        out.append((n2, rhs, polygon_from_halfspaces(n2, rhs)))
    return out


def heading_at(target, k, dt, window_s=0.5):
    j = max(k - int(round(window_s / dt)), 0)
    d = target[k] - target[j]
    n = np.linalg.norm(d)
    return None if n < 1e-9 or n / max((k - j) * dt, 1e-9) < 0.2 else tuple(d / n)


def from_run(run, t_before=3.0, t_after=6.0, half=(0.25, 0.25, 0.2, 0.2, 0.2, 0.2), switch=0):
    """Scenario around the `switch`-th Follow->Reacquire switch of a baseline run."""
    r = mf.load_run(run)
    with open(mf.run_dir(run) / "controller_input.json") as f:
        planner_boxes = json.load(f)["buildings"]
    k_sw = mf.switch_indices(r["mode"])[switch]
    k0 = k_sw - int(round(t_before / mf.LOG_STEP_S))
    n = int(round((t_before + t_after) / (mf.STRIDE * mf.LOG_STEP_S)))
    idx = k0 + mf.STRIDE * np.arange(n + 1)
    logged = [r["u"][i] if r["mode"][i] == "follow" else None for i in idx]
    return Scenario(f"run {run:02d}", r["boxes"], planner_boxes, r["target"][idx], logged,
                    mf.state_at(r["p"], k0, 3), np.array(half), real_p=r["p"][idx], t0=r["t"][k0])


def synthetic_corner(half=(0.5, 0.5, 0.3, 0.3, 0.3, 0.3), speed=1.0, dt=mf.STRIDE * mf.LOG_STEP_S):
    """One 12 x 12 x 20 m box at the origin; the target walks north 1.5 m off the east face
    (x = 7.5) and turns west round the NE corner (y = 7.5). Start: target at (7.5, 1.5),
    drone in steady Follow 6 m behind it at (7.5, -4.5), moving north at 1 m/s. 16 s horizon."""
    box = {"name": "block", "centre": [0.0, 0.0, 10.0], "size": [12.0, 12.0, 20.0], "yaw": 0.0}
    n = int(round(16.0 / dt))
    s = speed * dt * np.arange(n + 1)
    north = 6.0                                     # metres north until the corner (y 1.5 -> 7.5)
    target = np.where(s[:, None] <= north, np.column_stack([np.full_like(s, 7.5), 1.5 + s]),
                      np.column_stack([7.5 - (s - north), np.full_like(s, 7.5)]))
    x0 = np.array([7.5, -4.5, 0.0, speed, 0.0, 0.0])
    return Scenario("synthetic corner", [box], [box], target, [None] * (n + 1), x0, np.array(half))


# ---------------------------------------------------------------- the analysis

class CornerAnalysis:
    def __init__(self, model, scenario, config=Config()):
        assert model.order == 3
        self.m, self.sc, self.cfg = model, scenario, config
        self.dt = model.dt
        self.n = len(scenario.target) - 1
        self.planner = FollowPlanner(scenario.planner_boxes)
        self.feet = [np.array(footprint_corners(b)) for b in scenario.boxes]
        self.shadows = [shadow_slices(tuple(p), scenario.boxes) for p in scenario.target]
        W = np.zeros((8, 2))
        W[:6] = config.w_scale * model.W_generators
        self.W = Zonotope(np.zeros(8), W)
        self.chord = CHORD_M
        self._goal_cache = {}

    # -- setpoints --
    def route(self, start_xy, goal):
        return np.array(self.planner.path(tuple(start_xy), tuple(goal))[1])

    def follow_u(self, k, centre_xy):
        """(setpoint, routed goal or None if the logged waypoint is used)."""
        if self.sc.logged_u[k] is not None:
            return np.asarray(self.sc.logged_u[k]), None
        self.planner.heading = heading_at(self.sc.target, k, self.dt)
        goal = self.planner.behind_point(tuple(self.sc.target[k]), tuple(centre_xy))
        return self.route(centre_xy, goal), goal

    def reacquire_goal(self, k_switch):
        if k_switch not in self._goal_cache:
            self._goal_cache[k_switch] = self.planner.nearest_free(tuple(self.sc.target[k_switch - 1]))
        return self._goal_cache[k_switch]

    def dynamics(self, mode, k, k_switch, centre_xy):
        """(M, b, routed goal or None) of z_{k+1} = M z_k + b (+ W) in this mode."""
        A, B = self.m.A, self.m.B
        M, b = np.zeros((8, 8)), np.zeros(8)
        M[:6, :6] = A
        if mode == "follow":
            u, goal = self.follow_u(k, centre_xy)
        else:
            goal = self.reacquire_goal(k_switch)
            u = self.route(centre_xy, goal)
        if mode == "reacquire" and self.cfg.reacquire == "lowpass":
            ad = self.cfg.alpha * self.dt
            assert 0 < ad <= 1
            M[:6, 6:] = B                               # the drone flies to the filtered setpoint
            M[6:, 6:] = (1 - ad) * np.eye(2)
            b[6:] = ad * u
        else:
            b[:6] = B @ u
            b[6:] = u                                   # u_f tracks the raw setpoint
        return M, b, goal

    # -- set tests --
    def classify(self, Zp, k):
        labels = [classify_polygon(Zp, nrm, off, poly) for nrm, off, poly in self.shadows[k]]
        if "hidden" in labels:
            return "hidden"
        return "visible" if all(x == "visible" for x in labels) else "straddling"

    def partition(self, Z, k, depth, lo=None, hi=None):
        """Pieces of Z labelled hidden / visible / straddling (split up to `depth` times).

        A piece is the box lo <= alpha <= hi of Z's generator coefficients (Z.split, done
        in coefficient space), so pieces with the same destination can be re-joined by
        their coefficient bounding box (`restrict`): a sub-zonotope of Z, no hull growth.
        """
        m = Z.G.shape[1]
        lo = -np.ones(m) if lo is None else lo
        hi = np.ones(m) if hi is None else hi
        label = self.classify(restrict(Z, lo, hi).project([0, 1]), k)
        if label != "straddling" or depth == 0:
            return [(label, lo, hi)]
        i = int(np.argmax(np.linalg.norm(Z.G[:2], axis=0) * (hi - lo)))
        mid = (lo[i] + hi[i]) / 2
        hi_a, lo_b = hi.copy(), lo.copy()
        hi_a[i], lo_b[i] = mid, mid
        return self.partition(Z, k, depth - 1, lo, hi_a) + self.partition(Z, k, depth - 1, lo_b, hi)

    def checks(self, Zk, Zk1, k):
        """(clearance lower bound, target-distance upper bound) for the step k -> k+1."""
        lo, hi = Zk1.project([2, 3]).interval_hull()
        vmax = np.maximum(np.abs(lo), np.abs(hi))
        bloat = Zonotope(np.zeros(2), np.diag(self.dt * vmax + self.chord))
        P = (Zk.project([0, 1]) + bloat).vertices_2d()
        clear = min(polygon_distance(P, F) for F in self.feet)
        step = np.linalg.norm(self.sc.target[k + 1] - self.sc.target[k])
        dist = float(np.linalg.norm(P - self.sc.target[k], axis=1).max() + step)
        return clear, dist

    def route_ambiguous(self, Zp, goal):
        if goal is None:
            return False
        ref = self.route(Zp.c, goal)
        V = Zp.vertices_2d()
        sel = V[np.linspace(0, len(V) - 1, min(len(V), 8)).astype(int)]
        return any(np.linalg.norm(self.route(v, goal) - ref) > 1e-6 for v in sel)

    # -- main loop --
    def run(self):
        t_start = time.time()
        sc, cfg = self.sc, self.cfg
        z0 = np.concatenate([sc.x0, self.follow_u(0, sc.x0[:2])[0]])     # u_f starts at the Follow setpoint
        half = np.concatenate([sc.half, np.zeros(2)])
        # A branch is (S, Z): S = the set of modes the states in Z may be in; "F" = Follow,
        # an int s = Reacquire since the switch at step s (l = target at step s - 1, c = (k - s) dt).
        # Pieces still straddling after splitting keep every possible mode in one branch
        # (mode-set over-approximation), instead of being copied into two branches: copies
        # that later re-merge would double the generators at every step.
        branches = [(frozenset(["F"]), Zonotope(z0, np.diag(half)[:, half > 0]))]
        worst_clear, worst_dist, max_clock = np.inf, 0.0, 0.0
        reasons, max_br, ambiguous, contained, merges = set(), 1, 0, [], 0
        history = []                   # (k, mode label, position zonotope) for the figure
        for k in range(self.n):
            # 1-2. classify, guards and resets; pieces of one branch with the same new mode
            # set are re-joined by their coefficient bounding box (a sub-zonotope, exact)
            nxt = []
            for S, Z in branches:
                boxes = {}
                for label, lo, hi in self.partition(Z, k, cfg.split_depth):
                    reacq = {s for s in S if s != "F"} | ({k} if "F" in S else set())
                    new = {"visible": {"F"}, "hidden": reacq, "straddling": reacq | {"F"}}[label]
                    key = frozenset(new)
                    b = boxes.get(key)
                    boxes[key] = (lo, hi) if b is None else (np.minimum(b[0], lo), np.maximum(b[1], hi))
                nxt += [(key, restrict(Z, lo, hi)) for key, (lo, hi) in boxes.items()]
            while len(nxt) > MAX_BRANCHES:   # merge the two closest branches (sound union enclosure)
                i, j = closest_pair(nxt)
                (S1, Z1), (S2, Z2) = nxt[i], nxt[j]
                nxt = [b for t, b in enumerate(nxt) if t not in (i, j)]
                nxt.append((S1 | S2, union_enclosure([Z1, Z2]).reduce(cfg.max_order)))
                merges += 1
            branches = nxt
            max_br = max(max_br, len(branches))
            if sc.real_p is not None:
                contained.append(any(point_in(Z.project([0, 1]), sc.real_p[k]) for _, Z in branches))
            # 3-4. step every possible mode of a branch, enclose the images, add W, check
            stepped = []
            for S, Z in branches:
                for s in S - {"F"}:
                    clock = (k - s) * self.dt
                    max_clock = max(max_clock, clock)
                    if clock > HIDDEN_MAX_S:
                        reasons.add("hidden > 5 s")
                images = []
                for s in sorted(S, key=str):
                    mode, k_sw = ("follow", None) if s == "F" else ("reacquire", s)
                    M, b, goal = self.dynamics(mode, k, k_sw, Z.c[:2])
                    ambiguous += self.route_ambiguous(Z.project([0, 1]), goal)
                    images.append(Z.linear_map(M) + b)
                Z1 = (union_enclosure(images, aligned=True) + self.W).reduce(cfg.max_order)
                clear, dist = self.checks(Z, Z1, k)
                worst_clear, worst_dist = min(worst_clear, clear), max(worst_dist, dist)
                if clear < CLEAR_MIN_M:
                    reasons.add("clearance < 0.5 m")
                if dist > DIST_MAX_M:
                    reasons.add("target distance > 15 m")
                label = "follow" if S == {"F"} else ("reacquire" if "F" not in S else "either")
                history.append((k, label, Z.project([0, 1])))
                stepped.append((S, Z1))
            branches = stepped
        if any(s != "F" and (self.n - s) * self.dt <= HIDDEN_MAX_S for S, _ in branches for s in S):
            reasons.add("clock unresolved at horizon")
        result = {
            "scenario": sc.name, "reacquire": cfg.reacquire if cfg.reacquire == "baseline" else f"lowpass a={cfg.alpha}",
            "w_scale": cfg.w_scale,
            "steps": self.n, "max_branches": max_br, "worst_clearance_lb": worst_clear,
            "worst_target_dist_ub": worst_dist, "max_clock_s": max_clock, "reasons": sorted(reasons),
            "route_ambiguous_steps": int(ambiguous),
            "branch_merges": merges,
            "real_contained_frac": float(np.mean(contained)) if contained else None,
        }
        wit = self.witnesses() if reasons else None
        if not reasons:
            result["verdict"] = "PROVEN SAFE (model)"
        elif wit["violations"]:
            result["verdict"] = "UNSAFE-REACHABLE"
        else:
            result["verdict"] = "UNKNOWN"
        if wit:
            result["witness"] = {k: v for k, v in wit.items() if k != "traj"}
        result["runtime_s"] = time.time() - t_start
        self.history, self.result, self.witness = history, result, wit
        return result

    # -- concrete trajectories of the same model --
    def simulate(self, x0, E):
        """One model trajectory with exact switching; E: (n, 2) disturbances (residuals e)."""
        z = np.concatenate([x0, self.follow_u(0, x0[:2])[0]])
        mode, k_sw = "follow", None
        traj, clear, dist, clock = [z[:2].copy()], np.inf, 0.0, 0.0
        for k in range(self.n):
            hidden = any(np.all(nrm @ z[:2] <= off) for nrm, off, _ in self.shadows[k])
            if hidden and mode == "follow":
                mode, k_sw = "reacquire", k
            elif not hidden:
                mode, k_sw = "follow", None
            if mode == "reacquire":
                clock = max(clock, (k - k_sw) * self.dt)
            M, b, _ = self.dynamics(mode, k, k_sw, z[:2])
            z = M @ z + b
            z[:6] += self.m.D @ E[k]
            traj.append(z[:2].copy())
            clear = min(clear, min(polygon_distance(z[None, :2], F) for F in self.feet))
            dist = max(dist, float(np.linalg.norm(z[:2] - self.sc.target[k + 1])))
        return np.array(traj), clear, dist, clock

    def witnesses(self):
        rng = np.random.default_rng(self.cfg.seed)
        w = self.cfg.w_scale * self.m.w_half
        starts = [self.sc.x0] + [self.sc.x0 + self.sc.half * rng.choice([-1, 1], 6) for _ in range(self.cfg.n_witness // 2)]
        starts += [self.sc.x0 + self.sc.half * rng.uniform(-1, 1, 6) for _ in range(self.cfg.n_witness // 2)]
        best = None
        violations = 0
        for j, x0 in enumerate(starts):
            E = np.zeros((self.n, 2)) if j == 0 else w * rng.choice([-1, 1], (self.n, 2))
            traj, clear, dist, clock = self.simulate(x0, E)
            bad = clear < CLEAR_MIN_M or dist > DIST_MAX_M or clock > HIDDEN_MAX_S
            violations += bad
            if best is None or clear < best["min_clearance"] or (bad and not best["bad"]):
                best = {"min_clearance": clear, "max_dist": dist, "max_clock": clock, "traj": traj, "bad": bad}
            if bad:
                break                  # one witness is enough for UNSAFE-REACHABLE
        return {"violations": int(violations), "samples": j + 1, **best}


CHORD_M = 0.0013 * 1.2       # largest 8 ms deviation from the chord between model steps (model_fit.report) + 20%


MAX_BRANCHES = 16


def w_tube(model, seconds):
    """Half-width in x of sum_j A^j W over `seconds` (the spread W alone causes)."""
    G, A, total = model.W_generators, model.A, 0.0
    for _ in range(int(round(seconds / model.dt))):
        total += np.abs(G[0]).sum()
        G = A @ G
    return total


def union_enclosure(Zs, aligned=False):
    """A zonotope containing every Z in Zs.

    aligned=True: all Zs are linear images of one zonotope (same coefficient vector), so
    c_i + H_i a = cbar + Hbar a + (H_i - Hbar) a + (c_i - cbar): generators
    [Hbar, H_i - Hbar (non-zero ones), c_i - cbar]. Otherwise: [G_1, ..., G_n, c_i - cbar].
    """
    if len(Zs) == 1:
        return Zs[0]
    cbar = np.mean([Z.c for Z in Zs], axis=0)
    shifts = [(Z.c - cbar)[:, None] for Z in Zs]
    if aligned:
        Hbar = np.mean([Z.G for Z in Zs], axis=0)
        extra = [Z.G - Hbar for Z in Zs]
        extra = [E[:, np.abs(E).sum(axis=0) > 1e-12] for E in extra]
        G = np.hstack([Hbar] + extra + shifts)
    else:
        G = np.hstack([Z.G for Z in Zs] + shifts)
    return Zonotope(cbar, G[:, np.abs(G).sum(axis=0) > 1e-12])


def closest_pair(branches):
    best, pair = np.inf, (0, 1)
    for i in range(len(branches)):
        for j in range(i + 1, len(branches)):
            d = np.linalg.norm(branches[i][1].c[:2] - branches[j][1].c[:2]) + 1e3 * (branches[i][0] != branches[j][0])
            if d < best:
                best, pair = d, (i, j)
    return pair


def restrict(Z, lo, hi):
    """The part of Z with generator coefficients in [lo, hi] (exact, a zonotope)."""
    return Zonotope(Z.c + Z.G @ ((lo + hi) / 2), Z.G * ((hi - lo) / 2))


def point_in(Zp, p):
    V = Zp.vertices_2d()
    if len(V) < 3:
        return False
    e = np.roll(V, -1, axis=0) - V
    cross = e[:, 0] * (p[1] - V[:, 1]) - e[:, 1] * (p[0] - V[:, 0])
    return bool(np.all(cross >= -1e-9))


# ---------------------------------------------------------------- entry point

def analyse(model, scenario, config=Config()):
    a = CornerAnalysis(model, scenario, config)
    a.run()
    return a


def draw(ax, a, title, every=3):
    import matplotlib.patches as mpatches
    colours = {"follow": "#3b6fb6", "reacquire": "#d9822b", "either": "#8e44ad"}
    for F in a.feet:
        ax.add_patch(mpatches.Polygon(F, closed=True, fc="0.55", ec="k", zorder=3))
    k_star = next((k for k, m, _ in a.history if m == "reacquire"), a.n // 2)
    for nrm, off, _ in a.shadows[k_star]:
        P = polygon_from_halfspaces(nrm, off, reach=200)
        if len(P) >= 3:
            ax.add_patch(mpatches.Polygon(P, closed=True, fc="0.85", ec="0.6", ls="--", zorder=0))
    for k, mode, Zp in a.history:
        if k % every == 0:
            ax.add_patch(mpatches.Polygon(Zp.vertices_2d(), closed=True, fc=colours[mode], ec=colours[mode],
                                          alpha=0.25, lw=0.5, zorder=2))
    ax.plot(*a.sc.target.T, color="#2e8b57", lw=1.5, label="target path", zorder=4)
    if a.sc.real_p is not None:
        ax.plot(*a.sc.real_p.T, "k-", lw=1.2, label="real drone (Webots log)", zorder=5)
    if a.witness is not None:
        ax.plot(*a.witness["traj"].T, color="#b22222", ls=":", lw=1.2, label="model witness (closest)", zorder=5)
    ax.plot([], [], color=colours["follow"], lw=6, alpha=0.4, label="reach set, Follow")
    ax.plot([], [], color=colours["reacquire"], lw=6, alpha=0.4, label="reach set, Reacquire")
    ax.plot([], [], color=colours["either"], lw=6, alpha=0.4, label="reach set, either mode")
    allp = np.vstack([Zp.vertices_2d() for _, _, Zp in a.history] + [a.sc.target])
    lo, hi = allp.min(axis=0) - 3, allp.max(axis=0) + 3
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=9)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    r = a.result
    ax.text(0.02, 0.02, f"{r['verdict']}\nclearance >= {r['worst_clearance_lb']:.2f} m (bound)\n"
            "grey dashed: shadow at first hidden step", transform=ax.transAxes, fontsize=7,
            va="bottom", bbox=dict(fc="white", ec="0.7"))


def row(r):
    wit = r.get("witness") or {}
    real = "" if r["real_contained_frac"] is None else f"{100 * r['real_contained_frac']:.0f}%"
    return (f"{r['scenario']:<22} {r['reacquire']:<14} W{r['w_scale']:<3.0f} {r['verdict']:<20} {r['max_branches']:>3} "
            f"{r['worst_clearance_lb']:>7.2f} {wit.get('min_clearance', float('nan')):>7.2f} "
            f"{r['max_clock_s']:>5.1f} {r['route_ambiguous_steps']:>4} {real:>5} {r['runtime_s']:>5.1f}  "
            f"{'; '.join(r['reasons'])}")


HEADER = (f"{'scenario':<22} {'reacquire':<14} {'W':<4} {'verdict':<20} {'br':>3} {'clr_lb':>7} {'clr_wit':>7} "
          f"{'clock':>5} {'amb':>4} {'real':>5} {'sec':>5}  reasons")


def main(argv=()):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    model = mf.load_or_fit()
    RESULTS.mkdir(parents=True, exist_ok=True)
    print("W-only tube (no initial-set width), half-width in x after 1 s / 2 s:",
          [round(w_tube(model, s), 3) for s in (1.0, 2.0)], "m; observed max open-loop error on held-out runs:"
          " 0.15 / 0.87 m (python -m reach.model_fit)")
    lp = lambda alpha, w=1.0: Config(reacquire="lowpass", alpha=alpha, w_scale=w)  # noqa: E731
    nominal = Config(w_scale=0.0)
    syn = synthetic_corner()
    cases = [
        ("synthetic, box 0.25 m", synthetic_corner(half=(0.25, 0.25, 0.1, 0.1, 0.1, 0.1)), Config()),
        ("synthetic, box 0.5 m", syn, Config()),
        ("synthetic, box 1.0 m", synthetic_corner(half=(1.0, 1.0, 0.5, 0.5, 0.5, 0.5)), Config()),
        ("synthetic, box 0.5 m", syn, nominal),
    ] + [("synthetic, box 0.5 m", syn, lp(alpha, 0.0)) for alpha in (2.0, 1.0, 0.5)]
    for run in (15, 13, 7, 29, 2, 16):        # 15, 13: fail (d_o 0.15 / 0.17 m); 7, 29, 2, 16 pass
        cases.append((f"run {run:02d} (real box)", from_run(run), Config()))
        cases.append((f"run {run:02d} (real box)", from_run(run), nominal))
    cases += [("run 15 (real box)", from_run(15), lp(alpha, 0.0)) for alpha in (2.0, 1.0, 0.5)]
    cases += [("run 15 (real box)", from_run(15), lp(1.0))]
    print(HEADER)
    results, keep = [], {}
    for label, sc, cfg in cases:
        a = analyse(model, replace(sc, name=label), cfg)
        print(row(a.result), flush=True)
        results.append(a.result)
        keep[(label, a.result["reacquire"], cfg.w_scale)] = a
    with open(RESULTS / "corner.json", "w") as f:
        json.dump(results, f, indent=1, default=float)
    panels = [("run 15 (real box)", "baseline", 1.0), ("run 15 (real box)", "baseline", 0.0),
              ("run 15 (real box)", "lowpass a=1.0", 0.0), ("synthetic, box 0.5 m", "baseline", 0.0)]
    fig, axes = plt.subplots(2, 2, figsize=(11, 10))
    for ax, key in zip(axes.flat, panels):
        w = "fitted W" if key[2] == 1.0 else "W = 0 (nominal what-if, not a proof)"
        draw(ax, keep[key], f"{key[0]}: Reacquire {key[1]}, {w}")
    axes.flat[0].legend(fontsize=7, loc="upper right")
    fig.suptitle("Zonotope reach sets of the fitted linear model (a proof would hold for the model with the "
                 "empirical W, not for Webots)", fontsize=10)
    fig.tight_layout()
    fig.savefig(RESULTS / "corner.png", dpi=150)
    return results


if __name__ == "__main__":
    main(sys.argv[1:])
