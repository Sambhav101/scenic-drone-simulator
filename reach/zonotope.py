"""Zonotopes Z = {c + G a : |a_i| <= 1} and the 2D polygon tests the reachability needs.

Pure numpy. Operations follow Girard, "Reachability of uncertain linear systems using
zonotopes" (HSCC 2005): linear image and Minkowski sum are exact; order reduction and the
convex-hull enclosure over-approximate (never lose states).

2D helpers (for the horizontal position of the drone):
    vertices_2d        exact vertex list of a 2D zonotope (counter-clockwise)
    classify_polygon   'visible' / 'hidden' / 'straddling' against a convex polygon (exact, SAT)
    polygon_distance   exact distance between two convex polygons (0 if they touch or overlap)
"""

import numpy as np


class Zonotope:
    def __init__(self, center, generators=None):
        self.c = np.asarray(center, dtype=float).reshape(-1)
        n = self.c.size
        G = np.zeros((n, 0)) if generators is None else np.asarray(generators, dtype=float)
        self.G = G.reshape(n, -1)

    # ---- construction ----
    @classmethod
    def from_box(cls, low, high):
        low, high = np.asarray(low, float), np.asarray(high, float)
        return cls((low + high) / 2, np.diag((high - low) / 2))

    @property
    def dim(self):
        return self.c.size

    @property
    def order(self):
        return self.G.shape[1] / self.dim

    # ---- exact operations ----
    def linear_map(self, M):
        M = np.atleast_2d(np.asarray(M, float))
        return Zonotope(M @ self.c, M @ self.G)

    def __add__(self, other):
        """Minkowski sum with a zonotope, or translation by a vector."""
        if isinstance(other, Zonotope):
            return Zonotope(self.c + other.c, np.hstack([self.G, other.G]))
        return Zonotope(self.c + np.asarray(other, float), self.G)

    def project(self, dims):
        return Zonotope(self.c[list(dims)], self.G[list(dims), :])

    def support(self, d):
        """max over Z of d . x."""
        d = np.asarray(d, float)
        return float(d @ self.c + np.abs(d @ self.G).sum())

    def bounds_along(self, d):
        """(min, max) of d . x over Z."""
        d = np.asarray(d, float)
        mid, rad = float(d @ self.c), float(np.abs(d @ self.G).sum())
        return mid - rad, mid + rad

    def interval_hull(self):
        """Bounding box (low, high)."""
        rad = np.abs(self.G).sum(axis=1)
        return self.c - rad, self.c + rad

    def split(self, i, k=2):
        """Exact split along generator i into k zonotopes whose coefficient ranges a_i tile [-1, 1]
        (k = 2: a_i in [-1, 0] and [0, 1]); their union is Z."""
        G = self.G.copy()
        G[:, i] = self.G[:, i] / k
        return tuple(Zonotope(self.c + (2 * j + 1 - k) / k * self.G[:, i], G) for j in range(k))

    # ---- over-approximations ----
    def reduce(self, max_order):
        """Girard's reduction: keep the longest generators, box the rest (over-approximation)."""
        n, m = self.G.shape
        if m <= max_order * n:
            return self
        G = self.G[:, np.abs(self.G).sum(axis=0) > 0]
        m = G.shape[1]
        if m <= max_order * n:
            return Zonotope(self.c, G)
        keep = int(max_order * n) - n            # leave room for n box generators
        score = np.abs(G).sum(axis=0) - np.abs(G).max(axis=0)   # ||g||_1 - ||g||_inf (Girard)
        order = np.argsort(score)
        boxed, kept = G[:, order[:m - keep]], G[:, order[m - keep:]]
        return Zonotope(self.c, np.hstack([kept, np.diag(np.abs(boxed).sum(axis=1))]))

    def hull_enclosure(self, other):
        """A zonotope that contains the convex hull of self and other (Girard 2005, Sec. 3)."""
        m = max(self.G.shape[1], other.G.shape[1])
        G1 = np.hstack([self.G, np.zeros((self.dim, m - self.G.shape[1]))])
        G2 = np.hstack([other.G, np.zeros((self.dim, m - other.G.shape[1]))])
        return Zonotope((self.c + other.c) / 2,
                        np.hstack([(G1 + G2) / 2, ((self.c - other.c) / 2)[:, None], (G1 - G2) / 2]))

    # ---- 2D ----
    def vertices_2d(self):
        """Vertices (k, 2) of a 2D zonotope, counter-clockwise."""
        assert self.dim == 2
        G = self.G[:, np.linalg.norm(self.G, axis=0) > 1e-12]
        if G.shape[1] == 0:
            return self.c[None, :].copy()
        G = np.where((G[1] < 0) | ((G[1] == 0) & (G[0] < 0)), -G, G)   # point all into the upper half plane
        G = G[:, np.argsort(np.arctan2(G[1], G[0]))]
        start = self.c - G.sum(axis=1)
        steps = np.hstack([2 * G, -2 * G])
        return start + np.vstack([np.zeros(2), np.cumsum(steps.T, axis=0)[:-1]])

    def sample(self, rng, n):
        a = rng.uniform(-1, 1, size=(self.G.shape[1], n))
        return (self.c[:, None] + self.G @ a).T


# ---------------- convex polygons in the plane ----------------

def polygon_from_halfspaces(normals, offsets, reach=1e4):
    """Vertices (ccw) of {p : normals @ p <= offsets}, clipped to a square of half-side `reach`.

    Returns an empty (0, 2) array if the set is empty.
    """
    poly = np.array([[-reach, -reach], [reach, -reach], [reach, reach], [-reach, reach]], float)
    for a, b in zip(np.asarray(normals, float), np.asarray(offsets, float)):
        if len(poly) == 0:
            break
        vals = poly @ a - b
        out = []
        for k in range(len(poly)):
            p, q, vp, vq = poly[k], poly[(k + 1) % len(poly)], vals[k], vals[(k + 1) % len(poly)]
            if vp <= 0:
                out.append(p)
            if (vp < 0 < vq) or (vq < 0 < vp):
                out.append(p + (q - p) * (vp / (vp - vq)))
        poly = np.array(out).reshape(-1, 2)
    return poly


def edge_normals(poly):
    """Unit normals of the edges of a convex polygon (any orientation)."""
    edges = np.roll(poly, -1, axis=0) - poly
    edges = edges[np.linalg.norm(edges, axis=1) > 1e-12]
    normals = np.column_stack([edges[:, 1], -edges[:, 0]])
    return normals / np.linalg.norm(normals, axis=1)[:, None]


def polygons_separated(P, Q, gap=0.0):
    """True if the convex polygons P, Q (vertex arrays) are more than `gap` apart along some edge normal."""
    N = np.vstack([edge_normals(P), edge_normals(Q)])
    if len(N) == 0:
        return bool(np.linalg.norm(P[0] - Q[0]) > gap)
    p, q = P @ N.T, Q @ N.T
    return bool(np.any((p.max(axis=0) + gap < q.min(axis=0)) | (q.max(axis=0) + gap < p.min(axis=0))))


def point_segment_distance(p, a, b):
    ab = b - a
    t = 0.0 if ab @ ab == 0 else np.clip((p - a) @ ab / (ab @ ab), 0.0, 1.0)
    return float(np.linalg.norm(a + t * ab - p))


def polygon_distance(P, Q):
    """Exact Euclidean distance between two convex polygons (0 if they touch or overlap)."""
    if not polygons_separated(P, Q):
        return 0.0
    best = np.inf
    for A, B in ((P, Q), (Q, P)):
        a, ab = B, np.roll(B, -1, axis=0) - B                     # segments a + t ab
        L = np.maximum((ab ** 2).sum(axis=1), 1e-300)
        t = np.clip(((A[:, None, :] - a[None]) * ab[None]).sum(axis=2) / L, 0.0, 1.0)
        d = np.linalg.norm(a[None] + t[..., None] * ab[None] - A[:, None, :], axis=2)
        best = min(best, float(d.min()))
    return best


def classify_polygon(Z, normals, offsets, poly=None):
    """Where a 2D zonotope lies relative to the convex polygon {p : normals @ p <= offsets}.

    'hidden'     every point is in the polygon (closed set: the boundary counts as inside, s <= 0)
    'visible'    no point is in the polygon
    'straddling' otherwise
    Exact: containment by support functions, disjointness by the separating-axis test.
    """
    normals, offsets = np.asarray(normals, float), np.asarray(offsets, float)
    if all(Z.support(a) <= b for a, b in zip(normals, offsets)):
        return "hidden"
    poly = polygon_from_halfspaces(normals, offsets) if poly is None else poly
    if len(poly) < 3 or polygons_separated(Z.vertices_2d(), poly, gap=0.0):
        return "visible"
    return "straddling"
