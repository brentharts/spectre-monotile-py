#!/usr/bin/env python3
"""
toymodel_v13, stage S9: closed kite surfaces with square tiles, and the Hat Trick on any triangulated surface.

Question: does a sphere of six squares and hexagons carry a hat tiling with no holes?  Answer (searches exhausted, T up to 37): no.
What the same code finds instead (**Exact**, exhaustive on the eight surfaces of `examples()`): take ANY closed oriented triangulated surface G, cut every
triangle into 9 (the (3, 0) subdivision) and leave the tiles at the vertices of G open.  Then there are exactly 2^|V(G)| hat tilings of one hand, one bit per vertex
(a ring of deg(v) hats with two states), 3 |F(G)| hats, and the number of vertices of the hat complex is  7 |F(G)| - sum over the edges pq of G of sigma_p sigma_q.
The Hat Trick sphere is G = icosahedron.  The holes have cone angle 60 deg(v), so the curvature can have either sign and the surface any genus.

S7 found that hats cover a cone point at a tile centre only when the tile has an even number of kites, and that the cone of 240 degrees (a square, 4 kites, deficit +120)
is covered locally.  Six such points close a sphere (6 x 120 = 720).  The octahedral analogue of the Goldberg polyhedra GP(a, b) is the dual of the octahedron
subdivided with Caspar-Klug numbers (a, b): T = a^2 + a b + b^2, 4T + 2 tiles (6 squares, 4T - 4 hexagons), 24 T kites, so 3 T hats.

Construction (**Exact** combinatorics).  A triangulated sphere is built for a base polyhedron (tetrahedron, octahedron, icosahedron) and (a, b) by drawing each face on
the triangular lattice and identifying across edges.  A kite is a pair (vertex v, triangle t at v), with corners v, mid(v a), centroid(t), mid(v b) for t = (v, a, b)
counter-clockwise; its four edges lead to (v, t') across v a, to (a, t), to (b, t), and to (v, t'') across v b.  A hat is placed by walking a fixed labelled tree of 8 kites
(taken from the planar hat of t13_cone_cover.py, one tree per hand) from any kite, so no coordinates are used.  A placement is **strict** if two kites of the hat share an
edge only where they do in the plane; otherwise the hat touches itself around a cone point (it wraps a whole square) and is counted separately.

Searches: complete depth-first exact cover of all kites (or all kites except chosen hole tiles), counting every solution up to a cap.

Checks: the builder gives the right counts and degrees; the icosahedral GP(3,0) with its 12 pentagons as holes has exactly 4096 tilings of one hand (v12).

Run:  python3 t13_square_sphere.py     (`--tests-only` for the checks; the full run writes results_square_sphere.json)
"""
from __future__ import annotations

import cmath
import itertools
import json
import math
import os
import sys
import time
from collections import Counter

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t13_cone_cover as CC       # noqa: E402
import t13_gauss as GA            # noqa: E402

W = cmath.exp(1j * math.pi / 3)


# ---------------------------------------------------------------------------------------------
# base polyhedra and the (a, b) subdivision
# ---------------------------------------------------------------------------------------------
def base(name):
    if name == "octahedron":
        P = np.array([(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)], float)
        F = [(a, b, c) for a in (0, 1) for b in (2, 3) for c in (4, 5)]
    elif name == "tetrahedron":
        P = np.array([(1, 1, 1), (1, -1, -1), (-1, 1, -1), (-1, -1, 1)], float)
        F = list(itertools.combinations(range(4), 3))
    elif name == "icosahedron":
        P, edges = GA.icosahedron()
        es = set(edges)
        F = [t for t in itertools.combinations(range(12), 3) if all(tuple(sorted(p)) in es for p in itertools.combinations(t, 2))]
    else:
        raise ValueError(name)
    out = []
    for a, b, c in F:
        if np.cross(P[b] - P[a], P[c] - P[a]) @ (P[a] + P[b] + P[c]) < 0:
            b, c = c, b
        out.append((a, b, c))
    return P, out


def bary(q, p0, p1, p2):
    M = np.array([[p0.real, p1.real, p2.real], [p0.imag, p1.imag, p2.imag], [1, 1, 1]])
    return np.linalg.solve(M, [q.real, q.imag, 1.0])


def clip_area(tri, big):
    """area of the intersection of two counter-clockwise triangles (Sutherland-Hodgman)"""
    poly = list(tri)
    for i in range(3):
        a, b = big[i], big[(i + 1) % 3]
        d = b - a
        out = []
        for j in range(len(poly)):
            p, q = poly[j], poly[(j + 1) % len(poly)]
            sp = (d.conjugate() * (p - a)).imag
            sq = (d.conjugate() * (q - a)).imag
            if sp >= 0:
                out.append(p)
            if (sp > 0 and sq < 0) or (sp < 0 and sq > 0):
                out.append(p + (q - p) * sp / (sp - sq))
        poly = out
        if len(poly) < 3:
            return 0.0
    return abs(sum((poly[i].conjugate() * poly[(i + 1) % len(poly)]).imag for i in range(len(poly)))) / 2


class Surface:
    """Triangulated sphere: base polyhedron subdivided with (a, b).  tri[i] = (u, v, w) counter-clockwise seen from outside."""

    def __init__(self, name="octahedron", a=1, b=0):
        self.name, self.a, self.b = name, a, b
        self.T = a * a + a * b + b * b
        P, F = base(name)
        z = a + b * W
        big = (0j, z, z * W)
        ids, pos = {}, []

        def vid(x):
            k = tuple(np.round(x, 6) + 0.0)
            if k not in ids:
                ids[k] = len(pos)
                pos.append(np.array(x))
            return ids[k]

        def other_face(f, i, j):
            for g in F:
                if g != f and i in g and j in g:
                    return next(x for x in g if x not in (i, j))
            raise RuntimeError

        tris = set()
        n = a + b + 3
        for f in F:
            X = [P[f[0]], P[f[1]], P[f[2]]]
            for m in range(-n, n + 1):
                for k in range(-n, n + 1):
                    p = m + k * W
                    for small in ((p, p + 1, p + W), (p + 1, p + 1 + W, p + W)):
                        if clip_area(small, big) < 1e-9:
                            continue
                        vs = []
                        for q in small:
                            lam = bary(q, *big)
                            neg = [i for i in range(3) if lam[i] < -1e-9]
                            if not neg:
                                vs.append(vid(lam[0] * X[0] + lam[1] * X[1] + lam[2] * X[2]))
                                continue
                            assert len(neg) == 1, (name, a, b, lam)
                            i = neg[0]
                            j, l = (i + 1) % 3, (i + 2) % 3
                            D = P[other_face(f, f[j], f[l])]
                            r = big[j] + big[l] - big[i]
                            mu = bary(q, big[j], big[l], r)
                            assert mu.min() > -1e-9, (name, a, b, mu)
                            vs.append(vid(mu[0] * X[j] + mu[1] * X[l] + mu[2] * D))
                        assert len(set(vs)) == 3
                        tris.add(frozenset(vs))
        self.pos = np.array(pos)
        tri = []
        for t in tris:
            u, v, w = sorted(t)
            if np.cross(self.pos[v] - self.pos[u], self.pos[w] - self.pos[u]) @ (self.pos[u] + self.pos[v] + self.pos[w]) < 0:
                v, w = w, v
            tri.append((u, v, w))
        self.tri = sorted(tri)
        self.nv = len(pos)
        self._kites()

    @classmethod
    def subdivided(cls, tris, n=3, name="custom"):
        """Each triangle of an oriented triangulated closed surface cut into n^2 (class I, the (n, 0) subdivision); purely combinatorial.
        The original vertices are the tiles of degree deg(v); all new vertices have degree 6."""
        self = cls.__new__(cls)
        self.name, self.a, self.b, self.T = name, n, 0, n * n
        ids = {}

        def vid(key):
            if key not in ids:
                ids[key] = len(ids)
            return ids[key]

        def point(fi, f, i, j, k):                       # barycentric (i, j, k) / n on face f = (A, B, C)
            A, B, C = f
            if i == n: return vid(("v", A))
            if j == n: return vid(("v", B))
            if k == n: return vid(("v", C))
            if k == 0: return vid(("e", min(A, B), max(A, B), i if A < B else j))        # on A B: distance from the larger end
            if i == 0: return vid(("e", min(B, C), max(B, C), j if B < C else k))
            if j == 0: return vid(("e", min(A, C), max(A, C), i if A < C else k))
            return vid(("f", fi, i, j))

        tri = []
        for fi, f in enumerate(tris):
            for i in range(n):
                for j in range(n - i):
                    k = n - 1 - i - j
                    tri.append((point(fi, f, i + 1, j, k), point(fi, f, i, j + 1, k), point(fi, f, i, j, k + 1)))
                    if k >= 1:
                        tri.append((point(fi, f, i, j + 1, k), point(fi, f, i + 1, j, k), point(fi, f, i + 1, j + 1, k - 1)))
        self.tri = tri
        self.nv = len(ids)
        self.original = sorted(ids[k] for k in ids if k[0] == "v")
        self.orig_id = {k[1]: ids[k] for k in ids if k[0] == "v"}
        self.pos = None
        self._kites()
        return self

    def _kites(self):
        edge = {}
        for ti, t in enumerate(self.tri):
            for i in range(3):
                edge[(t[i], t[(i + 1) % 3])] = ti          # directed edge -> its triangle (each directed edge once on an oriented surface)
        assert len(edge) == 3 * len(self.tri)
        self.deg = Counter(v for t in self.tri for v in t)
        kid = {}
        self.kite = []
        for ti, t in enumerate(self.tri):
            for i in range(3):
                kid[(t[i], ti)] = len(self.kite)
                self.kite.append((t[i], ti))
        nb = np.zeros((len(self.kite), 4), int)
        for k, (v, ti) in enumerate(self.kite):
            t = self.tri[ti]
            i = t.index(v)
            a, b = t[(i + 1) % 3], t[(i + 2) % 3]
            nb[k, 0] = kid[(v, edge[(a, v)])]              # across v a: the triangle on the other side of edge v a
            nb[k, 1] = kid[(a, ti)]
            nb[k, 2] = kid[(b, ti)]
            nb[k, 3] = kid[(v, edge[(v, b)])]
        self.nb = nb
        self.kid = kid
        self.tile_kites = {}
        for k, (v, ti) in enumerate(self.kite):
            self.tile_kites.setdefault(v, []).append(k)

    def euler(self):
        E = len({frozenset(p) for t in self.tri for p in itertools.combinations(t, 2)})
        return self.nv - E + len(self.tri)

    # -----------------------------------------------------------------------------------------
    def hats(self, hands=(0, 1), strict=True):
        """all placements: list of (hand, sorted kites, strict?)"""
        out = {}
        for hand in hands:
            order, tree, adj = hat_tree(hand)
            for s in range(len(self.kite)):
                pos = [s]
                for parent, lab in tree:
                    pos.append(int(self.nb[pos[parent], lab]))
                if len(set(pos)) != 8:
                    continue
                if any(self.nb[pos[i], lab] != pos[j] for i, lab, j in adj):
                    continue                                 # cannot happen on a large surface; excludes collapsed placements on tiny ones
                inner = {(i, lab) for i, lab, j in adj}
                ps = set(pos)
                is_strict = not any(int(self.nb[pos[i], lab]) in ps and (i, lab) not in inner for i in range(8) for lab in range(4))
                if strict and not is_strict:
                    continue
                out[frozenset(pos)] = (hand, is_strict)
        return [(h, sorted(ks), st) for ks, (h, st) in out.items()]

    def order(self):
        """kites in breadth-first order from kite 0 (keeps the search front compact)"""
        seen, out, todo = {0}, [0], [0]
        while todo:
            nxt = []
            for k in todo:
                for j in self.nb[k]:
                    j = int(j)
                    if j not in seen:
                        seen.add(j); out.append(j); nxt.append(j)
            todo = nxt
        assert len(out) == len(self.kite)
        return out

    def cover(self, hands=(0, 1), strict=True, hole_tiles=(), cap=100000, node_limit=20_000_000, keep=1):
        """count exact covers of all kites outside the hole tiles.  Returns dict(count, capped, exhausted, nodes, solutions[:keep])."""
        holemask = 0
        for v in hole_tiles:
            for k in self.tile_kites[v]:
                holemask |= 1 << k
        H = self.hats(hands, strict)
        by = {}
        for hand, ks, st in H:
            mk = sum(1 << k for k in ks)
            if mk & holemask:
                continue
            for k in ks:
                by.setdefault(k, []).append((mk, hand))
        must = [k for k in self.order() if not (holemask >> k & 1)]
        if (len(must) % 8) or any(k not in by for k in must):
            return {"count": 0, "capped": False, "exhausted": True, "nodes": 0, "solutions": [], "n_hats": len(must) // 8}
        res = {"count": 0, "nodes": 0, "solutions": []}
        sol = []
        sys.setrecursionlimit(20000)

        class Stop(Exception):
            pass

        def rec(pos, occ):
            while pos < len(must) and (occ >> must[pos]) & 1:
                pos += 1
            if pos == len(must):
                res["count"] += 1
                if len(res["solutions"]) < keep:
                    res["solutions"].append(list(sol))
                if res["count"] >= cap:
                    raise Stop
                return
            res["nodes"] += 1
            if res["nodes"] > node_limit:
                raise Stop
            for mk, hand in by[must[pos]]:
                if not (mk & occ):
                    sol.append((mk, hand))
                    rec(pos + 1, occ | mk)
                    sol.pop()

        try:
            rec(0, holemask)
            exhausted = True
        except Stop:
            exhausted = False
        return {"count": res["count"], "capped": res["count"] >= cap, "exhausted": exhausted, "nodes": res["nodes"],
                "solutions": res["solutions"], "n_hats": len(must) // 8}


_TREE = {}


def hat_tree(hand):
    """(kite order, tree [(parent position, edge label)] for positions 1..7, all internal adjacencies [(i, label, j)]) of the planar hat of this hand"""
    if hand in _TREE:
        return _TREE[hand]
    c = CC.Cone("V", 6, R=4.0)
    ks = next(k for h, k in c.planar_hats if h == hand and max(abs(c.cent[i]) for i in k) < 6)

    def label(a, b):
        ca = [CC.key(p) for p in c.corners[a]]
        cb = {CC.key(p) for p in c.corners[b]}
        for i in range(4):
            if ca[i] in cb and ca[(i + 1) % 4] in cb:
                return i
        return None

    adj = []
    order = [ks[0]]
    tree = []
    i = 0
    while i < len(order):
        a = order[i]
        for b in ks:
            if b != a and label(a, b) is not None and b not in order:
                tree.append((i, label(a, b)))
                order.append(b)
        i += 1
    assert len(order) == 8
    for i, a in enumerate(order):
        for j, b in enumerate(order):
            if i != j and label(a, b) is not None:
                adj.append((i, label(a, b), j))
    _TREE[hand] = (order, tree, adj)
    return _TREE[hand]


def special_tiles(S):
    return sorted(v for v, d in S.deg.items() if d != 6)



# ---------------------------------------------------------------------------------------------
# the register on a general triangulation
# ---------------------------------------------------------------------------------------------
def torus7():
    """the 7-vertex triangulation of the torus (all degrees 6)"""
    return [t for i in range(7) for t in ((i, (i + 1) % 7, (i + 3) % 7), (i, (i + 2) % 7, (i + 3) % 7))]


def genus2():
    """two 7-vertex tori glued along a triangle: 11 vertices, chi = -2, three vertices of degree 10"""
    import t13_zero_modes as Z
    A = [tuple(t) for t in Z.oriented_faces(torus7())]
    B = [tuple(x + 7 for x in t) for t in A]
    tA, tB = A[0], B[0]
    m = {tB[0]: tA[0], tB[1]: tA[2], tB[2]: tA[1]}
    return [t for t in A if t != tA] + [tuple(m.get(x, x) for x in t) for t in B if t != tB]


def examples(big=True):
    import random
    import t13_zero_modes as Z
    ex = {"tetrahedron": base("tetrahedron")[1], "octahedron": base("octahedron")[1],
          "bipyramid": [(0, 2, 3), (0, 3, 4), (0, 4, 2), (1, 2, 3), (1, 3, 4), (1, 4, 2)],
          "torus (7 vertices)": torus7(),
          "random sphere (10 vertices)": Z.random_triangulation(10, random.Random(11))}
    if big:
        ex["icosahedron"] = base("icosahedron")[1]
        ex["genus 2 (11 vertices)"] = genus2()
        ex["stacked octahedron (14 vertices)"] = Z.octa_stacked()[0]
    return {k: Z.oriented_faces(v) for k, v in ex.items()}


def ring_states(S, sols, holes):
    """For every tiling: (number of vertices of the hat complex, {hole: frozenset of the hats of its ring}).  Faces are hats and holes; a vertex is a
    point of the kite complex where at least three boundary edges meet."""
    n = len(S.kite)

    def kite_edges(k):
        v, ti = S.kite[k]
        t = S.tri[ti]
        i = t.index(v)
        a, b = t[(i + 1) % 3], t[(i + 2) % 3]
        P = [("v", v), ("m", frozenset((v, a))), ("c", ti), ("m", frozenset((v, b)))]
        return [frozenset((P[j], P[(j + 1) % 4])) for j in range(4)]

    edges = [kite_edges(k) for k in range(n)]
    hole_of = {k: p for p in holes for k in S.tile_kites[p]}
    hat_hole = {}
    out = []
    for sol in sols:
        face = [None] * n
        state = {}
        for mk, hand in sol:
            ks = [k for k in range(n) if mk >> k & 1]
            if mk not in hat_hole:
                hs = {hole_of[int(S.nb[k, l])] for k in ks for l in range(4) if int(S.nb[k, l]) in hole_of}
                assert len(hs) == 1, hs                       # every hat touches exactly one hole: it belongs to that ring
                hat_hole[mk] = hs.pop()
            state.setdefault(hat_hole[mk], set()).add(mk)
            for k in ks:
                face[k] = mk
        for k, p in hole_of.items():
            face[k] = ("hole", p)
        deg, seen = {}, set()
        for k in range(n):
            for lab in range(4):
                if face[k] != face[int(S.nb[k, lab])] and edges[k][lab] not in seen:
                    seen.add(edges[k][lab])
                    for x in edges[k][lab]:
                        deg[x] = deg.get(x, 0) + 1
        out.append((sum(1 for d in deg.values() if d >= 3), {p: frozenset(v) for p, v in state.items()}))
    return out


def register_report(tris, name=""):
    """(3, 0) subdivision of the triangulation, its vertices as holes, one hand: count, ring sizes, and the vertex-count law."""
    S = Surface.subdivided(tris, 3, name)
    r = S.cover(hands=(0,), hole_tiles=S.original, cap=10 ** 6, keep=10 ** 6)
    rows = ring_states(S, r["solutions"], S.original)
    E = {frozenset(p) for t in tris for p in itertools.combinations(t, 2)}
    vmin = min(v for v, _ in rows)
    bottom = [st for v, st in rows if v == vmin]
    one = bottom[0]
    V0 = vmin + len(E)
    law = len(bottom) == 1
    ring_ok = True
    for v, st in rows:
        sig = {p: int(st[p] == one[p]) for p in st}
        n11 = sum(sig[S.orig_id[a]] * sig[S.orig_id[b]] for a, b in map(tuple, E))
        law &= (v == V0 - n11)
        ring_ok &= all(len(st[S.orig_id[p]]) == S.deg[S.orig_id[p]] for p in S.orig_id)
    nV = len(S.original)
    return {"name": name, "vertices": nV, "edges": len(E), "faces": len(tris), "chi": S.euler(), "degrees": sorted(S.deg[v] for v in S.original),
            "kites": len(S.kite), "hats": r["n_hats"], "tilings": r["count"], "exhausted": r["exhausted"], "is_2_pow_V": r["count"] == 2 ** nV,
            "V0": V0, "V0_is_7F": V0 == 7 * len(tris), "hats_is_3F": r["n_hats"] == 3 * len(tris), "vertex_law": bool(law),
            "ring_has_deg_hats": bool(ring_ok)}


def octahedral_survey(Tmax=37):
    rows = []
    ab = sorted(((a, b) for a in range(1, 8) for b in range(0, a + 1)), key=lambda p: p[0] ** 2 + p[0] * p[1] + p[1] ** 2)
    for a, b in ab:
        S = Surface("octahedron", a, b)
        if S.T > Tmax:
            break
        sq = special_tiles(S)
        # squares as holes: none, an antipodal pair, an adjacent pair, their complements, all six
        P = S.pos[sq]
        anti = next((i, j) for i in range(6) for j in range(i + 1, 6) if np.allclose(P[i], -P[j]))
        adj = next((i, j) for i in range(6) for j in range(i + 1, 6) if not np.allclose(P[i], -P[j]))
        choices = {"0": (), "2 opposite": anti, "2 adjacent": adj, "4 (not 2 opposite)": tuple(i for i in range(6) if i not in anti),
                   "4 (not 2 adjacent)": tuple(i for i in range(6) if i not in adj), "6": tuple(range(6))}
        row = {"a": a, "b": b, "T": S.T, "tiles": S.nv, "kites": len(S.kite)}
        for lab, ch in choices.items():
            holes = [sq[i] for i in ch]
            for hands in ((0,), (0, 1)):
                r = S.cover(hands=hands, strict=True, hole_tiles=holes, cap=100000, node_limit=20_000_000)
                assert r["exhausted"]
                row[f"holes {lab}; {len(hands)} hand"] = r["count"]
        r = S.cover(hands=(0, 1), strict=False, cap=100000, node_limit=20_000_000)
        assert r["exhausted"]
        row["no holes, hats may wrap a square; 2 hands"] = r["count"]
        rows.append(row)
    return rows


# ---------------------------------------------------------------------------------------------
def test_builder_counts():
    for name, f0, d0, n0 in (("octahedron", 8, 4, 6), ("icosahedron", 20, 5, 12), ("tetrahedron", 4, 3, 4)):
        for a, b in ((1, 0), (1, 1), (2, 0), (2, 1), (3, 0), (3, 1), (2, 2)):
            S = Surface(name, a, b)
            T = S.T
            assert len(S.tri) == f0 * T and S.euler() == 2, (name, a, b, len(S.tri))
            dc = Counter(S.deg.values())
            assert dc[d0] == n0 and dc[6] == S.nv - n0, (name, a, b, dc)


def test_kite_edges_are_involutions():
    pair = {0: 3, 3: 0, 1: 2, 2: 1}
    for S in (Surface("octahedron", 2, 1), Surface.subdivided(examples(big=False)["torus (7 vertices)"], 3)):
        for k in range(len(S.kite)):
            for lab in range(4):
                assert int(S.nb[int(S.nb[k, lab]), pair[lab]]) == k


def test_hat_trick_is_recovered():
    """icosahedral (3, 0), the 12 pentagons as holes, one hand: exactly 4096 tilings (v12, Result register); (1,1) and (2,1): none"""
    S = Surface("icosahedron", 3, 0)
    assert len(S.kite) == 540
    for hand in (0, 1):
        r = S.cover(hands=(hand,), hole_tiles=special_tiles(S), cap=10 ** 6)
        assert r["exhausted"] and r["count"] == 4096, (hand, r["count"], r["nodes"])
    for a, b in ((1, 1), (2, 1)):
        S = Surface("icosahedron", a, b)
        r = S.cover(hands=(0,), hole_tiles=special_tiles(S))
        assert r["exhausted"] and r["count"] == 0


def test_pentagons_and_triangles_cannot_be_covered():
    """odd tiles: no cover without holes (parity of S7), by exhausted search on small cases"""
    for name, a, b in (("icosahedron", 1, 1), ("tetrahedron", 2, 0), ("tetrahedron", 2, 2)):
        S = Surface(name, a, b)
        if len(S.kite) % 8:
            continue
        r = S.cover(hands=(0, 1), strict=False)
        assert r["exhausted"] and r["count"] == 0, (name, a, b, r["count"])


def test_no_hat_tiling_of_square_spheres_without_holes():
    for a, b in ((1, 0), (1, 1), (2, 0), (2, 1), (3, 0), (2, 2), (3, 1), (4, 0)):
        S = Surface("octahedron", a, b)
        r = S.cover(hands=(0, 1), strict=True)
        assert r["exhausted"] and r["count"] == 0, (a, b, r["count"])
    # the octahedral Hat Trick: (3, 0) with the six squares as holes has 2^6 tilings of one hand, and the two hands never mix
    S = Surface("octahedron", 3, 0)
    assert S.cover(hands=(0,), hole_tiles=special_tiles(S))["count"] == 64
    assert S.cover(hands=(0, 1), hole_tiles=special_tiles(S))["count"] == 128


def test_truncated_octahedron_with_two_square_holes():
    """(1, 1): 14 tiles.  With two opposite squares open, 8 hats of one hand cover the other 4 squares and the 8 hexagons, in 4 ways per hand;
    every covered square carries two hats with two kites each (a hat at a cone point of 240 degrees on a closed surface)."""
    S = Surface("octahedron", 1, 1)
    sq = special_tiles(S)
    P = S.pos[sq]
    i, j = next((i, j) for i in range(6) for j in range(i + 1, 6) if np.allclose(P[i], -P[j]))
    holes = [sq[i], sq[j]]
    for hands, n in (((0,), 4), ((1,), 4), ((0, 1), 8)):
        r = S.cover(hands=hands, hole_tiles=holes, keep=10)
        assert r["exhausted"] and r["count"] == n and r["n_hats"] == 8
        for sol in r["solutions"]:
            for p in sq:
                if p not in holes:
                    tile = sum(1 << k for k in S.tile_kites[p])
                    assert sorted(bin(mk & tile).count("1") for mk, h in sol if mk & tile) == [2, 2]


def test_register_on_any_triangulation():
    for name, tris in examples(big=False).items():
        r = register_report(tris, name)
        assert r["exhausted"] and r["is_2_pow_V"] and r["vertex_law"] and r["V0_is_7F"] and r["hats_is_3F"] and r["ring_has_deg_hats"], r
    r = register_report(examples(big=False)["random sphere (10 vertices)"])
    assert 7 in r["degrees"]                                    # a negative cone point (heptagon hole) is among them
    assert register_report(examples(big=False)["torus (7 vertices)"])["chi"] == 0


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t0 = time.time()
        t()
        print("ok  ", t.__name__, f"({time.time() - t0:.1f}s)")
    print(f"{len(tests)} checks passed")


def figure(path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    from matplotlib.collections import PatchCollection, LineCollection
    plt.rcParams.update({"font.size": 9, "axes.titlesize": 9, "legend.fontsize": 8, "savefig.dpi": 400, "savefig.bbox": "tight",
                         "axes.titleweight": "normal", "axes.titlelocation": "left", "legend.frameon": False})
    S = Surface("octahedron", 3, 0)
    sq = special_tiles(S)
    r = S.cover(hands=(0,), hole_tiles=sq, cap=10 ** 6, keep=10 ** 6)
    rows = ring_states(S, r["solutions"], sq)
    vmin = min(v for v, _ in rows)
    one = next(st for v, st in rows if v == vmin)
    zero = next(i for i, (v, st) in enumerate(rows) if all(st[p] != one[p] for p in sq))
    top = max(sq, key=lambda p: S.pos[p][2])
    flipped = next(i for i, (v, st) in enumerate(rows) if all((st[p] == one[p]) == (p == top) for p in sq))
    tints = ["#c9d6e3", "#e8d3a8", "#cfe3c9", "#e3c9d6", "#d6cfe8", "#d9d9d9"]
    U = S.pos / np.linalg.norm(S.pos, axis=1)[:, None]
    view = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1]], float)
    tilt = np.radians(28)
    Rx = np.array([[1, 0, 0], [0, np.cos(tilt), -np.sin(tilt)], [0, np.sin(tilt), np.cos(tilt)]])
    turn = np.radians(20)
    Rz = np.array([[np.cos(turn), -np.sin(turn), 0], [np.sin(turn), np.cos(turn), 0], [0, 0, 1]])
    M = Rx @ Rz

    def corners(k):
        v, ti = S.kite[k]
        t = S.tri[ti]
        i = t.index(v)
        a, b = t[(i + 1) % 3], t[(i + 2) % 3]
        pts = [U[v], U[v] + U[a], U[v] + U[a] + U[b], U[v] + U[b]]
        return [M @ (p / np.linalg.norm(p)) for p in pts]

    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.9))
    for ax, idx in zip(axes, (zero, flipped)):
        sol = r["solutions"][idx]
        st = rows[idx][1]
        patches, colors, segs = [], [], []
        for mk, hand in sol:
            ks = [k for k in range(len(S.kite)) if mk >> k & 1]
            ring = next(p for p in sq if mk in st[p])
            is_flipped = (idx == flipped and ring == top)
            col = "#1f4e79" if is_flipped else tints[sq.index(ring)]
            count = {}
            for k in ks:
                c = corners(k)
                if np.mean([p[2] for p in c]) <= 0.02:
                    continue
                patches.append(Polygon([(p[0], p[1]) for p in c], closed=True))
                colors.append(col)
                for j in range(4):
                    e = tuple(sorted(((round(c[j][0], 5), round(c[j][1], 5)), (round(c[(j + 1) % 4][0], 5), round(c[(j + 1) % 4][1], 5)))))
                    count[e] = count.get(e, 0) + 1
            segs += [e for e, m in count.items() if m == 1]
        ax.add_patch(plt.Circle((0, 0), 1.0, color="#f4f4f4", zorder=0))
        ax.add_collection(PatchCollection(patches, facecolors=colors, edgecolors=colors, linewidths=0.2))
        ax.add_collection(LineCollection(segs, colors="#222222", linewidths=0.55))
        ax.set_xlim(-1.05, 1.05); ax.set_ylim(-1.05, 1.05); ax.set_aspect("equal"); ax.axis("off")
    axes[0].set_title("Six square holes, 24 hats: all rings in state 0")
    axes[1].set_title("One ring of 4 hats flipped (dark)")
    for ax, letter in zip(axes, "ab"):
        ax.text(-0.02, 1.04, letter, transform=ax.transAxes, fontsize=10, fontweight="bold", va="bottom", ha="right")
    fig.subplots_adjust(left=0.02, right=0.98, top=0.92, bottom=0.02, wspace=0.04)
    fig.savefig(path)


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = {}
    rows = octahedral_survey()
    out["octahedral"] = rows
    keys = [k for k in rows[0] if k not in ("a", "b", "T", "tiles", "kites")]
    print("octahedral spheres (6 squares + hexagons); number of hat tilings, all searches exhausted")
    print("  (a,b)  T  kites | " + " | ".join(keys))
    for r in rows:
        print(f"  ({r['a']},{r['b']}) {r['T']:3d} {r['kites']:5d} | " + " | ".join(str(r[k]) for k in keys))
    out["register"] = []
    print("the (3,0) subdivision of a triangulation with its vertices as holes, one hand")
    for name, tris in examples().items():
        t0 = time.time()
        r = register_report(tris, name)
        out["register"].append(r)
        print(f"  {name}: V {r['vertices']}, chi {r['chi']}, degrees {r['degrees']}, hats {r['hats']}, tilings {r['tilings']} (2^V: {r['is_2_pow_V']}), "
              f"V0 = {r['V0']} = 7F: {r['V0_is_7F']}, vertex law for every tiling: {r['vertex_law']}  ({time.time() - t0:.0f}s)")
    json.dump(out, open(os.path.join(HERE, "results_square_sphere.json"), "w"), indent=1)
    if "--figure" in argv:
        figure(os.path.join(HERE, "fig_square_hat_trick.png"))
        print("wrote fig_square_hat_trick.png")


if __name__ == "__main__":
    main(sys.argv[1:])
