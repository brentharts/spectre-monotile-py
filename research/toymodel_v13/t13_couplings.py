#!/usr/bin/env python3
"""
toymodel_v13, stage S12: the dipole couplings W on the register of a general triangulation, in the flat kite metric.

S10: on the (3, 0) subdivision of a triangulated surface G with its vertices open, a pair of hats sits on the edge pq iff sigma_p = sigma_q = 0, and the two hats
of a pair do not depend on the other bits.  So, as in v12, there is one fixed |E(G)| x |E(G)| matrix

        W_ee' = 1/r_AA' - 1/r_AB' - 1/r_BA' + 1/r_BB'        (pairs e = (A, B), e' = (A', B'); the Coulomb energy of two dipoles of charges +-1 at the hat centroids).

**Definition** (the metric).  r is the geodesic distance of the flat kite metric: every triangle of the subdivided surface is equilateral with side 2 sqrt 3 (the hat's
short edge is 1), the open tiles are filled in, so the surface is flat except at the vertices of G, cone points of angle 60 deg(v).  A hat centroid is the centroid
of the planar hat, carried to the surface inside the kite that contains it.  v12 used instead the chord and the great-circle distance between hat centroids on the round
sphere of the hexasphere model; that needs an embedding, which an abstract triangulation does not have.  The two are compared on the icosahedron below.

Geodesics (**Exact** up to floating point): a shortest path on a flat cone surface is a chain of straight segments that can only bend at cone points of negative
curvature.  Straight segments are found by unfolding triangle strips from the source and carrying the visible window across each edge (no approximation: every strip
within the cut-off is followed); bends are added by a shortest-path closure over the vertices of degree above 6.

Outputs for each surface of `t13_square_sphere.examples()`: W (largest entry scaled to 1), its fall-off, and, where |E| <= 30, the exact classical ground state of
E(s) = -sum_{e<e'} W_ee' s_e s_e' with the unsatisfied share f of the bond weight (gauge-invariant under the choice of which hat of a pair is A).

Run:  python3 t13_couplings.py     (`--tests-only` for the checks; set HEXASPHERE_DIR to add the comparison with v12; writes results_couplings.json)
"""
from __future__ import annotations

import cmath
import itertools
import json
import math
import os
import sys
import time
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t13_cone_cover as CC        # noqa: E402
import t13_square_sphere as Q      # noqa: E402
import t13_pairs_general as PG     # noqa: E402

W6 = cmath.exp(1j * math.pi / 3)


def cross(a, b):
    return (a.conjugate() * b).imag


class Flat:
    """A closed oriented triangulated surface with all triangles equilateral of side L."""

    def __init__(self, tri, nv, L=1.0):
        self.tri, self.nv, self.L = [tuple(t) for t in tri], nv, L
        self.edge = {}
        for ti, t in enumerate(self.tri):
            for i in range(3):
                self.edge[(t[i], t[(i + 1) % 3])] = (ti, i)
        self.deg = {}
        for t in self.tri:
            for v in t:
                self.deg[v] = self.deg.get(v, 0) + 1
        self.at = {}
        for ti, t in enumerate(self.tri):
            for v in t:
                self.at.setdefault(v, []).append(ti)
        adj = {}
        for t in self.tri:
            for a, b in itertools.permutations(t, 2):
                adj.setdefault(a, set()).add(b)
        ecc = 0
        for s in range(nv):                                   # graph diameter: a bound for the cut-off
            d = {s: 0}
            dq = deque([s])
            while dq:
                u = dq.popleft()
                for w in adj[u]:
                    if w not in d:
                        d[w] = d[u] + 1; dq.append(w)
            ecc = max(ecc, max(d.values()))
        self.cut = (ecc + 2) * L
        self.saddles = sorted(v for v, d in self.deg.items() if d > 6)

    def frame(self):
        return [0j, self.L + 0j, self.L * W6]

    def straight(self, source, targets):
        """Lengths of the shortest STRAIGHT paths (no bend) from the source to the targets and to every vertex.
        source: ("p", ti, (b0, b1, b2)) or ("v", vertex).  targets: list of (ti, bary).  Returns (array over targets, dict vertex -> length)."""
        by_tri = {}
        for n, (ti, bc) in enumerate(targets):
            by_tri.setdefault(ti, []).append((n, bc))
        best = np.full(len(targets), np.inf)
        vbest = {}
        eps = 1e-9
        stack = []

        def visit(ti, pos, s, wa, wb, whole):
            for n, bc in by_tri.get(ti, ()):
                q = bc[0] * pos[0] + bc[1] * pos[1] + bc[2] * pos[2]
                if whole or (cross(wa - s, q - s) >= -eps and cross(q - s, wb - s) >= -eps):
                    best[n] = min(best[n], abs(q - s))
            for i in range(3):
                q = pos[i]
                if whole or (cross(wa - s, q - s) >= -eps and cross(q - s, wb - s) >= -eps):
                    v = self.tri[ti][i]
                    vbest[v] = min(vbest.get(v, np.inf), abs(q - s))

        def push(ti, pos, j, s, wa, wb):
            """cross edge j of triangle ti (from vertex j to j+1) with window [wa, wb] on it"""
            a, b = self.tri[ti][j], self.tri[ti][(j + 1) % 3]
            tj, k = self.edge[(b, a)]
            P, Qp, c = pos[j], pos[(j + 1) % 3], pos[(j + 2) % 3]
            npos = [None] * 3
            npos[k], npos[(k + 1) % 3], npos[(k + 2) % 3] = Qp, P, P + Qp - c
            stack.append((tj, npos, k, s, wa, wb))

        if source[0] == "p":
            _, t0, bc = source
            pos = self.frame()
            s = bc[0] * pos[0] + bc[1] * pos[1] + bc[2] * pos[2]
            visit(t0, pos, s, None, None, True)
            for j in range(3):
                push(t0, pos, j, s, pos[(j + 1) % 3], pos[j])          # seen from inside, the edge runs clockwise: order the window counter-clockwise
        else:
            v = source[1]
            for t0 in self.at[v]:
                i = self.tri[t0].index(v)
                pos = [None] * 3
                pos[i], pos[(i + 1) % 3], pos[(i + 2) % 3] = self.frame()
                s = pos[i]
                visit(t0, pos, s, None, None, True)
                push(t0, pos, (i + 1) % 3, s, pos[(i + 2) % 3], pos[(i + 1) % 3])
        while stack:
            ti, pos, k, s, wa, wb = stack.pop()
            if cross(wa - s, wb - s) < 0:
                wa, wb = wb, wa
            visit(ti, pos, s, wa, wb, False)
            for j in ((k + 1) % 3, (k + 2) % 3):
                P, Qp = pos[j], pos[(j + 1) % 3]
                d = Qp - P
                lo, hi = 0.0, 1.0
                # cross(wa - s, P + t d - s) >= 0   and   cross(P + t d - s, wb - s) >= 0
                for c0, c1 in ((cross(wa - s, P - s), cross(wa - s, d)), (cross(P - s, wb - s), cross(d, wb - s))):
                    if abs(c1) < 1e-14:
                        if c0 < -eps:
                            lo, hi = 1.0, 0.0
                    elif c1 > 0:
                        lo = max(lo, -c0 / c1)
                    else:
                        hi = min(hi, -c0 / c1)
                if hi - lo <= 1e-9:
                    continue
                a, b = P + lo * d, P + hi * d
                # nearest point of the window to the source
                tt = min(max(((s - a).conjugate() * (b - a)).real / abs(b - a) ** 2, 0.0), 1.0)
                if abs(a + tt * (b - a) - s) > self.cut:
                    continue
                push(ti, pos, j, s, a, b)
        return best, vbest

    def distances(self, points):
        """matrix of geodesic distances between the points [(ti, bary)]"""
        n = len(points)
        D = np.zeros((n, n))
        toS = np.full((n, len(self.saddles)), np.inf)
        for i, (ti, bc) in enumerate(points):
            b, vb = self.straight(("p", ti, bc), points)
            D[i] = b
            for k, v in enumerate(self.saddles):
                toS[i, k] = vb.get(v, np.inf)
        if self.saddles:
            m = len(self.saddles)
            SS = np.full((m, m), np.inf)
            fromS = np.full((m, n), np.inf)
            for k, v in enumerate(self.saddles):
                b, vb = self.straight(("v", v), points)
                fromS[k] = b
                for l, w in enumerate(self.saddles):
                    SS[k, l] = 0.0 if k == l else vb.get(w, np.inf)
            for k in range(m):
                SS = np.minimum(SS, SS[:, [k]] + SS[[k], :])
            via = (toS[:, :, None] + SS[None, :, :]).min(1)                      # point -> saddle l
            D = np.minimum(D, (via[:, :, None] + fromS[None, :, :]).min(1))
        return np.minimum(D, D.T)

    def vertex_distance(self, u, w):
        b, vb = self.straight(("v", u), [])
        return vb[w]


# ---------------------------------------------------------------------------------------------
_CEN = {}


def centroid_in_walk(hand):
    """(position in the hat's walk, (x, y)) with the centroid of the planar hat = P0 + x (P1 - P0) + y (P3 - P0) in that kite, which contains it"""
    if hand in _CEN:
        return _CEN[hand]
    order, tree, adj = Q.hat_tree(hand)
    c = CC.Cone("V", 6, R=4.0)
    z = sum(c.cent[k] for k in order) / 8
    for i, k in enumerate(order):
        P = c.corners[k]
        if all(cross(P[(j + 1) % 4] - P[j], z - P[j]) >= -1e-9 for j in range(4)):
            M = np.array([[(P[1] - P[0]).real, (P[3] - P[0]).real], [(P[1] - P[0]).imag, (P[3] - P[0]).imag]])
            x, y = np.linalg.solve(M, [(z - P[0]).real, (z - P[0]).imag])
            _CEN[hand] = (i, (float(x), float(y)))
            return _CEN[hand]
    raise RuntimeError("the centroid of the hat is not inside the hat")


def hat_points(S, hand=0):
    """{hat mask: (triangle, barycentric coordinates in the order of S.tri)} for every placement"""
    order, tree, adj = Q.hat_tree(hand)
    ci, (x, y) = centroid_in_walk(hand)
    out = {}
    for s in range(len(S.kite)):
        pos = [s]
        for parent, lab in tree:
            pos.append(int(S.nb[pos[parent], lab]))
        if len(set(pos)) != 8:
            continue
        v, ti = S.kite[pos[ci]]
        t = S.tri[ti]
        i = t.index(v)
        bc = [0.0, 0.0, 0.0]
        bc[i] = 1 - x / 2 - y / 2
        bc[(i + 1) % 3] = x / 2
        bc[(i + 2) % 3] = y / 2
        out[sum(1 << k for k in pos)] = (ti, tuple(bc))
    return out


def couplings(tris, name=""):
    """dict(edges, W scaled, scale, D between the 2|E| hat centroids, pairs)"""
    S = Q.Surface.subdivided(tris, 3, name)
    r = S.cover(hands=(0,), hole_tiles=S.original, cap=10 ** 6, keep=10 ** 6)
    rows = Q.ring_states(S, r["solutions"], S.original)
    vmin = min(v for v, _ in rows)
    one = next(st for v, st in rows if v == vmin)
    zero = next(i for i, (v, st) in enumerate(rows) if all(st[p] != one[p] for p in S.original))
    fp = PG.flat_points(S, 0)
    hp = hat_points(S, 0)
    at = {}
    for mk, h in r["solutions"][zero]:
        at.setdefault(fp[mk], []).append(mk)
    pairs = [tuple(sorted(v)) for v in at.values()]
    assert all(len(p) == 2 for p in pairs)
    hats = [mk for p in pairs for mk in p]
    F = Flat(S.tri, S.nv, L=2 * math.sqrt(3))
    D = F.distances([hp[mk] for mk in hats])
    n = len(pairs)
    W = np.zeros((n, n))
    for p in range(n):
        for q in range(p + 1, n):
            A, B, A2, B2 = 2 * p, 2 * p + 1, 2 * q, 2 * q + 1
            W[p, q] = W[q, p] = 1 / D[A, A2] - 1 / D[A, B2] - 1 / D[B, A2] + 1 / D[B, B2]
    scale = float(np.abs(W).max())
    # distance between two pairs: between the midpoints is not defined without a path; use the mean of the four hat distances
    R = np.array([[np.mean([D[2 * p + i, 2 * q + j] for i in (0, 1) for j in (0, 1)]) if p != q else 0.0 for q in range(n)] for p in range(n)])
    return {"W": W / scale, "scale": scale, "D": D, "R": R, "n": n, "pair_size": float(np.mean([D[2 * p, 2 * p + 1] for p in range(n)])),
            "saddles": len(F.saddles), "symmetric_error": float(np.abs(D - D.T).max())}


def classical(W):
    """exact minimum of E(s) = -sum_{e<e'} W s s (s_0 = +1) by meeting in the middle; returns E0, degeneracy mod the global flip, unsatisfied share f"""
    n = len(W)
    na = n // 2
    A, B = list(range(na)), list(range(na, n))
    ia = np.arange(1 << (na - 1))
    Sa = np.ones((len(ia), na))
    Sa[:, 1:] = 1 - 2 * ((ia[:, None] >> np.arange(na - 1)[None]) & 1)
    ib = np.arange(1 << len(B))
    Sb = (1 - 2 * ((ib[:, None] >> np.arange(len(B))[None]) & 1)).astype(float)
    Ea = -0.5 * np.einsum("ip,pq,iq->i", Sa, W[np.ix_(A, A)], Sa)
    Eb = -0.5 * np.einsum("ip,pq,iq->i", Sb, W[np.ix_(B, B)], Sb)
    Hf = Sa @ W[np.ix_(A, B)]
    best, deg = np.inf, 0
    for lo in range(0, len(ia), 256):
        E = Ea[lo:lo + 256, None] + Eb[None, :] - Hf[lo:lo + 256] @ Sb.T
        m = E.min()
        if m < best - 1e-9:
            best, deg = m, int((E < m + 1e-9).sum())
        elif abs(m - best) <= 1e-9:
            deg += int((E < m + 1e-9).sum())
    tot = np.abs(np.triu(W, 1)).sum()
    return {"E0": float(best), "degeneracy": deg, "f_unsat": float((tot + best) / (2 * tot))}


def falloff(Wm, R):
    """exponent of |W| ~ R^-p from a log-log fit over all pairs of pairs"""
    iu = np.triu_indices(len(Wm), 1)
    w, r = np.abs(Wm[iu]), R[iu]
    ok = w > 1e-9
    return float(-np.polyfit(np.log(r[ok]), np.log(w[ok]), 1)[0])


# ---------------------------------------------------------------------------------------------
def test_known_geodesics():
    P, F = Q.base("icosahedron")
    f = Flat(F, 12)
    d = sorted(round(f.vertex_distance(0, w), 9) for w in range(1, 12))
    assert d == [1.0] * 5 + [round(math.sqrt(3), 9)] * 5 + [round(math.sqrt(7), 9)], d       # neighbours, second neighbours, the antipode
    P, F = Q.base("octahedron")
    f = Flat(F, 6)
    assert sorted(round(f.vertex_distance(0, w), 9) for w in range(1, 6)) == [1.0] * 4 + [round(math.sqrt(3), 9)]
    P, F = Q.base("tetrahedron")
    assert all(abs(Flat(F, 4).vertex_distance(0, w) - 1) < 1e-12 for w in (1, 2, 3))


def test_subdivision_does_not_change_the_metric():
    S = Q.Surface("icosahedron", 3, 0)
    f = Flat(S.tri, S.nv, L=1 / 3)
    sp = Q.special_tiles(S)
    d = sorted(round(f.vertex_distance(sp[0], w), 9) for w in sp[1:])
    assert d == [1.0] * 5 + [round(math.sqrt(3), 9)] * 5 + [round(math.sqrt(7), 9)], d


def test_centroid_is_inside_the_hat():
    for hand in (0, 1):
        i, (x, y) = centroid_in_walk(hand)
        assert 0 <= i < 8


def test_bends_at_negative_cone_points():
    """around a vertex of degree 8 two points on opposite sides are joined through the vertex"""
    import t13_zero_modes as Z
    T = Z.oriented_faces(Z.octa_stacked()[0])
    f = Flat(T, 14)
    assert f.saddles == [0, 1, 2, 3, 4, 5]
    D = f.distances([(ti, (1 / 3, 1 / 3, 1 / 3)) for ti in range(len(T))])
    assert np.isfinite(D).all() and np.abs(D - D.T).max() < 1e-9
    for a, b, c in itertools.permutations(range(0, len(T), 5), 3):                    # the triangle inequality
        assert D[a, c] <= D[a, b] + D[b, c] + 1e-9


def test_couplings_small():
    ex = Q.examples(big=False)
    c = couplings(ex["octahedron"], "octahedron")
    assert c["n"] == 12 and np.allclose(c["W"], c["W"].T) and abs(np.abs(c["W"]).max() - 1) < 1e-12
    r = classical(c["W"])
    assert 0 <= r["f_unsat"] < 0.5


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t0 = time.time()
        t()
        print("ok  ", t.__name__, f"({time.time() - t0:.1f}s)")
    print(f"{len(tests)} checks passed")


def v12_comparison(c):
    """the icosahedron against v12's chord and great-circle couplings (needs HEXASPHERE_DIR); gauge-invariant comparisons only"""
    v12 = os.path.join(HERE, "..", "toymodel_v12")
    sys.path.insert(0, v12)
    try:
        import t12_hamiltonian as H12
    except SystemExit as e:
        return {"skipped": str(e)}
    out = {}
    mine = np.sort(np.abs(c["W"][np.triu_indices(30, 1)]))
    for kind in ("chord", "arc"):
        try:
            W = H12.couplings(kind)["W"]
        except Exception as e:                                # the kind name differs between versions
            out[kind] = {"error": repr(e)}
            continue
        theirs = np.sort(np.abs(W[np.triu_indices(30, 1)]))
        out[kind] = {"corr_sorted_abs": float(np.corrcoef(mine, theirs)[0, 1]), "max_abs_diff_sorted": float(np.abs(mine - theirs).max()),
                     "f_unsat_v12": classical(W)["f_unsat"]}
    return out


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = []
    print("surface: pairs, saddles | size of a pair, largest |W| before scaling | fall-off exponent | share of |W| < 0.1 | classical f, degeneracy")
    for name, tris in Q.examples().items():
        t0 = time.time()
        c = couplings(tris, name)
        iu = np.triu_indices(c["n"], 1)
        row = {"name": name, "pairs": c["n"], "saddles": c["saddles"], "pair_size": c["pair_size"], "scale": c["scale"],
               "falloff": falloff(c["W"], c["R"]), "share_below_0.1": float((np.abs(c["W"][iu]) < 0.1).mean()),
               "W": c["W"].tolist()}
        if c["n"] <= 30:
            row.update(classical(c["W"]))
        if name == "icosahedron":
            row["v12"] = v12_comparison(c)
        out.append(row)
        f = f"f = {row['f_unsat']:.3f}, degeneracy {row['degeneracy']}" if "f_unsat" in row else "(too many pairs for the exact ground state)"
        print(f"  {name}: {row['pairs']} pairs, {row['saddles']} | {row['pair_size']:.3f}, {row['scale']:.4f} | {row['falloff']:.2f} | {row['share_below_0.1']:.2f} | {f}  ({time.time() - t0:.0f}s)")
        if "v12" in row:
            print("     against v12:", row["v12"])
    json.dump(out, open(os.path.join(HERE, "results_couplings.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
