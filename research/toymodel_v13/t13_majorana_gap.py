#!/usr/bin/env python3
"""
toymodel_v13, stage S11: the gap assumption of the level-2 bound, tested on families of triangulated spheres.

Appendix C of `quantgravbits_arealaw.tex` (and the level-2 note in research/) bounds the entropy of a region by its boundary IF the quadratic Majorana model

        H_2(G) = -|E|/4 - (i/2) sum_<pq> s_pq gamma_p gamma_q ,      s_ab s_bc s_ca the same on every face (uniform flux),

keeps a single-particle gap as the number N of cone points grows.  That model is the level-2 skein Hamiltonian on the icosahedron; on other G it is a Definition here.
The sign pattern is a Kasteleyn orientation, built in linear time (spanning tree, then the faces peeled along the dual tree).  For G = the (n, 0) and (n, n)
subdivisions of the icosahedron, octahedron and tetrahedron (12, 6, 4 cone points of degree 5, 4, 3 among hexagonal vertices; by S9 each G is the graph of a hat register):

  * single-particle energies = singular values of A; the gap Delta_0 = the smallest; the number of modes below 0.1;
  * ground-state covariance Gamma = polar factor of A; entropy of graph balls R by Peschel's formula, fitted to  alpha |dR| + beta |R| + c.

Run:  python3 t13_majorana_gap.py     (`--tests-only` for the checks; the full run writes results_majorana_gap.json; about two minutes)
"""
from __future__ import annotations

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
import t13_square_sphere as Q      # noqa: E402


def kasteleyn(tri, nv, target=-1):
    """skew matrix A (0, +-1) with s_ab s_bc s_ca = target on every counter-clockwise face"""
    adj = {}
    for t in tri:
        for a, b in itertools.permutations(t, 2):
            adj.setdefault(a, set()).add(b)
    s = {}
    seen = {0}
    dq = deque([0])
    while dq:                                             # spanning tree: sign +1 from the smaller to the larger label
        u = dq.popleft()
        for w in adj[u]:
            if w not in seen:
                seen.add(w); dq.append(w)
                s[(min(u, w), max(u, w))] = 1
    assert len(seen) == nv
    edge_faces = {}
    for fi, t in enumerate(tri):
        for i in range(3):
            edge_faces.setdefault((min(t[i], t[(i + 1) % 3]), max(t[i], t[(i + 1) % 3])), []).append(fi)

    def sgn(a, b):
        return s[(a, b)] if a < b else -s[(b, a)]

    unknown = [sum(1 for i in range(3) if (min(t[i], t[(i + 1) % 3]), max(t[i], t[(i + 1) % 3])) not in s) for t in tri]
    todo = deque(fi for fi, u in enumerate(unknown) if u == 1)
    while todo:
        fi = todo.popleft()
        if unknown[fi] != 1:
            continue
        t = tri[fi]
        prod = 1
        miss = None
        for i in range(3):
            a, b = t[i], t[(i + 1) % 3]
            if (min(a, b), max(a, b)) in s:
                prod *= sgn(a, b)
            else:
                miss = (a, b)
        a, b = miss
        val = target * prod                              # needed value of s_ab
        s[(min(a, b), max(a, b))] = val if a < b else -val
        for fj in edge_faces[(min(a, b), max(a, b))]:
            unknown[fj] -= 1
            if unknown[fj] == 1:
                todo.append(fj)
    assert len(s) == len(edge_faces)
    A = np.zeros((nv, nv))
    for (a, b), v in s.items():
        A[a, b], A[b, a] = v, -v
    for t in tri:                                        # every face, the last one included
        assert A[t[0], t[1]] * A[t[1], t[2]] * A[t[2], t[0]] == target
    return A


def spectrum(A):
    U, sv, Vt = np.linalg.svd(A)
    return sv, U @ Vt                                    # singular values; the covariance (orthogonal and skew)


def balls(tri, nv, centre, rmax):
    adj = {}
    for t in tri:
        for a, b in itertools.permutations(t, 2):
            adj.setdefault(a, set()).add(b)
    dist = {centre: 0}
    dq = deque([centre])
    while dq:
        u = dq.popleft()
        for w in adj[u]:
            if w not in dist:
                dist[w] = dist[u] + 1; dq.append(w)
    out = []
    for r in range(1, rmax + 1):
        R = [v for v, d in dist.items() if d <= r]
        if len(R) > nv // 2:
            break
        cut = sum(1 for v in R for w in adj[v] if dist[w] > r)
        out.append((r, R, cut))
    return out, max(dist.values())


def entropy(Gam, R):
    G = Gam[np.ix_(R, R)]
    nu = np.clip(np.abs(np.linalg.eigvals(G).imag), 0, 1)
    nu = np.sort(nu)[::2]                                 # the eigenvalues come in pairs +-i nu (an unpaired one is 0 for odd |R|)
    if len(R) % 2:
        nu = np.sort(np.abs(np.linalg.eigvals(G).imag))
        nu = np.clip(np.concatenate([[nu[0]], nu[1::2]]), 0, 1)
    h = lambda x: 0.0 if x >= 1 - 1e-12 else -(1 + x) / 2 * math.log((1 + x) / 2) - (1 - x) / 2 * math.log((1 - x) / 2)
    return float(sum(h(x) for x in nu))


def analyse(name, a, b, with_entropy=True):
    S = Q.Surface(name, a, b)
    A = kasteleyn(S.tri, S.nv)
    sv, Gam = spectrum(A)
    row = {"base": name, "a": a, "b": b, "N": S.nv, "gap": float(sv.min()), "max": float(sv.max()), "below_0.1": int((sv < 0.1).sum()),
           "below_1": int((sv < 1.0).sum())}
    if with_entropy and S.nv >= 200:
        special = Q.special_tiles(S)
        pos = S.pos / np.linalg.norm(S.pos, axis=1)[:, None]
        far = int(np.argmax([min(np.linalg.norm(pos[v] - pos[p]) for p in special) for v in range(S.nv)]))
        pts = []
        for centre in (far, special[0]):
            bl, diam = balls(S.tri, S.nv, centre, 40)
            for r, R, cut in bl:
                pts.append((cut, len(R), entropy(Gam, R)))
        X = np.array([[c, n, 1.0] for c, n, _ in pts])
        y = np.array([s for _, _, s in pts])
        coef, res, *_ = np.linalg.lstsq(X, y, rcond=None)
        pred = X @ coef
        r2 = 1 - ((y - pred) ** 2).sum() / ((y - y.mean()) ** 2).sum()
        only_vol = np.linalg.lstsq(X[:, 1:], y, rcond=None)[0]
        r2v = 1 - ((y - X[:, 1:] @ only_vol) ** 2).sum() / ((y - y.mean()) ** 2).sum()
        row.update({"alpha": float(coef[0]), "beta": float(coef[1]), "R2": float(r2), "R2_volume_only": float(r2v), "regions": len(pts),
                    "max_region": int(max(n for _, n, _ in pts)), "S_per_cut_last": float(pts[len(pts) // 2 - 1][2] / pts[len(pts) // 2 - 1][0])})
    return row


def test_icosahedron():
    S = Q.Surface("icosahedron", 1, 0)
    A = kasteleyn(S.tri, S.nv)
    assert np.allclose(A @ A, -5 * np.eye(12))
    sv, Gam = spectrum(A)
    assert np.allclose(sv, math.sqrt(5)) and np.allclose(Gam, A / math.sqrt(5)) or np.allclose(Gam, -A / math.sqrt(5))


def test_kasteleyn_determinant():
    import t13_zero_modes as Z
    for name, a, b in (("octahedron", 1, 0), ("tetrahedron", 1, 0), ("octahedron", 1, 1), ("icosahedron", 1, 1)):
        S = Q.Surface(name, a, b)
        A = kasteleyn(S.tri, S.nv)
        assert round(abs(np.linalg.det(A))) == Z.matchings(S.tri, S.nv) ** 2, (name, a, b)


def test_covariance_is_a_pure_state():
    S = Q.Surface("icosahedron", 3, 0)
    sv, Gam = spectrum(kasteleyn(S.tri, S.nv))
    assert np.allclose(Gam @ Gam, -np.eye(S.nv)) and np.allclose(Gam, -Gam.T)
    assert abs(entropy(Gam, list(range(S.nv)))) < 1e-9


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(f"{len(tests)} checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    rows = []
    cases = [("icosahedron", n, 0) for n in (1, 2, 3, 4, 6, 8, 11, 14, 17, 20)] + [("icosahedron", n, n) for n in (1, 2, 4, 7, 10)]
    cases += [("octahedron", n, 0) for n in (1, 2, 4, 8, 14, 22, 30)] + [("tetrahedron", n, 0) for n in (1, 2, 5, 10, 20, 30, 40)]
    print("base (a,b)      N     gap   max   modes<0.1  modes<1 | alpha   beta     R2   (R2 volume only)  regions")
    for name, a, b in cases:
        t0 = time.time()
        r = analyse(name, a, b)
        rows.append(r)
        ent = f"| {r['alpha']:.4f} {r['beta']:+.5f} {r['R2']:.4f}   ({r['R2_volume_only']:.3f})  {r['regions']}" if "alpha" in r else "|"
        print(f"{name[:5]} ({a},{b}) {r['N']:6d}  {r['gap']:.4f} {r['max']:.3f}  {r['below_0.1']:5d} {r['below_1']:8d}  {ent}   ({time.time() - t0:.0f}s)", flush=True)
    json.dump(rows, open(os.path.join(HERE, "results_majorana_gap.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
