#!/usr/bin/env python3
"""toymodel_v15, S2c: the three limits stated with the gauging map (S2, S2b).

A.  What Hamiltonian does the map carry?  In the basis of link fluxes x_e = +-1 (the physical states of the
    Gauss law) the paper's H_gauge is

        -Gamma sum_e F_e + g sum_p [prod_{e at p} x_e = -1] - K sum_f B_f - J sum_e n_e x_e - kappa (...),

    F_e the flip of x_e (the pair move), B_f the flip of the three links of a triangle.  Claim tested: with
    J = kappa = 0 it commutes with every B_f and, on the flat sector B_f = +1, has the spectrum of the
    transverse-field Ising model  -Gamma sum_<pq> Z_p Z_q - (g/2) sum_p X_p + g V/2 - K F  on the even sector.
    And the J term leaves the flat sector.  So the map is a duality to another model, not a symmetry.

    Iterating it: phi* phi is, up to a factor 2, a projection.  Tested.

B.  Is the circuit of S2b locality-preserving in both directions?  It is a linear map L over F_2 on (spins,
    links).  Range of L and of its inverse: the largest graph distance between an output and an input it
    depends on.  For the trace (many roots, parent chosen nearest to a root) and for one root.

C.  Roots of the trace forward and backward: all 40320 orders of the children at level 2 and 3; level 6.

    python3 t15_limits.py [--tests-only]
"""
from __future__ import annotations

import itertools
import json
import os
import sys
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v14"))
sys.path.insert(0, HERE)
import t14_collar as C  # noqa: E402
import t14_gates as G  # noqa: E402
import t15_gauging as Q  # noqa: E402
import t15_sequential as S  # noqa: E402


# ----------------------------------------------------------------------------------------------- A
def gauge_hamiltonian(nv, E, Gamma, g, K, J=0.0):
    """H_gauge on the 2^|E| flux configurations (bit i of the index set: x_i = -1); kappa = 0"""
    m = len(E)
    dim = 2 ** m
    tri = Q.triangles(nv, E)
    star = [sum(1 << i for i, e in enumerate(E) if p in e) for p in range(nv)]
    loop = [sum(1 << E.index(tuple(sorted(x))) for x in ((a, b), (b, c), (a, c))) for a, b, c in tri]
    idx = np.arange(dim)
    par = lambda mask: np.array([bin(int(v)).count("1") & 1 for v in (idx & mask)])
    charge = [par(s) for s in star]                            # 1 - sigma_p: 1 iff the product of x at p is -1
    H = np.zeros((dim, dim))
    diag = g * sum(charge).astype(float)
    if J:
        for i, (a, b) in enumerate(E):
            diag = diag - J * charge[a] * charge[b] * (1.0 - 2 * ((idx >> i) & 1))      # n_e = (1 - sigma_a)(1 - sigma_b), times x_e
    H[idx, idx] = diag
    for i in range(m):
        H[idx ^ (1 << i), idx] -= Gamma
    for l in loop:
        H[idx ^ l, idx] -= K
    return H, loop


def ising_even(nv, E, Gamma, g):
    """-Gamma sum Z Z - (g/2) sum X + g V / 2 on the sector where the flip of all spins is +1"""
    dim = 2 ** nv
    idx = np.arange(dim)
    H = np.zeros((dim, dim))
    zz = np.zeros(dim)
    for a, b in E:
        zz += (1.0 - 2 * ((idx >> a) & 1)) * (1.0 - 2 * ((idx >> b) & 1))
    H[idx, idx] = -Gamma * zz + g * nv / 2
    for p in range(nv):
        H[idx ^ (1 << p), idx] -= g / 2
    eta = np.zeros((dim, dim))
    eta[idx ^ (dim - 1), idx] = 1.0
    P = (np.eye(dim) + eta) / 2
    w, v = np.linalg.eigh(P)
    Qm = v[:, w > 0.5]
    return np.linalg.eigvalsh(Qm.T @ H @ Qm)


def duality_check(name, nv, E, Gamma, g, K):
    H, loops = gauge_hamiltonian(nv, E, Gamma, g, K)
    dim = len(H)
    idx = np.arange(dim)
    commute = all(np.array_equal(H[np.ix_(idx ^ l, idx ^ l)], H) for l in loops)        # B_f is the permutation x -> x + loop
    group = [0]
    for l in loops:
        if l not in group:
            group = group + [v ^ l for v in group if (v ^ l) not in group]
    group = sorted(set(group))
    reps = sorted({min(int(x) ^ c for c in group) for x in idx})
    Qm = np.zeros((dim, len(reps)))                                                     # the flat sector: sums over the orbits of the loops
    for j, r in enumerate(reps):
        Qm[[r ^ c for c in group], j] = 1 / np.sqrt(len(group))
    flat = np.linalg.eigvalsh(Qm.T @ H @ Qm)
    ising = ising_even(nv, E, Gamma, g) - K * len(loops)
    HJ, _ = gauge_hamiltonian(nv, E, Gamma, g, K, J=0.3)
    v = HJ @ Qm
    leak = float(np.linalg.norm(v - Qm @ (Qm.T @ v)))
    return {"graph": name, "Gamma": Gamma, "g": g, "K": K, "flat_dimension": int(Qm.shape[1]), "commutes_with_every_B": bool(commute),
            "largest_difference_of_spectra": float(np.max(np.abs(np.sort(flat) - np.sort(ising)))), "J_term_leaves_the_flat_sector_norm": leak}


def iteration_check(nv, E):
    g = Q.Gauging(nv, E)
    rng = np.random.default_rng(1)
    a = rng.normal(size=(g.dv, g.dv))
    one = g.phi_dual(g.phi(a))
    two = g.phi_dual(g.phi(one))
    return bool(np.allclose(two, 2 * one))


# ----------------------------------------------------------------------------------------------- B
def graph_distances(n, edges, sources):
    nb = G.neighbours(n, edges)
    dist = np.full(n, -1)
    dq = deque()
    for s in sources:
        dist[s] = 0
        dq.append(s)
    while dq:
        u = dq.popleft()
        for v in nb[u]:
            if dist[v] < 0:
                dist[v] = dist[u] + 1
                dq.append(v)
    return dist


def circuit(n, edges, order, parent):
    """L over F_2 for the two layers, with the given parent of each tile (None: a root)"""
    m = len(edges)
    link = {}
    for i, (a, b) in enumerate(edges):
        link[(a, b)] = link[(b, a)] = n + i
    L = np.eye(n + m, dtype=np.uint8)
    for a, b in edges:
        L[link[(a, b)]] ^= L[a] ^ L[b]
    for t in order[::-1]:
        if parent[t] is not None:
            L[t] ^= L[parent[t]] ^ L[link[(t, parent[t])]]
    return L


def inverse_f2(L):
    n = len(L)
    A = np.concatenate([L.copy(), np.eye(n, dtype=np.uint8)], axis=1)
    for c in range(n):
        piv = c + int(np.argmax(A[c:, c]))
        assert A[piv, c] == 1
        if piv != c:
            A[[c, piv]] = A[[piv, c]]
        rows = np.nonzero(A[:, c])[0]
        rows = rows[rows != c]
        A[rows] ^= A[c]
    return A[:, n:]


def ranges(n, edges, order, parent):
    """largest distance (in tiles) between an output of the circuit and an input it depends on, for the circuit and for its inverse"""
    L = circuit(n, edges, order, parent)
    Li = inverse_f2(L)
    place = [[v] for v in range(n)] + [[a, b] for a, b in edges]            # where each bit sits
    nb = G.neighbours(n, edges)
    cache = {}

    def dist_from(v):
        if v not in cache:
            cache[v] = graph_distances(n, edges, [v])
        return cache[v]

    def rng_of(M):
        worst = 0
        for i in range(len(M)):
            cols = np.nonzero(M[i])[0]
            for v in place[i]:
                d = dist_from(v)
                for c in cols:
                    worst = max(worst, min(int(d[u]) for u in place[c]))
        return worst
    return rng_of(L), rng_of(Li)


def trace_parents(n, edges, order):
    """parent = the earlier neighbour nearest to a root (ties: the earliest); returns (parent, depth)"""
    pos = {t: i for i, t in enumerate(order)}
    nb = G.neighbours(n, edges)
    par, depth = {}, {}
    for t in order:
        earlier = sorted((s for s in nb[t] if pos[s] < pos[t]), key=lambda s: (depth[s], pos[s]))
        par[t] = earlier[0] if earlier else None
        depth[t] = depth[earlier[0]] + 1 if earlier else 0
    return par, depth


def one_root_parents(n, edges, root):
    """a breadth-first tree from one root; returns (order of visit, parent)"""
    nb = G.neighbours(n, edges)
    par = {root: None}
    order = [root]
    dq = deque([root])
    while dq:
        u = dq.popleft()
        for v in sorted(nb[u]):
            if v not in par:
                par[v] = u
                order.append(v)
                dq.append(v)
    return order, par


# ----------------------------------------------------------------------------------------------- C
def roots(n, nb, order):
    pos = np.empty(n, int)
    pos[order] = np.arange(n)
    return int(sum(1 for t in range(n) if not any(pos[s] < pos[t] for s in nb[t])))


def all_orders(k):
    pt = C.patch(k)
    n = len(pt["cen"])
    nb = G.neighbours(n, pt["edges"])
    d = pt["digits"]
    out = []
    for rank in itertools.permutations(range(8)):
        key = np.zeros(n, dtype=np.int64)
        r = np.array(rank)
        for col in range(d.shape[1]):
            key = key * 8 + r[d[:, col]]
        order = np.lexsort((np.arange(n), key))
        out.append((roots(n, nb, order), roots(n, nb, order[::-1])))
    return np.array(out)


# ---------------------------------------------------------------------------------------------
def test_gauge_model_on_flat_states_is_the_ising_model():
    r = duality_check("K4", *Q.k4(), Gamma=1.0, g=0.7, K=0.4)
    assert r["commutes_with_every_B"] and r["flat_dimension"] == 8 and r["largest_difference_of_spectra"] < 1e-10 and r["J_term_leaves_the_flat_sector_norm"] > 0.1, r


def test_iterating_the_map_stops_after_one_step():
    assert iteration_check(*Q.k4()) and iteration_check(*Q.octahedron())


def test_circuit_ranges_on_level_2():
    pt = C.patch(2)
    n = len(pt["cen"])
    order = list(range(n))
    par, depth = trace_parents(n, pt["edges"], order)
    assert S.check(n, pt["edges"], order)[0]
    r = ranges(n, pt["edges"], order, par)
    assert r[0] == 1 and r[1] == max(depth.values()), (r, max(depth.values()))
    o1, p1 = one_root_parents(n, pt["edges"], 0)
    r1 = ranges(n, pt["edges"], o1, p1)
    ecc = int(graph_distances(n, pt["edges"], [0]).max())
    assert r1[0] == 1 and r1[1] == ecc, (r1, ecc)


def test_inverse_over_f2():
    rng = np.random.default_rng(0)
    while True:
        M = rng.integers(0, 2, size=(12, 12)).astype(np.uint8)
        if round(abs(np.linalg.det(M.astype(float)))) % 2 == 1:
            break
    assert np.array_equal((M.astype(int) @ inverse_f2(M).astype(int)) % 2, np.eye(12, dtype=int))


def run_tests():
    tests = [v for n, v in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = {"duality": [], "ranges": {}, "roots": {}}
    for name, (nv, E) in (("K4", Q.k4()), ("octahedron", Q.octahedron())):
        for Gamma, g, K in ((1.0, 0.7, 0.4), (0.3, 1.5, 1.0), (1.0, 0.0, 0.2)):
            r = duality_check(name, nv, E, Gamma, g, K)
            out["duality"].append(r)
            print(r)
    out["iteration_stops"] = {"K4": iteration_check(*Q.k4()), "octahedron": iteration_check(*Q.octahedron())}
    print("phi* phi applied twice is twice phi* phi:", out["iteration_stops"])

    for k in (2, 3):
        pt = C.patch(k)
        n = len(pt["cen"])
        res = {}
        for name, order in (("forward", list(range(n))), ("backward", list(range(n))[::-1])):
            par, depth = trace_parents(n, pt["edges"], order)
            res[name] = {"roots": sum(1 for p in par.values() if p is None), "range_of_circuit_and_inverse": list(ranges(n, pt["edges"], order, par))}
        o1, p1 = one_root_parents(n, pt["edges"], 0)
        res["one_root"] = {"range_of_circuit_and_inverse": list(ranges(n, pt["edges"], o1, p1)), "eccentricity_of_the_root": int(graph_distances(n, pt["edges"], [0]).max())}
        out["ranges"][str(k)] = res
        print(f"level {k}: ranges (circuit, inverse): {res}")
    for k in (4, 5):                                          # the inverse range is the depth of the tree (checked at levels 2 and 3)
        pt = C.patch(k)
        n = len(pt["cen"])
        f = max(trace_parents(n, pt["edges"], list(range(n)))[1].values())
        b = max(trace_parents(n, pt["edges"], list(range(n))[::-1])[1].values())
        out["ranges"][str(k)] = {"tree_depth_forward": f, "tree_depth_backward": b, "eccentricity_of_the_first_tile": int(graph_distances(n, pt["edges"], [0]).max())}
        print(f"level {k}: tree depth forward {f}, backward {b}; one root at the first tile: {out['ranges'][str(k)]['eccentricity_of_the_first_tile']}")

    for k in (2, 3):
        a = all_orders(k)
        f, b = a[:, 0], a[:, 1]
        out["roots"][f"all_orders_level_{k}"] = {"orders": len(a), "trace": [int(f[0]), int(b[0])], "forward_min_median_max": [int(f.min()), float(np.median(f)), int(f.max())],
                                                 "backward_min_median_max": [int(b.min()), float(np.median(b)), int(b.max())],
                                                 "forward_fewer": int((f < b).sum()), "equal": int((f == b).sum()), "backward_fewer": int((f > b).sum()),
                                                 "orders_with_no_more_roots_than_the_trace_forward": int((f <= f[0]).sum()),
                                                 "orders_with_no_more_roots_than_the_trace_in_both": int(((f <= f[0]) & (b <= b[0])).sum()),
                                                 "orders_with_fewer_total_roots": int(((f + b) < (f[0] + b[0])).sum()),
                                                 "histogram_forward": np.bincount(f).tolist(), "histogram_backward": np.bincount(b).tolist()}
        print(f"level {k}, all 40320 orders of the children:", {q: w for q, w in out["roots"][f"all_orders_level_{k}"].items() if not q.startswith("histogram")})
    counts = {}
    for k in (2, 3, 4, 5, 6):
        pt = C.patch(k)
        n = len(pt["cen"])
        nb = G.neighbours(n, pt["edges"])
        counts[str(k)] = {"tiles": n, "forward": roots(n, nb, np.arange(n)), "backward": roots(n, nb, np.arange(n)[::-1])}
        print(f"level {k}: roots", counts[str(k)])
    out["roots"]["by_level"] = counts
    json.dump(out, open(os.path.join(HERE, "results_limits.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
