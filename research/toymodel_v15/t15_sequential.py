#!/usr/bin/env python3
"""toymodel_v15, S2b: the gauging map as a sequential circuit along a curve.

Spins on the vertices of a graph, link variables on its edges, all links starting at 0 (no wall).  Two layers
of reversible gates, written for bits (s = 0, 1; a wall is s_p + s_q mod 2):

    1.  for every link pq:                     link_pq += s_p + s_q          (any order: these commute)
    2.  for every vertex p, LAST visited first: s_p += s_parent + link(p, parent)

where the parent of p is a neighbour that the curve visited before p.  Step 2 empties the spin of p as long as
its parent has not been emptied yet, which is why it has to run against the curve.  A vertex with no earlier
neighbour has no parent: a root.  After the circuit the links hold the domain walls and only the roots still
hold their spin.  With one root this is the unitary map of S2 with the root as the hole; the non-invertible
map of the closed surface is this circuit followed by forgetting the root.  The inverse (from walls back to
spins) runs along the curve, roots first.

Measured: that the circuit does this (exactly, over F_2, as a linear map); the number of roots of the trace on
the tile graph of a Spectre patch, read forward and backward, against other orders.

    python3 t15_sequential.py [--tests-only]
"""
from __future__ import annotations

import json
import os
import random
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v14"))
sys.path.insert(0, HERE)
import t14_collar as C  # noqa: E402
import t14_gates as G  # noqa: E402
import t15_gauging as Q  # noqa: E402


def parents(n, edges, order):
    """for each vertex the neighbour visited most recently before it (None for a root), and the list of roots"""
    pos = {t: i for i, t in enumerate(order)}
    nb = G.neighbours(n, edges)
    par = {}
    for t in order:
        earlier = [s for s in nb[t] if pos[s] < pos[t]]
        par[t] = max(earlier, key=pos.get) if earlier else None
    return par, [t for t in order if par[t] is None]


def circuit_matrix(n, edges, order):
    """the linear map over F_2 of the circuit on (n spins, len(edges) links): a 0/1 matrix acting on column vectors"""
    m = len(edges)
    link = {e: n + i for i, e in enumerate(edges)}
    link.update({(b, a): i for (a, b), i in list(link.items())})
    L = np.eye(n + m, dtype=np.uint8)
    for a, b in edges:                                   # layer 1
        L[link[(a, b)]] ^= L[a] ^ L[b]
    par, roots = parents(n, edges, order)
    for t in order[::-1]:                                # layer 2, against the curve
        if par[t] is not None:
            L[t] ^= L[par[t]] ^ L[link[(t, par[t])]]
    return L, roots


def check(n, edges, order):
    """does the circuit send (s, 0) to (s on the roots only, walls of s)?"""
    L, roots = circuit_matrix(n, edges, order)
    A = L[:, :n]                                         # action on the spins, links starting at 0
    spins_out, links_out = A[:n], A[n:]
    want_spins = np.zeros((n, n), np.uint8)
    for r in roots:
        want_spins[r, r] = 1
    want_links = np.zeros((len(edges), n), np.uint8)
    for i, (a, b) in enumerate(edges):
        want_links[i, a] = want_links[i, b] = 1
    return bool(np.array_equal(spins_out, want_spins) and np.array_equal(links_out, want_links)), len(roots)


def causal_stats(n, edges, order):
    pos = {t: i for i, t in enumerate(order)}
    nb = G.neighbours(n, edges)
    roots, near, far = 0, {}, {}
    for t in order:
        earlier = [s for s in nb[t] if pos[s] < pos[t]]
        if not earlier:
            roots += 1
        near[t] = 1 + min(near[s] for s in earlier) if earlier else 0
        far[t] = 1 + max(far[s] for s in earlier) if earlier else 0
    return {"roots": roots, "largest_distance_to_a_root": max(near.values()), "longest_chain": max(far.values())}


# ---------------------------------------------------------------------------------------------
def test_circuit_on_the_octahedron_is_the_punctured_map():
    nv, E = Q.octahedron()
    order = [5, 1, 0, 2, 3, 4]                           # every vertex after the first has an earlier neighbour
    ok, roots = check(nv, E, order)
    assert ok and roots == 1
    L, r = circuit_matrix(nv, E, order)
    for s in range(64):                                  # all spin configurations: links end as the walls, spins as the root's spin alone
        v = np.array([(s >> p) & 1 for p in range(nv)] + [0] * len(E), np.uint8)
        w = (L.astype(int) @ v) % 2
        assert list(w[:nv]) == [int(p == 5) * v[5] for p in range(nv)]
        assert list(w[nv:]) == [(v[a] + v[b]) % 2 for a, b in E]


def test_wrong_direction_fails():
    """running layer 2 along the curve instead of against it does not empty the spins"""
    nv, E = Q.octahedron()
    order = [5, 1, 0, 2, 3, 4]
    m = len(E)
    link = {e: nv + i for i, e in enumerate(E)}
    link.update({(b, a): i for (a, b), i in list(link.items())})
    L = np.eye(nv + m, dtype=np.uint8)
    for a, b in E:
        L[link[(a, b)]] ^= L[a] ^ L[b]
    par, roots = parents(nv, E, order)
    for t in order:
        if par[t] is not None:
            L[t] ^= L[par[t]] ^ L[link[(t, par[t])]]
    assert L[:nv, :nv].sum() > 1


def test_circuit_on_the_tile_graph():
    pt = C.patch(2)
    n = len(pt["cen"])
    ok, roots = check(n, pt["edges"], list(range(n)))
    okb, rootsb = check(n, pt["edges"], list(range(n))[::-1])
    assert ok and okb and (roots, rootsb) == (7, 8)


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
    out = {"levels": {}}
    for k in (2, 3, 4, 5):
        pt = C.patch(k)
        n = len(pt["cen"])
        order = list(range(n))
        f, b = causal_stats(n, pt["edges"], order), causal_stats(n, pt["edges"], order[::-1])
        res = {"tiles": n, "level_1_supertiles": int(len(set(pt["anc"][:, 0].tolist()))), "forward": f, "backward": b}
        if k <= 3:
            res["circuit_checked"] = [check(n, pt["edges"], order)[0], check(n, pt["edges"], order[::-1])[0]]
        out["levels"][str(k)] = res
        print(f"level {k}: {n} tiles, {res['level_1_supertiles']} supertiles of height 1; forward {f}; backward {b}" + (f"; circuit exact: {res['circuit_checked']}" if k <= 3 else ""))
    pt = C.patch(3)
    n = len(pt["cen"])
    rng = random.Random(1)
    rf, rb, sh = [], [], []
    for _ in range(100):
        rank = list(range(8))
        rng.shuffle(rank)
        o = G.sibling_order(pt, rank)
        rf.append(causal_stats(n, pt["edges"], o)["roots"])
        rb.append(causal_stats(n, pt["edges"], o[::-1])["roots"])
        o = list(range(n))
        rng.shuffle(o)
        sh.append(causal_stats(n, pt["edges"], o)["roots"])
    out["controls_level_3"] = {"sibling_forward_5_50_95": [float(np.percentile(rf, q)) for q in (5, 50, 95)], "sibling_backward_5_50_95": [float(np.percentile(rb, q)) for q in (5, 50, 95)],
                               "sibling_forward_fewer": int(sum(a < b for a, b in zip(rf, rb))), "sibling_equal": int(sum(a == b for a, b in zip(rf, rb))),
                               "shuffled_5_50_95": [float(np.percentile(sh, q)) for q in (5, 50, 95)], "pairs": [[int(a), int(b)] for a, b in zip(rf, rb)]}
    c = out["controls_level_3"]
    print(f"level 3, roots for 100 other orders of the children: forward {c['sibling_forward_5_50_95']}, backward {c['sibling_backward_5_50_95']}; forward fewer in {c['sibling_forward_fewer']},"
          f" equal in {c['sibling_equal']}; shuffled {c['shuffled_5_50_95']}")
    json.dump(out, open(os.path.join(HERE, "results_sequential.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
