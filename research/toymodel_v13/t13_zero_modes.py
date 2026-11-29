#!/usr/bin/env python3
"""
toymodel_v13, stage S8: when does the level-2 Majorana matrix of a triangulation have zero modes?

`quantgravbits_arealaw.tex` (Appendix F, first version) argued: all vertex degrees odd  =>  det A = 1 mod 2  =>  no zero mode.  That step is wrong.
What holds (Kasteleyn's theorem for planar graphs): a sign pattern s_pq = -s_qp with the same flux s_ab s_bc s_ca on every (outward-oriented) face of a
triangulated sphere is a Kasteleyn orientation or its reverse, so

        det A = (number of perfect matchings of the triangulation)^2 .

So the uniform-flux matrix has no zero mode iff the triangulation has a perfect matching, whatever its degrees.  Checks (**Exact**, integer arithmetic):
  1. icosahedron: 125 perfect matchings, det A = 125^2 = 5^6 (as A^2 = -5 I says);
  2. a triangulation with 8 vertices, all of odd degree (3,3,5,5,5,5,5,5): its number of perfect matchings is even, so det A is even: the parity argument fails,
     although det A is not zero;
  3. the octahedron with a vertex stacked on every face (14 vertices): no perfect matching (8 mutually non-adjacent vertices, 6 others), det A = 0, zero modes;
  4. det A = (matchings)^2 on 40 random triangulations with 8 to 14 vertices.
Nothing here bounds the gap from below as the number of vertices grows.

Run:  python3 t13_zero_modes.py    (`--tests-only` for the checks)
"""
from __future__ import annotations

import itertools
import json
import os
import random
import sys
from fractions import Fraction

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t13_gauss as GA            # noqa: E402


def edges_of(T):
    E = {}
    for t in T:
        for e in itertools.combinations(sorted(t), 2):
            E.setdefault(e, []).append(t)
    return E


def oriented_faces(T):
    """orient the triangles consistently (each edge used once in each direction)"""
    T = [tuple(sorted(t)) for t in T]
    E = edges_of(T)
    ori = {T[0]: T[0]}
    todo = [T[0]]
    while todo:
        t = todo.pop()
        a, b, c = ori[t]
        for (p, q) in ((a, b), (b, c), (c, a)):
            for u in E[tuple(sorted((p, q)))]:
                u = tuple(sorted(u))
                if u not in ori:
                    r = next(x for x in u if x not in (p, q))
                    ori[u] = (q, p, r)                    # the neighbour runs the shared edge backwards
                    todo.append(u)
    return list(ori.values())


def uniform_flux(T, n, target=1):
    """integer skew matrix A (entries 0, +-1) with the same sign product on every oriented face; None if impossible"""
    E = sorted(edges_of(T))
    eidx = {e: i for i, e in enumerate(E)}
    F = oriented_faces(T)
    cols = [0] * len(E)
    rhs = 0
    for fi, (a, b, c) in enumerate(F):
        rev = 0
        for (p, q) in ((a, b), (b, c), (c, a)):
            cols[eidx[tuple(sorted((p, q)))]] |= 1 << fi
            rev ^= p > q
        rhs |= (rev ^ target) << fi
    sol = GA.solve_f2(cols, rhs)
    if sol is None:
        return None
    A = [[0] * n for _ in range(n)]
    for k, (p, q) in enumerate(E):
        t = -1 if k in sol else 1
        A[p][q], A[q][p] = t, -t
    return A


def det(A):
    n = len(A)
    M = [[Fraction(x) for x in row] for row in A]
    d = Fraction(1)
    for i in range(n):
        p = next((r for r in range(i, n) if M[r][i] != 0), None)
        if p is None:
            return 0
        if p != i:
            M[i], M[p] = M[p], M[i]
            d = -d
        d *= M[i][i]
        for r in range(i + 1, n):
            f = M[r][i] / M[i][i]
            if f:
                M[r] = [x - f * y for x, y in zip(M[r], M[i])]
    return int(d)


def matchings(T, n):
    adj = {v: set() for v in range(n)}
    for a, b in edges_of(T):
        adj[a].add(b); adj[b].add(a)

    def rec(free):
        if not free:
            return 1
        v = min(free)
        return sum(rec(free - {v, w}) for w in adj[v] if w in free)
    return rec(frozenset(range(n)))


def degrees(T, n):
    d = [0] * n
    for a, b in edges_of(T):
        d[a] += 1; d[b] += 1
    return d


# ---- triangulations --------------------------------------------------------------------------------------------------
def icosa_T():
    V, edges = GA.icosahedron()
    es = set(edges)
    return [t for t in itertools.combinations(range(12), 3) if all(tuple(sorted(p)) in es for p in itertools.combinations(t, 2))]


def octa_stacked():
    faces = [(a, b, c) for a in (0, 1) for b in (2, 3) for c in (4, 5)]
    T = []
    for i, (a, b, c) in enumerate(faces):
        v = 6 + i
        T += [(a, b, v), (b, c, v), (a, c, v)]
    return T, 14


def random_triangulation(n, rng, steps=400):
    T = {frozenset(t) for t in itertools.combinations(range(4), 3)}
    for v in range(4, n):
        a, b, c = sorted(rng.choice(sorted(map(sorted, T))))
        T.remove(frozenset((a, b, c)))
        T |= {frozenset((a, b, v)), frozenset((b, c, v)), frozenset((a, c, v))}
    for _ in range(steps):
        E = edges_of([tuple(sorted(t)) for t in T])
        (a, b), ts = rng.choice(sorted(E.items()))
        c = next(x for x in ts[0] if x not in (a, b)); d = next(x for x in ts[1] if x not in (a, b))
        if tuple(sorted((c, d))) in E:
            continue
        deg = degrees([tuple(sorted(t)) for t in T], n)
        if deg[a] <= 3 or deg[b] <= 3:
            continue
        T -= {frozenset(ts[0]), frozenset(ts[1])}
        T |= {frozenset((a, c, d)), frozenset((b, c, d))}
    return [tuple(sorted(t)) for t in T]


def odd_degree_example(n=8, seed=1):
    rng = random.Random(seed)
    while True:
        T = random_triangulation(n, rng, steps=rng.randint(20, 200))
        if all(d % 2 for d in degrees(T, n)):
            return T


# ---- checks ----------------------------------------------------------------------------------------------------------
def test_icosahedron_125():
    T = icosa_T()
    assert len(T) == 20 and matchings(T, 12) == 125
    assert det(uniform_flux(T, 12, 1)) == det(uniform_flux(T, 12, 0)) == 125 ** 2 == 5 ** 6


def test_odd_degrees_do_not_make_the_determinant_odd():
    T = odd_degree_example()
    assert sorted(degrees(T, 8)) == [3, 3, 5, 5, 5, 5, 5, 5]
    m = matchings(T, 8)
    assert m > 0 and m % 2 == 0
    assert det(uniform_flux(T, 8)) == m * m


def test_no_perfect_matching_gives_zero_modes():
    T, n = octa_stacked()
    assert matchings(T, n) == 0 and det(uniform_flux(T, n)) == 0


def test_kasteleyn_on_random_triangulations():
    rng = random.Random(5)
    for i in range(40):
        n = rng.choice((8, 10, 12, 14))
        T = random_triangulation(n, rng)
        A = uniform_flux(T, n)
        assert A is not None and det(A) == matchings(T, n) ** 2, (i, n)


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
    T8 = odd_degree_example()
    To, no = octa_stacked()
    out = {"icosahedron": {"matchings": matchings(icosa_T(), 12), "det": det(uniform_flux(icosa_T(), 12))},
           "odd_degree_8": {"degrees": sorted(degrees(T8, 8)), "matchings": matchings(T8, 8), "det": det(uniform_flux(T8, 8)), "triangles": T8},
           "stacked_octahedron": {"degrees": sorted(degrees(To, no)), "matchings": matchings(To, no), "det": det(uniform_flux(To, no))}}
    print(json.dumps({k: {a: b for a, b in v.items() if a != "triangles"} for k, v in out.items()}, indent=1))
    json.dump(out, open(os.path.join(HERE, "results_zero_modes.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
