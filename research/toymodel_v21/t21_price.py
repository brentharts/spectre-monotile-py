#!/usr/bin/env python3
"""
toymodel_v21, stage S3: what the matter charges for curvature.

S1 and S2 (t21_graph.py): a stretch by re-joining is free, and curvature lowers the count of a cut by its distance
beyond it.  That is geometry.  Now the matter: what does its ground state charge for a graph that is curved?

Kill condition (PLAN.md, set before any run): the geometry cannot move if the price of a pair of defects grows in
proportion to their separation.

Definitions.  H = - adjacency, half filled: the energy is the sum of the lower half of the levels.  The price of
a graph is that energy less the energy of the flat graph with as many sites.
  On a torus: one flip of the honeycomb makes faces of 5, 7, 7, 5 sides, two pairs of a five and a seven that
  share a bond.  Further flips are chosen that keep two such pairs and move them apart (each moves one pair by
  one step); the separation is the least number of bonds between the two five-sided faces.
  On a closed graph: the icosahedral graphs of t21_graph.py, 20 n^2 sites, twelve five-sided faces n faces
  apart; the flat energy is the number of sites times the energy per site of the honeycomb without end,
  -0.787299 (the mean of |1 + exp(i k1) + exp(i k2)| over 9 million wave numbers, halved).
  Control planned: defects with faces of four and eight sides only, which keep the two sublattices.

Results (run of this file)
  1. Two pairs on a torus, price against separation:
        separation          1       3       5       7       9       11      13      15      17
        24 by 24 (576)      0.191   0.192   0.174   0.174   0.165   0.151
        36 by 36 (1296)     0.208   0.221   0.204   0.210   0.206   0.199   0.199   0.196   0.188
     The price of one flip is 0.19 to 0.21 and does not grow as the pairs are moved apart; it falls a little,
     by 0.02 over 16 bonds on the larger torus.  The kill condition is not met.
  2. Twelve five-sided faces on a closed graph, price against n:
        n                   2       3       4       5       6       8       10      12      14
        sites               80      180     320     500     720     1280    2000    2880    3920
        price               1.233   0.681   0.964   0.943   0.674   0.826   0.776   0.646   0.731
     Bounded, and falling with n on each of two branches: n a multiple of 3 (0.681, 0.674, 0.646; the half-filled
     shell is closed, with a gap) and the others (1.233 to 0.731; the level at half filling is shared).  About
     0.05 to 0.06 for each five-sided face at the largest sizes, whatever their separation.
  3. (Not done) No defect with faces of an even number of sides only is made by two flips near each other, so
     the control was not run.  With odd faces the levels are not symmetric about zero (by 0.06 after one
     flip on 1296 sites).

Reading.  The matter charges for curvature, and the charge is a fixed price for each defect, not a price that
grows with the distance between defects.  Curvature is not confined: once made, it can move.  This is the
opposite of v20, where any uniform change of the bonds of one direction cost in proportion to the size of the
lattice.  What is not yet known is whether the price depends on where the energy of the matter is, which is S4:
a fixed price everywhere is a cosmological term and no law; a price lowered where the energy is would be a
source.

Run:  python3 t21_price.py    (`--tests-only` for the checks only; about two minutes)
"""
import json
import math
import os
import sys
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t21_graph as G  # noqa: E402


def bulk_energy(L=3000):
    """Energy per site of the honeycomb without end: minus half the mean of |1 + exp(i k1) + exp(i k2)|."""
    k = (np.arange(L) + 0.5) * 2 * math.pi / L
    f = np.abs(1 + np.exp(1j * k)[:, None] + np.exp(1j * k)[None, :])
    return float(-0.5 * f.mean())


def energy(adj):
    e = np.linalg.eigvalsh(-adj)
    n = len(e)
    return float(e[: n // 2].sum()), float(e[n // 2] - e[n // 2 - 1]), float(np.abs(e + e[::-1]).max())


def site_distance(g, sources, targets):
    d = {s: 0 for s in sources}
    q = deque(sources)
    targets = set(targets)
    while q:
        u = q.popleft()
        if u in targets:
            return d[u]
        for v in g.nbr[u]:
            if v not in d:
                d[v] = d[u] + 1
                q.append(v)
    return -1


def defects(g):
    return [f for f in g.faces() if len(f) != 6]


def tight(g):
    """True if the faces that are not six-sided are two of five and two of seven, each five sharing a bond with a seven."""
    fs = defects(g)
    if sorted(len(f) for f in fs) != [5, 5, 7, 7]:
        return False
    sev = [set(f) for f in fs if len(f) == 7]
    return all(any(len(set(f) & s) >= 2 for s in sev) for f in fs if len(f) == 5)


def separation(g):
    five = [f for f in defects(g) if len(f) == 5]
    return site_distance(g, five[0], five[1])


def glide(g, steps):
    """From one flip of the honeycomb (faces 5, 7, 7, 5), flips that keep two tight pairs and move them apart."""
    out, seen = [g.copy()], {frozenset(g.bonds())}
    for _ in range(steps):
        cur = out[-1]
        near = {s for f in defects(cur) for s in f}
        best = None
        for i, j in cur.bonds():
            if i not in near and j not in near:
                continue
            for back in (False, True):
                t = cur.copy()
                try:
                    t.flip(i, j, back=back)
                except ValueError:
                    continue
                key = frozenset(t.bonds())
                if key in seen or len(key) != len(cur.bonds()) or not tight(t):
                    continue
                s = separation(t)
                if best is None or s > best[0]:
                    best = (s, t, key)
        if best is None or best[0] < separation(cur):
            break
        seen.add(best[2])
        out.append(best[1])
    return out


def even_defect(g0, first):
    """Two flips that leave only faces with an even number of sides, if there are any near the first flip."""
    a = g0.copy().flip(*first)
    near = {s for f in defects(a) for s in f}
    found = []
    for i, j in a.bonds():
        if i not in near and j not in near:
            continue
        for back in (False, True):
            t = a.copy()
            try:
                t.flip(i, j, back=back)
            except ValueError:
                continue
            sides = [len(f) for f in defects(t)]
            if sides and all(s % 2 == 0 for s in sides) and len(t.bonds()) == len(g0.bonds()):
                found.append((sorted(sides), t))
    return found


def torus_prices(L, steps):
    g0 = G.honeycomb(L, L)
    E0, _, _ = energy(g0.adjacency())
    first = g0.bonds()[len(g0.bonds()) // 2]
    one = g0.copy().flip(*first)
    rows = []
    for t in glide(one, steps):
        E, gap, asym = energy(t.adjacency())
        rows.append({"separation": separation(t), "price": E - E0, "gap_at_half_filling": gap, "levels_not_symmetric_by": asym})
    ev = []
    for sides, t in even_defect(g0, first)[:6]:
        E, gap, asym = energy(t.adjacency())
        ev.append({"sides": sides, "price": E - E0, "levels_not_symmetric_by": asym})
    return {"L": L, "sites": g0.n, "energy_of_the_honeycomb": E0, "pairs": rows, "even_faces_only": ev}


def sphere_prices(ns, e_bulk):
    rows = []
    for n in ns:
        corners, tris, around = G.icosahedral(n)
        N = len(tris)
        A = np.zeros((N, N))
        for s, t in G.dual_bonds(tris):
            A[s, t] = A[t, s] = 1.0
        E, gap, asym = energy(A)
        rows.append({"n": n, "sites": N, "price_of_twelve": E - N * e_bulk, "gap_at_half_filling": gap})
    return rows


# ---------------------------------------------------------------------------------------------- report
def report():
    eb = bulk_energy()
    r = {"bulk_energy_per_site": eb, "torus_24": torus_prices(24, 9), "torus_36": torus_prices(36, 12),
         "sphere": sphere_prices((2, 3, 4, 5, 6, 8, 10, 12, 14), eb)}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_the_price_of_two_pairs_does_not_grow_with_their_separation():
    for key, lo, hi in (("torus_24", 0.14, 0.2), ("torus_36", 0.18, 0.23)):
        rows = rep()[key]["pairs"]
        sep = [x["separation"] for x in rows]
        assert sep == sorted(sep) and sep[0] == 1 and sep[-1] >= 11
        assert all(lo < x["price"] < hi for x in rows) and rows[-1]["price"] < rows[0]["price"]


def test_the_price_of_twelve_five_sided_faces_is_bounded():
    rows = {x["n"]: x for x in rep()["sphere"]}
    assert abs(rep()["bulk_energy_per_site"] + 0.7872986) < 1e-6
    assert rows[3]["price_of_twelve"] > rows[6]["price_of_twelve"] > rows[12]["price_of_twelve"] > 0.6
    assert rows[4]["price_of_twelve"] > rows[8]["price_of_twelve"] > rows[10]["price_of_twelve"] > rows[14]["price_of_twelve"] > 0.7
    assert all(0.6 < x["price_of_twelve"] < 1.3 for x in rep()["sphere"])
    assert all(x["gap_at_half_filling"] > 0.1 for n, x in rows.items() if n % 3 == 0)


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_price.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
