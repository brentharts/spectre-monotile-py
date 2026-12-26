#!/usr/bin/env python3
"""
toymodel_v18, stage S6 (gated in PLAN.md): is the 4D chair hierarchy a record of reductions?

toymodel_v17 S2 read each tile of the 4D chair hierarchy as an event along the last axis: a tile is a full cube in one
layer and a chair in the next.  With the notch forward a cube loses a corner; with the notch backward a notch is filled.
Forward tiles outnumber backward ones by 2^n of 16^n.  S4, S5 and S7 say what a record of reductions looks like:
    (a) an arrow in the film at every time and place, not only in a count (S5: the lean);
    (b) events that come at rates, so Poissonian in time (S1, S4);
    (c) or, in the strong-reduction limit, a reversible chain with no arrow at all (S7).

Definitions.  Time is the last axis.  The word of a column (x, y, z) is the sequence of signs of the time-notch of the
tiles the column passes through.  Time reversal turns a word round and changes every sign.

Results (levels n = 2, 3, 4: 256, 4096, 65536 tiles)
  1. (Exact) Forward minus backward is 2^n at every level: an excess of 8^-n of the tiles (1/64, 1/512, 1/4096).
  2. (By the definition of the rule, v17 S1; not computed here) The rule treats all sixteen orientations of the chair
     alike, so the reflection of time maps the hierarchy of a chair to the hierarchy of the reflected chair.  The rule
     prefers no direction; a patch does, through the one notch of its outermost chair.
  3. (Exact) Words.  The asymmetry of the three-letter words of the columns under time reversal is 0.0156, 0.0031,
     0.00043 at n = 2, 3, 4 (ratios 5.1 and 7.2, tending to the 8 of the excess).  In the limit the film is reversible.
  4. (Exact) The times of the events are 2-adic and not Poissonian.  The number of tiles centred at time t takes one of two
     values for each 2-adic valuation of t and falls by 8 per unit of valuation: at n = 4 it is 4096 or 3584 at odd t,
     then 512 or 448, 64 or 56, 8 or 7, and 1.  The variance of the count over its mean is 1530 (182 at n = 3); a
     Poisson record has 1.
  5. (Reading; Negative for (a) and (b)) The hierarchy is not a record of rate-driven reductions: it has no arrow in the
     film and its events are not Poissonian.  It is closer to (c), the reversible limit in which v1 lives, with the whole
     arrow carried by a boundary condition at the largest scale.  That is input (i) of v2's list (a pinned end), not the
     new input (vi) of S5.

Not done.  Any dynamics on the 4D tiling; marked tiles (v17 S16); the hierarchy read along a body diagonal.

Run:  python3 t18_chair4d.py    (`--tests-only` for the checks only)
"""
from __future__ import annotations

import collections
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v17"))
import beyond_chair44 as B     # noqa: E402


def excess(n):
    P = B.patch(4, n)
    f = sum(1 for c, nv in P if nv[3] == 1)
    return {"n": n, "tiles": len(P), "forward": f, "backward": len(P) - f, "excess": 2 * f - len(P)}


def columns(n):
    P = B.patch(4, n)
    side = 2 ** (n + 1)
    grid = -np.ones((side, side, side, side), dtype=np.int32)
    sign = np.array([nv[3] for c, nv in P], dtype=np.int8)
    for k, (c, nv) in enumerate(P):
        for x in B.cells(c, nv):
            grid[x] = k
    return grid, sign


def word_asymmetry(n, length=3):
    grid, sign = columns(n)
    side = grid.shape[0]
    counts = collections.Counter()
    for x in range(side):
        for y in range(side):
            for z in range(side):
                col = grid[x, y, z]
                col = col[col >= 0]
                if len(col) == 0:
                    continue
                keep = np.concatenate(([True], col[1:] != col[:-1]))
                w = sign[col[keep]]
                for i in range(len(w) - length + 1):
                    counts[tuple(int(v) for v in w[i:i + length])] += 1
    tot = sum(counts.values())
    asym = sum(abs(counts[w] - counts[tuple(-v for v in reversed(w))]) for w in counts) / (2 * tot)
    return {"n": n, "words": tot, "asymmetry": asym}


def valuation(t):
    v = 0
    while t % 2 == 0:
        t //= 2
        v += 1
    return v


def time_counts(n):
    P = B.patch(4, n)
    c = collections.Counter(cc[3] for cc, nv in P)
    by_val = collections.defaultdict(set)
    for t, k in c.items():
        by_val[valuation(t)].add(k)
    side = 2 ** (n + 1)
    arr = np.array([c.get(t, 0) for t in range(1, side)], float)
    return {"n": n, "counts_by_valuation": {v: sorted(s) for v, s in sorted(by_val.items())}, "fano": float(arr.var() / arr.mean())}


def report():
    return {"excess": [excess(n) for n in (1, 2, 3, 4)], "words": [word_asymmetry(n) for n in (2, 3, 4)], "times": [time_counts(n) for n in (3, 4)]}


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_excess_is_two_to_the_n():
    for e in rep()["excess"]:
        assert e["tiles"] == 16 ** e["n"] and e["excess"] == 2 ** e["n"]


def test_words_become_reversible():
    w = rep()["words"]
    assert w[0]["asymmetry"] > w[1]["asymmetry"] > w[2]["asymmetry"] > 0
    assert 5 < w[0]["asymmetry"] / w[1]["asymmetry"] < 12 and 5 < w[1]["asymmetry"] / w[2]["asymmetry"] < 12


def test_times_are_two_adic():
    for t in rep()["times"]:
        cv = t["counts_by_valuation"]
        assert all(len(s) <= 2 for s in cv.values())
        assert all(max(cv[v]) == 8 * max(cv[v + 1]) for v in range(len(cv) - 1))
        assert t["fano"] > 100


def test_columns_cover_the_chair():
    grid, sign = columns(2)
    side = grid.shape[0]
    assert int((grid >= 0).sum()) == 15 * 16 ** 2 and int((grid < 0).sum()) == side ** 4 - 15 * 16 ** 2


def run_tests():
    tests = [test_excess_is_two_to_the_n, test_columns_cover_the_chair, test_words_become_reversible, test_times_are_two_adic]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    for k, v in r.items():
        print(k, v)
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_chair4d.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
