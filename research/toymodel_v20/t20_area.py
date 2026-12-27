#!/usr/bin/env python3
"""
toymodel_v20, stage S6: the area law.

The plan's question: is there any constraint under which the bits still free in a region scale with its boundary.
S5 gave a logarithm (a classical tiling) and disorder gives a volume.  After S15 the question has a sharper
form: in a world whose fixed bits come into local reach, what does a region have left free.

Definitions.  For a region A of sites, its free bits are S(A) = |A| - (independent fixed operators supported in A),
the entropy of A.  The fixed bits of a state are local if the state is fixed by operators (generators) each on a
bounded set of neighbouring sites; a generator is cut by A if it acts both inside and outside.  Formed states used
here: (a) the two-sided agreement on a square lattice with a qubit on every link, every vertex fixing the product
of X on its four links and every square the product of Z on its four links (the toric code); (b) on a tiling,
a qubit on every tile, and for every tile the operator X on it times Z on every tile it shares an edge with
(the graph state of the tiling's meeting graph); (c) one-sided agreement, Z Z on every pair of neighbours, with
X on all sites (S11, t20_soft.py).

Exact statements
  E1  If the fixed bits are local and the state is pure, S(A) <= (generators cut by A) / 2.  A world whose fixed
      bits have all come into local reach has an area law, whatever the generators are.
  E2  An event inside A never raises S(A), so at most S(A) events inside A can lower it: the supply of free bits to
      an observer confined to A is what crosses its boundary.  A two-qubit gate across the boundary changes S(A) by
      at most 2 bits (1 for a controlled-not).
  E3  For a graph state, S(A) is the rank over GF(2) of the meeting matrix between A and the rest.

Results
  1. (Exact numerics) Toric code on a 6 x 6 torus (72 links): 70 bits fixed, 2 free (the frame, as in S11).  Blocks of
     k x k squares, k = 1, 2, 3: links 4, 12, 24; perimeter 4, 8, 12; S = 3, 7, 11 = perimeter - 1.
  2. (Exact numerics) Spectre patch of 4401 tiles (level 4; 11412 meeting pairs), graph state of the meeting
     graph, discs about the tile deepest in the patch:
            tiles in the disc       12     50     113    201    314    452    616
            meeting pairs cut       22     44     76     97     122    145    169
            free bits S             10     21     35     45     60     71     84
            S / pairs cut           0.455  0.477  0.461  0.464  0.492  0.490  0.497
     A straight fit of S against the pairs cut over 10 discs: slope 0.503, intercept -1.9.  One-sided agreement
     (c) on a line of 12: S = 1 for every interval.
  3. (Numeric) Volume to area.  The toric state scrambled by 24 layers of random gates on neighbouring links and
     run forward through the inverse layers with no events (70 bits fixed throughout).  S of the k x k blocks:
            layers run     0     18    20    22    23    24
            k = 1          4     4     4     4     4     3
            k = 2          12    12    12    11    9     7
            k = 3          24    24    23    18    14    11
  4. (Exact numerics) The budget of a region.  Toric state, block k = 3 (S = 11), 400 events on random links
     inside the block: S never rises and falls to 0; 11 of the 400 events lower it.  Then one random two-qubit
     gate across the boundary at each of 12 places: S = 8 <= 24.

Reading.  The area law is not a property of a tiling or of disorder.  It is the property of a state whose fixed
bits are local and two-sided: each tile's bit fixed relative to its neighbours, in a way that does not commute
with its neighbours' (S11).  For the Spectre meeting graph it holds with half a bit per meeting pair cut.  In the
form of the proposal that survives S15, forming is the passage from a volume law to this area law, and what a
region then has left to fix is its boundary.  That is the first of the things Jacobson's argument needs.  The
others are not here: there is no energy, no temperature, and the gates have a preferred frame.

Run:  python3 t20_area.py    (`--tests-only` for the checks only; a second; needs spectre_patch.py at
the repository root)
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", ".."))
import t20_events as EV  # noqa: E402
from spectre_patch import SpectrePatch  # noqa: E402


# ---------------------------------------------------------------------------------------------- toric code
def h(x, y, L):
    return 2 * ((x % L) + L * (y % L))


def v(x, y, L):
    return 2 * ((x % L) + L * (y % L)) + 1


def star(x, y, L):
    return [h(x, y, L), h(x - 1, y, L), v(x, y, L), v(x, y - 1, L)]


def square(x, y, L):
    return [h(x, y, L), h(x, y + 1, L), v(x, y, L), v(x + 1, y, L)]


def block(k, L):
    return sorted({s for x in range(k) for y in range(k) for s in square(x, y, L)})


def toric(L=6):
    n = 2 * L * L
    st = EV.State(n)
    for x in range(L):
        for y in range(L):
            st.measure(*EV.pauli(n, star(x, y, L), "X"))
            st.measure(*EV.pauli(n, square(x, y, L), "Z"))
    return st


def toric_table(L=6):
    st = toric(L)
    rows = [{"k": k, "links": len(block(k, L)), "perimeter": 4 * k, "S": int(st.block_entropy(block(k, L)))}
            for k in (1, 2, 3)]
    return {"links": st.n, "fixed": int(st.r), "free": int(st.n - st.r), "blocks": rows}


def volume_to_area(seed=0, L=6, layers=24):
    rng = np.random.default_rng(seed)
    st = toric(L)
    lays = []
    for _ in range(layers):
        ops = []
        for x in range(L):
            for y in range(L):
                i, j = rng.choice(star(x, y, L), size=2, replace=False)
                for _ in range(8):
                    g = int(rng.integers(3))
                    a, b = (int(i), int(j)) if rng.integers(2) else (int(j), int(i))
                    ops.append((g, a, b))
        lays.append(ops)
        st.gate(ops)
    rows = []

    def row(t):
        rows.append({"layers_run": t, "fixed": int(st.r), "S": [int(st.block_entropy(block(k, L))) for k in (1, 2, 3)]})

    row(0)
    for t, ops in enumerate(reversed(lays), 1):
        st.gate(list(reversed(ops)))                              # no signs in the tableau: S and its inverse act alike
        if t % 6 == 0 or t > layers - 6:
            row(t)
    return rows


def budget(seed=0, L=6, k=3, events=400):
    rng = np.random.default_rng(seed)
    st = toric(L)
    A = block(k, L)
    trace = [int(st.block_entropy(A))]
    lowered = raised = 0
    for _ in range(events):
        s = int(rng.choice(A))
        st.measure(*EV.pauli(st.n, [s], "XZ"[int(rng.integers(2))]))
        cur = int(st.block_entropy(A))
        lowered += cur < trace[-1]
        raised += cur > trace[-1]
        trace.append(cur)
    inside = set(A)
    gates = 0
    for x in range(k):                                             # one gate across the boundary at each of 4 k places
        for a, b in ((h(x, 0, L), v(x, -1, L)), (h(x, k, L), v(x, k, L)), (v(0, x, L), h(-1, x, L)), (v(k, x, L), h(k, x, L))):
            assert (a in inside) != (b in inside)
            st.gate([(int(rng.integers(3)), *((a, b) if rng.integers(2) else (b, a))) for _ in range(8)])
            gates += 1
    return {"S_start": trace[0], "S_after_events": trace[-1], "events": events, "lowered": int(lowered),
            "raised": int(raised), "boundary_gates": gates, "S_after_gates": int(st.block_entropy(A))}


# ---------------------------------------------------------------------------------------------- Spectre
def cut_rank(nbrs, inside):
    """Rank over GF(2) of the meeting matrix between a set of tiles and the rest."""
    outside = sorted({j for i in inside for j in nbrs[i]} - set(inside))
    col = {j: c for c, j in enumerate(outside)}
    rows = []
    for i in inside:
        m = 0
        for j in nbrs[i]:
            if j in col:
                m |= 1 << col[j]
        if m:
            rows.append(m)
    return EV.gf2_rank(rows)


def spectre(levels=4, sizes=(12, 28, 50, 79, 113, 154, 201, 314, 452, 616)):
    p = SpectrePatch(levels=levels)
    pairs = {(int(a), int(b)) for a, _, b, _ in p.edge_pairs()}
    nbrs = [set() for _ in range(p.n_tiles)]
    for a, b in pairs:
        nbrs[a].add(b)
        nbrs[b].add(a)
    pos = np.array([np.asarray(p.straight_polygon(i)).mean(axis=0) for i in range(p.n_tiles)])
    edge_tiles = {int(t) for t, _ in p.boundary_edges()}          # tiles on the rim of the patch: discs stop short of them
    rim = pos[sorted(edge_tiles)]
    depth = np.array([np.min(np.linalg.norm(rim - q, axis=1)) for q in pos])
    order = np.argsort(np.linalg.norm(pos - pos[int(np.argmax(depth))], axis=1))   # discs about the tile deepest in the patch
    rows = []
    for m in sizes:
        inside = [int(i) for i in order[:m]]
        if edge_tiles & set(inside):
            break
        ins = set(inside)
        cut = sum((a in ins) != (b in ins) for a, b in pairs)
        rows.append({"tiles": m, "pairs_cut": int(cut), "S": int(cut_rank(nbrs, inside)), "S_one_sided": 1})
    x = np.array([r["pairs_cut"] for r in rows], dtype=float)
    y = np.array([r["S"] for r in rows], dtype=float)
    slope, icpt = np.polyfit(x, y, 1)
    return {"tiles": int(p.n_tiles), "meeting_pairs": len(pairs), "discs": rows, "slope": float(slope), "intercept": float(icpt)}


def one_sided(n=12):
    """S11's state on a line: Z Z on neighbours and X on all sites.  S of every interval that is not everything."""
    st = EV.State(n)
    for s in range(n - 1):
        st.measure(*EV.pauli(n, [s, s + 1], "Z"))
    st.measure(*EV.pauli(n, range(n), "X"))
    return sorted({int(st.block_entropy(list(range(a, b)))) for a in range(n) for b in range(a + 1, n + 1) if b - a < n})


# ---------------------------------------------------------------------------------------------- report
def report():
    r = {"toric": toric_table(), "spectre": spectre(), "one_sided_line": one_sided(),
         "volume_to_area": volume_to_area(), "budget": budget()}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_two_sided_agreement_has_an_area_law():
    t = rep()["toric"]
    assert t["fixed"] == 70 and t["free"] == 2
    assert all(b["S"] == b["perimeter"] - 1 for b in t["blocks"])
    assert rep()["one_sided_line"] == [1]


def test_spectre_graph_state_area_law():
    s = rep()["spectre"]
    d = s["discs"]
    assert len(d) >= 8
    assert all(x["S"] <= x["pairs_cut"] for x in d)                          # E1: a cut pair cuts at most two generators
    ratios = [x["S"] / x["pairs_cut"] for x in d]
    assert max(ratios) - min(ratios) < 0.06 and 0.45 < s["slope"] < 0.55


def test_forming_is_volume_to_area():
    rows = rep()["volume_to_area"]
    assert all(x["fixed"] == 70 for x in rows)
    assert rows[0]["S"] == [4, 12, 24] and rows[-1]["S"] == [3, 7, 11]


def test_a_region_can_fix_only_its_boundary():
    b = rep()["budget"]
    assert b["S_start"] == 11 and b["S_after_events"] == 0 and b["raised"] == 0 and b["lowered"] == 11
    assert b["S_after_gates"] <= 2 * b["boundary_gates"]


def run_tests():
    tests = [v_ for k_, v_ in sorted(globals().items()) if k_.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_area.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
