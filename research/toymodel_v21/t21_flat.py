#!/usr/bin/env python3
"""
toymodel_v21, stage S0 (the flat case): the honeycomb has what v20 needed.

Before any change of the graph: does the matter on the flat graph have the three things v20 ended with on the
square lattice with half a flux quantum (v20 t20_plane.py)?  A critical state, an area law, and free bits that
answer to distant energy at the first-law value.

Kill condition (PLAN.md, set before any run): v21 stops at S0 if the honeycomb state has no area law, or if its
free bits do not answer to distant energy at the first-law value for wide packets.

Definitions.  The honeycomb of t21_graph.py with its rows cut open at both ends (a cylinder; the sites at the two
ends have two neighbours), H = - adjacency, half filled.  Along a row the level vanishes at k = pi / 3 with slope
v = sqrt(3) sites of the row per unit of time.  The region A is the right half of every row; the cut crosses one
bond in each row.  S(A) is the entropy of the correlations restricted to A.  K = (2 pi / v) sum x h_x with x the
distance from the cut in sites of the row (a bond along the row at its middle).  A packet: a Gaussian of width w,
in bond lengths with the honeycomb drawn regular, at D sites from the cut, times the lowest empty level of the
lattice, which sits at the cones, projected on the empty levels; the correlations are moved by eps toward those
with the packet filled.  No number is fitted.

Results (run of this file)
  1. The speed: 1.7320 = sqrt(3).
  2. Area law, rows of 46 sites: S(A) = 5.63, 10.10, 14.72, 19.40, 24.11, 28.85 bits for 8, 16, 24, 32, 40, 48
     rows (and so bonds cut): a line of 0.581 bits for each bond cut, to 0.12 bits; the steps of eight rows are
     4.48, 4.62, 4.68, 4.71, 4.73, rising toward 0.59 a bond.  (The lowest level is 0.039 at every Ly: one mode
     of the strip is close to critical and adds a term that is not a count.)
  3. Reach, 64 by 48, eps = 1e-6: the share dS / d<K> at D = 4, 8, 16 is 0.835, 0.843, 0.870 for packets as wide
     as half their distance (0.894, 0.923, 0.946 at eps = 1e-8), with E w = 1.22, 1.28, 1.18 and d<K> = 11.6,
     11.3, 9.7 nats; for packets of width one, 0.688, 0.422, 0.222.
  4. Small perturbations, D = 8 with the width equal to the distance: 0.870, 0.972, 1.009 for eps = 1e-4, 1e-6,
     1e-8: one, to 1 per cent, with the coefficient 2 pi / v and no fit.  (Smaller eps is lost in double precision:
     at 1e-10 the share moves between 0.983 and 1.037 when the sites are only renamed; at 1e-8, by 0.0004.)

Reading.  The kill condition is not met.  With no number on any bond and no flux, the honeycomb's ground state
has an area law of 0.58 to 0.59 bits for each bond cut and answers to distant energy at the first-law value as
the lattice of v20 did.  The flat case is a sound starting point.

Run:  python3 t21_flat.py    (`--tests-only` for the checks only; about a minute)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LN2 = math.log(2)
V = math.sqrt(3.0)                 # speed at the cones along a row, in sites of the row per unit of time
SX, SY = math.sqrt(3) / 2, 1.5     # the honeycomb drawn with bonds of length one: a site of a row, a row
DIST = (4, 8, 16)


def cylinder(Lx, Ly):
    """The honeycomb of t21_graph.py with the rows cut open at both ends: H = - adjacency, sites named x * Ly + y."""
    N = Lx * Ly
    h = np.zeros((N, N))
    idx = lambda x, y: x * Ly + (y % Ly)
    for x in range(Lx):
        for y in range(Ly):
            if x + 1 < Lx:
                h[idx(x, y), idx(x + 1, y)] = h[idx(x + 1, y), idx(x, y)] = -1.0
            if (x + y) % 2 == 0:
                h[idx(x, y), idx(x, y + 1)] = h[idx(x, y + 1), idx(x, y)] = -1.0
    return h


def speed():
    """The slope of the level |2 cos k + exp(i kappa)| at its zero (k = pi / 3, kappa = pi), along the row."""
    k, d = math.pi / 3, 1e-6
    return abs(2 * math.cos(k + d) - 1) / d


def setup(Lx, Ly):
    h = cylinder(Lx, Ly)
    e, U = np.linalg.eigh(h)
    assert np.sum(e < 0) == Lx * Ly // 2 and np.abs(e).min() > 1e-9
    occ = U[:, e < 0]
    j = int(np.argmin(np.where(e > 0, e, np.inf)))
    return {"Lx": Lx, "Ly": Ly, "h": h, "C0": occ @ occ.T, "lowest": float(np.abs(e).min()), "carrier": U[:, j]}


def entropy_bits(C):
    nu = np.clip(np.linalg.eigvalsh(C), 0.0, 1.0)
    s = 0.0
    for x in (nu, 1 - nu):
        k = x > 1e-300
        s -= float(np.sum(x[k] * np.log2(x[k])))
    return s


def region(st):
    return slice(st["Lx"] // 2 * st["Ly"], st["Lx"] * st["Ly"])


def weights(st):
    Lx, Ly = st["Lx"], st["Ly"]
    m = Lx // 2
    col = np.repeat(np.arange(Lx), Ly).astype(float)
    mid = (col[:, None] + col[None, :]) / 2 + 0.5 - m
    return np.where((col[:, None] >= m) & (col[None, :] >= m), mid, 0.0)


def packet(st, D, w):
    """A Gaussian of width w (in bond lengths) at D sites of a row from the cut, times the lowest empty level of the
    lattice (which sits at the cones), projected on the empty levels."""
    Lx, Ly = st["Lx"], st["Ly"]
    x = np.repeat(np.arange(Lx), Ly).astype(float)
    y = np.tile(np.arange(Ly), Lx).astype(float)
    dy = np.minimum(np.abs(y - Ly / 2), Ly - np.abs(y - Ly / 2))
    g = np.exp(-((SX * (x - (Lx // 2 + D))) ** 2 + (SY * dy) ** 2) / (2 * w * w)) * st["carrier"]
    u = g - st["C0"] @ g
    return u / np.linalg.norm(u)


def shares(st, width, eps_list=(1e-6, 1e-8), dist=DIST):
    A = region(st)
    S0 = entropy_bits(st["C0"][A, A])
    W = weights(st) * st["h"]
    rows = []
    for D in dist:
        u = packet(st, D, width(D))
        P = np.outer(u, u)
        dK = (2 * math.pi / V) * float(np.sum(W * P))
        row = {"D": D, "width": width(D), "E": float(np.sum(st["h"] * P)), "dK": dK, "share": {}}
        for eps in eps_list:
            row["share"][str(eps)] = float((entropy_bits(st["C0"][A, A] + eps * P[A, A]) - S0) * LN2 / eps / dK)
        rows.append(row)
    return rows


def area_law(Lx=46, rows=(8, 16, 24, 32, 40, 48)):
    S, low = [], []
    for Ly in rows:
        st = setup(Lx, Ly)
        S.append(entropy_bits(st["C0"][region(st), region(st)]))
        low.append(st["lowest"])
    p = np.polyfit(rows, S, 1)
    return {"Lx": Lx, "rows": list(rows), "S": [float(s) for s in S], "lowest_levels": low, "bits_per_row": float(p[0]), "intercept": float(p[1]),
            "bits_per_bond_cut": float(p[0]), "largest_deviation": float(np.abs(np.polyval(p, rows) - np.array(S)).max())}


def report(Lx=64, Ly=48):
    st = setup(Lx, Ly)
    r = {"speed": speed(), "area": area_law(), "lowest_level": st["lowest"],
         "wide": shares(st, lambda D: SX * D / 2), "narrow": shares(st, lambda D: 1.0, eps_list=(1e-6,)),
         "small_eps": shares(st, lambda D: SX * D, eps_list=(1e-4, 1e-6, 1e-8), dist=(8,))}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_the_honeycomb_has_an_area_law():
    a = rep()["area"]
    assert 0.57 < a["bits_per_row"] < 0.60 and a["largest_deviation"] < 0.15
    steps = [a["S"][i + 1] - a["S"][i] for i in range(5)]
    assert all(4.4 < s < 4.8 for s in steps) and all(steps[i] < steps[i + 1] for i in range(4))
    assert abs(rep()["speed"] - math.sqrt(3)) < 1e-5


def test_its_free_bits_answer_to_distant_energy():
    w = [x["share"]["1e-06"] for x in rep()["wide"]]
    n = [x["share"]["1e-06"] for x in rep()["narrow"]]
    assert min(w) > 0.82 and max(w) - min(w) < 0.05
    assert all(n[i] > n[i + 1] for i in range(2)) and n[-1] < 0.25
    s = rep()["small_eps"][0]["share"]
    v = [s[k] for k in ("0.0001", "1e-06", "1e-08")]
    assert all(v[i] < v[i + 1] for i in range(2)) and abs(v[-1] - 1) < 0.02


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_flat.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
