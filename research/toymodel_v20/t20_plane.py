#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (tenth test): two dimensions.  An area law and a first law that reaches, in the same state?

In one dimension the two things the thermodynamic route needs excluded each other (t20_cut.py, t20_critical.py):
a gapped chain has an area law (the free bits of a cut are a constant) and its free bits do not answer to energy at
a distance; the critical chain answers at every distance, and its free bits grow as the logarithm of the size and
are no count of links.  In two dimensions a critical state can have an area law.  The question here: does a
critical state on a plane have both, a count on the boundary and a response to distant energy at the first-law
value?

Kill condition (set before the run): the route stops in two dimensions as well if (a) the free bits of half a
cylinder of the critical state do not grow in proportion to the length of the cut, or (b) for packets whose width
grows in proportion to their distance from the cut, the share of the first-law value that the free bits reach
falls with the distance, as it does in the gapped chain.

Definitions.  Free fermions on a square lattice, Lx columns (open) by Ly rows (antiperiodic, so that the ground
state is unique), half filled:
        H = - sum_<x> c+_(x,y) c_(x+1,y)  -  sum_<y> (-1)^x c+_(x,y) c_(x,y+1)  +  m sum (-1)^(x+y) n_(x,y)  + h.c.
Half a flux quantum through every square.  The energies are E^2 = 4 cos^2 kx + 4 cos^2 ky + m^2: at m = 0 two
cones with speed v = 2 and no gap (critical); m > 0 is gapped.  The region A is the right half, columns x >= Lx/2;
its free bits S(A) are the entropy of the correlation matrix <c+_i c_j> restricted to A.
A packet at distance D of width w: the one-particle state whose wave function is the Gaussian
exp(-((x - x0)^2 + (y - y0)^2) / (2 w^2)), x0 = Lx/2 + D, times cos(pi (x + y) / 2 - pi / 4), which puts it at the
two cones (kx, ky) = +-(pi/2, pi/2) where the energy vanishes, projected on the empty levels.  (Without that
factor the packet sits at k = 0, the top of the band, and its energy does not fall with its width: 2.4 to 2.8
at every width, shares falling from 0.67 to 0.10, the same critical or gapped.  First run of this file.)  The perturbed state moves
the correlations a fraction eps from the ground state's toward the packet's.  The first-law value is d<K> with
        K = (2 pi / v) sum_x x h_x ,
x the distance of a bond or site from the cut and h_x its energy (bonds along x between columns x and x + 1 at
distance x + 1 - Lx/2, bonds along y and sites of column x at x + 1/2 - Lx/2).  No number is fitted.

Results (run of this file)
  1. Area law.  Half a cylinder of Lx = 48 columns, critical:
            Ly                    8        16       24       32       40       48
            S(A), bits            3.191    6.739    10.278   13.814   17.348   20.882
     a straight line, 0.4422 bits for each row cut, less 0.339 (largest deviation 0.007 bits).  Gapped (m = 1):
     0.3107 bits a row, less 0.008 (deviation 0.006).  With Ly = 24, S(A) = 10.258, 10.278, 10.278 for
     Lx = 24, 48, 72: no growth with the size.  The free bits of the critical state are a count on the boundary.
     Kill condition (a) is not met.
  2. Reach.  Lx = 64, Ly = 48 (lowest level of the critical lattice 0.139, of the gapped one 0.519), eps = 1e-6,
     the share dS / d<K> at D = 2, 4, 8, 16:
            critical, width D/2      0.876    0.843    0.845    0.845        (eps = 1e-8:  0.916  0.922  0.929  0.913)
            gapped m = 0.5, D/2      0.863    0.802    0.679    0.460
            critical, width 1        0.876    0.648    0.368    0.193
     The energy of the wide critical packet falls as one over its size (E w = 1.48, 1.69, 1.76, 1.84) and d<K>
     stays the same (11.4, 12.0, 11.7, 12.0 nats).  In the gapped state the energy stops falling at the gap
     (E = 1.58, 1.01, 0.69, 0.56) and d<K> grows (13.2 to 31.7).  On a lattice of 80 by 64 the share of the
     wide critical packet at D = 16 is 0.849 (0.845 on 64 by 48): the size does not matter.
  3. The limit of a small perturbation, D = 8, width 8 (d<K> = 6.3): 0.871, 0.954, 0.980, 0.984 for eps = 1e-4,
     1e-6, 1e-8, 1e-10.  With the coefficient 2 pi / v and no fit the share comes within 2 per cent of one; the
     remainder is not resolved here (the lattice has a lowest level of 0.139, and K is the form for a half
     plane).

Reading.  Neither kill condition is met.  In two dimensions one state has both things that excluded each other
on a line: its free bits are a count on the boundary, 0.44 bits for each row cut, and they answer to energy at
a distance at the first-law value with the temperature v / (2 pi x), for excitations as wide as they are far,
at every distance tried.  The gapped state has the count and not the answer, as in one dimension, and a small
excitation is not felt, critical or not.  What is still assumed, as before: that a change of the count on the
boundary is a change of geometry.  And what the route needs next is local: which rows of the boundary gain the
free bits, as a function of where the energy is along the boundary.

Run:  python3 t20_plane.py    (`--tests-only` for the checks only; about one minute)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LN2 = math.log(2)
V = 2.0
DIST = (2, 4, 8, 16)


def hamiltonian(Lx, Ly, m=0.0):
    N = Lx * Ly
    h = np.zeros((N, N))
    idx = lambda x, y: x * Ly + y
    for x in range(Lx):
        for y in range(Ly):
            i = idx(x, y)
            h[i, i] = m * (-1) ** (x + y)
            if x + 1 < Lx:
                j = idx(x + 1, y)
                h[i, j] = h[j, i] = -1.0
            j = idx(x, (y + 1) % Ly)
            t = -float((-1) ** x) * (-1.0 if y + 1 == Ly else 1.0)          # antiperiodic around the cylinder
            h[i, j] += t
            h[j, i] += t
    return h


def setup(Lx, Ly, m=0.0):
    h = hamiltonian(Lx, Ly, m)
    e, U = np.linalg.eigh(h)
    occ = U[:, e < 0]
    assert occ.shape[1] == Lx * Ly // 2 and np.abs(e).min() > 1e-9
    return {"Lx": Lx, "Ly": Ly, "m": m, "h": h, "C0": occ @ occ.T, "Up": U[:, e > 0], "gap": float(np.abs(e).min())}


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
    """The matrix W with K = (2 pi / v) sum_ij W_ij h_ij c+_i c_j: the distance from the cut of every term inside A."""
    Lx, Ly = st["Lx"], st["Ly"]
    mcut = Lx // 2
    col = np.repeat(np.arange(Lx), Ly).astype(float)
    mid = (col[:, None] + col[None, :]) / 2 + 0.5 - mcut            # sites and y bonds: x + 1/2 - m; x bonds: x + 1 - m
    inside = (col[:, None] >= mcut) & (col[None, :] >= mcut)
    return np.where(inside, mid, 0.0)


def packet(st, D, w):
    Lx, Ly = st["Lx"], st["Ly"]
    x = np.repeat(np.arange(Lx), Ly).astype(float)
    y = np.tile(np.arange(Ly), Lx).astype(float)
    dy = np.minimum(np.abs(y - Ly / 2), Ly - np.abs(y - Ly / 2))
    g = np.exp(-((x - (Lx // 2 + D)) ** 2 + dy ** 2) / (2 * w * w)) * np.cos(math.pi * (x + y) / 2 - math.pi / 4)   # at the cones
    u = st["Up"] @ (st["Up"].T @ g)
    return u / np.linalg.norm(u)


def shares(st, width, eps_list=(1e-6,), dist=DIST):
    A = region(st)
    S0 = entropy_bits(st["C0"][A, A])
    W = weights(st) * st["h"]
    rows = []
    for D in dist:
        u = packet(st, D, width(D))
        P = np.outer(u, u)
        E = float(np.sum(st["h"] * P))
        dK = (2 * math.pi / V) * float(np.sum(W * P))
        row = {"D": D, "width": width(D), "E": E, "dK": dK, "share": {}}
        for eps in eps_list:
            C = st["C0"][A, A] + eps * P[A, A]
            row["share"][str(eps)] = float((entropy_bits(C) - S0) * LN2 / eps / dK)
        rows.append(row)
    return rows


def area_law(Lx=48, rows=(8, 16, 24, 32, 40, 48), m=0.0):
    S = []
    for Ly in rows:
        st = setup(Lx, Ly, m)
        S.append(entropy_bits(st["C0"][region(st), region(st)]))
    p = np.polyfit(rows, S, 1)
    return {"Lx": Lx, "m": m, "rows": list(rows), "S": [float(s) for s in S], "slope": float(p[0]), "intercept": float(p[1]),
            "largest_deviation": float(np.abs(np.polyval(p, rows) - np.array(S)).max())}


def depth(Ly=24, cols=(24, 48, 72)):
    out = {}
    for Lx in cols:
        st = setup(Lx, Ly)
        out[str(Lx)] = entropy_bits(st["C0"][region(st), region(st)])
    return out


# ---------------------------------------------------------------------------------------------- report
def report(Lx=64, Ly=48):
    crit, gap = setup(Lx, Ly), setup(Lx, Ly, 0.5)
    big = setup(80, 64)
    r = {"area_critical": area_law(), "area_gapped": area_law(m=1.0), "depth": depth(),
         "gap_of_the_critical_lattice": crit["gap"], "gap_of_the_gapped_lattice": gap["gap"],
         "critical_wide": shares(crit, lambda D: D / 2, eps_list=(1e-6, 1e-8)),
         "gapped_wide": shares(gap, lambda D: D / 2),
         "critical_narrow": shares(crit, lambda D: 1.0),
         "critical_small_eps": shares(crit, lambda D: float(D), eps_list=(1e-4, 1e-6, 1e-8, 1e-10), dist=(8,)),
         "larger_lattice_16": shares(big, lambda D: D / 2, dist=(16,))}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_the_critical_plane_has_an_area_law():
    a, g, d = rep()["area_critical"], rep()["area_gapped"], rep()["depth"]
    assert a["largest_deviation"] < 0.01 and 0.43 < a["slope"] < 0.45 and -0.4 < a["intercept"] < -0.3
    assert g["largest_deviation"] < 0.01 and g["slope"] < a["slope"]
    assert abs(d["72"] - d["48"]) < 1e-3


def test_the_free_bits_answer_to_distant_energy_at_the_critical_point_only():
    w = [x["share"]["1e-06"] for x in rep()["critical_wide"]]
    g = [x["share"]["1e-06"] for x in rep()["gapped_wide"]]
    n = [x["share"]["1e-06"] for x in rep()["critical_narrow"]]
    assert min(w) > 0.83 and max(w) - min(w) < 0.04
    assert all(g[i] > g[i + 1] for i in range(3)) and g[-1] < 0.5
    assert all(n[i] > n[i + 1] for i in range(3)) and n[-1] < 0.25
    assert abs(rep()["larger_lattice_16"][0]["share"]["1e-06"] - w[3]) < 0.01
    k = [x["dK"] for x in rep()["critical_wide"]]
    assert max(k) / min(k) < 1.1


def test_the_share_tends_to_one_with_no_fit():
    s = rep()["critical_small_eps"][0]["share"]
    v = [s[k] for k in ("0.0001", "1e-06", "1e-08", "1e-10")]
    assert all(v[i] < v[i + 1] for i in range(3)) and 0.98 < v[-1] < 1.0


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_plane.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
