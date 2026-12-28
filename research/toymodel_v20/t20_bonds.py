#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (fifteenth test): a scale on every bond.

t20_link.py: on the plane a lapse with a Laplace law is spread along a cut, where the source the matter supplies
(the first-law value) is local to the rows of the energy.  A lapse is one number for each place.  Here every bond
has its own scale: a for the bonds along x, which cross the cut, and b for the bonds along y, which lie along it.
A lapse is a = b.  The length of the boundary at a row is carried by b.

Kill conditions (set before the run):
  (a) Some variable of the bonds answers row by row if, under a law that is local along each row, its value at
      the cut has rows nearer to the weighted energy than to the spread profile (both of t20_rows.py).
  (b) That variable can be the answer only if the matter leaves it without a mass: chi(0) = 0 for it.

Definitions.  The lattice of t20_plane.py, 64 by 64.  For the matter's answer it is closed in both directions
(t20_link.py), and the scales are a cos(q x) on the bonds along x and b cos(q x) on the bonds along y; the energy
per site at second order is -(lambda^2 / 4) (a, b) chi(q) (a, b)^T with chi a 2 by 2 matrix.
The row law: on the open cylinder, the second difference of b across the cut is the energy of the packet per
site, row by row, b = 0 beyond the matter, so that at the cut b(y) = sum over x of x e(x, y).  This is the
plane's form of the line's law (a second difference equal to the energy), taken along each row separately; its
continuum form is that the curvature of the space of the bond scales is the energy density.

Results (run of this file)
  1. (Exact numerics) The row law answers row by row.  For packets at (D, w) = (8, 4), (16, 8), (16, 4) the rows
     of b along the cut are at distance 0.0009, 0.0005, 0.0000 from the rows of the weighted energy and 1.14,
     1.03, 1.35 from the spread profile; their sum is the first-law value over 2 pi / v (ratio 1.0001, 1.0000,
     1.0000).  Kill condition (a): there is such a variable, the scale of the bonds that lie along the cut.
  2. (Exact numerics; Negative) The matter does not leave it without a mass.  Critical state, q = 2 pi n / 64:
            n                             0          1          2          4
            chi, bonds across (a)         0.16386    0.16428    0.16564    0.17109
            chi, bonds along (b)          0.16386    0.16341    0.16215    0.15754
            cross term                    -0.16386   -0.16384   -0.16384   -0.16382
            a = b (a lapse)               0          6.7e-6     1.1e-4     9.9e-4
            a = -b                        0.65544    0.65537    0.65546    0.65626
     The one direction without a mass is a = b, at every q (the softest direction is (0.707, 0.707) to 0.02).
     The bonds along the cut alone have chi(0) = 0.164, of the destabilizing sign, and a = -b has 0.655.
     Kill condition (b) is decided against: the variable that is local is not the one that is protected.
  3. (Numeric) What the matter adds in q^2.  chi of the bonds along the cut falls with q as 0.164 - 0.047 q^2
     (0.047, 0.044, 0.041 from n = 1, 2, 4), and that of the bonds across rises as 0.164 + 0.044 q^2 (0.044, 0.046, 0.047): for the
     bonds along the cut the term in q^2 has the stabilizing sign, an elastic constant 0.047 lambda^2 across the
     cut, beside the mass.
  4. In the gapped state (m = 0.5) a scale on every bond is not a scale on all of H, since the term on the sites
     is left out, and a = b has chi(0) = 0.060.  A lapse is without a mass only if it multiplies everything.

Reading.  There is a variable that answers the first-law value row by row: the scale of the bonds along the
cut, which carries the length of the boundary at each row, with a law that is a second difference across the
cut.  That is the lattice form of the focusing of a boundary's rays.  But the matter protects only the lapse.
Any other combination of bond scales changes the state when it is uniform, and the ground state answers with a
mass of the destabilizing sign; on a line this made the answer oscillate and change sign with the distance
(t20_backreaction.py, the agreement coupling), and the same equation holds here row by row (an argument; not
run).  In the continuum a uniform change of the space part of the metric is a change of coordinates and costs
nothing.  A lattice whose sites stay where they are has no such freedom, so the variable that would answer row
by row is the one the lattice cannot keep massless.  What would be needed is a lattice on which a uniform
stretch of the bonds along one direction changes no state: bonds that are relations and not lengths.

Run:  python3 t20_bonds.py    (`--tests-only` for the checks only; about three minutes)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_plane as PL  # noqa: E402
import t20_rows as RW  # noqa: E402
import t20_link as LK  # noqa: E402

MODES = (0, 1, 2, 4)


def response(L, m=0.0):
    """The answer of the ground state to a scale a cos(q x) on the bonds along x and b cos(q x) on the bonds along y."""
    h = LK.torus(L, m)
    e, U = np.linalg.eigh(h)
    Um, Up = U[:, e < 0], U[:, e > 0]
    gap = 1.0 / (e[e > 0][None, :] - e[e < 0][:, None])
    col = np.repeat(np.arange(L), L).astype(float)
    dx = col[None, :] - col[:, None]
    dx = np.where(dx > 1, dx - L, np.where(dx < -1, dx + L, dx))
    mid = col[:, None] + dx / 2
    xbond = (np.abs(dx) == 1)
    ybond = (dx == 0) & (h != 0) & ~np.eye(L * L, dtype=bool)
    rows = []
    for n in MODES:
        q = 2 * math.pi * n / L
        c = np.cos(q * mid)
        Ma = Um.T @ (np.where(xbond, h, 0.0) * c) @ Up
        Mb = Um.T @ (np.where(ybond, h, 0.0) * c) @ Up
        f = 4.0 / (L * L) * (0.5 if n == 0 else 1.0)
        aa, bb, ab = (float(f * np.sum(X * Y * gap)) for X, Y in ((Ma, Ma), (Mb, Mb), (Ma, Mb)))
        w, v = np.linalg.eigh(np.array([[aa, ab], [ab, bb]]))
        rows.append({"n": n, "q": q, "across": aa, "along": bb, "cross_term": ab, "both_equal": aa + bb + 2 * ab, "opposite": aa + bb - 2 * ab,
                     "softest": float(w[0]), "softest_direction": [float(v[0, 0]), float(v[1, 0])], "stiffest": float(w[1])})
    return rows


def row_law(st, D, w):
    """Bonds along the cut whose second difference across the cut is the energy, row by row, zero beyond the matter."""
    Lx, Ly = st["Lx"], st["Ly"]
    mcut = Lx // 2
    u = PL.packet(st, D, w)
    P = np.outer(u, u)
    e = (st["h"] * P).sum(axis=1).reshape(Lx, Ly)
    x = np.arange(Lx)
    b_cut = np.array([np.sum((x[mcut:] - mcut + 0.5) * e[mcut:, y]) for y in range(Ly)])       # sum of x e(x, y) beyond the cut
    T = PL.weights(st) * st["h"] * P
    A = PL.region(st)
    k_row = T.sum(axis=1)[A].reshape(Lx // 2, Ly).sum(axis=0)                                   # first-law value / (2 pi / v), per row
    pb, pk = b_cut / b_cut.sum(), k_row / k_row.sum()
    pp = RW.circ_convolve(pk, RW.poisson(D, Ly))
    return {"D": D, "width": w, "sum_over_first_law_sum": float(b_cut.sum() / k_row.sum()),
            "distance_to_the_weighted_energy": float(np.abs(pb - pk).sum()), "distance_to_the_spread_profile": float(np.abs(pb - pp).sum()),
            "width_of_the_bond_scale": RW.width(pb, Ly), "width_of_the_weighted_energy": RW.width(pk, Ly)}


# ---------------------------------------------------------------------------------------------- report
def report(L=64):
    st = PL.setup(L, L)
    r = {"critical": response(L), "gapped": response(L, 0.5),
         "row_law": [row_law(st, 8, 4.0), row_law(st, 16, 8.0), row_law(st, 16, 4.0)]}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_the_bonds_along_the_cut_answer_row_by_row():
    for x in rep()["row_law"]:
        assert x["distance_to_the_weighted_energy"] < 2e-3 and x["distance_to_the_spread_profile"] > 1.0
        assert abs(x["sum_over_first_law_sum"] - 1) < 2e-4


def test_the_matter_protects_only_the_lapse():
    c = rep()["critical"]
    assert abs(c[0]["both_equal"]) < 1e-12 and abs(c[0]["along"] - 0.16386) < 1e-4 and abs(c[0]["opposite"] - 0.65544) < 1e-4
    for x in c:
        assert x["both_equal"] < 1e-3 and x["opposite"] > 0.65 and x["along"] > 0.15
        assert abs(abs(x["softest_direction"][0]) - 0.7071) < 0.02 and x["softest_direction"][0] * x["softest_direction"][1] > 0
    assert 0.04 < (c[0]["along"] - c[1]["along"]) / c[1]["q"] ** 2 < 0.05
    assert 0.04 < (c[1]["across"] - c[0]["across"]) / c[1]["q"] ** 2 < 0.05
    assert 0.055 < rep()["gapped"][0]["both_equal"] < 0.065


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_bonds.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
