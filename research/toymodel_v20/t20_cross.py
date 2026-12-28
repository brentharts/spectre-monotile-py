#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (thirteenth test): energy that crosses the cut in time.

The thermodynamic argument is about heat that crosses a horizon.  t20_rows.py and t20_pure.py have the energy at
rest on one side of a cut: what the two sides share does not answer.  When energy crosses the cut the excitation
is for a time on both sides, and what they share must change.  The question is what is left afterwards.

Kill condition (set before the run): heat that crosses the cut leaves its count changed if, after a pure packet
has crossed, S(A) = S(B) differs from its value before by an amount of the order of the first-law value the
packet had at its start.  It does not if S(A) returns to its value before, to the part of the packet still on
the first side.

Definitions.  The critical lattice of t20_plane.py, 64 by 64 sites, evolved with its own H.  g is the Gaussian of
width 5 at distance 14 inside A, at the cones.  p is the part in the empty levels of g exp(-i q x), h the part in
the filled levels of g exp(+i q x), q = 0.5: both move toward the cut (measured speed 1.66; v = 2 at the cones).
  Pure: the filled level h turned by theta = 0.05 toward p (t20_pure.py), evolved; the even part in theta of
  S(A), over theta^2.  Its first-law value at the start is 90.3 theta^2 and its energy 1.98 theta^2 at all times.
  Mixed: the correlations moved by eps = 1e-8 toward those with p filled (t20_plane.py), evolved; the gains of
  S(A) and of S(B) over eps, against d<K> of each side with K = (2 pi / v) sum x h_x from the cut.

Results (run of this file)
  time                         0       4       6       7       8       9       10      12      14      16      18
  packet, columns from cut     14.5    7.9     4.6     2.9     1.3     -0.4    -2.1    -5.4    -8.7    -12.0   -15.3
  part of the packet in A      1.00    0.98    0.89    0.78    0.64    0.47    0.30    0.085   0.015   0.003   0.001
  1. pure, dS / theta^2        0.0001  0.104   0.759   1.368   1.873   2.178   1.763   0.683   0.137   0.034   0.018
  2. mixed, gain of A / eps    19.32   16.71   12.23   9.36    6.52    4.09    2.28    0.50    0.084   0.021   0.014
     d<K> of A                 45.14   24.88   15.22   10.92   7.25    4.40    2.40    0.52    0.08    0.02    0.01
     mixed, gain of B / eps    0.003   0.059   0.555   1.316   2.672   4.729   7.404   13.29   17.43   19.00   19.31
     d<K> of B                 0.00    0.06    0.56    1.33    2.75    4.97    8.06    16.33   26.06   36.15   46.30
  1. (Negative) Pure.  S(A) = S(B) throughout (to 2e-11 nats), with no term of first order.  What the two sides
     share rises while the packet is on both sides, to 2.18 theta^2 when half of it has crossed, and returns:
     0.018 theta^2 at the last time, with 0.14 per cent of the packet still in A.  The largest value is 2.4 per
     cent of the first-law value at the start; what is left is 2e-4 of it.  Nothing remains on the cut.
  2. Mixed.  Where d<K> of a side is below about 10 the gain of that side is 0.86 to 0.99 of it; above ln(1/eps)
     = 18.4 the gain stops at 19.3 to 19.4, the free bits of one level filled to eps.  The gain of A falls as the
     packet approaches the cut, to nothing as it leaves, and the gain of B grows from nothing as it recedes: the
     same energy counts for fewer free bits nearer the cut, where the temperature v / (2 pi x) is higher.  The two
     gains together are least, 8.8, when the packet is on the cut.

Reading.  The kill condition is decided against a lasting change.  Energy crossing a cut entangles the two
sides for as long as it is on both, by an amount of the order of theta^2 and a fortieth of its first-law value,
and leaves the count as it was.  The gain of a region for energy that is mixed in is not a quantity that is
carried across: it runs down to nothing at the cut and is built up again on the other side.  So on a fixed
lattice there is no heat that a boundary keeps.  In the thermodynamic argument the lasting change is a change
of area, which is a change of the geometry; a lattice whose links do not move has nothing to change.  This is
the same conclusion as t20_backreaction.py reached from the other end: the answer has to be given by a variable
of the geometry, and what the matter supplies is its source, the first-law value, local and at the place of the
energy.

Run:  python3 t20_cross.py    (`--tests-only` for the checks only; about six minutes)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_plane as PL  # noqa: E402

LN2 = math.log(2)
THETA, EPS = 0.05, 1e-8
D0, W, Q = 14, 5.0, 0.5
TIMES = (0, 2, 4, 5, 6, 7, 8, 9, 10, 12, 14, 16, 18)


def setup(Lx=64, Ly=64):
    h = PL.hamiltonian(Lx, Ly)
    e, U = np.linalg.eigh(h)
    occ = U[:, e < 0]
    return {"Lx": Lx, "Ly": Ly, "h": h, "e": e, "U": U, "C0": occ @ occ.T}


def moving(st):
    """A filled and an empty orbital at distance D0 inside A, both moving toward the cut with the speed v."""
    Lx, Ly = st["Lx"], st["Ly"]
    x = np.repeat(np.arange(Lx), Ly).astype(float)
    y = np.tile(np.arange(Ly), Lx).astype(float)
    x0 = Lx // 2 + D0
    dy = np.minimum(np.abs(y - Ly / 2), Ly - np.abs(y - Ly / 2))
    g = np.exp(-((x - x0) ** 2 + dy ** 2) / (2 * W * W)) * np.cos(math.pi * (x + y) / 2 - math.pi / 4)
    gm, gp = g * np.exp(-1j * Q * (x - x0)), g * np.exp(1j * Q * (x - x0))
    p = gm - st["C0"] @ gm            # empty levels, momentum toward the cut
    h = st["C0"] @ gp                 # filled levels: the opposite momentum moves the same way
    return h / np.linalg.norm(h), p / np.linalg.norm(p), x


def evolve(st, u, t):
    return st["U"] @ (np.exp(-1j * st["e"] * t) * (st["U"].T @ u))


def run(st):
    Lx, Ly = st["Lx"], st["Ly"]
    A = PL.region(st)
    B = slice(0, Lx // 2 * Ly)
    cut = Lx // 2 - 0.5
    SA0, SB0 = PL.entropy_bits(st["C0"][A, A]), PL.entropy_bits(st["C0"][B, B])
    col = np.repeat(np.arange(Lx), Ly).astype(float)
    mid = (col[:, None] + col[None, :]) / 2 - cut
    WA = np.where((col[:, None] > cut) & (col[None, :] > cut), mid, 0.0) * st["h"] * (2 * math.pi / PL.V)
    WB = np.where((col[:, None] < cut) & (col[None, :] < cut), -mid, 0.0) * st["h"] * (2 * math.pi / PL.V)
    h0, p0, x = moving(st)
    rows = []
    for t in TIMES:
        h, p = evolve(st, h0, t), evolve(st, p0, t)
        Pp, Ph = np.outer(p, p.conj()), np.outer(h, h.conj())
        row = {"t": t, "particle_from_cut": float(np.sum(np.abs(p) ** 2 * x) - cut), "hole_from_cut": float(np.sum(np.abs(h) ** 2 * x) - cut),
               "particle_in_A": float(np.sum(np.abs(p[A]) ** 2)), "hole_in_A": float(np.sum(np.abs(h[A]) ** 2))}
        d2 = Pp - Ph                                                          # the change of second order, per theta^2
        row["dK_A_over_theta2"] = float(np.sum(WA * d2.real))
        row["dK_B_over_theta2"] = float(np.sum(WB * d2.real))
        row["energy_in_A_over_theta2"] = float(np.sum(np.where((col[:, None] > cut) & (col[None, :] > cut), st["h"], 0.0) * d2.real))
        row["energy_over_theta2"] = float(np.sum(st["h"] * d2.real))
        s = {}
        for sign in (1, -1):
            tt = math.cos(THETA) * h + sign * math.sin(THETA) * p
            C = st["C0"] - Ph + np.outer(tt, tt.conj())
            s[sign] = (PL.entropy_bits(C[A, A]) - SA0) * LN2
            if sign == 1 and t in (TIMES[0], 7, TIMES[-1]):
                row["dSB_minus_dSA"] = float((PL.entropy_bits(C[B, B]) - SB0) * LN2 - s[1])
        row["pure_dS_over_theta2"] = float((s[1] + s[-1]) / 2 / THETA ** 2)
        row["pure_odd_dS_over_theta"] = float((s[1] - s[-1]) / 2 / THETA)
        C = st["C0"] + EPS * Pp
        row["mixed_dSA_over_eps"] = float((PL.entropy_bits(C[A, A]) - SA0) * LN2 / EPS)
        row["mixed_dSB_over_eps"] = float((PL.entropy_bits(C[B, B]) - SB0) * LN2 / EPS)
        row["mixed_dK_A"] = float(np.sum(WA * Pp.real))
        row["mixed_dK_B"] = float(np.sum(WB * Pp.real))
        rows.append(row)
        print(json.dumps(row), flush=True)
    return rows


# ---------------------------------------------------------------------------------------------- report
def report():
    return {"theta": THETA, "eps": EPS, "D0": D0, "width": W, "q": Q, "rows": run(setup())}


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_energy_that_crosses_leaves_the_count_as_it_was():
    rows = rep()["rows"]
    pure = [r["pure_dS_over_theta2"] for r in rows]
    k0 = rows[0]["dK_A_over_theta2"]
    assert 85 < k0 < 95 and pure[0] < 1e-3
    assert 2.0 < max(pure) < 2.4 and rows[pure.index(max(pure))]["t"] == 9
    assert pure[-1] < 0.01 * max(pure) and pure[-1] < 3e-4 * k0 and rows[-1]["particle_in_A"] < 0.002
    assert all(abs(r["pure_odd_dS_over_theta"]) < 1e-8 for r in rows)
    assert all(abs(r["dSB_minus_dSA"]) < 1e-9 for r in rows if "dSB_minus_dSA" in r)
    assert max(abs(r["energy_over_theta2"] - rows[0]["energy_over_theta2"]) for r in rows) < 1e-9


def test_the_gain_of_a_region_runs_down_at_the_cut_and_is_rebuilt_beyond_it():
    rows = rep()["rows"]
    a, b = [r["mixed_dSA_over_eps"] for r in rows], [r["mixed_dSB_over_eps"] for r in rows]
    assert all(a[i] > a[i + 1] for i in range(len(a) - 1)) and all(b[i] < b[i + 1] for i in range(len(b) - 1))
    cap = math.log(1 / EPS) + 1
    assert abs(a[0] - cap) < 0.2 and abs(b[-1] - cap) < 0.2 and a[-1] < 0.02 and b[0] < 0.01
    for r in rows:
        for s_, k_ in ((r["mixed_dSA_over_eps"], r["mixed_dK_A"]), (r["mixed_dSB_over_eps"], r["mixed_dK_B"])):
            if 0.5 < k_ < 10:
                assert 0.85 < s_ / k_ < 1.0
    total = [x + y for x, y in zip(a, b)]
    assert rows[total.index(min(total))]["t"] == 9 and 8.5 < min(total) < 9.1


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_cross.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
