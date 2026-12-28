#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (twelfth test): pure excitations.  Does what the two sides of a cut share answer to energy?

t20_rows.py: when an excitation is mixed into the critical state, half the cylinder gains free bits at the
first-law value, at the place of the energy, and the other half gains nothing.  The whole state is then no longer
pure.  In a pure state the two sides of a cut have the same free bits, S(A) = S(B), and that number is what they
share.  The remaining case: a pure excitation, where the first-law value is of second order in its size.

Kill condition (set before the run): what the two sides share answers to distant energy if, for pure excitations
at a distance, the change of S(A) is a share of the first-law value of the order found for mixed ones (0.9).  It
does not if that share is small beside one and is zero for an excitation made inside A.

Definitions.  Lattice, region and K of t20_plane.py, 64 by 64 sites.  g is the Gaussian of width w at distance D,
placed at the cones.
  A pair.  h and p are the parts of g in the filled and in the empty levels, each of length one.  The filled
  level h is turned by theta toward p: the state stays pure and Gaussian, and its energy rises by
  sin^2(theta) (E_p - E_h).
  A rotation inside A.  a and b are g on the two sublattices, set to zero outside A, each of length one; the
  state is turned by theta in their plane.  This is a unitary of A alone.
  For both, the even part in theta of d<K> and of dS(A) is taken from +theta and -theta, theta = 0.05 and 0.02.

Exact statement
  E1  A unitary of A alone changes neither S(A) nor, in a pure state, S(B).

Results (run of this file)
  1. (Exact numerics) E1.  Rotations inside A at (D, w) = (8, 4) and (16, 8): |dS(A)| and |dS(B)| below 1.2e-11
     nats, while the energy rises by 0.443 theta^2 and 0.230 theta^2 and d<K> by 11.74 theta^2 and 11.88 theta^2
     (the values of the mixed packets of t20_rows.py, 11.72 and 11.85, for a whole particle).
  2. (Negative) Pairs.  dS(A) = dS(B) to 3e-11 nats; no term of first order (odd part below 2.2e-6 theta); the
     second order, the same at theta = 0.05 and 0.02 to 1 per cent:
            (D, w)                  (8, 4)     (8, 8/3)    (8, 2)     (8, 4/3)    (16, 8)    (16, 4)    gapped (8, 4)
            energy / theta^2        0.876      1.294       1.691      2.394       0.453      0.876      1.370
            d<K> / theta^2          23.42      34.56       45.14      63.92       23.68      45.41      41.29
            dS / theta^2            0.0044     -0.0025     -0.0009    -0.0002     0.0129     -0.0007    0.0015
            share dS / d<K>         1.9e-4     -7.1e-5     -1.9e-5    -2.5e-6     5.4e-4     -1.5e-5    3.7e-5
     What the two sides share changes by less than a thousandth of the first-law value, with either sign.

Reading.  The kill condition is decided against an answer: what the two sides of a cut share does not respond
to energy at a distance, exactly for an excitation made on one side and to a thousandth for a pair.  The
first-law value is then all relative entropy, S_rel = d<K> - dS: the excitation is distinguishable from the
ground state by the energy weighted by its distance, and nothing that can be counted across the cut changes.
With t20_rows.py this closes the static question on a plane: a region's free bits answer to energy that is
mixed in, where the energy is; the count across the cut answers to nothing at a distance.  What has not been
asked is the case of the thermodynamic argument itself, energy that crosses the cut in time.

Run:  python3 t20_pure.py    (`--tests-only` for the checks only; about three minutes)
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
THETAS = (0.05, 0.02)


def gaussian(st, D, w):
    Lx, Ly = st["Lx"], st["Ly"]
    x = np.repeat(np.arange(Lx), Ly).astype(float)
    y = np.tile(np.arange(Ly), Lx).astype(float)
    dy = np.minimum(np.abs(y - Ly / 2), Ly - np.abs(y - Ly / 2))
    return np.exp(-((x - (Lx // 2 + D)) ** 2 + dy ** 2) / (2 * w * w)) * np.cos(math.pi * (x + y) / 2 - math.pi / 4), x, y


def pair(st, D, w, theta):
    """A filled level, the packet's part in the filled levels, turned by theta toward its part in the empty ones."""
    g, _, _ = gaussian(st, D, w)
    h = st["C0"] @ g
    p = g - h
    h, p = h / np.linalg.norm(h), p / np.linalg.norm(p)
    t = math.cos(theta) * h + math.sin(theta) * p
    return st["C0"] - np.outer(h, h) + np.outer(t, t)


def inside(st, D, w, theta):
    """A rotation by theta in the plane of two orbitals that are zero outside A: a unitary of A alone."""
    g, x, y = gaussian(st, D, w)
    g = np.where(x >= st["Lx"] // 2, g, 0.0)
    even = ((x + y) % 2 == 0)
    a, b = np.where(even, g, 0.0), np.where(even, 0.0, g)
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    U = np.eye(len(g)) + (math.cos(theta) - 1) * (np.outer(a, a) + np.outer(b, b)) + math.sin(theta) * (np.outer(b, a) - np.outer(a, b))
    return U @ st["C0"] @ U.T


def measure(st, make, D, w):
    A = PL.region(st)
    B = slice(0, st["Lx"] // 2 * st["Ly"])
    SA0, SB0 = PL.entropy_bits(st["C0"][A, A]), PL.entropy_bits(st["C0"][B, B])
    Wh = PL.weights(st) * st["h"]
    rows = []
    for th in THETAS:
        v = {}
        for sign in (1, -1):
            C = make(st, D, w, sign * th)
            dC = C - st["C0"]
            v[sign] = {"dSA": (PL.entropy_bits(C[A, A]) - SA0) * LN2, "dSB": (PL.entropy_bits(C[B, B]) - SB0) * LN2,
                       "dK": (2 * math.pi / PL.V) * float(np.sum(Wh * dC)), "dE": float(np.sum(st["h"] * dC)),
                       "pure": float(np.abs(C @ C - C).max())}
        even = lambda key: (v[1][key] + v[-1][key]) / 2
        rows.append({"theta": th, "energy_over_theta2": even("dE") / th ** 2, "dK_over_theta2": even("dK") / th ** 2,
                     "dS_over_theta2": even("dSA") / th ** 2, "share": even("dSA") / even("dK"),
                     "odd_part_of_dS_over_theta": (v[1]["dSA"] - v[-1]["dSA"]) / 2 / th,
                     "largest_dSA_minus_dSB": max(abs(v[s]["dSA"] - v[s]["dSB"]) for s in (1, -1)),
                     "largest_dS": max(abs(v[s]["dSA"]) for s in (1, -1)), "not_pure_by": max(v[s]["pure"] for s in (1, -1))})
    return {"D": D, "width": w, "rows": rows}


# ---------------------------------------------------------------------------------------------- report
def report(Lx=64, Ly=64):
    crit, gap = PL.setup(Lx, Ly), PL.setup(Lx, Ly, 0.5)
    r = {"pair_8": [measure(crit, pair, 8, w) for w in (4.0, 8 / 3, 2.0, 4 / 3)],
         "pair_16": [measure(crit, pair, 16, w) for w in (8.0, 4.0)],
         "pair_gapped_8": [measure(gap, pair, 8, 4.0)],
         "inside_8": [measure(crit, inside, 8, 4.0)], "inside_16": [measure(crit, inside, 16, 8.0)]}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_a_unitary_of_one_side_changes_nothing_that_is_shared():
    for key in ("inside_8", "inside_16"):
        for row in rep()[key][0]["rows"]:
            assert row["largest_dS"] < 1e-9 and row["largest_dSA_minus_dSB"] < 1e-9 and row["not_pure_by"] < 1e-12
            assert 11.5 < row["dK_over_theta2"] < 12.1 and row["energy_over_theta2"] > 0.2


def test_what_the_two_sides_share_does_not_answer_to_a_pair():
    for key in ("pair_8", "pair_16", "pair_gapped_8"):
        for case in rep()[key]:
            a, b = case["rows"]
            for row in (a, b):
                assert row["largest_dSA_minus_dSB"] < 1e-9 and row["not_pure_by"] < 1e-12
                assert abs(row["share"]) < 1e-3 and abs(row["odd_part_of_dS_over_theta"]) < 1e-5
                assert row["dK_over_theta2"] > 20
            assert abs(a["dS_over_theta2"] - b["dS_over_theta2"]) < 0.02 * abs(b["dS_over_theta2"]) + 1e-6


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_pure.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
