#!/usr/bin/env python3
"""
toymodel_v21, stage S4 decided: the trap measurement on a closed graph two and a half times larger.

t21_source.py left S4 undecided: on a closed graph of 4500 sites a particle and a hole in a narrow trap are
both cheaper near a five-sided face, but for wider traps the hole is not and then neither is, and the widest
trap was two thirds as wide as the distance between five-sided faces.  The same measurement on 11520 sites,
where those faces are 24 apart.

Condition (set before the run): energy is a source for positive curvature if, for traps at least 5 faces wide and
at most a third of the distance between five-sided faces, the level of a particle and that of a hole are both
lower at the five-sided face than at the flat face, by shares that agree within a factor of 1.5, and the effect
falls away with the distance.  It is not if the two differ in sign there.

Definitions.  Icosahedral graphs of t21_graph.py, n = 15 and n = 24.  A trap kappa d^2 about a centre face, d in
faces.  Particle: the least level of h + kappa d^2 within the empty levels.  Hole: the least level of -h + kappa
d^2 within the filled levels.  Only levels within 1.5 of half filling are kept (checked against all levels:
0.64225 against 0.64220).  The share by which a level is lower at a centre than at the flat face is taken of the
level measured from the edge of its own band: the lowest empty level for a particle, the highest filled one for
a hole (they are 0.007 and -0.127 at n = 15, 0.003 and -0.081 at n = 24: with twelve odd faces the levels are
not symmetric).

Results (run of this file), n = 24, the share by which the level is lower than at the flat face (16 faces from
any five-sided one):
        centre, faces from the five-sided face     0        1        2        4        6        8        12
  kappa 0.02    (width 3.3)    particle           0.037    0.056    0.066    0.044    0.018    0.005    -0.001
                               hole               0.094    0.112    0.107    0.061    0.023    0.009    0.001
  kappa 0.005   (width 5.4)    particle           0.052    0.068    0.077    0.070    0.045    0.020    0.000
                               hole               0.049    0.067    0.076    0.070    0.048    0.026    0.006
  kappa 0.00125 (width 9.1)    particle           0.056    0.069    0.078    0.080    0.066    0.042    0.004
                               hole               -0.044   -0.027   -0.013   0.008    0.018    0.019    0.013
  kappa 0.0004  (width 14.4)   particle           -0.021   -0.008   0.003    0.015    0.017    0.011    -0.001
                               hole               -0.181   -0.161   -0.142   -0.100   -0.061   -0.031   -0.005
  1. In the window of the condition (width 5.4, a quarter of the distance between five-sided faces) a particle
     and a hole are both cheaper near the five-sided face, by the same share to 0.006: 5 per cent at the face,
     7.7 per cent two faces from it, nothing at twelve.  The condition for a source is satisfied.
  2. The share does not depend on the strength of the trap where it can be compared: for the particle, 0.052 and
     0.056 at the face and 0.077 and 0.078 two faces away, for traps of width 5.4 and 9.1, whose levels differ by
     a factor 1.7.  It is a share of the energy.
  3. Where it fails is set by the size of the graph and not by the width in faces.  At n = 15 the hole lost the
     effect at width 5.7 and both at 9.7; at n = 24 the hole loses it at 9.1 and both at 14.4: in each case at
     0.38 and 0.60 of the distance between five-sided faces.  At n = 15, width 5.7: particle 0.050, hole -0.024;
     the same trap at n = 24: 0.052 and 0.049.
  4. In the narrowest trap, three faces wide, the two differ by a factor of two (0.04 to 0.07 against 0.06 to
     0.11): the lattice, not the cone.

Reading.  For the isolated five-sided face: energy, of either sign of charge, lowers its price near it by a fixed
share of itself, about 0.05 to 0.08, over a range of about two widths.  Whether that makes energy a source for
positive curvature depends on the seven-sided faces: t21_seven.py finds that their price is lowered as much, so
it does not.  The share is small and it is not a constant of the graph alone: it is the
answer of this matter.  Two things stand beside it from t21_source.py: with the state held fixed a single flip
is not steered (a flip has no curvature of one sign), and every flip is cheaper where the energy is.  Not
covered here: faces of seven sides (t21_seven.py); a window with more than
one trap strength for the hole, which needs a graph of n = 36 or more.

Run:  python3 t21_trap.py    (`--tests-only` for the checks only; about eight minutes, 4 GB of memory)
"""
import json
import math
import os
import sys
import time

import numpy as np
from scipy.linalg import eigh as subset_eigh

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t21_graph as G  # noqa: E402

CUTOFF = 1.5


def trapped(n, traps, offsets, cutoff=CUTOFF, full_check=None, build=None):
    """build(n) gives the closed graph (t21_graph.icosahedral by default); the odd faces are those not of six sides."""
    corners, tris, around = (build or G.icosahedral)(n)
    N = len(tris)
    A = np.zeros((N, N))
    for a, b in G.dual_bonds(tris):
        A[a, b] = A[b, a] = 1.0
    A *= -1.0
    e, U = subset_eigh(A, overwrite_a=True, check_finite=False)
    del A
    half = N // 2
    top, bottom = e[half], e[half - 1]
    keep_p = np.arange(half, N)[e[half:] < top + cutoff]
    keep_h = np.arange(0, half)[e[:half] > bottom - cutoff]
    Up, ep = U[:, keep_p], e[keep_p]
    Um, em = U[:, keep_h], e[keep_h]
    five = [i for i, a in enumerate(around) if len(a) != 6]
    dfive = np.min(np.array([G.distances(around, q) for q in five]), axis=0)
    d0 = G.distances(around, five[0])
    flat = int(np.argmax(dfive))

    def depth2(centre):
        d = np.array(G.distances(around, centre), float)
        return np.array([np.mean([d[u] for u in tri]) for tri in tris]) ** 2

    def least(centre, kappa, Ub=None, eb=None, sign=1.0):
        d2 = depth2(centre)
        M = np.diag(sign * eb) + kappa * (Ub.T * d2) @ Ub
        w, V = subset_eigh(M, subset_by_index=[0, 0])
        u = Ub @ V[:, 0]
        return float(w[0]), float(math.sqrt(np.sum(u * u * d2)))
    rows = []
    for kappa in traps:
        pf, wf = least(flat, kappa, Up, ep)
        hf, _ = least(flat, kappa, Um, em, -1.0)
        row = {"kappa": kappa, "flat": {"particle": pf, "hole": hf, "width": wf}, "at_distance": []}
        for x in offsets:
            c = max((i for i in range(len(around)) if d0[i] == x), key=lambda i: dfive[i] if x else 0)
            pv, wv = least(c, kappa, Up, ep)
            hv, _ = least(c, kappa, Um, em, -1.0)
            row["at_distance"].append({"x": x, "particle": pv, "hole": hv, "width": wv,
                                       "particle_lower_by_share": (pf - pv) / (pf - top), "hole_lower_by_share": (hf - hv) / (hf + bottom)})
        rows.append(row)
        print(json.dumps(row), flush=True)
    out = {"n": n, "sites": N, "lowest_empty_level": float(top), "highest_filled_level": float(bottom), "cutoff": cutoff,
           "levels_kept": [int(len(keep_p)), int(len(keep_h))], "flat_centre_from_a_five": int(dfive[flat]), "rows": rows}
    if full_check is not None:
        kappa = full_check
        out["cutoff_check"] = {"kappa": kappa, "with_cutoff": least(flat, kappa, Up, ep)[0], "all_levels": least(flat, kappa, U[:, half:], e[half:])[0]}
    return out


# ---------------------------------------------------------------------------------------------- report
def report():
    t = time.time()
    r = {"small": trapped(15, (0.02, 0.005, 0.00125), (0, 2, 4, 6), full_check=0.02)}
    print("small done", round(time.time() - t), flush=True)
    r["large"] = trapped(24, (0.02, 0.005, 0.00125, 0.0004), (0, 1, 2, 4, 6, 8, 12))
    print("large done", round(time.time() - t), flush=True)
    return r


_R = {}


def rep():
    if not _R:
        path = os.path.join(HERE, "results_trap.json")
        _R.update(json.load(open(path)) if os.path.exists(path) else report())
    return _R


def test_particle_and_hole_are_both_cheaper_near_a_five_sided_face():
    big = rep()["large"]
    assert big["sites"] == 11520 and big["flat_centre_from_a_five"] == 16
    row = big["rows"][1]
    assert 5 < row["flat"]["width"] < 8
    for a in row["at_distance"][:5]:
        p, h = a["particle_lower_by_share"], a["hole_lower_by_share"]
        assert 0.04 < p < 0.09 and 0.04 < h < 0.09 and abs(p - h) < 0.01
    assert abs(row["at_distance"][-1]["particle_lower_by_share"]) < 0.01 and abs(row["at_distance"][-1]["hole_lower_by_share"]) < 0.01
    wide = big["rows"][2]["at_distance"]
    assert abs(wide[0]["particle_lower_by_share"] - row["at_distance"][0]["particle_lower_by_share"]) < 0.01
    assert abs(wide[2]["particle_lower_by_share"] - row["at_distance"][2]["particle_lower_by_share"]) < 0.01


def test_the_failures_scale_with_the_size_of_the_graph():
    small, big = rep()["small"], rep()["large"]
    c = small["cutoff_check"]
    assert abs(c["with_cutoff"] - c["all_levels"]) < 1e-4
    assert small["rows"][1]["at_distance"][0]["hole_lower_by_share"] < 0 < big["rows"][1]["at_distance"][0]["hole_lower_by_share"]
    assert big["rows"][2]["at_distance"][0]["hole_lower_by_share"] < 0 and big["rows"][3]["at_distance"][0]["particle_lower_by_share"] < 0
    assert small["rows"][2]["at_distance"][0]["particle_lower_by_share"] < 0


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    if "--tests-only" not in argv:
        r = report()
        _R.clear()
        _R.update(r)
        with open(os.path.join(HERE, "results_trap.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
