#!/usr/bin/env python3
"""
toymodel_v18, stage S16: the clock on Lockwood's corner sector (LOCKWOOD_MONOTILE_MASS.md, C2 and C8).

Input: `Monotile_Check.py` by J. Lockwood (in this folder, unchanged), which carries the 380-corner uniform-flux
sector (450 signed edges, a real skew matrix S) and the twelve hole probes X, and certifies by exact arithmetic that
the lowest level of -S^2 projects on the probes as K = t A + s B + b C with s/t = 0.5131270806...  Here the same
numbers are recomputed in floating point and then asked two questions that v18 can ask: what a clock does to them,
and what a change of probe does.

Definitions.
  level       the lowest eigenvalue lambda of -S^2 (twelve-fold) and its projector P
  K           X^T S P X / w, with X^T P X = w I; t, s, b its components on the shells A, B, C of the icosahedron
  clock       a positive weight on each edge, S_ij -> N_ij S_ij (S1: the clock multiplies the hops)
  classes     edges by the degrees of their ends and the number of ends on a hole:
                 ring  (2,3) both ends on one hole    120      spoke (2,3) one end on a hole       60
                 mid   (2,3) no end on a hole         180      chain (2,2)                          60
                 core  (3,3)                           30
  probes      X(theta) = cos(theta) X_2 + sin(theta) X_3, the degree-2 and degree-3 corners of each hole;
              the note's probe is theta = 45 degrees

Results
  1. (Exact, his run; Numeric, here) `Monotile_Check.py` passes as written (20 s, SymPy 1.14.0): the planar
     identities, the 256 strip configurations (which are the flip charges used in S15), and the certificate
     t = 0.0281683132508177..., s = 0.0144539243446879..., b = -1.9788308543e-6, s/t = 0.5131270806308705...
     The floating-point recomputation here agrees to 1e-12 with lambda = 0.005011849, twelve-fold, next level 0.0350.
  2. (Exact) A uniform clock.  S -> N S gives lambda -> N^2 lambda and t, s, b -> N t, N s, N b.  The ratio s/t does
     not move, so the planar gap sqrt3 |t - 2 s| is proportional to the clock: C2 holds, with no assumption about how
     the two ranges read the clock, because both are projections of one operator (checked at N = 0.9 to 1e-10).
  3. (Numeric) A clock that differs between kinds of edge.  Exponents d ln / d ln(weight of a class):
            class (edges)      lambda     t         s         s/t        planar gap
            ring  (120)        +1.229     +0.619    +0.599    -0.0200    -0.163
            spoke  (60)        -1.214     -0.611    -0.592    +0.0196    +0.155
            mid   (180)        -1.255     -0.621    -0.654    -0.0338    -1.942
            chain  (60)        +2.062     +1.030    +1.033    +0.0025    +1.129
            core   (30)        +1.179     +0.583    +0.615    +0.0317    +1.821
            sum                 2          1         1         0          1
     Every class weight keeps the twelve-fold level and the form t A + s B + b C (defects below 1e-12).  The ratio is
     stiff: no single class weight between 0.2 and 5 brings it to the massless value 1/2.  The gap is not: because
     s/t is 2.6% from 1/2, its exponents are 39 times those of the ratio, and they differ in sign and size between
     classes.  If kinds of edge read the clock differently (S1: seams and tiles do, as c^2 and c), the mass is not
     proportional to the hopping t, and a body's rest energy and its limiting speed read different clocks.
  4. (Numeric) The probe.  (a) Reweighting the corners inside a hole, X = cos(theta) X_2 + sin(theta) X_3, changes
     the normalisation w only: t, s, b are the same for theta from 0 to 90 degrees.  (b) Mixing each hole with its
     five neighbours, X -> X (cos(alpha) + sin(alpha) A / sqrt5), is a rotation about the A axis: t is fixed,
     5 s^2 + b^2 is fixed, and s turns into b.  s/t = 1/2 is reached at alpha = 6.49 degrees, where b / s = -0.516.
     At alpha = 45 degrees s = 0 and all of it is b.
  5. (Reading) C8 is revised.  The ratio does depend on the probe, but not on anything inside a hole: only on how
     much a probe leaks onto neighbouring holes, and that leak has a signature, the antipodal term b.  The note's
     probes have b / s = -1.4e-4.  "No antipodal term" is therefore a criterion that fixes the convention, and the
     planar model, which has no antipodal shell, needs exactly that.  With it, s/t = 0.5131 is a property of the
     level, and reaching the massless ratio by a change of probe costs an antipodal term half as large as s.

Not done: which of the five classes are seams and which are tile edges (needs the corner model of the moving-curvature
paper); a clock gradient across the sphere (needs positions for the corners); other flux sectors.

Run:  python3 t18_corner.py    (`--tests-only` for the checks only; 20 s; needs Monotile_Check.py in this folder)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
from scipy.optimize import brentq

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import Monotile_Check as MC  # noqa: E402

N = 380
CLASSES = ("ring", "spoke", "mid", "chain", "core")


def structure():
    S = np.zeros((N, N))
    for i, j, v in MC.DATA["edges"]:
        S[i, j] = v
        S[j, i] = -v
    deg = (S != 0).sum(1)
    hole = np.full(N, -1)
    for h, hs in enumerate(MC.DATA["holes"]):
        hole[hs] = h
    cls = {}
    for i, j, v in MC.DATA["edges"]:
        d = tuple(sorted((int(deg[i]), int(deg[j]))))
        ends = int(hole[i] >= 0) + int(hole[j] >= 0)
        cls[(i, j)] = {((2, 3), 2): "ring", ((2, 3), 1): "spoke", ((2, 3), 0): "mid", ((2, 2), 0): "chain", ((3, 3), 0): "core"}[(d, ends)]
    X2 = np.zeros((N, 12))
    X3 = np.zeros((N, 12))
    for h, hs in enumerate(MC.DATA["holes"]):
        for c in hs:
            (X2 if deg[c] == 2 else X3)[c, h] = 1
    # the shells, from the note's own construction (exact integers)
    Si = S.astype(np.int64)
    X = (X2 + X3).astype(np.int64)
    V = X
    for _ in range(3):
        V = -Si @ (Si @ V)
    A, B, C = MC.shells((-(X.T @ (Si @ V))).astype(object))
    return S, deg, cls, X2, X3, [np.array(M, dtype=float) for M in (A, B, C)]


_ST = {}


def st():
    if not _ST:
        _ST["v"] = structure()
    return _ST["v"]


def weighted(weights=None):
    S, deg, cls, X2, X3, shells = st()
    if not weights:
        return S
    W = S.copy()
    for (i, j), c in cls.items():
        f = weights.get(c, 1.0)
        W[i, j] *= f
        W[j, i] *= f
    return W


def components(weights=None, theta=math.pi / 4, alpha=0.0):
    """lambda, w, (t, s, b) and the defects of the three structural facts they rest on."""
    S, deg, cls, X2, X3, (A, B, C) = st()
    W = weighted(weights)
    e, V = np.linalg.eigh(1j * W)
    y = e ** 2
    order = np.argsort(y)
    low = order[:12]
    P = V[:, low] @ V[:, low].conj().T
    X = math.sqrt(2) * (math.cos(theta) * X2 + math.sin(theta) * X3)
    if alpha:
        X = X @ (math.cos(alpha) * np.eye(12) + math.sin(alpha) * A / math.sqrt(5))    # each hole mixed with its five neighbours
    G = X.T @ P @ X
    w = float(np.real(np.trace(G)) / 12)
    K = np.real(X.T @ W @ P @ X) / w
    t, s, b = [float(np.sum(M * K) / np.sum(M * M)) for M in (A, B, C)]
    return {"lambda": float(y[low].mean()), "spread": float(y[low].max() - y[low].min()), "next": float(y[order[12]]), "w": w,
            "t": t, "s": s, "b": b, "ratio": s / t,
            "gram_defect": float(np.abs(G - w * np.eye(12)).max() / w),
            "shell_defect": float(np.abs(K - t * A - s * B - b * C).max() / abs(t)),
            "square_defect": float(abs(5 * t * t + 5 * s * s + b * b - y[low].mean()) / y[low].mean())}


def sensitivities(eps=1e-4):
    base = components()
    out = []
    for c in CLASSES:
        p, m = components({c: 1 + eps}), components({c: 1 - eps})
        row = {"class": c}
        for k in ("lambda", "t", "s", "ratio"):
            row["dln_" + k] = float((math.log(abs(p[k])) - math.log(abs(m[k]))) / (2 * eps))
        r0 = base["ratio"]
        row["dln_gap"] = row["dln_t"] - 2 * r0 / (1 - 2 * r0) * row["dln_ratio"]      # gap = sqrt3 |t - 2 s|
        row["defects"] = max(p["gram_defect"], p["shell_defect"], p["spread"] / p["lambda"])
        out.append(row)
    return base, out


def massless_weight(c, lo=0.2, hi=5.0):
    """The weight of one class at which s/t = 1/2 (the planar massless ratio), if there is one in [lo, hi]."""
    f = lambda x: components({c: x})["ratio"] - 0.5
    xs = np.geomspace(lo, hi, 41)
    vals = [f(x) for x in xs]
    for a, b, fa, fb in zip(xs[:-1], xs[1:], vals[:-1], vals[1:]):
        if fa * fb < 0:
            return float(brentq(f, a, b, xtol=1e-10))
    return None


def probe_family():
    out = []
    for deg_ in (0, 15, 30, 40, 44, 45, 46, 50, 60, 75, 90):
        r = components(theta=math.radians(deg_))
        out.append({"theta": deg_, "t": r["t"], "s": r["s"], "b": r["b"], "ratio": r["ratio"], "w": r["w"],
                    "gram_defect": r["gram_defect"], "shell_defect": r["shell_defect"], "square_defect": r["square_defect"]})
    f = lambda th: components(theta=th)["ratio"] - 0.5
    xs = np.radians(np.linspace(1, 89, 89))
    vals = [f(x) for x in xs]
    roots = [float(math.degrees(brentq(f, a, b, xtol=1e-12))) for a, b, fa, fb in zip(xs[:-1], xs[1:], vals[:-1], vals[1:]) if fa * fb < 0 and abs(fa) < 5]
    return out, roots


def probe_mixing():
    out = [dict(alpha=a, **{k: v for k, v in components(alpha=math.radians(a)).items() if k in ("t", "s", "b", "ratio", "gram_defect", "shell_defect", "square_defect")})
           for a in (0.0, 2.0, 5.0, 10.0, 20.0, 45.0)]
    f = lambda a: components(alpha=a)["ratio"] - 0.5
    a0 = brentq(f, 0.0, math.radians(20), xtol=1e-12)
    at = components(alpha=a0)
    return out, {"alpha_degrees": math.degrees(a0), "t": at["t"], "s": at["s"], "b": at["b"], "b_over_s": at["b"] / at["s"]}


def report():
    base, sens = sensitivities()
    S, deg, cls, X2, X3, shells = st()
    counts = {c: sum(1 for v in cls.values() if v == c) for c in CLASSES}
    out = {"counts": counts, "base": base, "uniform_clock": components({c: 0.9 for c in CLASSES}), "sensitivities": sens,
           "sum_rule": {k: float(sum(r["dln_" + k] for r in sens)) for k in ("lambda", "t", "s", "ratio")},
           "massless_weight": {c: massless_weight(c) for c in CLASSES}}
    out["probes"], out["probe_massless_theta"] = probe_family()
    out["mixing"], out["mixing_massless"] = probe_mixing()
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_reproduces_the_notes_certificate():
    b = rep()["base"]
    assert abs(b["t"] - 0.0281683132508177) < 1e-12 and abs(b["s"] - 0.0144539243446879) < 1e-12
    assert abs(b["b"] + 1.9788308543e-6) < 1e-12 and abs(b["ratio"] - 0.5131270806308705) < 1e-10
    assert b["gram_defect"] < 1e-10 and b["shell_defect"] < 1e-9 and b["square_defect"] < 1e-9 and b["spread"] < 1e-12


def test_uniform_clock_scales_mass_and_keeps_the_ratio():
    r = rep()
    u, b = r["uniform_clock"], r["base"]
    assert abs(u["t"] / b["t"] - 0.9) < 1e-10 and abs(u["s"] / b["s"] - 0.9) < 1e-10 and abs(u["ratio"] - b["ratio"]) < 1e-10
    assert abs(r["sum_rule"]["t"] - 1) < 1e-5 and abs(r["sum_rule"]["lambda"] - 2) < 1e-5 and abs(r["sum_rule"]["ratio"]) < 1e-5


def test_class_weights_keep_the_structure_and_move_the_ratio():
    r = rep()
    for x in r["sensitivities"]:
        assert x["defects"] < 1e-8, x
    assert max(abs(x["dln_ratio"]) for x in r["sensitivities"]) > 0.02
    assert abs(sum(x["dln_gap"] for x in r["sensitivities"]) - 1) < 1e-4
    assert max(abs(x["dln_gap"]) for x in r["sensitivities"]) > 1.5                  # the gap is not a common factor of the classes


def test_ratio_does_not_depend_on_the_weights_inside_a_hole():
    p = rep()["probes"]
    for x in p:
        assert x["square_defect"] < 1e-8 and x["shell_defect"] < 1e-8 and abs(x["ratio"] - p[0]["ratio"]) < 1e-9
    assert rep()["probe_massless_theta"] == []


def test_ratio_depends_on_mixing_holes_and_lambda_does_not():
    r = rep()
    for x in r["mixing"]:
        assert x["square_defect"] < 1e-8 and x["shell_defect"] < 1e-8 and x["gram_defect"] < 1e-8
        assert abs(x["t"] - r["mixing"][0]["t"]) < 1e-12                             # a rotation about the A axis
    assert r["mixing"][-1]["ratio"] < 0.01
    m = r["mixing_massless"]
    assert 1 < m["alpha_degrees"] < 15 and abs(m["b_over_s"]) > 0.1


def run_tests():
    tests = [test_reproduces_the_notes_certificate, test_uniform_clock_scales_mass_and_keeps_the_ratio,
             test_class_weights_keep_the_structure_and_move_the_ratio, test_ratio_does_not_depend_on_the_weights_inside_a_hole,
             test_ratio_depends_on_mixing_holes_and_lambda_does_not]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    fmt = lambda d: {a: (float("%.8g" % b) if isinstance(b, float) else b) for a, b in d.items()}
    print("counts", r["counts"])
    print("base", fmt(r["base"]))
    print("uniform", fmt(r["uniform_clock"]))
    for x in r["sensitivities"]:
        print("sens", fmt(x))
    print("sum rule", r["sum_rule"])
    print("massless weight", r["massless_weight"])
    for x in r["probes"]:
        print("probe", fmt(x))
    print("probe massless theta", r["probe_massless_theta"])
    for x in r["mixing"]:
        print("mixing", fmt(x))
    print("mixing massless", fmt(r["mixing_massless"]))
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_corner.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
