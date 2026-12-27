#!/usr/bin/env python3
"""
toymodel_v18, stage S16b: how much of S16's item 3 is the split of the links into five classes.

S16 (t18_corner.py) weights the 450 links of the corner sector in five classes (ring, spoke, mid, chain, core) and
finds exponents of the planar gap that are large and of both signs (-0.16, +0.16, -1.94, +1.13, +1.82).  The reading
"the mass and the limiting speed read different clocks" rests on that split.  Logarithmic exponents add when classes
are merged, so every coarser split is fixed by S16's table; here two coarser splits are run directly, with finite
weights as well, so that the statement does not rest on first order.

Splits (Definitions).
  by cone contact   cone = ring + spoke (links with an end on a corner of a cone point), bulk = mid + chain + core
  by degree         (2,3) = ring + spoke + mid,   rest = chain + core

Results
  1. (Numeric) Exponents d ln / d ln(weight):
            split              t          s/t         planar gap
            cone   (180)       +0.0074    -0.00040    -0.0081
            bulk   (270)       +0.9926    +0.00040    +1.0081
            (2,3)  (360)       -0.6133    -0.03420    -1.9500
            rest    (90)       +1.6133    +0.03420    +2.9500
     The sum rules of S16 hold in each split (1, 0, 1).  The twelve-fold level and the form t A + s B + b C are kept
     (defects below 1e-12).
  2. (Numeric) Finite weights on the cone links: for a weight 0.5, 0.8, 0.9, 1.1, 1.25, 2 the gap is 1.0117, 1.0023,
     1.0010, 0.9993, 0.9985, 0.9969 of its value, t is 0.9888 to 1.0028 of its value, and s/t stays within 0.0003.
  3. (Reading) Under the split by cone contact the gap and the hopping t read the clock of the bulk links, both with
     exponent 1 to 1%, and the cone links hardly enter: the mass and the limiting speed read the same clock.  Under
     the split by degree they do not (-1.95 against -0.61).  So S16's exact statements are the uniform clock (item 2)
     and the sum rules; which combination of links the mass reads is a property of the split, and is open until the
     seams are identified (S16, not done).

Run:  python3 t18_corner_split.py    (`--tests-only` for the checks only; a few seconds; needs Monotile_Check.py)
"""
from __future__ import annotations

import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_corner as TC  # noqa: E402

SPLITS = {"cone": ("ring", "spoke"), "bulk": ("mid", "chain", "core"), "deg23": ("ring", "spoke", "mid"), "rest": ("chain", "core")}


def gap(c):
    return math.sqrt(3) * abs(c["t"] - 2 * c["s"])


def exponents(classes, eps=1e-4):
    p = TC.components({c: 1 + eps for c in classes})
    m = TC.components({c: 1 - eps for c in classes})
    d = lambda k: (math.log(abs(p[k])) - math.log(abs(m[k]))) / (2 * eps)
    return {"t": d("t"), "ratio": d("ratio"), "gap": (math.log(gap(p)) - math.log(gap(m))) / (2 * eps),
            "defect": max(p["gram_defect"], p["shell_defect"], p["spread"] / p["lambda"])}


def finite(classes, weights=(0.5, 0.8, 0.9, 1.1, 1.25, 2.0)):
    base = TC.components()
    out = []
    for w in weights:
        c = TC.components({k: w for k in classes})
        out.append({"weight": w, "t": c["t"] / base["t"], "ratio": c["ratio"], "gap": gap(c) / gap(base),
                    "defect": max(c["gram_defect"], c["shell_defect"], c["spread"] / c["lambda"])})
    return out


def report():
    return {"exponents": {k: exponents(v) for k, v in SPLITS.items()}, "finite_cone": finite(SPLITS["cone"]),
            "base_ratio": TC.components()["ratio"]}


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_sum_rules_hold_in_each_split():
    e = rep()["exponents"]
    for a, b in (("cone", "bulk"), ("deg23", "rest")):
        assert abs(e[a]["t"] + e[b]["t"] - 1) < 1e-6 and abs(e[a]["ratio"] + e[b]["ratio"]) < 1e-6
        assert abs(e[a]["gap"] + e[b]["gap"] - 1) < 1e-5
    assert all(x["defect"] < 1e-10 for x in e.values())


def test_cone_links_hardly_enter_and_the_split_by_degree_is_different():
    e = rep()["exponents"]
    assert abs(e["cone"]["gap"]) < 0.02 and abs(e["cone"]["t"]) < 0.02 and abs(e["bulk"]["gap"] - 1) < 0.02
    assert e["deg23"]["gap"] < -1.5 and e["rest"]["gap"] > 2.5


def test_finite_weights_on_the_cone_links():
    for x in rep()["finite_cone"]:
        assert abs(x["gap"] - 1) < 0.02 and abs(x["t"] - 1) < 0.02 and abs(x["ratio"] - rep()["base_ratio"]) < 5e-4 and x["defect"] < 1e-10


def run_tests():
    for name, f in sorted(globals().items()):
        if name.startswith("test_") and callable(f):
            f()
            print("ok  ", name)


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return 0
    r = rep()
    with open(os.path.join(HERE, "results_corner_split.json"), "w") as fh:
        json.dump(r, fh, indent=1)
    for k, e in r["exponents"].items():
        print("%-6s t %+.4f   s/t %+.5f   gap %+.4f" % (k, e["t"], e["ratio"], e["gap"]))
    for x in r["finite_cone"]:
        print("cone weight %.2f   t %.4f   s/t %.5f   gap %.4f" % (x["weight"], x["t"], x["ratio"], x["gap"]))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
