#!/usr/bin/env python3
"""
toymodel_v13, stage S6: can a bit register hold the seam's negative cone angles?

The register of v12 is {0,1}^12: one bit per pentagon, the two tilings of a ring of 5 hats on 40 kites.  Facts (all **Exact**):

  1. Curvature is not in the bit.  Hats are unions of kites, so the angle sum at every vertex of the kite complex, and therefore every cone angle, is a property of the
     complex and the same for all 4096 tilings.  A flip changes (V, E, F) by (-k, -k, 0) (v12) and creates only flat 4-valent vertices.  So the register cannot hold curvature of either
     sign; the 12 deficits of +60 are fixed by the kite complex.  The question is therefore which cone angles a kite complex can have.
  2. A vertex of the kite grid is a hexagon centre V (6 kites of 60 degrees, rotation order 6), a hexagon corner C (3 of 120, order 3) or an edge midpoint M (4 of 90,
     order 2).  A cone point that is the standard grid away from its apex has cone angle 60 n (V), 120 n (C) or 180 n (M): exactly the multiples of 60 (t13_cone_cover.py).
  3. At a seam corner of the glued surface (gap angle alpha, ball-face angle beta = 120 in the flat model) the cone angle is 720 - alpha - beta = 600 - alpha.  The corner
     can be a cone point of the grid only if 600 - alpha is a multiple of 60.  For alpha = 120 (480: 8 wedges at V or 4 at C) it can; for alpha = 90 (510) it cannot.
  4. Over the 24 gaps recorded for k = 2 to 5 (data_gap_by_k.json, from brentharts/spectre `spectre_gap_by_k.py`) the fraction of corners that are representable and the
     number of gaps with all five corners representable are computed.

Whether hats tile around such a cone point is S7 (t13_cone_cover.py): they do at 480 and 540, with both hands, and never at a V apex with an odd number of wedges.
S4 and S5 dropped the bit of the replaced pentagon (a Definition); if that ring is kept the register stays {0,1}^12 and the seam sits outside it.

Run:  python3 t13_register.py    (`--tests-only` for the checks; writes results_register.json)
"""
from __future__ import annotations

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BETA = 120


def representable(angle, max_angle=720):
    """(type, wedges) of a cone point of the hat's kite grid with this cone angle, [] if none.  The cone must be the standard grid away from its apex, so its
    holonomy is a symmetry of the grid about the apex (t13_cone_cover.py): 60 n at a hexagon centre (V), 120 n at a hexagon corner (C), 180 n at an edge
    midpoint (M).  (Revision: the first version of S6 also allowed 90 n at M, which is not a grid symmetry; 450 and 270 are not cone angles of the grid.)"""
    out = []
    for name, a in (("V", 60), ("C", 120), ("M", 180)):
        if angle % a == 0 and 0 < angle <= max_angle:
            out.append((name, angle // a))
    return out


def hats_can_cover(angle):
    """Can hats cover the kites at the apex (t13_cone_cover.py, radius 10, both hands)?  V needs an even number of wedges (parity, exact); C and M: found for
    1 to 5 and 1 to 3 wedges."""
    return [(t, n) for t, n in representable(angle) if not (t == "V" and n % 2)]


def seam_cone(alpha, beta=BETA):
    return 720 - alpha - beta


def table():
    rows = []
    for alpha in range(30, 331, 30):
        c = seam_cone(alpha)
        rows.append({"alpha": alpha, "cone": c, "deficit": 360 - c, "kite_vertex": representable(c), "hats_at_apex": hats_can_cover(c)})
    return rows


def gaps():
    with open(os.path.join(HERE, "data_gap_by_k.json")) as f:
        d = json.load(f)
    out = []
    for k, rec in d.items():
        for w in rec["windows"]:
            out.append({"k": int(k), "theta": w["theta"], "angles": w["angles"]})
    return out


def classify():
    res = []
    for g in gaps():
        cones = [seam_cone(a) for a in g["angles"]]
        rep = [bool(representable(c)) for c in cones]
        res.append({**g, "cones": cones, "representable": rep, "n_rep": sum(rep), "n_hats": sum(bool(hats_can_cover(c)) for c in cones),
                    "deficit_sum": sum(360 - c for c in cones)})
    return res


# ---------------------------------------------------------------------------------------------
def test_kite_vertex_angles():
    assert representable(360) == [("V", 6), ("C", 3), ("M", 2)]
    assert representable(300) == [("V", 5)]                     # the +60 cone of the Hat Trick: five wedges of a hexagon
    assert representable(480) == [("V", 8), ("C", 4)] and representable(540) == [("V", 9), ("M", 3)] and representable(420) == [("V", 7)]
    for bad in (510, 330, 570, 390, 450, 270):
        assert representable(bad) == [], bad
    assert hats_can_cover(480) == [("V", 8), ("C", 4)] and hats_can_cover(540) == [("M", 3)] and hats_can_cover(420) == [] and hats_can_cover(300) == []


def test_seam_table_flat_model():
    t = {r["alpha"]: r for r in table()}
    assert t[120]["cone"] == 480 and t[120]["deficit"] == -120 and t[120]["kite_vertex"]
    assert t[90]["cone"] == 510 and t[90]["deficit"] == -150 and not t[90]["kite_vertex"]
    assert t[240]["cone"] == 360 and t[240]["kite_vertex"]
    assert [a for a, r in t.items() if r["kite_vertex"]] == [60, 120, 180, 240, 300]
    assert [a for a, r in t.items() if r["hats_at_apex"]] == [60, 120, 240]


def test_k3_first_gap():
    g = [x for x in classify() if x["k"] == 3 and abs(x["theta"] - 433.197) < 1e-6][0]
    assert g["angles"] == [120, 90, 120, 90, 120] and g["cones"] == [480, 510, 480, 510, 480]
    assert g["representable"] == [True, False, True, False, True] and g["n_rep"] == 3 and g["deficit_sum"] == -660


def test_every_gap_has_the_same_deficit_sum():
    res = classify()
    assert len(res) == 24 and all(r["deficit_sum"] == -660 for r in res)


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(f"{len(tests)} checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    t = table()
    print("seam corner, flat ball face (beta = 120):  alpha -> cone angle, deficit, kite vertex")
    for r in t:
        print(f"  alpha {r['alpha']:3d}  cone {r['cone']:3d}  deficit {r['deficit']:+4d}   {r['kite_vertex'] or 'not a cone point of the grid'}   hats at the apex: {r['hats_at_apex'] or 'no'}")
    res = classify()
    n_corner = sum(len(r["angles"]) for r in res)
    n_rep = sum(r["n_rep"] for r in res)
    all_rep = [r for r in res if r["n_rep"] == 5]
    print(f"corners where hats can cover the apex: {sum(r['n_hats'] for r in res)}; gaps with all five such: {sum(r['n_hats'] == 5 for r in res)}")
    print(f"recorded gaps (k = 2..5): {len(res)}, corners {n_corner}, representable {n_rep}; gaps with all five representable: {len(all_rep)}",
          [(r['k'], r['theta'], r['angles']) for r in all_rep])
    neg = [(r["k"], r["theta"]) for r in res if all(c > 360 for c in r["cones"])]
    json.dump({"table": t, "gaps": res, "n_corners": n_corner, "n_representable": n_rep, "all_representable": all_rep},
              open(os.path.join(HERE, "results_register.json"), "w"), indent=1, default=int)


if __name__ == "__main__":
    main(sys.argv[1:])
