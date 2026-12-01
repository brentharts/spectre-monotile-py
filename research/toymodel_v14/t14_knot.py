#!/usr/bin/env python3
"""toymodel_v14, S8: the lifted trace as a knot.

The trace is lifted by the height rule of spectre_tiles_blender.py (t14_trace.lift) and closed by a straight
segment from its last point to its first (a Definition; Blender draws a Bezier curve, this is the polygon
through the same points).  The planar diagram is read off the crossings of the polygon and given to SnapPy:

  * is the closed curve knotted at all, and which knot is it after simplification?
  * is the knot the same as its reverse (invertible) and as its mirror image (amphicheiral)?  For a hyperbolic
    knot both are decided by the symmetry group of the complement.
  * the rule depends on the end from which the curve is built (S5): is the knot built from the other end the
    same knot?
  * a second lift that needs no rule: the crossings taken alternately over and under (unique up to mirror
    image).  Its knot is split into prime summands and each is tested.

Needs the `snappy` package (pip install snappy).  Without it the tests of the diagram code still run.

    python3 t14_knot.py [--tests-only]
"""
from __future__ import annotations

import json
import math
import os
import sys
import warnings

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t14_trace as T  # noqa: E402

warnings.filterwarnings("ignore")
try:
    import snappy
    import spherogram
except Exception:                                    # pragma: no cover
    snappy = spherogram = None


def diagram(P, z):
    """planar diagram of the closed polygon through the points (P[i], z[i]).
    Returns (pd, writhe): pd is a list of [a, b, c, d], the arcs round each crossing counterclockwise from the incoming lower one."""
    Pc = np.vstack([P, P[:1]])
    zc = np.append(z, z[0])
    cr = T.crossings(Pc)
    passages = []                                    # (segment, parameter, crossing, is the upper strand)
    for c, (i, j, t, u, sgn) in enumerate(cr):
        zi = zc[i] + t * (zc[i + 1] - zc[i])
        zj = zc[j] + u * (zc[j + 1] - zc[j])
        assert abs(zi - zj) > 1e-9, "two strands at the same height"
        passages.append((i, t, c, zi > zj))
        passages.append((j, u, c, zj > zi))
    passages.sort()
    n2 = len(passages)
    where = {}
    for m, (seg, par, c, upper) in enumerate(passages):
        where[(c, upper)] = (m, seg)
    pd, w = [], 0
    for c, (i, j, t, u, sgn) in enumerate(cr):
        (mu, su), (mo, so) = where[(c, False)], where[(c, True)]
        du, do = Pc[su + 1] - Pc[su], Pc[so + 1] - Pc[so]
        cross = du[0] * do[1] - du[1] * do[0]
        a_in, a_out = mu + 1, (mu + 1) % n2 + 1
        o_in, o_out = mo + 1, (mo + 1) % n2 + 1
        pd.append([a_in, o_out, a_out, o_in] if cross < 0 else [a_in, o_in, a_out, o_out])
        w += 1 if cross < 0 else -1                   # upper strand to lower strand turning left: a positive crossing
    return pd, w


def alternating_diagram(P):
    """the closed planar polygon P with its crossings taken alternately over and under along the curve (every closed planar curve allows this;
    the other choice is the mirror image)"""
    Pc = np.vstack([P, P[:1]])
    cr = T.crossings(Pc)
    passages = sorted([(i, t, c) for c, (i, j, t, u, s) in enumerate(cr)] + [(j, u, c) for c, (i, j, t, u, s) in enumerate(cr)])
    n2 = len(passages)
    where = {(c, m % 2 == 0): (m, seg) for m, (seg, par, c) in enumerate(passages)}
    pd = []
    for c in range(len(cr)):
        (mu, su), (mo, so) = where[(c, False)], where[(c, True)]      # a KeyError here would mean the curve cannot be made alternating
        du, do = Pc[su + 1] - Pc[su], Pc[so + 1] - Pc[so]
        cross = du[0] * do[1] - du[1] * do[0]
        a_in, a_out = mu + 1, (mu + 1) % n2 + 1
        o_in, o_out = mo + 1, (mo + 1) % n2 + 1
        pd.append([a_in, o_out, a_out, o_in] if cross < 0 else [a_in, o_in, a_out, o_out])
    return pd


TORUS = {"aabbb": "trefoil 3_1", "aabbbbb": "5_1", "aabbbbbbb": "7_1"}


def summands(pd):
    """prime summands of the knot of an alternating diagram: {name: {count, invertible, amphicheiral, right, left}}"""
    L = spherogram.Link(pd)
    L.simplify("basic")
    reduced = len(L.crossings)
    alt = bool(L.is_alternating())
    out = {}
    for Q in L.deconnect_sum():
        Q.simplify("basic")
        n = len(Q.crossings)
        if n == 0:
            continue
        w = Q.writhe()
        M = Q.exterior()
        G = M.fundamental_group()
        if G.num_generators() == 1:
            continue
        inv = amph = None
        rel = sorted(str(r) for r in G.relators())
        if float(M.volume()) > 0.5:
            ids = M.identify()
            name = str(ids[0]).replace("(0,0)", "") if ids else f"hyperbolic, {n} crossings, volume {float(M.volume()):.5f}"
            try:
                S = M.symmetry_group()
                inv, amph = bool(S.is_invertible_knot()), bool(S.is_amphicheiral())
            except Exception:                        # pragma: no cover
                pass
        else:
            key = min(rel[0], rel[0].swapcase()) if len(rel) == 1 else None
            name = TORUS.get(rel[0]) or TORUS.get(rel[0].swapcase()) or f"not hyperbolic, {n} crossings, relators {rel}"
            if name in TORUS.values():
                inv, amph = True, False             # torus knots are invertible and not amphicheiral
        e = out.setdefault(name, {"count": 0, "invertible": inv, "amphicheiral": amph, "positive_writhe": 0, "negative_writhe": 0, "crossings": n})
        e["count"] += 1
        e["positive_writhe" if w > 0 else "negative_writhe"] += 1
    return {"crossings": len(pd), "crossings_reduced": reduced, "alternating": alt, "summands": out}


def analyse(pd):
    """what SnapPy says about the knot with this diagram"""
    out = {"crossings": len(pd)}
    if not pd:
        out["knot"] = "unknot (no crossings)"
        return out, None
    L = spherogram.Link(pd)
    assert len(L.link_components) == 1
    L.simplify("global")
    out["crossings_after_simplification"] = len(L.crossings)
    if len(L.crossings) == 0:
        out["knot"] = "unknot"
        return out, None
    M = L.exterior()
    G = M.fundamental_group()
    out["group_generators"] = G.num_generators()
    out["volume"] = float(M.volume())
    out["solution"] = M.solution_type()
    if G.num_generators() == 1:
        out["knot"] = "unknot (the group is cyclic)"
        return out, None
    if out["volume"] > 0.5 and "positively oriented" in out["solution"]:
        out["names"] = [str(x) for x in M.identify()]
        try:
            S = M.symmetry_group()
            out["symmetry_group"] = str(S)
            out["amphicheiral"] = bool(S.is_amphicheiral())
            out["invertible"] = bool(S.is_invertible_knot())
        except Exception as e:                       # pragma: no cover
            out["symmetry_group"] = "not found: " + str(e)[:80]
        out["knot"] = "hyperbolic"
    else:
        out["knot"] = "knotted, not hyperbolic by this triangulation"
        out["group_relators"] = [str(r) for r in G.relators()][:4]
    return out, M


def curves(k):
    """the lifted trace built from its first point, and the same rule applied from the last point: (P, z) each"""
    tr = T.trace(k)
    P = np.array([[M[0, 2], M[1, 2]] for _, M in tr])
    rev = tr[::-1]
    Pr = np.array([[M[0, 2], M[1, 2]] for _, M in rev])
    return (P, T.lift(tr)), (Pr, T.lift(rev))


# ---------------------------------------------------------------------------------------------
def _param(f, n=240):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False) + 0.0123
    x, y, z = f(t)
    return np.column_stack([x, y]), np.asarray(z)


def test_writhe_of_the_diagram_is_that_of_the_trace():
    tr = T.trace(2)
    P = np.array([[M[0, 2], M[1, 2]] for _, M in tr])
    z = T.lift(tr)
    open_cr = T.crossings(P)
    pd, w = diagram(P, z)
    assert len(pd) >= len(open_cr)
    if len(pd) == len(open_cr):
        assert w == T.writhe(tr)[1]
    flat = sorted(a for x in pd for a in x)
    assert flat == sorted(list(range(1, 2 * len(pd) + 1)) * 2)             # every arc ends at two crossings


def test_known_knots():
    if spherogram is None:
        print("     (snappy not installed: skipped)")
        return
    pd, w = diagram(*_param(lambda t: (np.sin(t) + 2 * np.sin(2 * t), np.cos(t) - 2 * np.cos(2 * t), -np.sin(3 * t))))
    L = spherogram.Link(pd)
    assert L.writhe() == w and abs(w) == 3, (L.writhe(), w)                 # the trefoil, and the sign convention of the crossings
    a, _ = analyse(pd)
    assert a["crossings_after_simplification"] == 3 and a["group_generators"] == 2
    pd, w = diagram(*_param(lambda t: ((2 + np.cos(2 * t)) * np.cos(3 * t), (2 + np.cos(2 * t)) * np.sin(3 * t), np.sin(4 * t))))
    a, _ = analyse(pd)
    assert a["knot"] == "hyperbolic" and abs(a["volume"] - 2.0298832128) < 1e-6 and a["amphicheiral"] and a["invertible"], a     # the figure-eight knot
    pd, w = diagram(*_param(lambda t: (np.cos(t), np.sin(t) + 0.3 * np.sin(2 * t), np.cos(3 * t))))
    a, _ = analyse(pd)
    assert a["knot"].startswith("unknot"), a


def test_alternating_lift_of_a_trefoil_projection():
    if spherogram is None:
        return
    P, _ = _param(lambda t: (np.sin(t) + 2 * np.sin(2 * t), np.cos(t) - 2 * np.cos(2 * t), 0 * t))
    a = summands(alternating_diagram(P))
    assert a["alternating"] and list(a["summands"]) == ["trefoil 3_1"] and a["summands"]["trefoil 3_1"]["count"] == 1, a


def test_a_knot_that_differs_from_its_reverse_is_detected():
    if spherogram is None:
        return
    L = spherogram.Link("8_17")
    S = L.exterior().symmetry_group()
    assert not S.is_invertible_knot() and S.is_amphicheiral()


def run_tests():
    tests = [v for n, v in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv or spherogram is None:
        return
    out = {}
    for k in (1, 2, 3, 4):
        (P, z), (Pr, zr) = curves(k)
        res = {}
        mans = {}
        for name, (Q, zz) in (("built_forward", (P, z)), ("built_backward", (Pr, zr))):
            pd, w = diagram(Q, zz)
            a, M = analyse(pd)
            a["writhe_closed"] = w
            res[name] = a
            mans[name] = M
            print(f"level {k}, {name}: {a}")
        if mans["built_forward"] is not None and mans["built_backward"] is not None:
            try:
                res["same_knot_complement"] = bool(mans["built_forward"].is_isometric_to(mans["built_backward"]))
            except Exception as e:                   # pragma: no cover
                res["same_knot_complement"] = "undecided: " + str(e)[:80]
            print(f"level {k}: the two complements are isometric: {res['same_knot_complement']}")
        if k in (2, 3):
            alt = summands(alternating_diagram(P))
            res["alternating_lift"] = alt
            print(f"level {k}, alternating lift: {alt['crossings']} crossings, {alt['crossings_reduced']} reduced, {sum(v['count'] for v in alt['summands'].values())} prime summands")
            for name, v in sorted(alt["summands"].items(), key=lambda x: -x[1]["count"]):
                print(f"     {v['count']:3d} x {name}: invertible {v['invertible']}, amphicheiral {v['amphicheiral']}, writhe > 0 in {v['positive_writhe']}, < 0 in {v['negative_writhe']}")
        out[str(k)] = res
    json.dump(out, open(os.path.join(HERE, "results_knot.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
