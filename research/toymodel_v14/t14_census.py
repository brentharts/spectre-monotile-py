#!/usr/bin/env python3
"""toymodel_v14, S16: the knots of the trace, level by level.

S8 found that the closed trace with its crossings taken alternately over and under is a sum of small knots,
and could not split level 4.  Here the splitting is done on the crossing sequence itself:

    going once round the closed curve, write down the crossing met at each passage (2n entries for n
    crossings).  A stretch of the sequence in which every crossing that occurs, occurs twice, is a part of
    the curve that crosses only itself: a summand.  Taking out the smallest such stretches until none is left
    gives the prime summands (for a reduced alternating diagram every summand is visible in this way: Menasco).

Each summand is a small diagram, identified with SnapPy.  Also here: the height rule of the Blender code with
other thresholds, and other height rules, to see whether a rule of that kind ties a knot.

Definitions: the curve goes through the placement points of the tiles in the order of the trace and is
closed by a straight segment; the first passage of the closed curve goes over (the other choice is the
mirror image of everything); the sign of a summand is the sign of its crossings.

    python3 t14_census.py [--tests-only] [--level5]      (needs snappy; level 5 takes a few minutes)
"""
from __future__ import annotations

import json
import math
import os
import sys
import warnings
from collections import Counter

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t14_trace as T  # noqa: E402
import t14_knot as K  # noqa: E402

warnings.filterwarnings("ignore")
spherogram = K.spherogram


def points(k):
    return np.array([[M[0, 2], M[1, 2]] for _, M in T.trace(k)])


def passages(P):
    """the closed polygon P: (crossings, seq) with seq[m] = (crossing, segment, parameter) in the order of travel"""
    Pc = np.vstack([P, P[:1]])
    cr = T.crossings(Pc)
    seq = sorted([(i, t, c) for c, (i, j, t, u, s) in enumerate(cr)] + [(j, u, c) for c, (i, j, t, u, s) in enumerate(cr)])
    return Pc, cr, [(c, seg, par) for seg, par, c in seq]


def split(code):
    """code: list of (passage id, crossing id) round a closed curve.  Returns the list of prime pieces, each a list of the same pairs."""
    pieces = []
    work = list(code)

    def index(w):
        first, last = {}, {}
        for p, (_, c) in enumerate(w):
            first.setdefault(c, p)
            last[c] = p
        return first, last
    changed = True
    while changed:
        changed = False
        first, last = index(work)
        i = 0
        while i < len(work):
            hi = i
            p = i
            ok = True
            while p <= hi:
                c = work[p][1]
                if first[c] < i:
                    ok = False
                    break
                hi = max(hi, last[c])
                p += 1
            if ok and hi - i + 1 < len(work):
                sub = work[i:hi + 1]
                del work[i:hi + 1]
                pieces.extend(split(sub))
                first, last = index(work)
                changed = True
            else:
                i += 1
    if work:
        pieces.append(work)
    return pieces


def piece_pd(piece, Pc, seq, upper):
    """planar diagram of one piece.  upper[m]: does passage m go over.  Returns (pd, sign of the crossings summed)"""
    n2 = len(piece)
    where = {}
    for a, (m, c) in enumerate(piece):
        where[(c, bool(upper[m]))] = (a, seq[m][1])
    pd, w = [], 0
    for c in {c for _, c in piece}:
        (mu, su), (mo, so) = where[(c, False)], where[(c, True)]
        du, do = Pc[su + 1] - Pc[su], Pc[so + 1] - Pc[so]
        cross = du[0] * do[1] - du[1] * do[0]
        a_in, a_out = mu + 1, (mu + 1) % n2 + 1
        o_in, o_out = mo + 1, (mo + 1) % n2 + 1
        pd.append([a_in, o_out, a_out, o_in] if cross < 0 else [a_in, o_in, a_out, o_out])
        w += 1 if cross < 0 else -1
    return pd, w


_NAMES = {}
_BY_VOLUME = {}                                      # (crossings, volume) -> name; a mirror image has the same entry


def geometric(pd):
    """the complement of the knot of a diagram, retriangulated until SnapPy finds a geometric solution"""
    M = spherogram.Link(pd).exterior()
    for _ in range(30):
        if "positively oriented" in M.solution_type():
            break
        M.randomize()
    return M


def _worker():
    """child process: symmetry group of the knot whose diagram is on standard input (SnapPea can fail to return on some triangulations)"""
    pd = json.load(sys.stdin)
    M = spherogram.Link(pd).exterior()
    for _ in range(int(sys.argv[sys.argv.index("--worker") + 1])):
        M.randomize()
    for _ in range(30):
        if "positively oriented" in M.solution_type():
            break
        M.randomize()
    S = M.symmetry_group()
    print("RESULT " + json.dumps([int(S.order()) if S.is_full_group() else None, bool(S.is_invertible_knot()), bool(S.is_amphicheiral())]), flush=True)


def symmetry(pd, seconds=40, attempts=4):
    """(order of the symmetry group, same as reverse, same as mirror image) or (None, None, None) if SnapPy does not finish"""
    import subprocess
    for attempt in range(attempts):
        try:
            r = subprocess.run([sys.executable, os.path.abspath(__file__), "--worker", str(attempt)], input=json.dumps(pd), capture_output=True, text=True, timeout=seconds)
            for line in r.stdout.splitlines():
                if line.startswith("RESULT "):
                    return tuple(json.loads(line[7:]))
        except subprocess.TimeoutExpired:
            pass
    return None, None, None


def reverse_pd(pd):
    """the same diagram travelled the other way"""
    n2 = 2 * len(pd)
    f = lambda x: n2 + 1 - x
    return [[f(c), f(d), f(a), f(b)] for a, b, c, d in pd]


def relation(pd1, pd2):
    """how the oriented knots of two diagrams are related: a subset of {"same", "reverse", "mirror", "mirror-reverse"}.
    An isometry of the complements that keeps the orientation of space and sends meridian to meridian is an equivalence of the oriented knots; with
    meridian to minus meridian, of one with the reverse of the other.  An isometry that reverses the orientation of space and keeps the direction
    of the knot sends meridian to minus meridian (the meridian is fixed by the right-hand rule), so there the signs are the other way round.
    Checked on 9_32, which has no symmetry."""
    M1, M2 = geometric(pd1), geometric(pd2)
    out = set()
    try:
        for iso in M1.is_isometric_to(M2, return_isometries=True):
            m = iso.cusp_maps()[0]
            det = m[0, 0] * m[1, 1] - m[0, 1] * m[1, 0]
            if det > 0:
                out.add("same" if m[0, 0] > 0 else "reverse")
            else:
                out.add("mirror" if m[0, 0] < 0 else "mirror-reverse")
    except Exception:                                # pragma: no cover
        return None
    return out


def name_of(pd):
    """(name, order of the symmetry group, invertible, amphicheiral) of the knot of a small diagram"""
    if len(pd) < 3:
        return "unknot", None, True, True
    L = spherogram.Link(pd)
    L.simplify("basic")
    n = len(L.crossings)
    if n < 3:
        return "unknot", None, True, True
    M = geometric(pd)
    if float(M.volume()) > 0.5 and "positively oriented" in M.solution_type():
        key = (n, round(float(M.volume()), 6))
        if key not in _BY_VOLUME:
            ids = [str(x).replace("(0,0)", "") for x in M.identify()] if n <= 15 else []
            pick = [x for x in ids if "_" in x and x[0].isdigit()] if n <= 10 else [x for x in ids if x.startswith("K")]
            _BY_VOLUME[key] = (pick or ids or [f"alternating, {n} crossings, volume {float(M.volume()):.4f}"])[0]
        name = _BY_VOLUME[key]
        if name not in _NAMES:
            _NAMES[name] = symmetry(pd)
        return (name,) + _NAMES[name]
    G = M.fundamental_group()                        # small diagrams only reach this line: torus knots and unknots
    if G.num_generators() == 1:
        return "unknot", None, True, True
    rel = sorted(str(r) for r in G.relators())
    name = torus_name(rel[0]) if len(rel) == 1 else None
    if name:
        return name, None, True, False               # torus knots are the same as their reverse and differ from their mirror image
    return f"not hyperbolic, {n} crossings, relators {rel}", None, None, None


TORUS = {(2, 3): "3_1", (2, 5): "5_1", (2, 7): "7_1", (2, 9): "9_1", (3, 4): "8_19", (3, 5): "10_124"}


def torus_name(relator):
    """a group with one relator x^p = y^q is that of the torus knot T(p, q)"""
    import re
    m = re.fullmatch(r"([a-zA-Z])\1*([a-zA-Z])\2*", relator)
    if not m or m.group(1).lower() == m.group(2).lower():
        return None
    p = len(re.match(r"(%s)+" % m.group(1), relator).group(0))
    return TORUS.get(tuple(sorted((p, len(relator) - p))), f"torus knot T{tuple(sorted((p, len(relator) - p)))}")


def census(P, upper=None):
    """prime summands of the closed curve P.  upper: which passages go over (default: alternately, the first over).
    Returns (result, located, (Pc, crossings, seq)): located [(name, sign, [crossing ids], [passages])]"""
    Pc, cr, seq = passages(P)
    if upper is None:
        upper = [m % 2 == 0 for m in range(len(seq))]
        by = {}
        for m, (c, _, _) in enumerate(seq):
            by.setdefault(c, []).append(upper[m])
        assert all(sorted(v) == [False, True] for v in by.values()), "the curve cannot be made alternating"
    pieces = split([(m, c) for m, (c, _, _) in enumerate(seq)])
    table, located, pds = {}, [], {}
    for piece in pieces:
        pd, w = piece_pd(piece, Pc, seq, upper)
        name, order, inv, amph = name_of(pd)
        if name == "unknot":
            continue
        e = table.setdefault(name, {"count": 0, "crossings": len(pd), "symmetry_order": order, "invertible": inv, "amphicheiral": amph, "positive": 0, "negative": 0})
        e["count"] += 1
        e["positive" if w > 0 else "negative"] += 1
        pds.setdefault(name, []).append(pd)
        if any(seq[m][1] == len(Pc) - 2 for m, _ in piece):
            e["on_closing_segment"] = e.get("on_closing_segment", 0) + 1
        located.append((name, 1 if w > 0 else -1, sorted({c for _, c in piece}), [m for m, _ in piece]))
    # is the whole knot the same as its reverse?  Prime decomposition of oriented knots is unique, so it is exactly when every summand that differs
    # from its reverse occurs as often as its reverse does.
    verdict, undecided = True, False
    for name, e in table.items():
        if e["invertible"] is None:
            undecided = True
        if e["invertible"] is not False:
            continue
        rels = [relation(pds[name][0], q) for q in pds[name]]
        if any(r is None for r in rels):
            undecided = True
            continue
        same = sum(1 for r in rels if "same" in r)
        rev = sum(1 for r in rels if "reverse" in r and "same" not in r)
        mir = sum(1 for r in rels if r and r <= {"mirror", "mirror-reverse"})
        e["copies_same_as_first"], e["copies_reverse_of_first"], e["copies_mirror_of_first"] = same, rev, mir
        if same != rev or mir:
            verdict = False
    res = {"crossings": len(cr), "pieces": len(pieces), "summands": sum(v["count"] for v in table.values()), "table": table,
           "same_as_reverse": (None if (undecided and verdict) else verdict)}
    return res, located, (Pc, cr, seq)


def lift_with(tr, threshold=90.0, tilt=0.001, step=0.1):
    """the Blender rule with its three numbers free"""
    Z, prot, zs = 0.0, None, []
    for label, M in tr:
        rot = math.degrees(math.atan2(M[1, 0], M[0, 0]))
        zs.append(Z)
        Z += rot * tilt
        Z += step if (prot is None or abs(rot - prot) > threshold) else -step
        prot = rot
    return np.array(zs)


def rule_scan(levels=(2, 3, 4)):
    """is the closed curve knotted under the Blender rule with other thresholds, and under two other rules?"""
    out = []
    for k in levels:
        tr = T.trace(k)
        P = np.array([[M[0, 2], M[1, 2]] for _, M in tr])
        rot = np.array([math.degrees(math.atan2(M[1, 0], M[0, 0])) for _, M in tr])
        rules = [(f"Blender rule, threshold {t}", lift_with(tr, threshold=t)) for t in (15, 45, 75, 90, 105, 135, 165)]
        rules.append(("Blender rule without the tilt term", lift_with(tr, tilt=0.0)))
        rules.append(("height = rotation of the tile", rot + 1e-4 * np.arange(len(rot))))
        rules.append(("height = cos(rotation)", np.cos(np.radians(rot)) + 1e-6 * np.arange(len(rot))))
        for name, z in rules:
            d = np.diff(z)
            try:
                pd, w = K.diagram(P, z)
                res = {"crossings": len(pd), "after": 0, "knot": "unknot"}
                if pd:
                    L = spherogram.Link(pd)
                    L.simplify("global")
                    res["after"] = len(L.crossings)
                    if res["after"]:
                        G = L.exterior().fundamental_group()
                        res["knot"] = "unknot (the group is cyclic)" if G.num_generators() == 1 else "knotted"
                        if res["knot"] == "knotted":
                            res["volume"] = float(L.exterior().volume())
            except AssertionError as e:
                res = {"knot": "undefined: " + str(e)}
            out.append({"level": k, "rule": name, "ups": int((d > 0).sum()), "downs": int((d < 0).sum()), "net": float(z[-1] - z[0]), **res})
    return out


# ---------------------------------------------------------------------------------------------
def test_split_of_a_sum_and_of_a_prime():
    # two trefoil codes one after the other, and a single crossing loop between them
    tre = [1, 2, 3, 1, 2, 3]
    code = [(m, c) for m, c in enumerate(tre + [9, 9] + [c + 3 for c in tre])]
    sizes = sorted(len(p) for p in split(code))
    assert sizes == [2, 6, 6], sizes
    fig8 = [1, 2, 3, 1, 4, 3, 2, 4]
    assert [len(p) for p in split([(m, c) for m, c in enumerate(fig8)])] == [8]
    nested = [1, 2, 5, 6, 7, 5, 6, 7, 3, 1, 2, 3]                       # a trefoil with a trefoil tied in one strand
    assert sorted(len(p) for p in split([(m, c) for m, c in enumerate(nested)])) == [6, 6]


def test_census_agrees_with_spherogram_at_levels_2_and_3():
    if spherogram is None:
        print("     (snappy not installed: skipped)")
        return
    for k in (2, 3):
        P = points(k)
        mine, _, _ = census(P)
        theirs = K.summands(K.alternating_diagram(P))["summands"]
        a = {n: (v["count"], v["positive"], v["negative"]) for n, v in mine["table"].items()}
        b = {n.replace("trefoil 3_1", "3_1"): (v["count"], v["positive_writhe"], v["negative_writhe"]) for n, v in theirs.items()}
        assert a == b, (k, a, b)


def test_reverse_and_relation_on_8_17_and_5_2():
    """8_17 differs from its reverse; 5_2 does not.  This fixes the reading of the cusp maps."""
    if spherogram is None:
        return
    pd = [list(x) for x in spherogram.Link("8_17").PD_code(min_strand_index=1)]
    assert "same" in relation(pd, pd)
    r = relation(pd, reverse_pd(pd))
    assert "reverse" in r and "same" not in r, r
    pd = [list(x) for x in spherogram.Link("9_32").PD_code(min_strand_index=1)]          # no symmetry at all
    assert relation(pd, pd) == {"same"} and relation(pd, reverse_pd(pd)) == {"reverse"}
    mir = [[a, d, c, b] for a, b, c, d in pd]                                             # every crossing changed, same direction of travel
    assert relation(pd, mir) == {"mirror"} and relation(pd, reverse_pd(mir)) == {"mirror-reverse"}, (relation(pd, mir), relation(pd, reverse_pd(mir)))
    assert name_of(pd)[:4] == ("9_32", 1, False, False)
    pd = [list(x) for x in spherogram.Link("5_2").PD_code(min_strand_index=1)]
    assert {"same", "reverse"} == relation(pd, reverse_pd(pd))


def test_torus_names():
    assert torus_name("aabbb") == "3_1" and torus_name("aaaaabb") == "5_1" and torus_name("AAbbbbbbb") == "7_1" and torus_name("abab") is None


def test_blender_rule_is_the_default_of_lift_with():
    tr = T.trace(2)
    assert np.allclose(lift_with(tr), T.lift(tr))


def run_tests():
    tests = [v for n, v in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "checks passed")


def main(argv):
    if "--worker" in argv:
        return _worker()
    run_tests()
    if "--tests-only" in argv or spherogram is None:
        return
    out = {"levels": {}}
    for k in (2, 3, 4) + ((5,) if "--level5" in argv else ()):
        res, located, _ = census(points(k))
        out["levels"][str(k)] = res
        print(f"level {k}: {res['crossings']} crossings, {res['pieces']} pieces, {res['summands']} prime summands; the knot is the same as its reverse: {res['same_as_reverse']}", flush=True)
        for name, v in sorted(res["table"].items(), key=lambda x: (x[1]["crossings"], x[0])):
            extra = "" if "copies_same_as_first" not in v else f"; copies: {v['copies_same_as_first']} same, {v['copies_reverse_of_first']} reversed, {v['copies_mirror_of_first']} mirrored"
            print(f"    {v['count']:5d} x {name:44s} +{v['positive']} / -{v['negative']}   symmetries {v['symmetry_order']}, same as reverse {v['invertible']}, as mirror {v['amphicheiral']}{extra}", flush=True)
    out["rules"] = rule_scan()
    for r in out["rules"]:
        print(f"level {r['level']}, {r['rule']}: {r.get('ups')} up, {r.get('downs')} down, net {r.get('net'):.1f}: {r['knot']}"
              + (f" ({r['crossings']} crossings, {r['after']} after simplification)" if "crossings" in r else ""))
    old = {}
    path = os.path.join(HERE, "results_census.json")
    if os.path.exists(path) and "--level5" not in argv:
        old = json.load(open(path)).get("levels", {})
        if "5" in old:
            out["levels"]["5"] = old["5"]
    json.dump(out, open(path, "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
