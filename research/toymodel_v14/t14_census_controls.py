#!/usr/bin/env python3
"""toymodel_v14, K1 and K2 of TRACE_KNOTS.md: is the knot of the trace special?

K2.  The census of t14_census.py for other orders of the children of a supertile (the same order in every
     supertile), at levels 3 and 4: how many prime summands, and does the knot differ from its reverse?
K3.  Consecutive levels have opposite hands.  Each summand without symmetry that occurs at levels 4 and 5 is
     compared with its first copy at level 4: the same, its reverse, its mirror image or the reverse of that.
K4.  The two-level link: is the curve of level k the beginning of the curve of level k + 1 (then the two
     curves coincide along it and do not form a link diagram)?
K1.  The census of the trace at level 5 (--level5; slow: the symmetry groups of large summands may not finish,
     and are then left undecided).

    python3 t14_census_controls.py [--tests-only] [--level3 N] [--level4 N] [--level5] [--k3] [--k4]
"""
from __future__ import annotations

import json
import os
import random
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t14_collar as C  # noqa: E402
import t14_gates as G  # noqa: E402
import t14_census as K  # noqa: E402

PATH = os.path.join(HERE, "results_census_controls.json")


def points_for(k, rank):
    pt = C.patch(k)
    order = G.sibling_order(pt, rank)
    return pt["M"][order][:, :2, 2]


def summary(res):
    t = res["table"]
    big = {n: v for n, v in t.items() if v["invertible"] is False}
    und = {n: v for n, v in t.items() if v["invertible"] is None}
    tre = t.get("3_1", {"positive": 0, "negative": 0})
    return {"crossings": res["crossings"], "summands": res["summands"], "same_as_reverse": res["same_as_reverse"],
            "kinds_that_differ_from_their_reverse": len(big), "summands_that_differ_from_their_reverse": int(sum(v["count"] for v in big.values())),
            "crossings_in_them": int(sum(v["count"] * v["crossings"] for v in big.values())), "undecided_kinds": len(und),
            "largest_summand": int(max((v["crossings"] for v in t.values()), default=0)), "trefoils": [tre["positive"], tre["negative"]]}


def controls(k, n, seed):
    rng = random.Random(seed)
    rows = []
    for i in range(n):
        rank = list(range(8))
        rng.shuffle(rank)
        t0 = time.time()
        P = points_for(k, rank)
        moved = False
        try:
            res, _, _ = K.census(P)
        except AssertionError:                       # the curve passes through a point twice: move every point by at most 0.01 (edge 10) and say so
            moved = True
            res, _, _ = K.census(P + np.random.default_rng(i).uniform(-0.01, 0.01, P.shape))
        rows.append({"rank": rank, **summary(res), "moved_into_general_position": moved, "seconds": round(time.time() - t0, 1)})
        print(f"level {k}, order {i + 1}/{n} {rank}: {rows[-1]}", flush=True)
    return rows


def relation_safe(pd1, pd2, seconds=60):
    """t14_census.relation in a child process (SnapPy can fail to return)"""
    import subprocess
    code = ("import sys, json, warnings; warnings.filterwarnings('ignore'); sys.path.insert(0, %r); import t14_census as K; "
            "a, b = json.load(sys.stdin); r = K.relation(a, b); print('RESULT ' + json.dumps(sorted(r) if r is not None else None))" % HERE)
    try:
        r = subprocess.run([sys.executable, "-c", code], input=json.dumps([pd1, pd2]), capture_output=True, text=True, timeout=seconds)
        for line in r.stdout.splitlines():
            if line.startswith("RESULT "):
                return json.loads(line[7:])
    except subprocess.TimeoutExpired:
        pass
    return None


def pieces_with(k, sizes):
    """the prime pieces of the alternating knot of the level-k trace with the given numbers of crossings: [(crossings, volume, sign, pd)]"""
    P = K.points(k)
    Pc, cr, seq = K.passages(P)
    upper = [m % 2 == 0 for m in range(len(seq))]
    out = []
    for piece in K.split([(m, c) for m, (c, _, _) in enumerate(seq)]):
        if len(piece) // 2 in sizes:
            pd, w = K.piece_pd(piece, Pc, seq, upper)
            vol = round(float(K.geometric(pd).volume()), 4)
            out.append((len(pd), vol, 1 if w > 0 else -1, pd))
    return out


def mirror_or_reverse(kinds=((11, None), (16, 30.0066), (72, 146.5501), (96, 214.0696))):
    """K3: each summand without symmetry that occurs at levels 4 and 5, compared with its first copy at level 4"""
    sizes = {n for n, _ in kinds}
    p4, p5 = pieces_with(4, sizes), pieces_with(5, sizes)
    out = {}
    for n, vol in kinds:
        a = [x for x in p4 if x[0] == n and (vol is None or abs(x[1] - vol) < 2e-3)]
        b = [x for x in p5 if x[0] == n and (vol is None or abs(x[1] - vol) < 2e-3)]
        if not a:
            continue
        ref = a[0][3]
        count = {4: {}, 5: {}}
        for lvl, group in ((4, a), (5, b)):
            for x in group:
                r = relation_safe(ref, x[3])
                key = "undecided" if r is None else "+".join(r)
                count[lvl][key] = count[lvl].get(key, 0) + 1
        out[f"{n} crossings" + ("" if vol is None else f", volume {vol}")] = {"level_4": count[4], "level_5": count[5]}
        print(f"{n} crossings: relation to the first copy at level 4: level 4 {count[4]}, level 5 {count[5]}", flush=True)
    return out


def two_level_overlap(k):
    """K4: is the curve of level k, moved rigidly (a reflection allowed), the beginning of the curve of level k + 1?  Largest distance between the points."""
    A, B = K.points(k), K.points(k + 1)[:len(K.points(k))]
    best = None
    for refl in (1, -1):
        A2 = A * np.array([1, refl])
        a0, b0 = A2.mean(0), B.mean(0)
        H = (A2 - a0).T @ (B - b0)
        U, S, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[-1] *= -1
            R = Vt.T @ U.T
        dev = float(np.max(np.linalg.norm((A2 - a0) @ R.T + b0 - B, axis=1)))
        if best is None or dev < best[0]:
            best = (dev, refl == -1)
    return {"points": len(A), "largest_distance": best[0], "with_a_reflection": best[1]}


def test_level_k_curve_is_the_start_of_level_k_plus_1():
    r = two_level_overlap(2)
    assert r["largest_distance"] < 1e-6, r


def test_identity_order_is_the_trace():
    assert np.allclose(points_for(3, list(range(8))), K.points(3))
    s = summary(K.census(K.points(3))[0])
    assert s["summands"] == 35 and s["same_as_reverse"] is True and s["trefoils"] == [4, 26]


def main(argv):
    test_identity_order_is_the_trace()
    test_level_k_curve_is_the_start_of_level_k_plus_1()
    print("ok   test_identity_order_is_the_trace\nok   test_level_k_curve_is_the_start_of_level_k_plus_1\n2 checks passed", flush=True)
    if "--tests-only" in argv or K.spherogram is None:
        return
    out = json.load(open(PATH)) if os.path.exists(PATH) else {}
    if "--k4" in argv:
        out = json.load(open(PATH)) if os.path.exists(PATH) else {}
        out["two_level_overlap"] = {str(k): two_level_overlap(k) for k in (2, 3, 4)}
        print("the curve of level k as the start of level k + 1:", out["two_level_overlap"], flush=True)
        json.dump(out, open(PATH, "w"), indent=1)
    if "--k3" in argv:
        r = mirror_or_reverse()
        out = json.load(open(PATH)) if os.path.exists(PATH) else {}
        out["mirror_or_reverse"] = r
        json.dump(out, open(PATH, "w"), indent=1)
    for flag, k, seed in (("--level3", 3, 11), ("--level4", 4, 12)):
        if flag in argv:
            n = int(argv[argv.index(flag) + 1])
            rows = controls(k, n, seed)
            out = json.load(open(PATH)) if os.path.exists(PATH) else {}
            out[f"level_{k}"] = {"trace": summary(K.census(K.points(k))[0]), "orders": rows}
            json.dump(out, open(PATH, "w"), indent=1)
    if "--level5" in argv:
        t0 = time.time()
        res, _, _ = K.census(K.points(5))
        out = json.load(open(PATH)) if os.path.exists(PATH) else {}
        out["trace_level_5"] = {"summary": summary(res), "table": res["table"], "seconds": round(time.time() - t0, 1)}
        print("level 5:", out["trace_level_5"]["summary"], flush=True)
        json.dump(out, open(PATH, "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
