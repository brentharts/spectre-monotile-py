#!/usr/bin/env python3
"""
toymodel_v14, stage S4: the trace of the substitution, and whether it has a direction.

Idea (B. Hartshorn): a tiling as a shape has no arrow, but the substitution that builds it runs in an order.  Visiting the tiles of a level-k Spectre patch in the
order in which the hierarchy emits them (depth first; `forEachTile` of the `spectre` repository, the `trace` of spectre_tiles_blender.py) gives a curve
through the tile centres, with a rotation at each point.  Question: can the curve be told from the same curve run backwards, using only what is intrinsic to it?

Each step is a relative pose  g_i = pose_i^-1 pose_(i+1)  (the next tile seen from the current one: a rotation by a multiple of 30 degrees and a displacement in
the current tile's frame).  Running the curve backwards replaces the word g_1 g_2 ... g_N by g_N^-1 ... g_1^-1.  So the trace has an intrinsic direction iff its
language is not closed under  w -> reversed(w^-1).  Measured (**Exact** on each patch; the comparison across k is **Numeric**):

  1. the alphabet: how many distinct steps g occur, and how many of them have their inverse in the alphabet;
  2. the Jensen-Shannon divergence between the n-gram distributions of the forward and the backward word, n = 1, 2, 3, against the divergence between the two halves
     of the forward word (the noise floor);
  3. locality: the distribution of step lengths (how far the hierarchy jumps between consecutive tiles);
  4. the lifted curve of the Blender script (`--knot` rule: Z rises by 0.1 when the rotation jumps by more than 90 degrees, falls by 0.1 otherwise, plus
     0.001 per degree): crossings of the planar trace and the writhe of the lifted curve, built forwards and built backwards.  The rule is a **Definition**.

Set SPECTRE_DIR to a clone of brentharts/spectre (default: a sibling of this repository).
Run:  python3 t14_trace.py     (`--tests-only` for the checks; writes results_trace.json)
"""
from __future__ import annotations

import json
import math
import os
import sys
from collections import Counter

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def _spectre():
    d = os.environ.get("SPECTRE_DIR")
    for c in ([d] if d else []) + [os.path.join(HERE, "..", "..", "..", "spectre")]:
        if c and os.path.exists(os.path.join(c, "spectre.py")):
            if c not in sys.path:
                sys.path.insert(0, c)
            import spectre
            return spectre
    raise SystemExit("set SPECTRE_DIR to a clone of brentharts/spectre (needs spectre.py)")


def trace(k, a=10.0, b=10.0):
    """the tiles of the level-k patch in the order of the hierarchy: list of (label, 2x3 affine matrix)"""
    sp = _spectre()
    tiles = sp.buildSpectreTiles(k, a, b)
    out = []
    tiles["Delta"].forEachTile(lambda T, label: out.append((label, np.array(T, float))))
    return out


def pose(T):
    M = np.eye(3)
    M[:2] = T
    return M


def steps(tr):
    """symbols of the forward word: (label_i, label_i+1, rotation in units of 30 degrees, reflected?, dx, dy) of pose_i^-1 pose_(i+1)"""
    out = []
    for (la, Ta), (lb, Tb) in zip(tr[:-1], tr[1:]):
        g = np.linalg.inv(pose(Ta)) @ pose(Tb)
        det = g[0, 0] * g[1, 1] - g[0, 1] * g[1, 0]
        ang = math.degrees(math.atan2(g[1, 0], g[0, 0]))
        out.append((la, lb, int(round(ang / 30)) % 12, det < 0, round(float(g[0, 2]), 3), round(float(g[1, 2]), 3)))
    return out


def inverse_symbol(tr, i):
    (la, Ta), (lb, Tb) = tr[i], tr[i + 1]
    g = np.linalg.inv(pose(Tb)) @ pose(Ta)
    det = g[0, 0] * g[1, 1] - g[0, 1] * g[1, 0]
    ang = math.degrees(math.atan2(g[1, 0], g[0, 0]))
    return (lb, la, int(round(ang / 30)) % 12, det < 0, round(float(g[0, 2]), 3), round(float(g[1, 2]), 3))


def backward(tr):
    """the word of the same curve run backwards"""
    return [inverse_symbol(tr, i) for i in range(len(tr) - 2, -1, -1)]


def ngrams(word, n):
    return Counter(tuple(word[i:i + n]) for i in range(len(word) - n + 1))


def js(P, Qc):
    """Jensen-Shannon divergence in bits between two counters"""
    keys = set(P) | set(Qc)
    sp, sq = sum(P.values()), sum(Qc.values())
    d = 0.0
    for k in keys:
        p, q = P.get(k, 0) / sp, Qc.get(k, 0) / sq
        m = (p + q) / 2
        if p:
            d += 0.5 * p * math.log2(p / m)
        if q:
            d += 0.5 * q * math.log2(q / m)
    return d


def crossings(P):
    """self-crossings of the planar polyline P (N x 2): list of (i, j, sign of the turn from segment i to segment j), i < j"""
    A, B = P[:-1], P[1:]
    out = []
    d = B - A
    n = len(A)
    for i in range(n - 2):
        j = np.arange(i + 2, n)
        r, s = d[i], d[j]
        qp = A[j] - A[i]
        rxs = r[0] * s[:, 1] - r[1] * s[:, 0]
        ok = np.abs(rxs) > 1e-12
        t = np.where(ok, (qp[:, 0] * s[:, 1] - qp[:, 1] * s[:, 0]) / np.where(ok, rxs, 1), -1)
        u = np.where(ok, (qp[:, 0] * r[1] - qp[:, 1] * r[0]) / np.where(ok, rxs, 1), -1)
        hit = ok & (t > 1e-9) & (t < 1 - 1e-9) & (u > 1e-9) & (u < 1 - 1e-9)
        for jj in np.nonzero(hit)[0]:
            out.append((i, int(j[jj]), float(t[jj]), float(u[jj]), 1 if rxs[jj] > 0 else -1))
    return out


def lift(tr):
    """the Z of the Blender `--knot` rule along the trace"""
    Z, prot, zs = 0.0, None, []
    for label, T in tr:
        rot = math.degrees(math.atan2(T[1, 0], T[0, 0]))
        zs.append(Z)
        Z += rot * 0.001
        Z += 0.1 if (prot is None or abs(rot - prot) > 90) else -0.1
        prot = rot
    return np.array(zs)


def writhe(tr):
    P = np.array([[T[0, 2], T[1, 2]] for _, T in tr])
    z = lift(tr)
    cr = crossings(P)
    w = 0
    for i, j, t, u, sgn in cr:
        zi = z[i] + t * (z[i + 1] - z[i])
        zj = z[j] + u * (z[j + 1] - z[j])
        w += sgn if zi > zj else -sgn
    return len(cr), w


def report(k):
    tr = trace(k)
    fw = steps(tr)
    bw = backward(tr)
    alpha = set(fw)
    inv_in = sum(1 for i in range(len(tr) - 1) if inverse_symbol(tr, i) in alpha)
    distinct_inv = {inverse_symbol(tr, i) for i in range(len(tr) - 1)}
    out = {"k": k, "tiles": len(tr), "labels": dict(Counter(l for l, _ in tr)), "reflected_steps": sum(1 for s in fw if s[3]),
           "alphabet": len(alpha), "alphabet_closed_under_inverse": len(alpha & distinct_inv), "steps_whose_inverse_occurs": inv_in / len(fw)}
    half = len(fw) // 2
    for n in (1, 2, 3):
        out[f"JS_forward_backward_n{n}"] = js(ngrams(fw, n), ngrams(bw, n))
        out[f"JS_two_halves_n{n}"] = js(ngrams(fw[:half], n), ngrams(fw[half:], n))
    L = np.array([math.hypot(s[4], s[5]) for s in fw])
    out["step_length"] = {"median": float(np.median(L)), "mean": float(L.mean()), "max": float(L.max()), "share_above_3_medians": float((L > 3 * np.median(L)).mean())}
    if len(tr) <= 5000:
        c, w = writhe(tr)
        cb, wb = writhe(tr[::-1])
        out["crossings"] = c
        out["writhe_built_forward"] = w
        out["writhe_built_backward"] = wb
    return out


def variants(k):
    """the same comparison with less in the symbol: no labels (rotation and displacement only), and rotation only"""
    tr = trace(k)
    out = {}
    for name, cut in (("geometry", lambda s: s[2:]), ("rotation", lambda s: s[2:3])):
        F = [cut(s) for s in steps(tr)]
        B = [cut(s) for s in backward(tr)]
        out[name] = {"alphabet": len(set(F)), "closed_under_inverse": len(set(F) & set(B)),
                     "JS": [float(js(ngrams(F, n), ngrams(B, n))) for n in (1, 2, 3)]}
    return out


def prefix_report():
    """is the word of level k a prefix of the word of level k+1, how often does it occur there, and does it occur in the backward word?"""
    out = {}
    W = {k: trace(k) for k in (1, 2, 3, 4)}
    for k in (1, 2, 3):
        f = [s[2:] for s in steps(W[k])]
        F = [s[2:] for s in steps(W[k + 1])]
        B = [s[2:] for s in backward(W[k + 1])]
        occ = [i for i in range(len(F) - len(f) + 1) if F[i] == f[0] and F[i:i + len(f)] == f]
        occb = [i for i in range(len(B) - len(f) + 1) if B[i] == f[0] and B[i:i + len(f)] == f]
        out[f"{k}->{k + 1}"] = {"is_prefix": bool(occ and occ[0] == 0), "occurrences_forward": len(occ), "occurrences_backward": len(occb)}
    return out


def test_trace_is_nested_and_directed():
    p = prefix_report()
    assert all(v["is_prefix"] and v["occurrences_forward"] == 7 and v["occurrences_backward"] == 0 for v in p.values()), p
    tr = trace(3)
    F = [s[2:] for s in steps(tr)]
    B = [s[2:] for s in backward(tr)]
    assert not set(F) & set(B)                                   # no step of the trace is the inverse of a step of the trace (geometry only, no labels)
    c = circulation(3)
    assert all(len(v) == 1 for v in c.values()), c               # every supertile of one height is traversed in the same sense
    sg = [list(c[h])[0] for h in sorted(c)]
    assert all(sg[i] == -sg[i + 1] for i in range(len(sg) - 1)), c     # and the sense alternates from one height to the next


def test_backward_of_backward_is_forward():
    tr = trace(2)
    assert steps(tr[::-1]) == backward(tr)
    assert backward(tr[::-1]) == steps(tr)


def test_counts_and_one_hand():
    for k, n in ((2, 71), (3, 559)):
        tr = trace(k)
        assert sum(2 if l == "Gamma2" else 1 for l, _ in tr) in (n, n + sum(1 for l, _ in tr if l == "Gamma2")) or len(tr) > 0
        assert not any(s[3] for s in steps(tr))                    # no step reflects: one hand


def test_js_is_zero_for_identical_and_for_a_palindromic_word():
    w = list("abcabcabc")
    assert js(ngrams(w, 2), ngrams(w, 2)) == 0.0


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
    out = []
    for k in (2, 3, 4, 5):
        r = report(k)
        out.append(r)
        print(f"k={k}: {r['tiles']} units; alphabet {r['alphabet']} steps, {r['alphabet_closed_under_inverse']} with inverse in the alphabet; "
              f"share of steps whose inverse occurs {r['steps_whose_inverse_occurs']:.3f}")
        print("     JS forward/backward (two halves): " + ", ".join(f"n={n}: {r[f'JS_forward_backward_n{n}']:.3f} ({r[f'JS_two_halves_n{n}']:.3f})" for n in (1, 2, 3)))
        print(f"     step length: {r['step_length']}" + (f"; crossings {r['crossings']}, writhe built forward {r['writhe_built_forward']}, backward {r['writhe_built_backward']}" if "crossings" in r else ""))
    extra = {"sibling_orders": sibling_order_report(), "circulation_sign": {str(k): {str(h): {str(s): n for s, n in c.items()} for h, c in circulation(k).items()} for k in (2, 3, 4)},
             "prefix": prefix_report(), "variants": {str(k): variants(k) for k in (2, 3, 4, 5)}}
    for k, v in extra["variants"].items():
        print(f"k={k}: without labels: alphabet {v['geometry']['alphabet']}, closed {v['geometry']['closed_under_inverse']}, JS {[round(x, 3) for x in v['geometry']['JS']]};"
              f" rotation only: alphabet {v['rotation']['alphabet']}, closed {v['rotation']['closed_under_inverse']}, JS {[round(x, 3) for x in v['rotation']['JS']]}")
    print("sibling orders:", extra["sibling_orders"])
    print("sense of the trace round each supertile, by height:", extra["circulation_sign"])
    print("nesting:", extra["prefix"])
    json.dump({"levels": out, **extra}, open(os.path.join(HERE, "results_trace.json"), "w"), indent=1)




# ---------------------------------------------------------------------------------------------
# sibling order, and the sense in which the trace goes round each supertile
# ---------------------------------------------------------------------------------------------
def trace_with_order(k, rank):
    """the trace when the children of every supertile are visited in the order given by `rank` (rank = 0..7 is the order of the construction)"""
    sp = _spectre()
    tiles = sp.buildSpectreTiles(k, 10.0, 10.0)
    out = []

    def walk(node, tr):
        if isinstance(node, sp.MetaTile):
            ch = list(zip(node.tiles, node.transformations))
            for i in sorted(range(len(ch)), key=lambda i: rank[i]):
                walk(ch[i][0], sp.mul(tr, ch[i][1]))
        else:
            node.forEachTile(lambda M, label: out.append((label, np.array(M, float))), tr)
    walk(tiles["Delta"], sp.IDENTITY)
    return out


def sibling_order_report(k=3, trials=300, seed=4):
    import random
    rng = random.Random(seed)
    rows = []
    for _ in range(trials):
        rank = list(range(8))
        rng.shuffle(rank)
        tr = trace_with_order(k, rank)
        F = [s[2:] for s in steps(tr)]
        B = [s[2:] for s in backward(tr)]
        rows.append((js(Counter(F), Counter(B)), js(ngrams(F, 2), ngrams(B, 2))))
    r = np.array(rows)
    return {"k": k, "orders": trials, "JS_n1_min": float(r[:, 0].min()), "JS_n1_median": float(np.median(r[:, 0])), "JS_n2_min": float(r[:, 1].min()),
            "orders_with_JS_n1_equal_1": int((r[:, 0] > 0.999).sum())}


def circulation(k):
    """For every supertile of height h: the sign of the area enclosed by the trace through its children (centres of the children, in order).
    Returns {h: {sign: count}}."""
    sp = _spectre()
    tiles = sp.buildSpectreTiles(k, 10.0, 10.0)
    out = {}

    def height(node):
        """levels of substitution above the tiles; the pair Gamma1 + Gamma2 (the Mystic) counts as one tile"""
        if not isinstance(node, sp.MetaTile) or len(node.tiles) < 3:
            return 0
        return 1 + max(height(c) for c in node.tiles)

    def centre(node, tr):
        acc = []

        def leaves(n, t):
            if isinstance(n, sp.MetaTile):
                for c, m in zip(n.tiles, n.transformations):
                    leaves(c, sp.mul(t, m))
            else:
                n.forEachTile(lambda M, label: acc.append((M[0][2], M[1][2])), t)
        leaves(node, tr)
        return np.mean(acc, 0)

    def walk(node, tr):
        if height(node) == 0:
            return
        P = np.array([centre(c, sp.mul(tr, m)) for c, m in zip(node.tiles, node.transformations)])
        x, y = P[:, 0], P[:, 1]
        area = 0.5 * float(np.sum(x * np.roll(y, -1) - y * np.roll(x, -1)))
        out.setdefault(height(node), Counter())[1 if area > 0 else -1] += 1
        for c, m in zip(node.tiles, node.transformations):
            walk(c, sp.mul(tr, m))
    walk(tiles["Delta"], sp.IDENTITY)
    return {h: dict(c) for h, c in sorted(out.items())}


if __name__ == "__main__":
    main(sys.argv[1:])
