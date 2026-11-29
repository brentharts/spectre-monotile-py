#!/usr/bin/env python3
"""
toymodel_v13, stage S10: the pair rule on the register of a general triangulation.

S9: the (3, 0) subdivision of a closed oriented triangulated surface G, with the tiles at the vertices of G open, has exactly 2^|V(G)| hat tilings of one hand,
one bit per vertex.  v12 found on the icosahedron that a bump-and-dent pair (two flat vertices of two hats at one point) sits on the edge pq iff sigma_p = sigma_q = 0,
and that a hat of a ring in state 1 has its flat vertex on the hole.  Here the same is tested on every surface of `t13_square_sphere.examples()`.

The flat vertex of a hat is the one point of its outline where the outline goes straight on (the midpoint of its side of length 2); on the kite complex it is a fixed
corner of a fixed kite of the hat's walk, so it needs no coordinates.

Checked for every tiling of every surface (**Exact**, exhaustive):
  (P1) every point of the surface carries 0, 1 or 2 flat vertices;
  (P2) the points with 2 are exactly one point per edge pq of G with sigma_p = sigma_q = 0 (the point where the rings of p and q meet in the all-0 tiling);
  (P3) the flat vertices of the hats of a ring in state 1 all lie on the boundary of its hole, and those of a ring in state 0 never do;
  so the number of pairs is n_00(sigma), at most |E(G)|, and in the all-0 tiling every one of the 3|F| = 2|E| hats is in a pair.

Run:  python3 t13_pairs_general.py    (`--tests-only` for the small surfaces only; the full run writes results_pairs_general.json)
"""
from __future__ import annotations

import itertools
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t13_cone_cover as CC        # noqa: E402
import t13_square_sphere as Q      # noqa: E402

_FLAT = {}


def flat_corner(hand):
    """(position in the hat's walk, corner index 0..3) of the flat vertex of the planar hat of this hand"""
    if hand in _FLAT:
        return _FLAT[hand]
    order, tree, adj = Q.hat_tree(hand)
    c = CC.Cone("V", 6, R=4.0)
    count = {}
    for k in order:
        P = c.corners[k]
        for j in range(4):
            e = (CC.key(P[j]), CC.key(P[(j + 1) % 4]))
            count[frozenset(e)] = count.get(frozenset(e), 0) + 1
    nbrs = {}
    for e, m in count.items():
        if m == 1:
            a, b = tuple(e)
            nbrs.setdefault(a, []).append(b)
            nbrs.setdefault(b, []).append(a)
    assert len(nbrs) == 14 and all(len(v) == 2 for v in nbrs.values())          # 13 corners and the flat vertex
    straight = [p for p, (a, b) in nbrs.items()
                if abs((a[0] - p[0]) * (b[1] - p[1]) - (a[1] - p[1]) * (b[0] - p[0])) < 1e-3]
    assert len(straight) == 1, straight
    p = straight[0]
    for i, k in enumerate(order):
        for j in range(4):
            if CC.key(c.corners[k][j]) == p:
                _FLAT[hand] = (i, j)
                return _FLAT[hand]
    raise RuntimeError


def corner_name(S, k, j):
    v, ti = S.kite[k]
    t = S.tri[ti]
    i = t.index(v)
    a, b = t[(i + 1) % 3], t[(i + 2) % 3]
    return [("v", v), ("m", frozenset((v, a))), ("c", ti), ("m", frozenset((v, b)))][j]


def flat_points(S, hand=0):
    """{hat mask: the point of the kite complex where its flat vertex lies} for every placement of this hand"""
    order, tree, adj = Q.hat_tree(hand)
    fi, fj = flat_corner(hand)
    out = {}
    for s in range(len(S.kite)):
        pos = [s]
        for parent, lab in tree:
            pos.append(int(S.nb[pos[parent], lab]))
        if len(set(pos)) == 8:
            out[sum(1 << k for k in pos)] = corner_name(S, pos[fi], fj)
    return out


def report(tris, name=""):
    S = Q.Surface.subdivided(tris, 3, name)
    r = S.cover(hands=(0,), hole_tiles=S.original, cap=10 ** 6, keep=10 ** 6)
    rows = Q.ring_states(S, r["solutions"], S.original)
    vmin = min(v for v, _ in rows)
    one = next(st for v, st in rows if v == vmin)
    fp = flat_points(S, 0)
    hole_pts = {p: {corner_name(S, k, j) for k in S.tile_kites[p] for j in range(4)} for p in S.original}
    E = {frozenset(p) for t in tris for p in itertools.combinations(t, 2)}
    # the pair point of each edge, read off the all-0 tiling, then tested on all tilings
    zero = next(i for i, (v, st) in enumerate(rows) if all(st[p] != one[p] for p in S.original))
    cnt = {}
    for mk, h in r["solutions"][zero]:
        cnt[fp[mk]] = cnt.get(fp[mk], 0) + 1
    all_zero_pairs = {pt for pt, m in cnt.items() if m == 2}
    ok0 = len(all_zero_pairs) == len(E) and set(cnt.values()) == {2}
    # which pair point belongs to which edge: the two rings whose hats meet there
    hat_ring = {mk: p for p in S.original for mk in set(rows[zero][1][p]) | set(one[p])}
    pt_edge = {}
    for mk, h in r["solutions"][zero]:
        pt_edge.setdefault(fp[mk], set()).add(hat_ring[mk])
    inv = {S.orig_id[a]: a for a in S.orig_id}
    edge_pt = {frozenset(inv[x] for x in v): pt for pt, v in pt_edge.items() if len(v) == 2}
    ok_edges = set(edge_pt) == E
    p1 = p2 = p3 = True
    for (v, st), sol in zip(rows, r["solutions"]):
        sig = {p: int(st[p] == one[p]) for p in S.original}
        cnt = {}
        for mk, h in sol:
            cnt[fp[mk]] = cnt.get(fp[mk], 0) + 1
            on_hole = fp[mk] in hole_pts[hat_ring[mk]]
            p3 &= (on_hole == bool(sig[hat_ring[mk]]))
        p1 &= max(cnt.values()) <= 2
        pairs = {pt for pt, m in cnt.items() if m == 2}
        want = {edge_pt[e] for e in E if all(sig[S.orig_id[x]] == 0 for x in e)} if ok_edges else None
        p2 &= (pairs == want)
    return {"name": name, "vertices": len(S.original), "edges": len(E), "tilings": r["count"], "hats": r["n_hats"],
            "all0_every_hat_in_a_pair": bool(ok0), "pair_points_are_the_edges": bool(ok_edges), "P1": bool(p1), "P2": bool(p2), "P3": bool(p3)}


def test_flat_vertex_is_unique():
    for hand in (0, 1):
        i, j = flat_corner(hand)
        assert 0 <= i < 8 and j in (1, 3)                 # an edge midpoint of the grid (M vertex): corner 1 or 3 of a kite


def test_pair_rule_on_small_surfaces():
    for name, tris in Q.examples(big=False).items():
        r = report(tris, name)
        assert r["all0_every_hat_in_a_pair"] and r["pair_points_are_the_edges"] and r["P1"] and r["P2"] and r["P3"], r


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t0 = time.time()
        t()
        print("ok  ", t.__name__, f"({time.time() - t0:.1f}s)")
    print(f"{len(tests)} checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = []
    for name, tris in Q.examples().items():
        t0 = time.time()
        r = report(tris, name)
        out.append(r)
        print(f"  {name}: {r['tilings']} tilings, {r['edges']} edges; all-0: every hat in a pair {r['all0_every_hat_in_a_pair']}; "
              f"P1 {r['P1']}  P2 (pair iff both bits 0) {r['P2']}  P3 (flat vertex on the hole iff bit 1) {r['P3']}  ({time.time() - t0:.0f}s)")
    json.dump(out, open(os.path.join(HERE, "results_pairs_general.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
