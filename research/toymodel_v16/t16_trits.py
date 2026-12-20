#!/usr/bin/env python3
"""
toymodel_v16 S5: what the trits of S4 are, and whether they interact.

S4: on the flat 3-torus with the 8 cells around every point of the superchair lattice 4 Z^3 left open, the decorated Chair44 has exactly 3^h tilings.

(T1) The three tilings of the 4x4x4 torus with one hole are one orbit of the rotation by 120 degrees about the body diagonal of the hole, the cyclic
     permutation (x, y, z) -> (z, x, y) of the torus.  All three cut the cells into the same 8 chairs; they differ only in how each chair is turned
     about its own three-fold axis, all 8 together.  The trit is the orientation of the decoration of one superchair, and bare chairs cannot see it.
(T2) Superchairs are independent: placing one of the three fillings in every superchair of a torus, in all 3^h ways, gives a tiling whose every shared
     face passes the lifted pyramid check of S4 (all 81 assignments on 8x8x4, a sample on 8x8x8).
(T3) The law.  Any count made of cells alone is the same in all 3^h tilings.  What changes are the contacts between chairs of neighbouring superchairs:
     the contact type of a face (the relative pose of the two chairs, up to swapping them, one of the 44 atlas contacts) depends on the two trits.
     The script tabulates, for every direction of neighbouring superchairs, the contact types as a function of (t_i, t_j) and fits the totals.

Run:  python3 t16_trits.py [--tests-only]      (needs S4's t16_closed3.py and the spectre repository)
"""
from __future__ import annotations

import argparse
import collections
import itertools
import json
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t16_closed3 as T  # noqa: E402

C = T.C


def all_tilings(cx, geo):
    """every tiling (a frozenset of placement keys), by blocking clauses"""
    from pysat.card import CardEnc, EncType
    from pysat.formula import IDPool
    import pysat.solvers as Sv
    P = T.placements(cx, geo)
    keys = list(P)
    pool = IDPool()
    xv = [pool.id(("x", i)) for i in range(len(keys))]
    cover = [[] for _ in cx.centre]
    for i, k in enumerate(keys):
        for c in k:
            cover[c].append(xv[i])
    cl = []
    for lits in cover:
        cl.append(lits)
        cl += CardEnc.atmost(lits, 1, vpool=pool, encoding=EncType.seqcounter).clauses
    faces = {}
    for i, k in enumerate(keys):
        for f, sig in T.exposed(cx, geo, k, P[k]):
            faces.setdefault(f, {}).setdefault(sig, []).append(xv[i])
    for f, sigs in faces.items():
        if len(sigs) < 2:
            continue
        ys = []
        for sig, lits in sigs.items():
            y = pool.id(("y", f, sig))
            ys.append(y)
            cl += [[-x, y] for x in lits]
        cl += CardEnc.atmost(ys, 1, vpool=pool, encoding=EncType.seqcounter).clauses
    s = Sv.Cadical153(bootstrap_with=cl)
    out = []
    while s.solve():
        m = set(v for v in s.get_model() if v > 0)
        sol = [keys[i] for i in range(len(keys)) if xv[i] in m]
        out.append(frozenset(sol))
        s.add_clause([-xv[i] for i in range(len(keys)) if xv[i] in m])
    s.delete()
    return out


def cellpos(cx):
    pos = [tuple((x - 1) // 2 for x in c) for c in cx.centre]
    return pos, {p: i for i, p in enumerate(pos)}


def canonical_fillings(geo):
    """the three tilings of the 4x4x4 torus with the hole at the origin, as lists of chairs (each chair: its cells in chair-cell order, as positions
    mod 4), ordered so that filling t+1 is filling t under the cyclic permutation (x, y, z) -> (z, x, y)"""
    cx = T.torus_with_blocks((4, 4, 4), [(0, 0, 0)])
    pos, idx = cellpos(cx)
    sols = [sorted(tuple(pos[c] for c in k) for k in S) for S in all_tilings(cx, geo)]
    assert len(sols) == 3
    rot = lambda f: sorted(tuple((p[2], p[0], p[1]) for p in ch) for ch in f)
    order = [sols[0]]
    for _ in range(2):
        order.append(rot(order[-1]))
    assert sorted(map(tuple, order)) == sorted(map(tuple, sols)), "the three fillings are one orbit of the 120-degree rotation"
    # unwrap every chair into R^3 (its cells to the nearest images of its first cell); the three fillings share their cell sets, so one unwrapping
    # (a fundamental domain of 4 Z^3 made of whole chairs) serves all three
    lift = {}
    for ch in order[0]:
        ref = ch[0]
        for p in ch:
            lift[p] = tuple(ref[j] + ((p[j] - ref[j] + 2) % 4) - 2 for j in range(3))
    return [[tuple(lift[p] for p in ch) for ch in f] for f in order]


def build(sides, trits, fill):
    """the tiling of the torus with blocks at 4 Z^3 in which the superchair with lower corner b carries filling trits[b]"""
    blocks = sorted(trits)
    cx = T.torus_with_blocks(sides, blocks)
    pos, idx = cellpos(cx)
    sol = []
    owner_block = {}
    for b in blocks:
        for ch in fill[trits[b]]:
            key = tuple(idx[tuple((b[j] + p[j]) % sides[j] for j in range(3))] for p in ch)
            sol.append(list(key))
            owner_block[tuple(key)] = b
    return cx, dict(solution=sol, sat=True), owner_block


def lifted_poses_contacts(cx, sol, geo, owner_block):
    """For every unit face shared by two chairs of different superchairs: (direction from the first block to the second, contact type), where the
    contact type is the relative pose of the two lifted chairs, canonical up to swapping them."""
    per = [q // 2 for q in cx.period]
    pos, idx = cellpos(cx)
    chairs = [tuple(k) for k in sol["solution"]]
    owner = {c: i for i, k in enumerate(chairs) for c in k}

    def lift(key, anchor_cell, anchor_pt):
        cells = []
        for c in key:
            d = [pos[c][j] - pos[anchor_cell][j] for j in range(3)]
            d = [x - per[j] * round(x / per[j]) for j, x in enumerate(d)]
            cells.append(tuple(anchor_pt[j] + d[j] for j in range(3)))
        for A in C.ROT24:
            t = T.vsub(cells[0], C.cell_image(A, (0, 0, 0), C.CELLS[0]))
            if C.pose_cells(A, t) == cells:
                return (A, t)

    out = collections.Counter()
    for i, key in enumerate(chairs):
        bi = owner_block[key]
        for c in key:
            for d in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)):
                p2 = tuple((pos[c][j] + d[j]) % per[j] for j in range(3))
                n = idx.get(p2)
                if n is None or n not in owner:
                    continue
                j = owner[n]
                bj = owner_block[chairs[j]]
                if bj == bi or j < i:
                    continue
                Pi = lift(key, c, pos[c])
                Pj = lift(chairs[j], n, tuple(pos[c][q] + d[q] for q in range(3)))
                rel = C.compose(C.inverse(Pi), Pj)
                inv = C.compose(C.inverse(Pj), Pi)
                ctype = min(rel, inv)
                out[(d, bi, bj, ctype)] += 1
    return out


def hierarchy_contacts(depth=3):
    """contact classes (relative pose up to swapping the two chairs) of face-adjacent chairs in the depth-th supertile: 17 of the 24 atlas classes"""
    poses = [(C.I3, (0, 0, 0))]
    for _ in range(depth):
        poses = [c for p in poses for c in C.children(*p)]
    owner = {}
    for i, P in enumerate(poses):
        for c in C.pose_cells(*P):
            owner[c] = i
    out = set()
    for c, i in owner.items():
        for d in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
            j = owner.get(tuple(c[k] + d[k] for k in range(3)))
            if j is not None and j != i:
                rel, inv = C.compose(C.inverse(poses[i]), poses[j]), C.compose(C.inverse(poses[j]), poses[i])
                out.add(min(rel, inv))
    return out


def run(verbose=True, sample=60, only_t3=False):
    geo = C.Geometry(T.SOLID)
    fill = canonical_fillings(geo)
    parts = {frozenset(frozenset(ch) for ch in f) for f in fill}
    res = {"T1_orbit": True, "T1_same_cells": len(parts) == 1}
    if verbose:
        print("T1: the three fillings of a superchair are one orbit of the 120-degree rotation about the hole's diagonal; same cells in every chair:",
              len(parts) == 1)
    if only_t3:
        rows, blocks, sides = [], [], (8, 8, 4)
        res["T2_8x8x4_all_valid"] = res.get("T2_8x8x4_all_valid", "tests: 8x4x4 only")
    if verbose and not only_t3 and sample < 60:     # tests: T2 on the 9 assignments of 8x4x4 only
        sides2 = (8, 4, 4)
        bl2 = [(0, 0, 0), (4, 0, 0)]
        for tr in itertools.product(range(3), repeat=2):
            cx, sol, ob = build(sides2, dict(zip(bl2, tr)), fill)
            assert T.lifted_pair_check(cx, sol, geo)[1] == 0
        print("T2: all 9 trit assignments on 8x4x4 give valid tilings")
        only_t3 = True
    # T2 on 8x8x4: 4 superchairs
    sides = (8, 8, 4)
    blocks = [(0, 0, 0), (4, 0, 0), (0, 4, 0), (4, 4, 0)]
    rows = []
    for tr in (itertools.product(range(3), repeat=4) if not only_t3 else []):
        trits = dict(zip(blocks, tr))
        cx, sol, ob = build(sides, trits, fill)
        nf, bad = T.lifted_pair_check(cx, sol, geo)
        assert bad == 0, (tr, bad)
        rows.append((tr, lifted_poses_contacts(cx, sol, geo, ob)))
    res["T2_8x8x4_all_valid"] = len(rows)
    if verbose and not only_t3:
        print("T2: all %d trit assignments on 8x8x4 give tilings whose every shared face passes the lifted check" % len(rows))
    # sample on 8x8x8
    rng = random.Random(1)
    b8 = [(x, y, z) for x in (0, 4) for y in (0, 4) for z in (0, 4)]
    for _ in range(sample if not only_t3 else 0):
        trits = {b: rng.randrange(3) for b in b8}
        cx, sol, ob = build((8, 8, 8), trits, fill)
        nf, bad = T.lifted_pair_check(cx, sol, geo)
        assert bad == 0
    res["T2_8x8x8_sample_valid"] = sample
    if verbose and not only_t3:
        print("T2: %d random assignments on 8x8x8 (8 superchairs) are all valid" % sample)
    # T3.  Every face between two superchairs is attributed to its direction d (from the chair of the lower index) and its two blocks.  For each
    # direction the number of faces whose contact is outside the hierarchy is tabulated against the two trits (t of the block on the -d side,
    # t of the block on the +d side), using all 81 assignments.
    H = hierarchy_contacts(3)
    res["hierarchy_contact_classes"] = len(H)
    types = sorted({k[3] for _, cnt in rows for k in cnt}, key=str)
    res["contact_classes_between_superchairs"] = len(types)
    res["non_hierarchy_classes_between_superchairs"] = sum(1 for k in types if k not in H)
    table = {}                                         # (axis, t_minus, t_plus) -> set of per-plane non-hierarchy counts
    seen_types = set(types)
    for ax in range(3):                               # a torus of two superchairs along each axis: both trit pairs occur on its two planes
        sd = [4, 4, 4]
        sd[ax] = 8
        bl = [(0, 0, 0), tuple(4 if q == ax else 0 for q in range(3))]
        for tr in itertools.product(range(3), repeat=2):
            trit = dict(zip(bl, tr))
            cx, sol, ob = build(tuple(sd), trit, fill)
            nf, bad = T.lifted_pair_check(cx, sol, geo)
            assert bad == 0
            cnt = lifted_poses_contacts(cx, sol, geo, ob)
            seen_types.update(k[3] for k in cnt)
            perplane = collections.Counter()
            for (d, bi, bj, ct), n in cnt.items():
                if ct in H or not d[ax]:
                    continue
                lo, hi = (bi, bj) if d[ax] > 0 else (bj, bi)
                perplane[(lo, hi)] += n
            for lo, hi in ((bl[0], bl[1]), (bl[1], bl[0])):
                table.setdefault((ax, trit[lo], trit[hi]), set()).add(perplane.get((lo, hi), 0))
    law = {f"axis {'xyz'[ax]}": [[sorted(table[(ax, a, b)]) for b in range(3)] for a in range(3)] for ax in range(3)}
    res["non_hierarchy_faces_per_plane"] = law
    res["law_is_exact"] = all(len(v) == 1 for v in table.values())
    types = sorted(seen_types, key=str)
    res["contact_classes_between_superchairs"] = len(types)
    res["non_hierarchy_classes_between_superchairs"] = sum(1 for k in types if k not in H)
    assert res["law_is_exact"]
    for ax in range(3):                               # the law: 12 faces on a plane iff the two trits are equal and differ from the axis
        for a, b in itertools.product(range(3), repeat=2):
            assert table[(ax, a, b)] == {12 if (a == b and a != ax) else 0}, (ax, a, b, table[(ax, a, b)])
    res["law"] = "per plane between superchairs along axis a (x=0, y=1, z=2): 12 non-hierarchy faces iff t_i = t_j != a, else 0"
    if verbose:
        print("T3: %d contact classes occur between superchairs, %d of them outside the hierarchy (the hierarchy has %d of the 24 atlas classes)"
              % (len(types), res["non_hierarchy_classes_between_superchairs"], len(H)))
        print("    faces with a non-hierarchy contact on one plane between superchairs, against (trit below, trit above); exact (one value per cell): %s"
              % res["law_is_exact"])
        for ax in range(3):
            print("    axis %s:" % "xyz"[ax], "  ".join(" ".join("%2d" % min(table[(ax, a, b)]) for b in range(3)) for a in range(3)))
    return res, rows, types


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests-only", action="store_true")
    a = ap.parse_args()
    res, rows, types = run(sample=20 if a.tests_only else 60)
    if a.tests_only:
        print("all tests passed")
    if not a.tests_only:
        json.dump(res, open(os.path.join(HERE, "results_trits.json"), "w"), indent=1, default=str)
        print("-> results_trits.json")


if __name__ == "__main__":
    main()
