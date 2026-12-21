#!/usr/bin/env python3
"""
toymodel_v16 S8: the register on every closed cube complex, and hinges of degree 3.

S4 reported that the boundary of the 4-cube (32 hinges of degree 3, +90 degrees) with its vertices open has no decorated tiling.  That was a bug:
`tesseract_complex` gave every facet the axes e_j in increasing order, so half the facets carried the opposite orientation of S^3, and the
"proper" placements there were mirror chairs (the decorated chair is chiral, the bare chair is not, which is why bare chairs still tiled).  With
the facets oriented as the boundary of the 4-box:

  (C1) The orientation is consistent: no face flips it (before the fix 96 of 384 directed faces of the n = 2 boundary did).
  (C2) The boundary of [0, 4]^4 with its 16 vertices open (448 cells, 8 cubes of 4x4x4 minus their corners) has exactly 3^8 = 6561 decorated
       tilings, and they are exactly the choices of one director per facet.
  (C3) The construction behind it, for any closed oriented cube complex K: cut each cube of K into 4x4x4 cells, open the corner cells at every
       vertex, and fill each cube with one of the three flat fillings in the cube's own frame.  Chairs stay inside cubes, the rules are
       face-local, and two cubes glued along a face unfold into two adjacent cubes of the flat register with some pair of directors, which S4
       shows always fit.  So every complex K has at least 3^(cubes of K) tilings.  Here the construction is carried out and every shared face
       re-checked with c44core.fits on charts unfolded across the faces (an independent check that needs no torus) on the 4-cube boundary and
       on the boundary of a 4-box of 2 x 1 x 1 x 1 superchairs, with a bare control.
  (C4) The face law of S6 with directors carried across faces: on the 4-cube boundary N_def is the number of faces between cubes whose
       directors, carried into one chart, are equal and perpendicular to the face.

Run:  python3 t16_cubecx.py [--tests-only]           (needs t16_closed3.py, t16_trits.py, t16_regge.py and the spectre repository)
"""
from __future__ import annotations

import argparse
import itertools
import json
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t16_closed3 as T  # noqa: E402
import t16_trits as R  # noqa: E402
import t16_regge as G  # noqa: E402

C = T.C
E3 = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


def orientation_flips(cx):
    bad = tot = 0
    for i in range(len(cx.centre)):
        for a in cx.axes[i]:
            for sg in (1, -1):
                d = T.vscale(sg, a)
                st = cx.step(i, d)
                if st is None:
                    continue
                j, nB = st
                tot += 1
                bad += not T.frame_is_proper(tuple(cx.transport(v, d, nB) for v in cx.axes[i]), cx.axes[j])
    return bad, tot


def box_boundary_with_vertex_holes(units):
    """the boundary of the 4-box of the given sides in superchairs (4 cells each), with every cell at a vertex of the superchair lattice open:
    a cube complex K (cubes = superchairs) cut into 4x4x4 cells with the corner cells of each cube open"""
    sides = tuple(4 * u for u in units)
    full = T.tesseract_complex(None, sides)
    keep = []
    for c, ax in zip(full.centre, full.axes):
        # a corner cell of a superchair cube: every in-facet coordinate in the first or last unit of a 4-block
        inner = [x for x in c if x % 2 == 1]
        if all(((x - 1) // 2) % 4 in (0, 3) for x in inner):
            continue
        keep.append((c, ax))
    return T.Complex(keep, None, "boundary of the 4-box %s superchairs, vertices open" % "x".join(map(str, units))), sides


def cubes_of(cx, sides):
    """the cubes of K: (facet coordinate i, side, block lower corner in the other coordinates) -> cell indices; and each cube's frame"""
    out = {}
    for k, c in enumerate(cx.centre):
        i = next(j for j in range(4) if c[j] % 2 == 0)
        blk = tuple(((x - 1) // 2) // 4 for j, x in enumerate(c) if j != i)
        out.setdefault((i, c[i], blk), []).append(k)
    return out


def construct(cx, sides, fill, directors):
    """one tiling: cube q gets filling directors[q] in its own frame (the axes of its cells, which are the same throughout a facet)"""
    index = {c: k for k, c in enumerate(cx.centre)}
    cubes = cubes_of(cx, sides)
    tiling = []
    for q, (key, cells) in enumerate(sorted(cubes.items())):
        i, lev, blk = key
        ax = cx.axes[cells[0]]
        others = [j for j in range(4) if j != i]
        # doubled lower corner of the cube in R^4
        base = [0] * 4
        base[i] = lev
        for j, b in zip(others, blk):
            base[j] = 8 * b
        # the cube's own frame: its axes, each pointing into the cube from the corner chosen so that the frame is ax (proper)
        corner = list(base)
        for a in ax:
            j = a.index(1) if 1 in a else a.index(-1)
            if sum(a) < 0:
                corner[j] += 8
        for ch in fill[directors[q]]:
            cells_k = []
            for p in ch:                          # canonical cell (lower corner) in [1, 5)^3: centre at 2(p - 1) + 1 along each axis
                v = list(corner)
                for a, x in zip(ax, p):
                    for j in range(4):
                        v[j] += a[j] * (2 * (x - 1) + 1)
                cells_k.append(index[tuple(v)])
            tiling.append(tuple(cells_k))
    return tiling


def unfold_chair(cx, key, anchor, frame, at):
    """positions of a chair's cells in a chart: anchor cell at `at` with chart axes `frame` (ambient vectors), walking across faces with
    transport; returns the pose (A, t) or None"""
    mine = set(key)
    pos, fr = {anchor: at}, {anchor: frame}
    q = [anchor]
    while q:
        c = q.pop()
        F = fr[c]
        for k in range(3):
            for sg in (1, -1):
                d = T.vscale(sg, F[k])
                st = cx.step(c, d)
                if not st or st[0] not in mine or st[0] in pos:
                    continue
                j, nB = st
                pos[j] = tuple(pos[c][m] + (sg if m == k else 0) for m in range(3))
                fr[j] = tuple(cx.transport(v, d, nB) for v in F)
                q.append(j)
    cells = [pos[c] for c in key]
    for A in C.ROT24:
        t = T.vsub(cells[0], C.cell_image(A, (0, 0, 0), C.CELLS[0]))
        if C.pose_cells(A, t) == cells:
            return A, t
    return None


def face_check(cx, tiling, geo, H=None):
    """every face shared by two chairs: both chairs unfolded into the chart of one of its cells, c44core.fits; with H, also the number of faces
    whose contact class is outside the hierarchy"""
    owner = {c: i for i, k in enumerate(tiling) for c in k}
    faces = bad = ndef = 0
    for i, key in enumerate(tiling):
        for c in key:
            F = cx.axes[c]
            for k in range(3):
                for sg in (1, -1):
                    d = T.vscale(sg, F[k])
                    st = cx.step(c, d)
                    if not st or st[0] not in owner:
                        continue
                    j = owner[st[0]]
                    if (j, st[0]) < (i, c):
                        continue
                    nB = st[1]
                    Pi = unfold_chair(cx, key, c, F, (0, 0, 0))
                    Pj = unfold_chair(cx, tiling[j], st[0], tuple(cx.transport(v, d, nB) for v in F),
                                      tuple(sg if m == k else 0 for m in range(3)))
                    if j == i and Pi == Pj:
                        continue
                    faces += 1
                    nonov, nsh, ok = geo.fits(Pi, Pj)
                    bad += not (nsh > 0 and ok)
                    if H is not None:
                        rel, inv = C.compose(C.inverse(Pi), Pj), C.compose(C.inverse(Pj), Pi)
                        ndef += min(rel, inv) not in H
    return faces, bad, ndef


def face_law(cx, sides, directors):
    """S6's law with directors carried across faces: faces between different cubes whose directors (as ambient lines) agree and are
    perpendicular to the face"""
    cubes = cubes_of(cx, sides)
    cube_of = {c: q for q, (k, cells) in enumerate(sorted(cubes.items())) for c in cells}
    n = 0
    for c in range(len(cx.centre)):
        for a in [T.vscale(sg, v) for v in cx.axes[c] for sg in (1, -1)]:
            st = cx.step(c, a)
            if not st or cube_of[st[0]] == cube_of[c] or st[0] < c:     # each face once
                continue
            j, nB = st
            qa, qb = cube_of[c], cube_of[j]
            da = cx.axes[c][directors[qa]]
            db = cx.transport(cx.axes[j][directors[qb]], nB, a)      # B's director carried into A's chart
            same = da == db or da == T.vneg(db)
            perp = T.dot(da, a) == 0
            n += same and perp
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests-only", action="store_true")
    a = ap.parse_args()
    geo = C.Geometry(T.SOLID)
    fill = R.canonical_fillings(geo)
    H = R.hierarchy_contacts(3)
    rot = G.rotation_trits(fill)
    out = {}
    random.seed(1)
    b, tot = orientation_flips(T.tesseract_complex(2))
    assert b == 0
    out["C1"] = dict(faces_flipping_orientation=b, directed_faces=tot)
    print("C1: boundary of the 4-cube (n = 2): %d of %d directed faces flip the orientation" % (b, tot))

    cx, sides = box_boundary_with_vertex_holes((1, 1, 1, 1))
    t0 = time.time()
    r = T.solve(cx, geo, count=0 if a.tests_only else 7000)
    print("C2: %s: %d cells, decorated tiling: %s%s (%.0f s)" % (cx.name, len(cx.centre), r["sat"],
          "" if a.tests_only else ", %d tilings" % r["solutions"], time.time() - t0), flush=True)
    assert r["sat"] and (a.tests_only or r["solutions"] == 3 ** 8)
    out["C2"] = dict(cells=len(cx.centre), sat=r["sat"], tilings=r["solutions"])
    # the SAT tiling is one of the constructed ones: read its directors (rotations in each cube's own frame) and rebuild it
    cubes = sorted(cubes_of(cx, sides).items())
    cube_of = {c: q for q, (k, cells) in enumerate(cubes) for c in cells}
    sol = [tuple(k) for k in r["solution"]]
    dirs = [None] * len(cubes)
    for k in sol:
        P = unfold_chair(cx, k, k[0], cx.axes[k[0]], (0, 0, 0))
        q = cube_of[k[0]]
        assert all(cube_of[c] == q for c in k), "a chair crosses a cube"
        t = rot[P[0]]
        assert dirs[q] in (None, t)
        dirs[q] = t
    same = set(construct(cx, sides, fill, dirs)) == set(sol)
    print("C2: the SAT tiling has no chair crossing a cube, one director per cube %s, and is the constructed tiling for them: %s" % (dirs, same))
    assert same
    out["C2"]["sat_tiling_is_constructed"] = same

    # C3: construction + independent check on two complexes, with a bare control; C4: the face law
    out["C3"] = {}
    for units, nsamp in (((1, 1, 1, 1), 3 if a.tests_only else 20), ((2, 1, 1, 1), 2 if a.tests_only else 10)):
        cx, sides = box_boundary_with_vertex_holes(units)
        nq = len(cubes_of(cx, sides))
        bad_all = faces_all = 0
        law_ok = True
        for _ in range(nsamp):
            dirs = [random.randrange(3) for _ in range(nq)]
            til = construct(cx, sides, fill, dirs)
            assert sorted(c for k in til for c in k) == list(range(len(cx.centre)))
            faces, bad, ndef = face_check(cx, til, geo, H)
            faces_all += faces
            bad_all += bad
            law = face_law(cx, sides, dirs)
            law_ok &= law == ndef
        assert bad_all == 0 and law_ok
        # bare control: the SAT tiling of bare chairs, re-checked with the decorations
        rb = T.solve(cx, geo, rules=False)
        fb, bb, _ = face_check(cx, [tuple(k) for k in rb["solution"]], geo)
        assert bb > 0
        out["C3"][cx.name] = dict(cubes=nq, cells=len(cx.centre), samples=nsamp, faces_checked=faces_all, failing=bad_all, face_law_exact=law_ok,
                                  bare_control_failing=(bb, fb))
        print("C3/C4: %s: %d cubes; %d random director choices constructed, %d shared faces re-checked on unfolded charts, %d failing; face law "
              "(directors carried across faces) = N_def on every one: %s; a bare tiling fails on %d of %d faces" % (
                  cx.name, nq, nsamp, faces_all, bad_all, law_ok, bb, fb), flush=True)
    if a.tests_only:
        print("all tests passed")
        return
    json.dump(out, open(os.path.join(HERE, "results_cubecx.json"), "w"), indent=1, default=str)
    print("-> results_cubecx.json")


if __name__ == "__main__":
    main()
