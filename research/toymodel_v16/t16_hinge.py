#!/usr/bin/env python3
"""
toymodel_v16, Phase 8 of PLAN_2PLUS1_GRAVITY.md: can the 3D einstein Chair44 carry curvature on a hinge?

In a piecewise-flat 3-space the curvature sits on edges (Regge).  In a cube complex an edge with k cubes around it is a hinge of deficit (4 - k) 90 degrees:
k = 4 is flat, k = 3 positive curvature, k = 5, 6, 8 negative.  The 2D analogue is v13 S7: hats cover the kites around a cone point of 480 and 540 degrees,
never around an odd one, and an open tile of n kites carries a two-state ring.  Here the same question for Chair44 (Tsiokos, arXiv:2609.19214).

The space.  k wedges, each a quadrant x, y >= 0 of unit cubes, 0 <= z < H, glued cyclically about the z-axis: the cell (w, x, -1, z) of wedge w is the cell
(w-1, 0, x, z), and (w, -1, y, z) is (w+1, y, 0, z).  A chart about wedge c is flat: wedge c is the first quadrant, c+1 the second, c-1 the fourth; the
third quadrant is absent unless k = 4.  A chair (2x2x2 minus a corner, 24 proper rotations) is placed in a chart; it can never reach the third quadrant
(its bounding cube would need a cell there), so every chair lies in at most two wedges, and every placement is a flat placement.

The rule.  The decorated solid has 8 pyramids (bumps and dents) on each of its 24 exposed unit panels; two chairs fit iff their apexes coincide on every
unit face they share (this is the test that turns 2388 candidate contacts into the 44-contact atlas, chair44_independent/c44core.py `fits`).  The test is
face-local, so it is encoded per face: a placement that exposes face f with apex set s forces the variable y(f, s), and each face takes at most one s.
Apexes are carried to a common frame by the rotations of the wedges along the path between them, never around the axis (where the frames would differ
by the holonomy R^k).

Two variants:  `edge`    every cell is covered: the curvature is on the edge alone;
               `column`  the k cells along the edge are left open in every layer (the 3D analogue of the open hole of the 2D register).
SAT question: can every cell with max(x, y) < R - margin and margin <= z < H - margin be covered exactly once, the rest of the region at most once, by
chairs that fit?  (A local question, as v13 S7's covers of radius 10 were.)

Needs the brentharts/spectre repository for the solid (SPECTRE_DIR, default ../../../spectre) and python-sat.
Run:  python3 t16_hinge.py [--R 5 --H 6 --margin 1]          all k in 3..8, both variants; writes results_hinge.json
      python3 t16_hinge.py --tests-only                      k = 4 must be satisfiable in both variants (flat baseline)
"""
from __future__ import annotations

import argparse
import itertools
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SPECTRE = os.environ.get("SPECTRE_DIR", os.path.join(HERE, "..", "..", "..", "spectre"))
sys.path.insert(0, os.path.join(SPECTRE, "chair44_independent"))
import c44core as C  # noqa: E402

SOLID = os.path.join(SPECTRE, "chair44_data", "r44_solid.json")


def rot(m, p):
    """R^m about the z-axis, R(x, y, z) = (-y, x, z)."""
    x, y, z = p
    for _ in range(m % 4):
        x, y = -y, x
    return (x, y, z)


def rot_cell(m, c):
    """the cell (min corner) that the cell with min corner c goes to under R^m"""
    cx, cy, cz = rot(m, (2 * c[0] + 1, 2 * c[1] + 1, 0))
    return ((cx - 1) // 2, (cy - 1) // 2, c[2])


class Hinge:
    def __init__(self, k, R, H, margin, variant):
        self.k, self.R, self.H, self.margin, self.variant = k, R, H, margin, variant
        self.cells = [(w, x, y, z) for w in range(k) for x in range(R) for y in range(R) for z in range(H)
                      if not (variant == "column" and x == 0 and y == 0)]
        self.cellset = set(self.cells)

    def from_chart(self, c, p):
        """chart-c cell p = (x, y, z) -> (complex cell, offset m of its wedge) or None"""
        x, y, z = p
        if x >= 0 and y >= 0:
            cell, m = ((c) % self.k, x, y, z), 0
        elif x < 0 and y >= 0:                       # second quadrant: wedge c+1, R maps its first quadrant here
            a, b, _ = rot_cell(-1, p)
            cell, m = ((c + 1) % self.k, a, b, z), 1
        elif x >= 0 and y < 0:                       # fourth quadrant: wedge c-1
            a, b, _ = rot_cell(1, p)
            cell, m = ((c - 1) % self.k, a, b, z), -1
        else:
            return None
        return (cell, m) if cell in self.cellset else None

    def neighbour(self, cell, d):
        """neighbour of a complex cell in direction d (in its own wedge frame): (cell, extra rotation offset)"""
        w, x, y, z = cell
        x2, y2, z2 = x + d[0], y + d[1], z + d[2]
        if x2 >= 0 and y2 >= 0:
            return (w, x2, y2, z2), 0
        if y2 == -1 and x2 >= 0:
            return ((w - 1) % self.k, 0, x2, z2), -1
        if x2 == -1 and y2 >= 0:
            return ((w + 1) % self.k, y2, 0, z2), 1
        return None, 0

    def inner(self, cell):
        w, x, y, z = cell
        m = self.margin
        return max(x, y) < self.R - m and m <= z < self.H - m


def placements(hg, geo):
    """all chair placements in the region: dict key (complex cells in chair-cell order) -> (chart, A, t)"""
    out = {}
    R, H = hg.R, hg.H
    for c in range(hg.k):
        for A in C.ROT24:
            for t in itertools.product(range(-R - 2, R + 2), range(-R - 2, R + 2), range(-2, H + 2)):
                loc = C.pose_cells(A, t)
                img = [hg.from_chart(c, p) for p in loc]
                if any(i is None for i in img):
                    continue
                key = tuple(i[0] for i in img)
                if len(set(key)) == 7 and key not in out:
                    out[key] = (c, A, t, tuple(i[1] for i in img))
    return out


DIRS = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]


def exposed(hg, geo, key, pl):
    """[(face, signature)] for the exposed faces of a placement whose other side is a cell of the region"""
    c, A, t, offs = pl
    loc = C.pose_cells(A, t)
    mine = set(key)
    ap = geo.apexes(A, t)                            # chart-c face key (axis, min corner of the face square) -> apex set
    out = []
    for L, cell, m in zip(loc, key, offs):
        for dchart in DIRS:
            nl = tuple(L[i] + dchart[i] for i in range(3))
            ax = [i for i in range(3) if dchart[i]][0]
            fmin = list(L)
            if dchart[ax] > 0:
                fmin[ax] += 1
            pts = ap.get((ax, tuple(fmin)))
            dw = rot(-m, dchart)                     # the direction in the wedge frame of the cell
            nb, dm = hg.neighbour(cell, dw)
            if nb is None or nb in mine or nb not in hg.cellset:
                continue
            assert pts is not None, "an exposed panel must carry pyramids"
            u0 = min(cell, nb)
            m0 = m if u0 == cell else m + dm         # path offset from chart c to the wedge of u0
            sig = frozenset(rot(-m0, p) for p in pts)
            out.append((frozenset((cell, nb)), sig))
    return out


def solve(k, R, H, margin, variant, geo, verbose=False, rules=True, count_sleeves=0):
    from pysat.card import CardEnc, EncType
    from pysat.formula import IDPool
    import pysat.solvers as S
    t0 = time.time()
    hg = Hinge(k, R, H, margin, variant)
    P = placements(hg, geo)
    keys = list(P)
    pool = IDPool()
    xv = {i: pool.id(("x", i)) for i in range(len(keys))}
    clauses = []
    cover = {c: [] for c in hg.cells}
    for i, key in enumerate(keys):
        for c in key:
            cover[c].append(xv[i])
    n_inner = 0
    for c, lits in cover.items():
        if hg.inner(c):
            n_inner += 1
            if not lits:
                return dict(k=k, variant=variant, sat=False, reason=f"no placement covers {c}", placements=len(keys))
            clauses.append(lits)
        if len(lits) > 1:
            clauses += CardEnc.atmost(lits, 1, vpool=pool, encoding=EncType.seqcounter).clauses
    faces = {}
    for i, key in enumerate(keys):
        for f, sig in exposed(hg, geo, key, P[key]):
            faces.setdefault(f, {}).setdefault(sig, []).append(xv[i])
    for f, sigs in faces.items():
        if len(sigs) < 2 or not rules:
            continue
        ys = []
        for sig, lits in sigs.items():
            y = pool.id(("y", f, sig))
            ys.append(y)
            for x in lits:
                clauses.append([-x, y])
        clauses += CardEnc.atmost(ys, 1, vpool=pool, encoding=EncType.seqcounter).clauses
    s = S.Cadical153(bootstrap_with=clauses)
    sat = s.solve()
    sleeves = None
    if count_sleeves and sat:                         # distinct sets of chairs on the cells next to the axis, by blocking clauses
        axis = [i for i, key in enumerate(keys) if any(c[1] == 0 and c[2] == 0 for c in key)]
        sleeves = 0
        first = s.get_model()
        while sleeves < count_sleeves and s.solve():
            model = set(v for v in s.get_model() if v > 0)
            on = [xv[i] for i in axis if xv[i] in model]
            sleeves += 1
            s.add_clause([-v for v in on])
        s.delete()
        s = S.Cadical153(bootstrap_with=clauses)
        s.solve()
    used = []
    if sat:
        model = set(v for v in s.get_model() if v > 0)
        used = [keys[i] for i in range(len(keys)) if xv[i] in model]
    s.delete()
    r = dict(k=k, variant=variant, deficit_deg=(4 - k) * 90, R=R, H=H, margin=margin, cells=len(hg.cells), inner_cells=n_inner,
             placements=len(keys), sat=bool(sat), chairs=len(used), seconds=round(time.time() - t0, 1), sleeves=sleeves)
    if sat:
        r["chairs_touching_axis"] = sum(1 for key in used if any(c[1] == 0 and c[2] == 0 for c in key))
        r["wedges_per_chair"] = sorted({len({c[0] for c in key}) for key in used})
        r["solution"] = [[list(c) for c in key] for key in used]
    if verbose:
        print({k_: v for k_, v in r.items() if k_ != "solution"}, flush=True)
    return r


def to_chart(hg, c, cell):
    """complex cell -> chart-c cell, or None if the wedge is not within one step of c"""
    w, a, b, z = cell
    for m in (0, 1, -1):
        if (c + m) % hg.k == w:
            return rot_cell(m, (a, b, z))
    return None


def pose_in_chart(hg, c, key):
    loc = [to_chart(hg, c, cell) for cell in key]
    if any(p is None for p in loc) or any(p[0] < 0 and p[1] < 0 for p in loc):
        return None
    for A in C.ROT24:
        base = C.cell_image(A, (0, 0, 0), C.CELLS[0])
        t = tuple(loc[0][i] - base[i] for i in range(3))
        if C.pose_cells(A, t) == loc:
            return (A, t)
    return None


ROTZ = {n: tuple(tuple(int(v) for v in row) for row in
               (((1, 0, 0), (0, 1, 0), (0, 0, 1)), ((0, -1, 0), (1, 0, 0), (0, 0, 1)), ((-1, 0, 0), (0, -1, 0), (0, 0, 1)),
                ((0, 1, 0), (-1, 0, 0), (0, 0, 1)))[n % 4]) for n in range(4)}


def check_solution(r, geo):
    """Independent re-check of a solution, face by face: chairs disjoint, inner cells covered, and on every unit face shared by two chairs the
    pyramids of c44core.Geometry.apexes coincide, after the second chair's pose is carried into the first chair's chart by the rotation of the
    path through that face (pose composition, not the point rotation of the encoding).  Chairs touching on both sides of the axis are checked
    face by face, which is the only meaning a contact has when the frames differ by the holonomy.  Returns (faces checked, faces failing)."""
    hg = Hinge(r["k"], r["R"], r["H"], r["margin"], r["variant"])
    geo_cache = {}
    P = {}
    chairs = [tuple(tuple(c) for c in key) for key in r["solution"]]
    owner = {}
    for i, key in enumerate(chairs):
        for c in key:
            assert c not in owner, "overlap"
            owner[c] = i
    assert all(c in owner for c in hg.cells if hg.inner(c)), "inner cell uncovered"
    home = {}
    for i, key in enumerate(chairs):
        for c in range(hg.k):
            pose = pose_in_chart(hg, c, key)
            if pose:
                offs = {}
                for cell in key:
                    w = cell[0]
                    offs[cell] = next(m for m in (0, 1, -1) if (c + m) % hg.k == w)
                home[i] = (c, pose, offs)
                break
    checked = bad = 0
    for i, key in enumerate(chairs):
        ci, (Ai, ti), offi = home[i]
        api = geo.apexes(Ai, ti)
        for cell in key:
            for d in DIRS:
                nb, dm = hg.neighbour(cell, d)
                j = owner.get(nb)
                if j is None or j <= i:
                    continue
                cj, (Aj, tj), offj = home[j]
                n = offi[cell] + dm - offj[nb]                  # chart cj -> chart ci along the path through this face
                Rn = ROTZ[n % 4]
                A2 = C.mul(Rn, Aj)
                t2 = C.app(Rn, tj)
                apj = geo.apexes(A2, t2)
                dch = rot(offi[cell], d)                         # the face in chart ci
                L = rot_cell(offi[cell], cell[1:])
                ax = [q for q in range(3) if dch[q]][0]
                fmin = list(L)
                if dch[ax] > 0:
                    fmin[ax] += 1
                fk = (ax, tuple(fmin))
                checked += 1
                bad += not (fk in api and fk in apj and api[fk] == apj[fk])
    return checked, bad


def run_tests(geo):
    for variant in ("edge", "column"):
        r = solve(4, 4, 4, 1, variant, geo)
        assert r["sat"], r
        n, bad = check_solution(r, geo)
        assert n > 0 and bad == 0, (variant, n, bad)
    r = solve(4, 4, 4, 1, "edge", geo, rules=False)              # negative control: bare chairs, pyramids ignored
    n0, bad0 = check_solution(r, geo)
    assert bad0 > 0, "the checker must catch contacts that ignore the pyramids"
    print("negative control: with the pyramid rule off, %d of %d shared faces fail the check" % (bad0, n0))
    print("flat baseline: k = 4 is satisfiable for both variants (R = 4, H = 4), and every shared face of the solutions passes the pyramid test of c44core")
    print("all tests passed")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests-only", action="store_true")
    ap.add_argument("--R", type=int, default=5)
    ap.add_argument("--H", type=int, default=6)
    ap.add_argument("--margin", type=int, default=1)
    ap.add_argument("--ks", type=str, default="3,4,5,6,8")
    a = ap.parse_args()
    geo = C.Geometry(SOLID)
    if a.tests_only:
        run_tests(geo)
        return
    out = []
    for variant in ("edge", "column"):
        for k in [int(x) for x in a.ks.split(",")]:
            r = solve(k, a.R, a.H, a.margin, variant, geo, verbose=True)
            if r["sat"]:
                r["pairs_checked"], r["pairs_failing"] = check_solution(r, geo)
                print("   independent check: %d shared faces, %d failing" % (r["pairs_checked"], r["pairs_failing"]), flush=True)
            out.append(r)
    json.dump(out, open(os.path.join(HERE, "results_hinge.json"), "w"), indent=1)
    print("-> results_hinge.json")


if __name__ == "__main__":
    main()
