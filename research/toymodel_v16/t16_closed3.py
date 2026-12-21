#!/usr/bin/env python3
"""
toymodel_v16, Phase 9 of PLAN_2PLUS1_GRAVITY.md: the 3D einstein Chair44 on closed cube complexes.

S3 showed that the decorated chair covers a bare hinge of any degree tested, but that a finite neighbourhood does not force a register.  The 2D register
appears on closed surfaces, where nothing is left for the boundary to absorb.  This script asks the same of closed 3-manifolds: subdivide every cube of a
closed cube complex into n^3 unit cells and ask for chair tilings in which the pyramids coincide on every shared unit face.

The engine is general.  A complex is a list of unit cells, each given by its doubled centre (integers) in R^3 or R^4 and its three spanning axes.  Two
cells are neighbours when they have a face centre in common; crossing a face carries directions by the face normals (a tangent direction is kept, the
outward normal of one cell becomes the inward normal of the other), which is the parallel transport of the piecewise-flat metric.  A chair is placed
wherever its 2x2x2 box unfolds without ambiguity from an anchor cell around its missing corner (24 proper rotations).  Pyramids are compared face by
face in absolute in-face coordinates plus the signed offset across the face, oriented from the lower to the higher cell, so no global frame is used.

Complexes:
  box      an open flat box of side m with a margin (local cover; must be satisfiable, like S3 at k = 4);
  torus    the flat 3-torus of side n (closed): **must be unsatisfiable** for every n, since a tiling of T^3 lifts to a periodic tiling of R^3 and the
           decorated Chair44 has none (Tsiokos's registration theorem plus the aperiodicity of atlas tilings).  This is the test of the engine;
  tesseract the boundary of the 4-cube, a cube complex of S^3 with 8 cubes, 24 squares, 32 edges of degree 3 (deficit +90 each) and 16 vertices,
           each cube cut into n^3 unit cells.

Needs the spectre repository (SPECTRE_DIR) and python-sat.
Run:  python3 t16_closed3.py --tests-only        about 1.5 minutes: box, tori, the register on 4Z^3, the tesseract with open vertices
      python3 t16_closed3.py                     also the six smallest 4-box boundaries and the 4-block register (about 25 minutes); results_closed3.json
      python3 t16_closed3.py --large             also the tesseract boundary n = 7 (2744 cells; not finished in 30 minutes here)
"""
from __future__ import annotations

import argparse
import itertools
import json
import os
import sys
import time
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
SPECTRE = os.environ.get("SPECTRE_DIR", os.path.join(HERE, "..", "..", "..", "spectre"))
sys.path.insert(0, os.path.join(SPECTRE, "chair44_independent"))
import c44core as C  # noqa: E402

SOLID = os.path.join(SPECTRE, "chair44_data", "r44_solid.json")
S = C.S


def vadd(a, b): return tuple(x + y for x, y in zip(a, b))
def vsub(a, b): return tuple(x - y for x, y in zip(a, b))
def vscale(k, a): return tuple(k * x for x in a)
def vneg(a): return tuple(-x for x in a)
def dot(a, b): return sum(x * y for x, y in zip(a, b))


class Complex:
    """cells: list of (doubled centre, axes) with axes three unit vectors of the ambient space.  period: None, or the doubled side of a torus."""

    def __init__(self, cells, period=None, name=""):
        self.name, self.period = name, period
        self.centre = [c for c, _ in cells]
        self.axes = [a for _, a in cells]
        self.dim = len(cells[0][0])
        self.faces = {}                          # doubled face centre -> list of (cell, outward normal)
        for i, (c, ax) in enumerate(cells):
            for a in ax:
                for sg in (1, -1):
                    n = vscale(sg, a)
                    self.faces.setdefault(self.red(vadd(c, n)), []).append((i, n))
        assert all(len(v) <= 2 for v in self.faces.values())

    def red(self, p):
        """reduce a doubled point modulo the period lattice: a box (tuple of doubled sides) or an upper-triangular HNF basis (columns, doubled)"""
        if self.period is None:
            return p
        if isinstance(self.period[0], tuple):
            return hnf_reduce(p, self.period)
        return tuple(x % q for x, q in zip(p, self.period))

    def step(self, i, d):
        """neighbour of cell i across the face in direction d (an outward normal): (cell, its outward normal at that face) or None"""
        f = self.faces[self.red(vadd(self.centre[i], d))]
        for j, n in f:
            if j != i or n != d:
                if not (j == i and n == d):
                    return j, n
        return None

    def transport(self, v, nA, nB):
        """carry a direction of cell A across the face with A-normal nA and B-normal nB"""
        if v == nA:
            return vneg(nB)
        if v == vneg(nA):
            return nB
        return v


def hnf_reduce(p, B):
    """B = (col1, col2, col3) of an upper-triangular basis [[a, b, c], [0, d, e], [0, 0, f]]; reduce p to 0 <= z < f, 0 <= y < d, 0 <= x < a"""
    x, y, z = p
    (a, _, _), (b, d, _), (c, e, f) = B
    k = z // f; x, y, z = x - k * c, y - k * e, z - k * f
    k = y // d; x, y = x - k * b, y - k * d
    return (x % a, y, z)


def lattice_torus(H):
    """R^3 / L with L the columns of the upper-triangular integer matrix H = ((a, b, c), (0, d, e), (0, 0, f)); a*d*f cells"""
    (a, b, c), (_, d, e), (_, _, f) = H
    B = ((2 * a, 0, 0), (2 * b, 2 * d, 0), (2 * c, 2 * e, 2 * f))
    cells = [((2 * x + 1, 2 * y + 1, 2 * z + 1), ((1, 0, 0), (0, 1, 0), (0, 0, 1))) for x in range(a) for y in range(d) for z in range(f)]
    return Complex(cells, B, "torus HNF %s" % (H,))


def torus_with_columns(sides, columns):
    """the 3-torus of the given sides with open 2x2 columns along z: `columns` lists (x, y) of the lower corner of each column (cells x, x+1 by
    y, y+1, every z).  The column is the k = 4 hinge of S3 with its four cells left open, the 3D analogue of the open tile of the 2D register."""
    a, b, h = sides
    hole = {((x + dx) % a, (y + dy) % b) for x, y in columns for dx in (0, 1) for dy in (0, 1)}
    cells = [((2 * x + 1, 2 * y + 1, 2 * z + 1), ((1, 0, 0), (0, 1, 0), (0, 0, 1)))
             for x in range(a) for y in range(b) for z in range(h) if (x, y) not in hole]
    return Complex(cells, (2 * a, 2 * b, 2 * h), "3-torus %dx%dx%d with %d open column(s)" % (a, b, h, len(columns)))


def torus_with_blocks(sides, blocks):
    """the 3-torus of the given sides with open 2x2x2 blocks, each given by its lower corner"""
    hole = {tuple((b[i] + d[i]) % sides[i] for i in range(3)) for b in blocks for d in itertools.product((0, 1), repeat=3)}
    cells = [(tuple(2 * x + 1 for x in p), ((1, 0, 0), (0, 1, 0), (0, 0, 1))) for p in itertools.product(*[range(n) for n in sides]) if p not in hole]
    return Complex(cells, tuple(2 * n for n in sides), "3-torus %s with %d open 2x2x2 block(s)" % ("x".join(map(str, sides)), len(blocks)))


def tesseract_with_vertex_holes(n):
    """the boundary of [0, n]^4 with every cell that touches one of the 16 vertices left open: 4 cells per vertex (one in each facet at that vertex),
    where a flat vertex has 8.  The curved analogue of the 2x2x2 holes of `torus_with_blocks`."""
    full = tesseract_complex(n)
    keep = []
    for c, ax in zip(full.centre, full.axes):
        corner = all(x in (1, 2 * n - 1, 0, 2 * n) for x in c)       # every coordinate at the first or last unit of its range (or the facet level)
        if not corner:
            keep.append((c, ax))
    return Complex(keep, None, "tesseract boundary %d with its 16 vertices open" % n)


class DoubleCover(Complex):
    """Two sheets of the flat torus of the given sides, glued crosswise along the slit y = y0 (the plane between cells y0-1 and y0) for
    x0 <= x < x1: crossing the slit changes the sheet.  The z-lines through (x0, y0) and (x1, y0) become hinges of degree 8 (deficit -360 degrees),
    the branch lines.  `open_points` are lattice points (corner coordinates) whose touching cells are left open in both sheets.  branched=False
    glues the slit straight (two separate flat tori): the control."""

    def __init__(self, sides, x0, x1, y0, open_points=(), branched=True):
        self.sides, self.x0, self.x1, self.y0, self.branched = sides, x0, x1, y0, branched
        a, b, h = sides
        hole = set()
        for (px, py, pz) in open_points:
            for dx, dy, dz in itertools.product((-1, 0), repeat=3):
                hole.add(((px + dx) % a, (py + dy) % b, (pz + dz) % h))
        self.pos = [(sh, x, y, z) for sh in (0, 1) for x in range(a) for y in range(b) for z in range(h) if (x, y, z) not in hole]
        self.index = {p: i for i, p in enumerate(self.pos)}
        self.centre = [(2 * x + 1, 2 * y + 1, 2 * z + 1) for _, x, y, z in self.pos]
        self.axes = [((1, 0, 0), (0, 1, 0), (0, 0, 1))] * len(self.pos)
        self.dim, self.period = 3, tuple(2 * n for n in sides)
        self.name = "double cover of the %s torus, branch lines at x = %d, %d (y = %d)%s, %d open points" % (
            "x".join(map(str, sides)), x0, x1, y0, "" if branched else " [unbranched control]", len(open_points))

    def step(self, i, d):
        sh, x, y, z = self.pos[i]
        a, b, h = self.sides
        x2, y2, z2 = (x + d[0]) % a, (y + d[1]) % b, (z + d[2]) % h
        crossing = d[1] != 0 and self.x0 <= x < self.x1 and ((d[1] > 0 and y2 == self.y0) or (d[1] < 0 and y == self.y0))
        sh2 = 1 - sh if (crossing and self.branched) else sh
        j = self.index.get((sh2, x2, y2, z2))
        return None if j is None else (j, vneg(d))


def unfolded_pair_check(cx, r, geo):
    """Independent check on any complex whose chairs are flat: unfold each chair into R^3 by walking its own cells (from an anchor placed at a given
    point, steps of cx.step within the chair), and for every unit face shared by two chairs run c44core.Geometry.fits on the two unfolded poses,
    the second unfolded from the cell across the face at the neighbouring point.  Also counts the faces where the step changes the sheet of a
    DoubleCover (contacts across the branch cut).  Returns (faces, failing, faces across the cut)."""
    chairs = [tuple(k) for k in r["solution"]]
    owner = {c: i for i, k in enumerate(chairs) for c in k}
    dirs = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]

    def unfold(i, anchor, at):
        mine = set(chairs[i])
        pt = {anchor: at}
        q = [anchor]
        while q:
            c = q.pop()
            for d in dirs:
                st = cx.step(c, d)
                if st and st[0] in mine and st[0] not in pt:
                    pt[st[0]] = tuple(pt[c][k] + d[k] for k in range(3))
                    q.append(st[0])
        cells = [pt[c] for c in chairs[i]]
        for A in C.ROT24:
            t = vsub(cells[0], C.cell_image(A, (0, 0, 0), C.CELLS[0]))
            if C.pose_cells(A, t) == cells:
                return (A, t)
        return None

    faces = bad = cut = 0
    for i, key in enumerate(chairs):
        for c in key:
            for d in dirs:
                st = cx.step(c, d)
                if not st or st[0] not in owner or owner[st[0]] == i and unfold(i, c, (0, 0, 0)) == unfold(i, st[0], d):
                    continue
                j = owner[st[0]]
                if (j, st[0]) < (i, c):
                    continue
                Pi, Pj = unfold(i, c, (0, 0, 0)), unfold(j, st[0], d)
                faces += 1
                nonov, nsh, ok = geo.fits(Pi, Pj)
                bad += not (nsh > 0 and ok)
                if isinstance(cx, DoubleCover) and cx.pos[c][0] != cx.pos[st[0]][0]:
                    cut += 1
    return faces, bad, cut


def lifted_pair_check(cx, r, geo):
    """Independent check on a flat torus: for every unit face shared by two chairs, lift both chairs to R^3 next to that face (each chair's cells
    unwrapped from the face's cell) and run c44core.Geometry.fits on the two lifted poses.  Returns (faces, failing)."""
    per = [q // 2 for q in cx.period]
    pos_of = [tuple((x - 1) // 2 for x in c) for c in cx.centre]
    idx = {p: i for i, p in enumerate(pos_of)}
    chairs = [tuple(k) for k in r["solution"]]
    owner = {c: i for i, k in enumerate(chairs) for c in k}

    def lift(key, anchor_cell, anchor_pt):
        """unwrap the chair's cells around the lifted point anchor_pt of anchor_cell, then find its pose"""
        cells = []
        for c in key:
            p = pos_of[c]
            d = [p[j] - pos_of[anchor_cell][j] for j in range(3)]
            d = [x - per[j] * round(x / per[j]) for j, x in enumerate(d)]     # nearest image (the chair spans 2 cells)
            cells.append(tuple(anchor_pt[j] + d[j] for j in range(3)))
        for A in C.ROT24:
            base = C.cell_image(A, (0, 0, 0), C.CELLS[0])
            t = vsub(cells[0], base)
            if C.pose_cells(A, t) == cells:
                return (A, t)
        return None

    faces = bad = 0
    for i, key in enumerate(chairs):
        for c in key:
            for d in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)):
                p2 = tuple((pos_of[c][j] + d[j]) % per[j] for j in range(3))
                n = idx.get(p2)
                if n is None or owner.get(n) is None:
                    continue
                j = owner[n]
                Pi = lift(chairs[i], c, pos_of[c])
                Pj = lift(chairs[j], n, tuple(pos_of[c][q] + d[q] for q in range(3)))
                if j == i and Pi == Pj:
                    continue                                                    # a face inside the chair
                faces += 1
                nonov, nsh, ok = geo.fits(Pi, Pj)
                bad += not (nsh > 0 and ok)
    return faces, bad


def box_complex(m):
    cells = [(tuple(2 * x + 1 for x in p), ((1, 0, 0), (0, 1, 0), (0, 0, 1))) for p in itertools.product(range(m), repeat=3)]
    return Complex(cells, None, f"box {m}")


def torus_complex(sides):
    cells = [(tuple(2 * x + 1 for x in p), ((1, 0, 0), (0, 1, 0), (0, 0, 1))) for p in itertools.product(*[range(n) for n in sides])]
    return Complex(cells, tuple(2 * n for n in sides), "3-torus %dx%dx%d" % tuple(sides))


def tesseract_complex(n, sides=None):
    """boundary of the 4D box prod [0, sides_i] (default n^4): facets x_i = 0 and x_i = sides_i, cut into unit cubes.  A cube complex of S^3 whose
    32 box edges are hinges of degree 3 (deficit +90 degrees)."""
    sides = sides or (n, n, n, n)
    E = [tuple(int(j == i) for j in range(4)) for i in range(4)]
    cells = []
    for i in range(4):
        others = [j for j in range(4) if j != i]
        for side in (0, sides[i]):
            for p in itertools.product(*[range(sides[j]) for j in others]):
                c = [0] * 4
                c[i] = 2 * side
                for j, x in zip(others, p):
                    c[j] = 2 * x + 1
                ax = [E[j] for j in others]
                # orient every facet as the boundary of the 4-box: (outward normal, axes) a positive basis of R^4.  The outward normal of x_i = 0
                # is -e_i, of x_i = side +e_i, and det(e_i, e_others in order) = (-1)^i; flip two axes where the product is negative.  (Before
                # this fix half the facets carried the opposite orientation, so their "proper" placements were mirror chairs.)
                if (1 if side else -1) * (-1) ** i < 0:
                    ax[0], ax[1] = ax[1], ax[0]
                cells.append((tuple(c), tuple(ax)))
    return Complex(cells, None, "boundary of the 4-box %s" % "x".join(map(str, sides)))


def unfold_box(cx, anchor, frame, offset, missing):
    """Map the box positions [0,2)^3 minus `missing` to cells, starting at `anchor` at position `offset` with chart axes `frame` (three ambient
    vectors).  Returns {position: (cell, frame at that cell)} or None if a position is reached twice inconsistently or two positions share a cell."""
    pos = {offset: (anchor, frame)}
    q = deque([offset])
    while q:
        p = q.popleft()
        cell, F = pos[p]
        for i in range(3):
            for sg in (1, -1):
                p2 = tuple(p[j] + (sg if j == i else 0) for j in range(3))
                if not all(0 <= x < 2 for x in p2) or p2 == missing:
                    continue
                d = vscale(sg, F[i])
                st = cx.step(cell, d)
                if st is None:
                    if p2 in pos:
                        return None
                    continue
                j, nB = st
                F2 = tuple(cx.transport(v, d, nB) for v in F)
                if p2 in pos:
                    if pos[p2] != (j, F2):
                        return None
                else:
                    pos[p2] = (j, F2)
                    q.append(p2)
    if len(pos) != 7 or len({c for c, _ in pos.values()}) != 7:
        return None
    return pos


def placements(cx, geo):
    """{key: (chart positions -> (cell, frame), A, t)}; key = the cells in chair-cell order.  A chair in pose (A, t) in a chart of frame F is the
    chair in pose (I, t') in the chart of frame F A, so the identity pose and the 24 proper frames of every anchor cell give every placement."""
    out = {}
    A = C.I3
    t = (0, 0, 0)
    miss = (1, 1, 1)
    chair = C.pose_cells(A, t)
    for anchor in range(len(cx.centre)):
        for F in itertools.permutations(cx.axes[anchor]):
            for signs in itertools.product((1, -1), repeat=3):
                frame = tuple(vscale(s_, v) for s_, v in zip(signs, F))
                if not frame_is_proper(frame, cx.axes[anchor]):
                    continue
                pos = unfold_box(cx, anchor, frame, chair[0], miss)
                if pos is None:
                    continue
                key = tuple(pos[p][0] for p in chair)
                if key not in out:
                    out[key] = (pos, A, t)
    return out


def frame_is_proper(frame, axes):
    """a chart frame must have the orientation of the cell's own axes (the solid is chiral; only proper rotations are used)"""
    M = [[dot(f, a) for a in axes] for f in frame]
    return C.det(tuple(tuple(r) for r in M)) == 1


def exposed(cx, geo, key, pl):
    """[(face id, signature)]: for each face of the chair whose other side is a cell, the pyramid apexes in absolute in-face coordinates plus the
    signed offset across the face, oriented from the lower-numbered to the higher-numbered cell"""
    pos, A, t = pl
    ap = geo.apexes(A, t)
    mine = set(key)
    out = []
    for p, (cell, F) in pos.items():
        corner = vsub(vscale(S // 2, cx.centre[cell]), vscale(S // 2, tuple(sum(v[k] for v in F) for k in range(cx.dim))))   # chart-min corner, scaled
        for i in range(3):
            for sg in (1, -1):
                d = vscale(sg, F[i])
                st = cx.step(cell, d)
                if st is None:
                    continue
                nb, nB = st
                p2 = tuple(p[j] + (sg if j == i else 0) for j in range(3))
                if p2 in pos:                                      # interior to the chair's own box; a contact with its own cell elsewhere
                    continue                                       # (a periodic image) is an exposed face and is checked like any other
                fmin = list(p)
                if sg > 0:
                    fmin[i] += 1
                pts = ap.get((i, tuple(fmin)))
                assert pts is not None
                sig = []
                for X in pts:
                    q = vsub(X, vscale(S, p))                      # chart point relative to the chart-min corner of this cell, in [0, S]
                    level = S if sg > 0 else 0
                    s_off = (q[i] - level) * sg                    # > 0: the apex sticks into the neighbour
                    tang = corner
                    for j in range(3):
                        tang = vadd(tang, vscale(level if j == i else q[j], F[j]))
                    if cx.period is not None:
                        if isinstance(cx.period[0], tuple):
                            tang = hnf_reduce(tang, tuple(tuple(v * S // 2 for v in col) for col in cx.period))
                        else:
                            tang = tuple(x % (q * S // 2) for x, q in zip(tang, cx.period))
                    sig.append((tang, s_off if cell < nb else -s_off))
                # the face is named by its two sides, (cell, outward direction) each: two cells can share more than one face (on small tori,
                # or a cell and its mirror on the double of a polycube), and naming a face by its pair of cells would merge those faces
                out.append((frozenset(((cell, d), (nb, nB))), frozenset(sig)))
    return out


def solve(cx, geo, inner=None, rules=True, count=0):
    from pysat.card import CardEnc, EncType
    from pysat.formula import IDPool
    import pysat.solvers as Sv
    t0 = time.time()
    if inner is None and len(cx.centre) % 7:
        return dict(complex=cx.name, cells=len(cx.centre), placements=0, sat=False, reason="cell count not divisible by 7", seconds=0.0)
    P = placements(cx, geo)
    keys = list(P)
    pool = IDPool()
    xv = [pool.id(("x", i)) for i in range(len(keys))]
    cover = [[] for _ in cx.centre]
    for i, key in enumerate(keys):
        for c in key:
            cover[c].append(xv[i])
    clauses = []
    for c, lits in enumerate(cover):
        must = inner is None or inner(c)
        if must:
            if not lits:
                return dict(complex=cx.name, cells=len(cx.centre), placements=len(keys), sat=False, reason=f"cell {c} has no placement")
            clauses.append(lits)
        if len(lits) > 1:
            clauses += CardEnc.atmost(lits, 1, vpool=pool, encoding=EncType.seqcounter).clauses
    if rules:
        faces = {}
        for i, key in enumerate(keys):
            for f, sig in exposed(cx, geo, key, P[key]):
                faces.setdefault(f, {}).setdefault(sig, []).append(xv[i])
        for f, sigs in faces.items():
            if len(sigs) < 2:
                continue
            ys = []
            for sig, lits in sigs.items():
                y = pool.id(("y", f, sig))
                ys.append(y)
                clauses += [[-x, y] for x in lits]
            clauses += CardEnc.atmost(ys, 1, vpool=pool, encoding=EncType.seqcounter).clauses
    s = Sv.Cadical153(bootstrap_with=clauses)
    sat = s.solve()
    used, n_sol = [], None
    if sat:
        model = set(v for v in s.get_model() if v > 0)
        used = [keys[i] for i in range(len(keys)) if xv[i] in model]
        if count:
            n_sol = 0
            while n_sol < count and s.solve():
                model = set(v for v in s.get_model() if v > 0)
                n_sol += 1
                s.add_clause([-xv[i] for i in range(len(keys)) if xv[i] in model])
    s.delete()
    return dict(complex=cx.name, cells=len(cx.centre), placements=len(keys), sat=bool(sat), chairs=len(used),
                solutions=n_sol, seconds=round(time.time() - t0, 1), solution=[list(k) for k in used], poses={tuple(k): P[k][1:] for k in used})


def pairwise_check_flat(cx, r, geo):
    """Independent check for a flat open box: every pair of chairs of the solution with a common face passes c44core.Geometry.fits with
    their global poses (the box is one chart).  Returns (pairs, failing)."""
    poses = {}
    for key in r["solution"]:
        key = tuple(key)
        cells = [tuple((x - 1) // 2 for x in cx.centre[c]) for c in key]
        for A in C.ROT24:
            base = C.cell_image(A, (0, 0, 0), C.CELLS[0])
            t = vsub(cells[0], base)
            if C.pose_cells(A, t) == cells:
                poses[key] = (A, t)
                break
    keys = list(poses)
    owner = {c: k for k in keys for c in k}
    pairs = set()
    for k in keys:
        for c in k:
            for d in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)):
                st = cx.step(c, d)
                if st and st[0] in owner and owner[st[0]] != k:
                    pairs.add(frozenset((k, owner[st[0]])))
    bad = 0
    for pr in pairs:
        a, b = tuple(pr)
        nonov, nsh, ok = geo.fits(poses[a], poses[b])
        bad += not (nonov and nsh > 0 and ok)
    return len(pairs), bad


def run_tests(geo, verbose=True):
    m = 6
    cx = box_complex(m)
    inner = lambda c: all(3 <= x <= 2 * m - 3 for x in cx.centre[c])            # cells 1 .. m-2 on every axis
    r = solve(cx, geo, inner)
    assert r["sat"]
    n, bad = pairwise_check_flat(cx, r, geo)
    assert n > 0 and bad == 0, (n, bad)
    r0 = solve(cx, geo, inner, rules=False)
    n0, bad0 = pairwise_check_flat(cx, r0, geo)
    assert bad0 > 0
    if verbose:
        print("box %d: covered; %d touching pairs all pass c44core.fits; with the pyramid rule off %d of %d fail" % (m, n, bad0, n0))
    out = {"box": dict(sat=r["sat"], pairs=n, failing=bad, control_failing=bad0, control_pairs=n0)}
    # tori R^3 / L tiled by bare chairs (found by a search over Hermite normal forms of volume 7 and 14): the decorated chair must tile none
    for H in (((7, 2, 3), (0, 1, 0), (0, 0, 1)), ((7, 3, 5), (0, 1, 0), (0, 0, 1)), ((2, 0, 0), (0, 7, 2), (0, 0, 1)),
              ((7, 2, 0), (0, 1, 0), (0, 0, 2)), ((14, 2, 3), (0, 1, 0), (0, 0, 1)), ((7, 6, 1), (0, 2, 1), (0, 0, 1))):
        cx = lattice_torus(H)
        rb = solve(cx, geo, rules=False)
        rt = solve(cx, geo)
        assert rb["sat"], ("bare chairs should tile", H)
        assert not rt["sat"], ("a chair tiling of a 3-torus would be periodic", H)
        out["torus %s" % (H,)] = dict(cells=rt["cells"], bare_sat=rb["sat"], sat=rt["sat"])
    if verbose:
        print("6 tori R^3/L (volume 7 and 14) that bare chairs tile: the decorated chair tiles none of them")
    # the register: open 2x2x2 blocks on the lattice 4 Z^3 give exactly 3^(number of blocks) tilings; off that lattice none
    for sides, blocks, want in (((4, 4, 4), [(0, 0, 0)], 3), ((8, 4, 4), [(0, 0, 0), (4, 0, 0)], 9), ((12, 4, 4), [(0, 0, 0), (4, 0, 0), (8, 0, 0)], 27),
                                ((8, 4, 4), [(0, 0, 0), (4, 2, 2)], 0)):
        cx = torus_with_blocks(sides, blocks)
        r = solve(cx, geo, count=1000)
        got = r["solutions"] if r["sat"] else 0
        assert got == want, (sides, blocks, got)
        if got:
            nf, bad = lifted_pair_check(cx, r, geo)
            assert nf > 0 and bad == 0
        out[cx.name + (" offset" if want == 0 else "")] = dict(cells=r["cells"], tilings=got)
    if verbose:
        print("register: open 2x2x2 blocks on 4Z^3 give exactly 3, 9, 27 tilings for 1, 2, 3 blocks (every shared face passes the lifted check);"
              " blocks off that lattice give none")
    # curvature: a branched double cover of the 8x4x4 torus, two z-lines as hinges of degree 8 (deficit -360 degrees) through the open points
    for br in (False, True):
        cx = DoubleCover((8, 4, 4), 1, 5, 1, [(1, 1, 1), (5, 1, 1)], branched=br)
        r = solve(cx, geo, count=1000)
        nf, bad, cut = unfolded_pair_check(cx, r, geo)
        assert r["solutions"] == 81 and bad == 0 and (cut > 0) == br, (br, r["solutions"], bad, cut)
        out[cx.name] = dict(cells=r["cells"], tilings=r["solutions"], faces=nf, failing=bad, across_cut=cut)
    r0 = solve(cx, geo, rules=False)
    assert unfolded_pair_check(cx, r0, geo)[1] > 0
    if verbose:
        print("curved register: the branched double cover of 8x4x4 (two hinges of degree 8, 16-cell holes on them) has exactly 81 = 3^4 tilings,"
              " as its unbranched control; chairs meet across the cut, every face passes the unfolded check, which bare chairs fail")
    cx = tesseract_with_vertex_holes(4)
    rb, rt = solve(cx, geo, rules=False), solve(cx, geo)
    assert rb["sat"] and rt["sat"]
    out[cx.name] = dict(cells=rt["cells"], bare_sat=rb["sat"], sat=rt["sat"])
    if verbose:
        print("curved: the tesseract boundary (n = 4) with its 16 vertices open (448 cells, 32 hinges of degree 3) is tiled by the decorated chair"
              " (3^8 tilings: t16_cubecx.py; S4 reported none because of a facet-orientation bug, fixed in tesseract_complex)")
    if verbose:
        print("all tests passed")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests-only", action="store_true")
    ap.add_argument("--large", action="store_true", help="also the full tesseract boundary n = 7 (2744 cells; over 30 minutes, not finished here)")
    a = ap.parse_args()
    geo = C.Geometry(SOLID)
    out = run_tests(geo)
    if a.tests_only:
        return
    for sides in ((2, 2, 2, 4), (2, 2, 3, 8), (2, 2, 5, 5), (2, 3, 4, 5), (3, 3, 4, 4), (3, 3, 3, 6)):
        cx = tesseract_complex(None, sides)
        rb = solve(cx, geo, rules=False)
        rt = solve(cx, geo) if rb["sat"] else dict(sat=None)
        print("%s: %d cells; bare chairs: %s; decorated: %s" % (cx.name, rb["cells"], rb["sat"], rt["sat"]), flush=True)
        out[cx.name] = dict(cells=rb["cells"], bare_sat=rb["sat"], sat=rt["sat"])
    cx = torus_with_blocks((8, 8, 4), [(0, 0, 0), (4, 0, 0), (0, 4, 0), (4, 4, 0)])
    r = solve(cx, geo, count=1000)
    out[cx.name] = dict(cells=r["cells"], tilings=r["solutions"], lifted=lifted_pair_check(cx, r, geo))
    print(cx.name, out[cx.name], flush=True)
    if a.large:
        cx = tesseract_complex(7)
        rb = solve(cx, geo, rules=False)
        rt = solve(cx, geo, count=50) if rb["sat"] else dict(sat=None, solutions=None)
        out[cx.name] = dict(cells=rb["cells"], bare_sat=rb["sat"], sat=rt["sat"], solutions=rt.get("solutions"))
        print(cx.name, out[cx.name], flush=True)
    json.dump(out, open(os.path.join(HERE, "results_closed3.json"), "w"), indent=1, default=str)
    print("-> results_closed3.json")


if __name__ == "__main__":
    main()
