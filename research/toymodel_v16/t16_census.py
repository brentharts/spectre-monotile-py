#!/usr/bin/env python3
"""
toymodel_v16 S9: is the register exactly one director per cube on every closed cube complex?

S8 proved that for a closed oriented cube complex K, cut into 4x4x4 cells with the corner cells at its vertices open (K_4), filling every cube with
one of the three flat fillings is a tiling, so K_4 has at least 3^(cubes of K) tilings; equality was seen on every complex counted.  Equality
means that no tiling has a chair crossing between cubes or a cube filled otherwise.  That is one SAT question, which scales far beyond counting:

    is there a tiling in which some cube is in none of its three fillings?      UNSAT  <=>  exactly 3^(cubes) tilings.

Complexes:
  * boundaries of 4-boxes of a x b x c x d superchairs (3-spheres; edges of degree 3 on the box's 2-faces' edges, 4 elsewhere);
  * doubles of polycubes made of superchair cubes (two copies glued along their boundary by the identity, the second with the opposite
    orientation; 3-spheres): edges of degree 2 where the polycube is convex, 6 at its reflex edges (deficit -180 degrees, a degree no earlier
    complex had), 4 elsewhere;
  * flat 3-tori and the branched double cover of S6 (degree 8), as controls.
For each: the degrees of its edges (by walking round every edge of cells), the decorated SAT, the construction checked as a tiling by the
solver, and the exactness question.

Run:  python3 t16_census.py [--tests-only]          (needs t16_closed3.py, t16_trits.py, t16_regge.py, t16_cubecx.py and the spectre repository)
"""
from __future__ import annotations

import argparse
import collections
import itertools
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t16_closed3 as T  # noqa: E402
import t16_trits as R  # noqa: E402
import t16_regge as G  # noqa: E402
import t16_cubecx as X  # noqa: E402

C = T.C
E3 = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


class DoubledPolycube(T.Complex):
    """two copies of a polycube P of superchair cubes (unit cube Q = cells 4Q + [0, 4)^3), glued along the boundary of P by the identity; copy 1
    carries the opposite orientation.  The corner cells of every cube are open."""

    def __init__(self, cubes, name=None):
        self.P = set(map(tuple, cubes))
        self.pos = []
        for s in (0, 1):
            for Q in sorted(self.P):
                for r in itertools.product(range(4), repeat=3):
                    if all(x in (0, 3) for x in r):
                        continue
                    self.pos.append((s,) + tuple(4 * Q[k] + r[k] for k in range(3)))
        self.index = {p: i for i, p in enumerate(self.pos)}
        self.centre = [tuple(2 * x + 1 for x in p[1:]) for p in self.pos]
        self.frames = (E3, ((1, 0, 0), (0, 1, 0), (0, 0, -1)))
        self.axes = [self.frames[p[0]] for p in self.pos]
        self.dim, self.period = 3, None
        self.name = name or "double of a polycube of %d cubes" % len(self.P)

    def inside(self, p):
        return tuple(x // 4 for x in p) in self.P

    def step(self, i, d):
        s, *p = self.pos[i]
        q = tuple(p[k] + d[k] for k in range(3))
        if self.inside(q):
            j = self.index.get((s,) + q)
            return None if j is None else (j, T.vneg(d))
        j = self.index.get((1 - s,) + tuple(p))            # through the boundary of P into the other copy, the same cell
        return None if j is None else (j, d)

    def cubes(self):
        """cube -> (frame, the cell of the cube where every frame coordinate is lowest)"""
        out = []
        for s in (0, 1):
            F = self.frames[s]
            for Q in sorted(self.P):
                corner = [4 * Q[k] for k in range(3)]
                for a in F:
                    k = next(m for m in range(3) if a[m])
                    if a[k] < 0:
                        corner[k] += 3
                out.append(((s, Q), F, (s, tuple(corner))))
        return out

    def construct(self, fill, directors):
        tiling = []
        for (key, F, (s, corner)), t in zip(self.cubes(), directors):
            for ch in fill[t]:
                cells = []
                for p in ch:
                    v = list(corner)
                    for a, x in zip(F, p):
                        for k in range(3):
                            v[k] += a[k] * (x - 1)
                    cells.append(self.index[(s,) + tuple(v)])
                tiling.append(tuple(cells))
        return tiling


def edge_degrees(cx):
    """walk round every edge of cells: Counter of degree -> number of cell edges (each counted once)"""
    seen = set()
    out = collections.Counter()
    for c in range(len(cx.centre)):
        F = cx.axes[c]
        dirs = [T.vscale(sg, a) for a in F for sg in (1, -1)]
        for u, v in itertools.permutations(dirs, 2):
            if T.dot(u, v) != 0:
                continue
            state = (c, u, v)
            path = []
            ok = True
            while True:
                path.append(state)
                X0, uu, vv = state
                st = cx.step(X0, uu)
                if st is None:
                    ok = False
                    break
                Y, nB = st
                v2 = cx.transport(vv, uu, nB)
                state = (Y, v2, nB)
                if state == path[0] or len(path) > 64:
                    break
            if not ok or len(path) > 64:
                continue
            key = frozenset(path)
            if key in seen:
                continue
            seen.add(key)
            for X0, uu, vv in path:                      # the same edge, entered from its other side
                seen.add(frozenset((x, b, a) for x, a, b in path))
            out[len(path)] += 1
    return out


def build_sat(cx, geo):
    from pysat.card import CardEnc, EncType
    from pysat.formula import IDPool
    P = T.placements(cx, geo)
    keys = list(P)
    kid = {k: i for i, k in enumerate(keys)}
    pool = IDPool()
    xv = [pool.id(("x", i)) for i in range(len(keys))]
    cl = []
    cover = [[] for _ in cx.centre]
    for i, k in enumerate(keys):
        for c in k:
            cover[c].append(xv[i])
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
    return keys, kid, xv, cl, pool


def census(cx, geo, fill, cube_fillings, verbose=True):
    """cube_fillings: for each cube, its three fillings as lists of placement keys"""
    import pysat.solvers as Sv
    t0 = time.time()
    deg = edge_degrees(cx)
    keys, kid, xv, cl, pool = build_sat(cx, geo)
    res = dict(complex=cx.name, cells=len(cx.centre), cubes=len(cube_fillings), edge_degrees=dict(sorted(deg.items())))
    if len(cx.centre) % 7:
        res.update(sat=False, reason="volume")
        return res
    s = Sv.Cadical153(bootstrap_with=cl)
    res["sat"] = s.solve()
    # every director choice of the constructed kind is a tiling: check the all-0, all-1, all-2 and a mixed one as assumptions
    missing = 0
    for ts in ([0] * len(cube_fillings), [1] * len(cube_fillings), [2] * len(cube_fillings), [q % 3 for q in range(len(cube_fillings))]):
        lits = []
        for q, t in enumerate(ts):
            for k in cube_fillings[q][t]:
                if k not in kid:
                    missing += 1
                else:
                    lits.append(xv[kid[k]])
        res.setdefault("constructed_are_tilings", True)
        res["constructed_are_tilings"] &= (missing == 0) and s.solve(assumptions=lits)
    # exactness: some cube in none of its fillings
    ws = []
    for q, fl in enumerate(cube_fillings):
        w = pool.id(("w", q))
        ws.append(w)
        for t in range(3):
            s.add_clause([-w] + [-xv[kid[k]] for k in fl[t]])
    s.add_clause(ws)
    other = s.solve()
    res["other_tiling_exists"] = other
    res["tilings"] = "3^%d" % len(cube_fillings) if (res["sat"] and not other) else ("more than 3^%d" % len(cube_fillings) if other else 0)
    if other:
        m = set(v for v in s.get_model() if v > 0)
        sol = [keys[i] for i in range(len(keys)) if xv[i] in m]
        res["other_example_chairs"] = len(sol)
    s.delete()
    res["seconds"] = round(time.time() - t0, 1)
    if verbose:
        print("%-62s %5d cells %3d cubes  edges %-24s decorated %-5s constructions are tilings %-5s  other tilings: %-5s => %s  (%.0f s)" % (
            cx.name, res["cells"], res["cubes"], dict(sorted(deg.items())), res["sat"], res.get("constructed_are_tilings"), other,
            res["tilings"], res["seconds"]), flush=True)
    return res


def box_case(units, fill):
    cx, sides = X.box_boundary_with_vertex_holes(units)
    nq = len(X.cubes_of(cx, sides))
    fl = []
    for q in range(nq):
        per = []
        for t in range(3):
            dirs = [0] * nq
            dirs[q] = t
            til = X.construct(cx, sides, fill, dirs)
            # the chairs of cube q: those whose cells lie in it
            cells_q = set(sorted(X.cubes_of(cx, sides).items())[q][1])
            per.append([k for k in til if k[0] in cells_q])
        fl.append(per)
    return cx, fl


def double_case(cubes, fill, name):
    cx = DoubledPolycube(cubes, name)
    nq = len(cx.cubes())
    fl = []
    for q in range(nq):
        per = []
        for t in range(3):
            dirs = [0] * nq
            dirs[q] = t
            til = cx.construct(fill, dirs)
            per.append(til[8 * q:8 * q + 8])
        fl.append(per)
    return cx, fl


def torus_case(sides, fill, geo, slits=None, N=1):
    cx = G.Cover(sides, N, slits or [], G.vertex_holes(sides), name="%d-sheet %s %s" % (N, "x".join(map(str, sides)), "with slit" if slits else "torus"))
    scs, sc_of = G.superchairs(cx, sides)
    tl = R.all_tilings(cx, geo) if 3 ** len(scs) <= 729 else None
    fl = []
    if tl is not None:
        rot = G.rotation_trits(fill)
        for comp in scs:
            per = {}
            for S in tl:
                t = G.trit_of(cx, comp, S, rot)
                per.setdefault(t, [k for k in S if k[0] in comp])
            fl.append([per[t] for t in range(3)])
    return cx, fl


POLYCUBES = [
    ("double of one cube", [(0, 0, 0)]),
    ("double of a 2x1x1 bar", [(0, 0, 0), (1, 0, 0)]),
    ("double of an L tromino", [(0, 0, 0), (1, 0, 0), (0, 1, 0)]),
    ("double of a 2x2x1 square", [(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0)]),
    ("double of a T tetromino", [(0, 0, 0), (1, 0, 0), (2, 0, 0), (1, 1, 0)]),
    ("double of a 3D corner (tripod)", [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)]),
    ("double of a 2x2x2 cube", [q for q in itertools.product(range(2), repeat=3)]),
    ("double of a 2x2x2 cube minus one", [q for q in itertools.product(range(2), repeat=3) if q != (1, 1, 1)]),
]
BOXES = [(1, 1, 1, 1), (2, 1, 1, 1), (2, 2, 1, 1), (3, 1, 1, 1)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests-only", action="store_true")
    a = ap.parse_args()
    geo = C.Geometry(T.SOLID)
    fill = R.canonical_fillings(geo)
    out = []
    polys = POLYCUBES[:3] if a.tests_only else POLYCUBES
    for name, cubes in polys:
        cx, fl = double_case(cubes, fill, name)
        r = census(cx, geo, fill, fl)
        assert r["sat"] and r["constructed_are_tilings"]
        out.append(r)
    for units in (BOXES[:1] if a.tests_only else BOXES):
        cx, fl = box_case(units, fill)
        r = census(cx, geo, fill, fl)
        assert r["sat"] and r["constructed_are_tilings"]
        out.append(r)
    if not a.tests_only:
        for sides, slits, N in (((8, 4, 4), None, 2), ((8, 4, 4), [(1, 1, 0, 1, 5, 1)], 2)):
            cx, fl = torus_case(sides, fill, geo, slits, N)
            if fl:
                out.append(census(cx, geo, fill, fl))
    if a.tests_only:
        print("all tests passed")
        return
    json.dump(out, open(os.path.join(HERE, "results_census.json"), "w"), indent=1, default=str)
    print("-> results_census.json")


if __name__ == "__main__":
    main()
