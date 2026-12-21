#!/usr/bin/env python3
"""
toymodel_v16 S6a: the defect count on branched covers as a function of the trits and the deficits, and what it induces.

S5 found on the flat 3-torus that the faces whose contact is outside the substitution hierarchy count as an anisotropic Potts energy of the trits.
Here, on N-sheeted cyclic branched covers of flat tori with hinges of degree 8 and 12 along x, y and z, and with slits that split superchair planes:

  (R1) Geometry (Exact).  A superchair is the 4x4x4 cube [1, 5)^3 + 4 Z^3 minus its 8 corner cells; a hole is the 2x2x2 block at a vertex of that
       cube lattice, one corner cell from each of the 8 cubes.  The trit is a director: the filling with trit t is invariant under the quarter turns
       about the axis t (x = 0, y = 1, z = 2) through its cube's centre (symmetry order 8), and the 24 rotations of the cube permute the three.
  (R2) The law (Exact).  Every face between two chairs of different superchairs lies on a cube-lattice plane, and its contact is outside the
       hierarchy exactly when the two directors are equal and perpendicular to the face:
           N_def(t) = sum over faces f between superchairs A(f), B(f)   [ t_A = t_B  and  t_A != axis(f) ] .
       On every cover tested this holds tiling by tiling.  The cover changes only which superchairs meet across a face: no term sits on the
       hinges, and the number of such faces is the same as on the unbranched cover.
  (R3) What it induces (Numeric).  Summing over the trits at inverse temperature beta, with the law as the energy, gives a free energy per layer of
       superchairs along the hinges (exact transfer matrices).  Its excess over flat space of the same volume is attributed to the hinges and
       compared with a Regge term proportional to the deficit.

Run:  python3 t16_regge.py [--tests-only]     (needs t16_closed3.py, t16_trits.py, t16_orbifold.py and the spectre repository)
"""
from __future__ import annotations

import argparse
import collections
import itertools
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t16_closed3 as T  # noqa: E402
import t16_trits as R  # noqa: E402

C = T.C
DIRS = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]


class Cover(T.Complex):
    """N sheets of the flat torus of the given sides.  A slit is (n, v0, w, u0, u1, s): the plane x_n = v0 (between cells v0 - 1 and v0), over
    u0 <= x_w < u1 on the axis w, all of the remaining axis h; crossing it in the +n direction adds s to the sheet (mod N).  Its hinges are the
    lines along h at (x_n, x_w) = (v0, u0) (monodromy +s) and (v0, u1) (monodromy -s).  `open_points` (corner coordinates) open the 8 touching
    cells in every sheet."""

    def __init__(self, sides, N, slits, open_points=(), name=None):
        self.sides, self.N, self.slits = tuple(sides), N, list(slits)
        hole = set()
        for p in open_points:
            for d in itertools.product((-1, 0), repeat=3):
                hole.add(tuple((p[k] + d[k]) % sides[k] for k in range(3)))
        self.pos = [(sh,) + p for sh in range(N) for p in itertools.product(*[range(n) for n in sides]) if p not in hole]
        self.index = {p: i for i, p in enumerate(self.pos)}
        self.centre = [tuple(2 * x + 1 for x in p[1:]) for p in self.pos]
        self.axes = [((1, 0, 0), (0, 1, 0), (0, 0, 1))] * len(self.pos)
        self.dim, self.period = 3, tuple(2 * n for n in sides)
        self.open_points = list(open_points)
        self.name = name or "%d-sheet cover of %s, slits %s, %d open points" % (N, "x".join(map(str, sides)), self.slits, len(open_points))

    def shift(self, p, d):
        """sheet shift for the step from base cell p in direction d"""
        k = next(i for i in range(3) if d[i])
        q = tuple((p[i] + d[i]) % self.sides[i] for i in range(3))
        out = 0
        for n, v0, w, u0, u1, s in self.slits:
            if n != k or not (u0 <= p[w] < u1):
                continue
            if d[k] > 0 and q[k] == v0 % self.sides[k]:
                out += s
            elif d[k] < 0 and p[k] == v0 % self.sides[k]:
                out -= s
        return out

    def step(self, i, d):
        sh, *p = self.pos[i]
        p = tuple(p)
        q = tuple((p[k] + d[k]) % self.sides[k] for k in range(3))
        j = self.index.get(((sh + self.shift(p, d)) % self.N,) + q)
        return None if j is None else (j, T.vneg(d))

    def hinges(self):
        """every edge of the base torus with nonzero monodromy: (axis h, (lower corner of the edge), order m, degree 4m, deficit degrees, length)"""
        out = []
        for n, v0, w, u0, u1, s in self.slits:
            h = 3 - n - w
            m = self.N // math.gcd(s % self.N, self.N)
            for u in (u0, u1):
                out.append(dict(axis="xyz"[h], at={"xyz"[n]: v0 % self.sides[n], "xyz"[w]: u % self.sides[w]}, order=m, degree=4 * m,
                                deficit=90 * (4 - 4 * m), length=self.sides[h], copies=self.N // m))
        return out


def components(tilings):
    """every tiling has the same chair cell sets; group them into superchairs (cell sets whose choices are determined by one another)"""
    sets0 = {frozenset(k) for k in tilings[0]}
    for S in tilings:
        assert {frozenset(k) for k in S} == sets0, "the chair cells differ between tilings"
    choice = {cs: [] for cs in sets0}
    for S in tilings:
        by = {frozenset(k): k for k in S}
        for cs in sets0:
            choice[cs].append(by[cs])
    sig = {}
    for cs, ks in choice.items():
        lab, seen = [], {}
        for k in ks:
            lab.append(seen.setdefault(k, len(seen)))
        sig.setdefault(tuple(lab), []).append(cs)
    comps = [frozenset().union(*v) for k, v in sig.items() if max(k) > 0]
    frozen = [cs for k, v in sig.items() if max(k) == 0 for cs in v]
    return comps, frozen


def rotation_trits(fill):
    """the three flat fillings use disjoint sets of 8 chair rotations: rotation -> trit.  Steps of a Cover are translations, so a chair's rotation
    is global and names the trit of its superchair."""
    out = {}
    for t, f in enumerate(fill):
        for ch in f:
            for A in C.ROT24:
                tt = T.vsub(ch[0], C.cell_image(A, (0, 0, 0), C.CELLS[0]))
                if C.pose_cells(A, tt) == list(ch):
                    assert A not in out
                    out[A] = t
    assert len(out) == 24
    return out


def trit_of(cx, comp, tiling, rot):
    """the trit of a superchair: the rotations of its chairs (None if they disagree)"""
    ts = set()
    for k in tiling:
        if k[0] in comp:
            P = pose_unfolded(cx, k, k[0], (0, 0, 0))
            ts.add(rot.get(P[0]))
    return ts.pop() if len(ts) == 1 else None


def pose_unfolded(cx, chair, anchor, at):
    mine = set(chair)
    pt = {anchor: at}
    q = [anchor]
    while q:
        c = q.pop()
        for d in DIRS:
            st = cx.step(c, d)
            if st and st[0] in mine and st[0] not in pt:
                pt[st[0]] = T.vadd(pt[c], d)
                q.append(st[0])
    cells = [pt[c] for c in chair]
    for A in C.ROT24:
        t = T.vsub(cells[0], C.cell_image(A, (0, 0, 0), C.CELLS[0]))
        if C.pose_cells(A, t) == cells:
            return (A, t)
    return None


def defect_faces(cx, tiling, H, geo=None):
    """[(cell, direction, cell across)] for every shared face of two chairs whose contact class is outside the hierarchy H.  With geo, also
    checks every shared face with c44core.fits and returns the number failing."""
    chairs = list(tiling)
    owner = {c: i for i, k in enumerate(chairs) for c in k}
    out, bad = [], 0
    for i, key in enumerate(chairs):
        for c in key:
            for d in DIRS:
                st = cx.step(c, d)
                if not st or st[0] not in owner:
                    continue
                j = owner[st[0]]
                if (j, st[0]) < (i, c):
                    continue
                Pi, Pj = pose_unfolded(cx, key, c, (0, 0, 0)), pose_unfolded(cx, chairs[j], st[0], d)
                if j == i and Pi == Pj:
                    continue
                if geo is not None:
                    nonov, nsh, ok = geo.fits(Pi, Pj)
                    bad += not (nsh > 0 and ok)
                rel, inv = C.compose(C.inverse(Pi), Pj), C.compose(C.inverse(Pj), Pi)
                if min(rel, inv) not in H:
                    out.append((c, d, st[0]))
    return out, bad


def cube_of(p, sides):
    """the superchair cube [1 + 4I, 5 + 4I) x ... of a base cell"""
    return tuple(((p[k] - 1) % sides[k]) // 4 for k in range(3))


def base_of(cx):
    """base-torus position of each cell: a Cover keeps (sheet, x, y, z), a torus Complex only its centre"""
    if isinstance(cx, Cover):
        return lambda i: cx.pos[i][1:]
    pos = [tuple((x - 1) // 2 for x in c) for c in cx.centre]
    return lambda i: pos[i]


def superchairs(cx, sides):
    """the superchairs of a complex whose base is a torus of the given sides with holes on the vertices of the cube lattice: connected sets of
    cells inside one base cube, walking with cx.step (which crosses slits).  Returns (list of cell sets, cell -> index)."""
    base = base_of(cx)
    seen, out = {}, []
    for i in range(len(cx.centre)):
        if i in seen:
            continue
        cb = cube_of(base(i), sides)
        comp, st = {i}, [i]
        while st:
            c = st.pop()
            for d in DIRS:
                stp = cx.step(c, d)
                if stp and stp[0] not in comp and cube_of(base(stp[0]), sides) == cb and \
                        all(((base(c)[k] - 1) % 4 != 3 or d[k] <= 0) and ((base(c)[k] - 1) % 4 != 0 or d[k] >= 0) for k in range(3)):
                    comp.add(stp[0])
                    st.append(stp[0])
        for c in comp:
            seen[c] = len(out)
        out.append(frozenset(comp))
    return out, seen


def law_bonds(cx, sides, sc_of):
    """every face between superchairs (a face on a cube-lattice plane, from the cell at relative coordinate 3 to the next): (A, B, axis)"""
    base = base_of(cx)
    out = collections.Counter()
    for c in range(len(cx.centre)):
        for k in range(3):
            if (base(c)[k] - 1) % 4 != 3:
                continue
            d = tuple(int(q == k) for q in range(3))
            st = cx.step(c, d)
            if st is None or st[0] not in sc_of or c not in sc_of:
                continue
            out[(sc_of[c], sc_of[st[0]], k)] += 1
    return out


def law_energy(trits, bonds):
    return sum(n for (a, b, k), n in bonds.items() if trits[a] == trits[b] != k)


def director_symmetry(fill):
    """(R1): for each filling, the rotations about its cube's centre that keep it, and the axis of its quarter turns"""
    def img(M, p):
        q = [2 * x + 1 - 6 for x in p]
        r = [sum(M[i][j] * q[j] for j in range(3)) + 6 for i in range(3)]
        return tuple((x - 1) // 2 for x in r)
    sets = [{tuple(ch) for ch in f} for f in fill]
    out = []
    for t, S in enumerate(sets):
        sym = [M for M in C.ROT24 if {tuple(img(M, p) for p in ch) for ch in S} == S]
        quarter = sorted({"xyz"[i] for M in sym for i in range(3) if M[i][i] == 1 and sum(abs(M[k][k]) for k in range(3)) == 1})
        out.append(dict(trit=t, symmetry_order=len(sym), quarter_turn_axis=quarter))
    cells = {p for ch in fill[0] for p in ch}
    corners = {p for p in itertools.product(range(1, 5), repeat=3) if all(x in (1, 4) for x in p)}
    shape = cells == set(itertools.product(range(1, 5), repeat=3)) - corners
    return out, shape


def analyse(cx, geo, fill, H, cap=20000, check=0, verbose=True, sides=None):
    t0 = time.time()
    tilings = R.all_tilings(cx, geo) if cap else []
    res = dict(complex=cx.name, cells=len(cx.centre), tilings=len(tilings), hinges=cx.hinges())
    if not tilings:
        res["seconds"] = round(time.time() - t0, 1)
        return res, None
    comps, frozen = components(tilings)
    res["superchairs"], res["frozen_chairs"] = len(comps), len(frozen)
    cidx = {c: a for a, comp in enumerate(comps) for c in comp}
    scs, sc_of = superchairs(cx, sides or cx.sides)
    bonds = law_bonds(cx, sides or cx.sides, sc_of)
    res["superchairs_are_cube_components"] = sorted(map(sorted, comps)) == sorted(map(sorted, scs))
    res["faces_between_superchairs"] = sum(bonds.values())
    perm = [scs.index(comp) for comp in comps] if res["superchairs_are_cube_components"] else None
    rows = []
    rot = rotation_trits(fill)
    bad_total = 0
    for n, S in enumerate(tilings):
        trits = [trit_of(cx, comp, S, rot) for comp in comps]
        faces, bad = defect_faces(cx, S, H, geo if n < check else None)
        bad_total += bad
        pairs = collections.Counter()
        for c, d, c2 in faces:
            a, b = cidx.get(c, -1), cidx.get(c2, -1)
            cut = cx.pos[c][0] != cx.pos[c2][0]
            pairs[(min(a, b), max(a, b), "xyz"[next(k for k in range(3) if d[k])], cut)] += 1
        pred = None
        if perm is not None and None not in trits:
            t_sc = [None] * len(scs)
            for a, t in zip(perm, trits):
                t_sc[a] = t
            pred = law_energy(t_sc, bonds)
        rows.append(dict(trits=tuple(trits), n_def=len(faces), pairs=pairs, law=pred))
    res["unmatched_trits"] = sum(t is None for r in rows for t in r["trits"])
    res["checked_tilings"], res["checked_failing"] = min(check, len(tilings)), bad_total
    res["law_exact"] = all(r["law"] == r["n_def"] for r in rows)
    nd = [r["n_def"] for r in rows]
    res["n_def_min"], res["n_def_max"], res["n_def_mean"] = min(nd), max(nd), sum(nd) / len(nd)
    res["seconds"] = round(time.time() - t0, 1)
    if verbose:
        print("%s: %d cells, %d tilings, %d superchairs (%d frozen chairs), N_def %d..%d mean %.3f; law exact on every tiling: %s; %.0f s" % (
            cx.name, res["cells"], res["tilings"], res["superchairs"], len(frozen), res["n_def_min"], res["n_def_max"], res["n_def_mean"],
            res["law_exact"], res["seconds"]), flush=True)
    return res, dict(rows=rows, comps=comps, cidx=cidx)


# ---------------------------------------------------------------------------------------------------------------------------------------------
# (R3) the free energy that the law induces, by transfer matrices along z (hinges along z, one layer of superchairs = 4 cells)

def vertex_holes(sides):
    return [(1 + 4 * i, 1 + 4 * j, 1 + 4 * k) for i in range(sides[0] // 4) for j in range(sides[1] // 4) for k in range(sides[2] // 4)]


def director_perm(M):
    """the permutation of the directors x, y, z by a rotation matrix"""
    return tuple(next(j for j in range(3) if M[j][i]) for i in range(3))


def layer_model(cx, sides, cell_gens=(), order=None):
    """The law on a complex of z-side 4, as a transfer problem: sites = superchairs (orbits of superchairs under the group generated by
    cell_gens, each (cell map, director permutation)), in-layer bonds and per-site z weights.  Energies are per |G|."""
    scs, sc_of = superchairs(cx, sides)
    bonds = law_bonds(cx, sides, sc_of)
    n = len(scs)
    gens = []
    for f, pi in cell_gens:
        perm = []
        for comp in scs:
            img = {sc_of[f(c)] for c in comp}
            assert len(img) == 1
            perm.append(img.pop())
        gens.append((tuple(perm), tuple(pi)))
    ident = (tuple(range(n)), (0, 1, 2))
    group = {ident}
    frontier = [ident]
    while frontier:
        P, pi = frontier.pop()
        for Q, rho in gens:
            R2 = (tuple(Q[P[a]] for a in range(n)), tuple(rho[pi[t]] for t in range(3)))
            if R2 not in group:
                group.add(R2)
                frontier.append(R2)
    order = order or len(group)                 # |G| acting on cells (the action on superchairs can have a kernel)
    rep, how = {}, {}
    reps = []
    for a in range(n):
        if a in rep:
            continue
        reps.append(a)
        for P, pi in group:
            b = P[a]
            if b not in rep:
                rep[b], how[b] = a, pi            # t_b = pi(t_rep)
    site = {r: i for i, r in enumerate(reps)}
    allowed = []
    for r in reps:
        ok = [all(pi[t] == t for P, pi in group if P[r] == r) for t in range(3)]
        allowed.append(ok)
    intra, wz = collections.Counter(), [0.0] * len(reps)
    for (a, b, k), m in bonds.items():
        if k == 2:
            assert a == b, "a z face between different superchairs: the geometry is not invariant along z"
            assert how[a][2] == 2
            wz[site[rep[a]]] += m / order
        else:
            intra[(site[rep[a]], how[a], site[rep[b]], how[b], k)] += m / order
    return dict(sites=len(reps), order=order, superchairs=n, intra=intra, wz=wz, allowed=allowed, faces=sum(bonds.values()))


def free_energy(model, betas, tol=1e-12):
    """-log of the largest eigenvalue of the symmetric transfer matrix, for each beta"""
    import numpy as np
    from scipy.sparse.linalg import LinearOperator, eigsh
    n = model["sites"]
    E = np.zeros((3,) * n)
    for (ia, pa, ib, pb, k), w in model["intra"].items():
        if ia == ib:
            tab = np.array([w * (pa[t] == pb[t] != k) for t in range(3)], dtype=float)
            sh = [1] * n
            sh[ia] = 3
            E += tab.reshape(sh)
        else:
            tab = np.array([[w * (pa[t] == pb[u] != k) for u in range(3)] for t in range(3)], dtype=float)
            sh = [1] * n
            sh[ia], sh[ib] = 3, 3
            E += (tab if ia < ib else tab.T).reshape(sh)
    mask = np.ones((3,) * n)
    for i, ok in enumerate(model["allowed"]):
        sh = [1] * n
        sh[i] = 3
        mask = mask * np.array(ok, dtype=float).reshape(sh)
    out = {}
    for beta in betas:
        D = np.sqrt(np.exp(-beta * (E - E[mask > 0].min())) * mask).ravel()
        Ks = [np.array([[np.exp(-beta * w * (t == u != 2)) for u in range(3)] for t in range(3)]) for w in model["wz"]]

        def mv(v, D=D, Ks=Ks):
            x = (D * v.ravel()).reshape((3,) * n)
            for r, K in enumerate(Ks):
                x = np.moveaxis(np.tensordot(K, x, axes=([1], [r])), 0, r)
            return D * x.ravel()
        N = 3 ** n
        if N <= 729:
            M = np.array([mv(e) for e in np.eye(N)])
            lam = np.linalg.eigvalsh((M + M.T) / 2)[-1]
        else:
            op = LinearOperator((N, N), matvec=mv, dtype=float)
            lam = eigsh(op, k=1, which="LA", tol=tol, return_eigenvectors=False)[0]
        out[beta] = -math.log(lam) + beta * E[mask > 0].min()
    return out


def orbifold_lift(sides, gens):
    """the torus of the given sides with holes on the cube-lattice vertices, and the generators as (cell map, director permutation)"""
    import t16_orbifold as OB
    holes = {tuple((p[i] + d[i]) % sides[i] for i in range(3)) for p in vertex_holes(sides) for d in itertools.product((-1, 0), repeat=3)}
    o = OB.Orbifold(sides, gens, holes, "lift")
    return o.cx, [((lambda c, g=g: o.image(g, c)), director_perm(g[0])) for g in gens], o


def orbifold_hinges(o):
    """vertical lines of the lift fixed by elements of G: their cone angle in the quotient and the number of distinct hinges per layer"""
    gens = [g for g in o.gens]
    n = len(o.pos)
    perms = [tuple(o.image(g, i) for i in range(n)) for g in gens]
    group = {tuple(range(n))}
    fr = [tuple(range(n))]
    while fr:
        P = fr.pop()
        for Q in perms:
            R2 = tuple(Q[P[i]] for i in range(n))
            if R2 not in group:
                group.add(R2)
                fr.append(R2)
    a, b, h = o.sides
    lines = {}
    for x in range(a):
        for y in range(b):
            cells = {o.idx.get(((x + dx) % a, (y + dy) % b, z)) for dx in (-1, 0) for dy in (-1, 0) for z in (2,)}
            if None in cells:
                continue
            stab = sum(1 for P in group if {P[c] for c in cells} == cells)
            if stab > 1:
                lines[(x, y)] = (stab, frozenset(cells))
    seen, hinges = set(), []
    for (x, y), (m, cells) in sorted(lines.items()):
        if cells in seen:
            continue
        orbit = {frozenset(P[c] for c in cells) for P in group}
        seen |= orbit
        hinges.append(dict(at=(x, y), stabilizer=m, cone_angle=360 // m, deficit=360 - 360 // m))
    return len(group), hinges


def induced(betas, sizes=((2, 2), (4, 4)), big=False, verbose=True, flat_known=None):
    """excess free energy per layer of superchairs, against flat space of the same volume, for covers and orbifolds with hinges along z"""
    import t16_orbifold as OB
    rows = []
    flat = {}
    for L in sizes:
        sd = (4 * L[0], 4 * L[1], 4)
        if 3 ** (L[0] * L[1]) > 3 ** 12 and not big:
            continue
        cx = Cover(sd, 1, [], vertex_holes(sd))
        known = (flat_known or {}).get(L, {})
        flat[L] = dict(known) if all(b in known for b in betas) else free_energy(layer_model(cx, sd), betas)
        rows.append(dict(geometry="flat", base=L, sites=L[0] * L[1], F=flat[L], dF={b: 0.0 for b in betas}, hinges=[], deficit_sum=0))
        if verbose:
            print("flat %dx%d superchairs: F per layer" % L, {b: round(v, 6) for b, v in flat[L].items()}, flush=True)
    cases = []
    for L in flat:
        sd = (4 * L[0], 4 * L[1], 4)
        for N in (2, 3):
            if 3 ** (N * L[0] * L[1]) <= (3 ** 16 if big else 3 ** 12):
                cases.append(("cover N=%d, hinges through holes" % N, L, N, Cover(sd, N, [(1, 1, 0, 1, 5, 1)], vertex_holes(sd)), None))
        for name, M, c in (("pillow (180), axes through holes", OB.RZ, (1, 1, 0)), ("pillow (180), axes on cube faces", OB.RZ, (1, 3, 0)),
                           ("pillow (180), axes through cube centres", OB.RZ, (3, 3, 0)), ("quarter turn, axes through holes", OB.QZ, (1, 1, 0)),
                           ("quarter turn, axes through cube centres", OB.QZ, (3, 3, 0))):
            if M is OB.QZ and L[0] != L[1]:
                continue
            cases.append((name, L, None, None, (M, c)))
    for name, L, N, cx, g in cases:
        sd = (4 * L[0], 4 * L[1], 4)
        if cx is not None:
            model = layer_model(cx, sd)
            vol = N
            hs = [dict(deficit=hh["deficit"], copies=hh["copies"]) for hh in cx.hinges()]
            dsum = sum(hh["deficit"] * hh["copies"] for hh in hs)
        else:
            lift, cg, o = orbifold_lift(sd, [g])
            model = layer_model(lift, sd, cg, order=max(len(x) for x in o.group_cells()))
            vol = 1.0 / model["order"]
            _, hs = orbifold_hinges(o)
            dsum = sum(hh["deficit"] for hh in hs)
        if 3 ** model["sites"] > (3 ** 16 if big else 3 ** 12):
            continue
        F = free_energy(model, betas)
        dF = {b: F[b] - vol * flat[L][b] for b in betas}
        rows.append(dict(geometry=name, base=L, sites=model["sites"], group_order=model["order"], F=F, dF=dF, hinges=hs, deficit_sum=dsum))
        if verbose:
            print("%-42s base %dx%d, %2d sites, deficits %s: dF per layer" % (name, L[0], L[1], model["sites"], [hh["deficit"] for hh in hs]),
                  {b: round(v, 6) for b, v in dF.items()}, flush=True)
    return rows


O2 = [(1, 1, 1), (5, 1, 1)]
COVERS = [
    # (name, cover, in the tests)
    ("unbranched control", lambda: Cover((8, 4, 4), 2, [], O2), False),
    ("z hinges through holes (degree 8)", lambda: Cover((8, 4, 4), 2, [(1, 1, 0, 1, 5, 1)], O2), True),
    ("x hinges through holes (degree 8)", lambda: Cover((4, 8, 4), 2, [(2, 1, 1, 1, 5, 1)], [(1, 1, 1), (1, 5, 1)]), False),
    ("y hinges through holes (degree 8)", lambda: Cover((8, 4, 4), 2, [(2, 1, 0, 1, 5, 1)], O2), False),
    ("z hinges on cube faces, slit on a cube plane", lambda: Cover((8, 4, 4), 2, [(1, 1, 0, 2, 6, 1)], O2), False),
    ("z hinges on cube faces, slit through cubes", lambda: Cover((8, 4, 4), 2, [(1, 2, 0, 1, 5, 1)], O2), True),
    ("z hinges, a hole and a cube face, half a plane", lambda: Cover((8, 4, 4), 2, [(1, 1, 0, 1, 3, 1)], O2), False),
    ("z hinges through cube interiors", lambda: Cover((8, 4, 4), 2, [(1, 2, 0, 2, 6, 1)], O2), False),
    ("z hinges through holes (degree 12)", lambda: Cover((8, 4, 4), 3, [(1, 1, 0, 1, 5, 1)], O2), False),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests-only", action="store_true")
    a = ap.parse_args()
    geo = C.Geometry(T.SOLID)
    fill = R.canonical_fillings(geo)
    H = R.hierarchy_contacts(3)
    out = {}
    sym, shape = director_symmetry(fill)
    assert shape and [d["quarter_turn_axis"] for d in sym] == [["x"], ["y"], ["z"]] and all(d["symmetry_order"] == 8 for d in sym)
    out["R1"] = dict(superchair_is_cube_minus_corners=shape, fillings=sym)
    print("R1: the superchair is the 4-cube minus its 8 corner cells; filling t has symmetry order 8, its quarter turns about axis x, y, z for "
          "t = 0, 1, 2: the trit is a director")
    out["R2"] = {}
    for name, make, in_tests in COVERS:
        if a.tests_only and not in_tests:
            continue
        cx = make()
        res, data = analyse(cx, geo, fill, H, check=2 if a.tests_only else 5, verbose=False)
        res.pop("complex")
        out["R2"][name] = res
        if res["tilings"]:
            assert res["law_exact"] and res["superchairs_are_cube_components"] and res["checked_failing"] == 0, name
        print("R2: %-48s %s, %d cells: %4d tilings%s" % (
            name, cx.name.split(",")[0], res["cells"], res["tilings"],
            "" if not res["tilings"] else ", %d superchairs, %d faces between superchairs, N_def %d..%d (mean %.2f); the law holds on every tiling"
            % (res["superchairs"], res["faces_between_superchairs"], res["n_def_min"], res["n_def_max"], res["n_def_mean"])), flush=True)
    betas = [0.1, 0.5, 50.0] if not a.tests_only else [0.1, 50.0]
    rows = induced(betas, sizes=((2, 2),) if a.tests_only else ((2, 2), (4, 2), (4, 4)), big=not a.tests_only, verbose=False)
    out["R3"] = rows
    print("R3: excess free energy per layer of superchairs over flat space of the same volume (exact transfer matrices); E0 = ground energy per layer")
    for r in rows:
        if r["geometry"] == "flat":
            continue
        e0 = r["F"][50.0] / 50.0 if r["F"][50.0] > 1 else 0.0
        print("    %-42s base %dx%d %2d sites  deficits %-22s  dF: %s   E0 %.2f" % (
            r["geometry"], r["base"][0], r["base"][1], r["sites"], [h["deficit"] for h in r["hinges"] for _ in range(h.get("copies", 1))],
            "  ".join("b=%g %+.4f" % (b, v) for b, v in r["dF"].items()), e0), flush=True)
    if a.tests_only:
        print("all tests passed")
        return
    json.dump(out, open(os.path.join(HERE, "results_regge.json"), "w"), indent=1, default=lambda o: float(o) if hasattr(o, "dtype") else str(o))
    print("-> results_regge.json")


if __name__ == "__main__":
    main()
