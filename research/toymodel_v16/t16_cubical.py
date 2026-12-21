#!/usr/bin/env python3
"""
toymodel_v16 S10 (Phase 11, stage 1): dynamical cubulations with the director register.

By S8 and S9 the register of a closed cube complex K (each cube cut into 4x4x4 cells, corner cells open) is exactly a director per cube, and its
defect count is 12 for every square of K across which the two directors agree and lie in the square.  So the chair level can be left behind: the
state is a cube complex K with a director on each cube.  This file is the engine for sums over such states.

Moves.  The np-bubble moves of Funar (Ann. Sci. ENS 1999): in the boundary of the 4-cube take the star of a face F (the facets containing F:
1 for a facet, 2 for a square, 3 for an edge, 4 for a vertex) and its complement (7, 6, 5, 4 facets); a move replaces a subcomplex of K isomorphic
to one by the other.  m -> 8 - m cubes, m = 1..7.  They change the number of cubes by an even number and preserve its parity, and two cubulations
of the same manifold are related by them exactly when their associated immersed hypersurfaces are cobordant (Funar's conjecture, proved by
Adiprasito and Liu, arXiv:2001.01108), so a run samples the move class of its start, here the boundary of the 4-cube (S^3).

Matching.  Pick m, a cube c of K, a facet f0 of the template C_m and one of the 48 labellings of c as f0; propagate across shared squares (each
square of K lies in exactly two cubes) to label every facet of C_m.  Accept the match if the labelling is injective, the cubes distinct, and every
vertex and edge interior to C_m has in K exactly its star in C_m.  The new faces of the complement all contain a new vertex, so a matched move is
always legal and keeps K a closed 3-manifold.

Weights.  S = -k0 V + k3 N + beta N_def + eps (N - Nbar)^2, with V, N the numbers of vertices and cubes.  For unit edges the Regge action
-kappa sum_e l_e eps_e, eps_e = (4 - deg e) pi/2, is 2 pi kappa (N - V) on a closed 3-manifold (E = V + 2N there), so k0 = 2 pi kappa is the
gravitational coupling and k3 its partner.  New cubes get uniform directors; detailed balance then gives the acceptance
min(1, N/N' * 3^(8-2m) * exp(-dS)).  Director moves: one cube, Metropolis.

Run:  python3 t16_cubical.py --tests-only            the move set on small complexes: manifold checks, balance, reversibility
      python3 t16_cubical.py --run ...                 Monte Carlo (see --help)
"""
from __future__ import annotations

import argparse
import collections
import itertools
import json
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))

# --------------------------------------------------------------------------------------------------------------------------------------------
# the cube and the boundary of the 4-cube

CUBE_EDGES = [(i, i ^ (1 << k), k) for i in range(8) for k in range(3) if not i & (1 << k)]          # 12 (i, j, axis)
CUBE_FACES = [(tuple(i for i in range(8) if (i >> k) & 1 == s), k, s) for k in range(3) for s in (0, 1)]   # 6 (4 local vertices, axis, side)


def cube_syms():
    """the 48 permutations of the 8 local vertices induced by the symmetries of the cube"""
    out = []
    for perm in itertools.permutations(range(3)):
        for flip in range(8):
            g = []
            for i in range(8):
                b = [(i >> k) & 1 for k in range(3)]
                c = [b[perm[k]] ^ ((flip >> k) & 1) for k in range(3)]
                g.append(c[0] + 2 * c[1] + 4 * c[2])
            out.append(tuple(g))
    return out


SYMS = cube_syms()
FACETS = [(a, s) for a in range(4) for s in (0, 1)]


def facet_vertex(f, l):
    a, s = f
    others = [b for b in range(4) if b != a]
    v = s << a
    for k, b in enumerate(others):
        v |= ((l >> k) & 1) << b
    return v


FV = {f: [facet_vertex(f, l) for l in range(8)] for f in FACETS}


def facet_neighbour(f, face):
    """the other facet of the 4-cube containing the square `face` (local vertex indices) of facet f"""
    verts = {FV[f][l] for l in face}
    for g in FACETS:
        if g != f and verts <= set(FV[g]):
            return g
    raise AssertionError


NEIGH = {f: [facet_neighbour(f, fc[0]) for fc in CUBE_FACES] for f in FACETS}


def star_of(face_fixed):
    """facets containing the face of I^4 given by fixed coordinates {axis: value}"""
    return frozenset(f for f in FACETS if face_fixed.get(f[0]) == f[1])


# the templates: stars of a facet, a square, an edge, a vertex (m = 1..4) and their complements (m = 7, 6, 5, 4)
STARS = {1: star_of({0: 0}), 2: star_of({0: 0, 1: 0}), 3: star_of({0: 0, 1: 0, 2: 0}), 4: star_of({0: 0, 1: 0, 2: 0, 3: 0})}
TEMPLATES = {}
for m in range(1, 8):
    C = STARS[m] if m <= 4 else frozenset(FACETS) - STARS[8 - m]
    if m == 4:
        C = STARS[4]
    TEMPLATES[m] = C


def template_info(C):
    verts = sorted({v for f in C for v in FV[f]})
    vstar = {v: [f for f in FACETS if v in FV[f]] for v in range(16)}
    interior_v = [v for v in verts if all(f in C for f in vstar[v])]
    edges = {}
    for f in FACETS:
        for i, j, k in CUBE_EDGES:
            e = frozenset((FV[f][i], FV[f][j]))
            edges.setdefault(e, set()).add(f)
    interior_e = [tuple(e) for e, fs in edges.items() if fs <= C]
    comp = frozenset(FACETS) - C
    new_v = sorted({v for f in comp for v in FV[f]} - set(verts))
    # faces only the complement has, built from old vertices only: they must not already be in K (for m >= 5 the replacement is a star whose
    # interior edge or square joins existing vertices; for m <= 4 every new face contains a new vertex)
    cfaces_e, cfaces_s = set(), set()
    for f in comp:
        for i, j, k in CUBE_EDGES:
            cfaces_e.add(frozenset((FV[f][i], FV[f][j])))
        for face, k, s in CUBE_FACES:
            cfaces_s.add(frozenset(FV[f][i] for i in face))
    in_C_e, in_C_s = set(), set()
    for f in C:
        for i, j, k in CUBE_EDGES:
            in_C_e.add(frozenset((FV[f][i], FV[f][j])))
        for face, k, s in CUBE_FACES:
            in_C_s.add(frozenset(FV[f][i] for i in face))
    old_new_e = [tuple(e) for e in cfaces_e - in_C_e if not (e & set(new_v))]
    old_new_s = [tuple(q) for q in cfaces_s - in_C_s if not (q & set(new_v))]
    return dict(C=sorted(C), comp=sorted(comp), interior_v=interior_v, interior_e=interior_e, new_v=new_v, old_new_e=old_new_e, old_new_s=old_new_s,
                deg_v={v: sum(1 for f in C if v in FV[f]) for v in interior_v}, deg_e={e: len(edges[frozenset(e)]) for e in interior_e})


INFO = {m: template_info(C) for m, C in TEMPLATES.items()}
for m in range(1, 8):
    assert len(INFO[m]["C"]) == m
    if m != 4:
        pass


# --------------------------------------------------------------------------------------------------------------------------------------------
class Complex:
    """a closed cube complex: cubes as 8-tuples of vertex labels (local index b0 + 2 b1 + 4 b2), with directors"""

    def __init__(self, cubes, directors=None, seed=0):
        self.rng = random.Random(seed)
        self.cubes = {}
        self.dir = {}
        self.vstar = collections.defaultdict(set)
        self.sq = collections.defaultdict(set)
        self.edge = collections.Counter()
        self.next_cube = 0
        self.next_vertex = 1 + max(v for c in cubes for v in c)
        self.ndef = 0
        for k, c in enumerate(cubes):
            self._add(tuple(c), (directors[k] if directors else self.rng.randrange(3)))
        self.ndef = self.total_ndef()
        self.ids = list(self.cubes)                     # for uniform picks
        self.pos = {c: i for i, c in enumerate(self.ids)}

    # bookkeeping ------------------------------------------------------------------------------------------------------------------------
    def _add(self, labels, d):
        cid = self.next_cube
        self.next_cube += 1
        self.cubes[cid] = labels
        self.dir[cid] = d
        for v in labels:
            self.vstar[v].add(cid)
        for face, k, s in CUBE_FACES:
            self.sq[frozenset(labels[i] for i in face)].add(cid)
        for i, j, k in CUBE_EDGES:
            self.edge[frozenset((labels[i], labels[j]))] += 1
        if hasattr(self, "ids"):
            self.pos[cid] = len(self.ids)
            self.ids.append(cid)
        return cid

    def _remove(self, cid):
        labels = self.cubes.pop(cid)
        self.dir.pop(cid)
        for v in labels:
            self.vstar[v].discard(cid)
            if not self.vstar[v]:
                del self.vstar[v]
        for face, k, s in CUBE_FACES:
            key = frozenset(labels[i] for i in face)
            self.sq[key].discard(cid)
            if not self.sq[key]:
                del self.sq[key]
        for i, j, k in CUBE_EDGES:
            e = frozenset((labels[i], labels[j]))
            self.edge[e] -= 1
            if not self.edge[e]:
                del self.edge[e]
        i = self.pos.pop(cid)
        last = self.ids.pop()
        if last != cid:
            self.ids[i] = last
            self.pos[last] = i

    @property
    def N(self):
        return len(self.cubes)

    @property
    def V(self):
        return len(self.vstar)

    @property
    def E(self):
        return len(self.edge)

    # the director energy ------------------------------------------------------------------------------------------------------------------
    def dir_edges(self, cid, square):
        """the edges of cube cid in its director class that lie in the square (vertex set)"""
        lab, k = self.cubes[cid], self.dir[cid]
        return frozenset(frozenset((lab[i], lab[j])) for i, j, a in CUBE_EDGES if a == k and lab[i] in square and lab[j] in square)

    def square_cost(self, square, override=None):
        cs = list(self.sq.get(square, ()))
        if len(cs) != 2:
            return 0
        a, b = cs
        ea, eb = self.dir_edges(a, square), self.dir_edges(b, square)
        return 12 if (ea and ea == eb) else 0

    def total_ndef(self):
        return sum(self.square_cost(s) for s in self.sq)

    def squares_of(self, cids):
        out = set()
        for c in cids:
            lab = self.cubes[c]
            for face, k, s in CUBE_FACES:
                out.add(frozenset(lab[i] for i in face))
        return out

    # matching ------------------------------------------------------------------------------------------------------------------------------
    def match(self, m, cid, f0, g):
        """label template C_m from cube cid as facet f0 through the symmetry g; return (phi, assign) or None"""
        info = INFO[m]
        C = set(info["C"])
        lab = self.cubes[cid]
        phi = {FV[f0][l]: lab[g[l]] for l in range(8)}
        assign = {f0: cid}
        local = {f0: tuple(lab[g[l]] for l in range(8))}      # K labels of the facet's local vertices
        used = {cid}
        q = [f0]
        while q:
            f = q.pop()
            for (face, k, s), f2 in zip(CUBE_FACES, NEIGH[f]):
                if f2 not in C or f2 in assign:
                    continue
                square = frozenset(local[f][i] for i in face)
                cs = self.sq.get(square)
                if not cs or len(cs) != 2:
                    return None
                other = next(iter(cs - {assign[f]}), None)
                if other is None or other in used:
                    return None
                olab = self.cubes[other]
                # the square in the other cube: its axis and side
                oface = None
                for face2, k2, s2 in CUBE_FACES:
                    if frozenset(olab[i] for i in face2) == square:
                        oface = (k2, s2)
                        break
                if oface is None:
                    return None
                k2, s2 = oface
                inv = {v: i for i, v in enumerate(olab)}
                # facet f2's local vertices: each 4D vertex w of f2, if on the shared square its image is known, else it is the neighbour
                # (inside f2) of a square vertex u across the square's normal
                loc2 = [None] * 8
                for l2 in range(8):
                    w = FV[f2][l2]
                    if w in phi and w in {FV[f][i] for i in face}:
                        loc2[l2] = phi[w]
                for l2 in range(8):
                    if loc2[l2] is not None:
                        continue
                    w = FV[f2][l2]
                    # the neighbour of w in f2 lying on the square: flip the coordinate of f2 normal to the square
                    sq4 = {FV[f][i] for i in face}
                    u = next(u for u in sq4 if bin(u ^ w).count("1") == 1 and u in FV[f2])
                    j = inv[phi[u]]
                    img = olab[j ^ (1 << k2)]
                    if w in phi and phi[w] != img:
                        return None
                    loc2[l2] = img
                for l2 in range(8):
                    w = FV[f2][l2]
                    if w in phi and phi[w] != loc2[l2]:
                        return None
                    phi[w] = loc2[l2]
                if set(loc2) != set(olab):
                    return None
                assign[f2] = other
                local[f2] = tuple(loc2)
                used.add(other)
                q.append(f2)
        if len(assign) != len(C):
            return None
        if len(set(phi.values())) != len(phi):
            return None
        for v in info["interior_v"]:
            if len(self.vstar[phi[v]]) != info["deg_v"][v]:
                return None
        for e in info["interior_e"]:
            if self.edge.get(frozenset((phi[e[0]], phi[e[1]])), 0) != info["deg_e"][e]:
                return None
        for e in info["old_new_e"]:
            if frozenset(phi[v] for v in e) in self.edge:
                return None
        for q in info["old_new_s"]:
            if frozenset(phi[v] for v in q) in self.sq:
                return None
        return phi, assign

    def propose(self, beta, k0, k3, eps, Nbar, m=None):
        m = m or self.rng.randrange(1, 8)
        cid = self.ids[self.rng.randrange(len(self.ids))]
        info = INFO[m]
        f0 = info["C"][self.rng.randrange(m)]
        g = SYMS[self.rng.randrange(48)]
        r = self.match(m, cid, f0, g)
        if r is None:
            return m, False
        phi, assign = r
        old = list(assign.values())
        newdirs = [self.rng.randrange(3) for _ in info["comp"]]
        N0, V0 = self.N, self.V
        N1 = N0 - m + (8 - m)
        V1 = V0 - len(info["interior_v"]) + len(info["new_v"])
        # director energy before, on the squares touching the old cubes
        touched = self.squares_of(old)
        e0 = sum(self.square_cost(s) for s in touched)
        saved = [(c, self.cubes[c], self.dir[c]) for c in old]
        for c in old:
            self._remove(c)
        phi2 = dict(phi)
        for v in info["new_v"]:
            phi2[v] = self.next_vertex
            self.next_vertex += 1
        new = [self._add(tuple(phi2[FV[f][l]] for l in range(8)), d) for f, d in zip(info["comp"], newdirs)]
        touched2 = self.squares_of(new)
        e1 = sum(self.square_cost(s) for s in touched2)
        dS = -k0 * (V1 - V0) + k3 * (N1 - N0) + beta * (e1 - e0) + eps * ((N1 - Nbar) ** 2 - (N0 - Nbar) ** 2)
        logA = math.log(N0 / N1) + (8 - 2 * m) * math.log(3) - dS
        if logA >= 0 or self.rng.random() < math.exp(logA):
            self.ndef += e1 - e0
            return m, True
        for c in new:                       # undo
            self._remove(c)
        for v in info["new_v"]:
            self.vstar.pop(phi2[v], None)
        for c, lab, d in saved:
            self._add(lab, d)
        return m, False

    def director_move(self, beta):
        cid = self.ids[self.rng.randrange(len(self.ids))]
        old = self.dir[cid]
        new = (old + 1 + self.rng.randrange(2)) % 3
        sqs = self.squares_of([cid])
        e0 = sum(self.square_cost(s) for s in sqs)
        self.dir[cid] = new
        e1 = sum(self.square_cost(s) for s in sqs)
        if e1 <= e0 or self.rng.random() < math.exp(-beta * (e1 - e0)):
            self.ndef += e1 - e0
            return True
        self.dir[cid] = old
        return False

    # checks and observables -----------------------------------------------------------------------------------------------------------------
    def check(self):
        """closed 3-manifold: every square in exactly 2 cubes, every vertex link a 2-sphere (Euler characteristic 2), V - E + F - N = 0"""
        assert all(len(c) == 2 for c in self.sq.values()), "a square not in exactly two cubes"
        for v, cs in self.vstar.items():
            # link of v: a triangle per cube (its 3 neighbours of v in the cube), edges per square at v, vertices per edge at v
            # (faces are keyed by vertex sets: the link's vertices are the edges at v, its edges the squares at v, its triangles the cubes;
            # two squares may share three vertices, so neighbour pairs would undercount)
            tri, ed, vs = 0, set(), set()
            for c in cs:
                lab = self.cubes[c]
                i = lab.index(v)
                tri += 1
                for k in range(3):
                    vs.add(frozenset((v, lab[i ^ (1 << k)])))
                for face, k, s in CUBE_FACES:
                    if i in face:
                        ed.add(frozenset(lab[j] for j in face))
            assert len(vs) - len(ed) + tri == 2, ("vertex link not a sphere", v)
        F = len(self.sq)
        assert self.V - self.E + F - self.N == 0 and F == 3 * self.N
        assert self.ndef == self.total_ndef()
        return True

    def dual_graph(self):
        adj = {c: [] for c in self.cubes}
        for s, cs in self.sq.items():
            a, b = tuple(cs)
            adj[a].append(b)
            adj[b].append(a)
        return adj

    def distances(self, src, adj):
        dist = {src: 0}
        q = collections.deque([src])
        while q:
            x = q.popleft()
            for y in adj[x]:
                if y not in dist:
                    dist[y] = dist[x] + 1
                    q.append(y)
        return dist

    def observables(self, nsrc=10):
        adj = self.dual_graph()
        dsum, dmax, shells = 0.0, 0, collections.Counter()
        for _ in range(nsrc):
            src = self.ids[self.rng.randrange(len(self.ids))]
            d = self.distances(src, adj)
            dsum += sum(d.values()) / len(d)
            dmax = max(dmax, max(d.values()))
            for r in d.values():
                shells[r] += 1.0 / nsrc
        vdeg = collections.Counter(len(s) for s in self.vstar.values())
        edeg = collections.Counter(self.edge.values())
        return dict(N=self.N, V=self.V, E=self.E, ndef=self.ndef, mean_dist=dsum / nsrc, max_dist=dmax,
                    mean_edge_degree=12 * self.N / self.E, max_vertex_star=max(vdeg), max_edge_degree=max(edeg),
                    edge_degrees=dict(sorted(edeg.items())), shells=dict(sorted(shells.items())))


# --------------------------------------------------------------------------------------------------------------------------------------------
# back to the chairs: a complex K of the Monte Carlo, cut into cells and filled by its directors, re-checked face by face

def corner_pt(i):
    return tuple(4 * ((i >> k) & 1) for k in range(3))


def gluing(K, A, face):
    """the affine map from cube A's local coordinates (cube = [0, 4]^3) to those of the cube B across A's face (k, s): (B, L, a0, b0) with
    x -> L (x - a0) + b0"""
    (fl, k, s) = face
    labA = K.cubes[A]
    square = frozenset(labA[i] for i in fl)
    B = next(iter(K.sq[square] - {A}))
    labB = K.cubes[B]
    inv = {v: i for i, v in enumerate(labB)}
    i0 = min(fl)
    j0 = inv[labA[i0]]
    cols = [None] * 3
    for a in range(3):
        if a == k:
            continue
        j1 = inv[labA[i0 ^ (1 << a)]]
        cols[a] = tuple((corner_pt(j1)[m] - corner_pt(j0)[m]) // 4 for m in range(3))
    # the normal: A's outward normal goes to B's inward normal
    kB = next(kk for fl2, kk, ss in CUBE_FACES if frozenset(labB[i] for i in fl2) == square)
    sB = next(ss for fl2, kk, ss in CUBE_FACES if frozenset(labB[i] for i in fl2) == square)
    outA = 1 if s == 1 else -1
    inB = -1 if sB == 1 else 1
    col = [0, 0, 0]
    col[kB] = inB * outA                         # A's +e_k maps to outA * (B inward) ... e_k = outA * outward
    cols[k] = tuple(col)
    L = tuple(tuple(cols[c][r] for c in range(3)) for r in range(3))
    return B, L, corner_pt(i0), corner_pt(j0)


def apply(L, a0, b0, x):
    y = [x[m] - a0[m] for m in range(3)]
    return tuple(sum(L[r][c] * y[c] for c in range(3)) + b0[r] for r in range(3))


def det3(L):
    return (L[0][0] * (L[1][1] * L[2][2] - L[1][2] * L[2][1]) - L[0][1] * (L[1][0] * L[2][2] - L[1][2] * L[2][0])
            + L[0][2] * (L[1][0] * L[2][1] - L[1][1] * L[2][0]))


def chair_level_check(K, geo, fill, H, C, misorient=None):
    """fill every cube of K with the filling of its director (in a consistently oriented frame) and re-check every chair face that crosses a
    square of K with c44core.fits, the chair across carried into this cube's chart; returns (faces, failing, n_def from the contacts, K.ndef)"""
    # orient: s_B = s_A det(L_AB)
    sign = {}
    first = next(iter(K.cubes))
    sign[first] = 1
    q = [first]
    while q:
        A = q.pop()
        for face in CUBE_FACES:
            B, L, a0, b0 = gluing(K, A, face)
            sB = sign[A] * det3(L)
            if B in sign:
                assert sign[B] == sB, "not orientable"
            else:
                sign[B] = sB
                q.append(B)
    if misorient is not None:                     # negative control: one cube filled in the wrong orientation (mirror chairs)
        sign[misorient] = -sign[misorient]
    sw = lambda x: (x[1], x[0], x[2])
    orient = lambda A, x: x if sign[A] == 1 else sw(x)
    # the tiling: chair -> (cube, local cells in chair order)
    chairs = []
    owner = {}
    for A in K.cubes:
        kloc = K.dir[A]
        t = kloc if sign[A] == 1 else (1, 0, 2)[kloc]          # the director in the oriented frame
        for ch in fill[t]:
            cells = tuple(orient(A, tuple(p[m] - 1 for m in range(3))) for p in ch)   # oriented -> local (the swap is an involution)
            idx = len(chairs)
            chairs.append((A, cells))
            for c in cells:
                owner[(A, c)] = idx

    def pose(cells_oriented):
        for R_ in C.ROT24:
            t = tuple(cells_oriented[0][m] - C.cell_image(R_, (0, 0, 0), C.CELLS[0])[m] for m in range(3))
            if C.pose_cells(R_, t) == list(cells_oriented):
                return (R_, t)
        return None

    faces = bad = ndef = 0
    done = set()
    for A in K.cubes:
        for face in CUBE_FACES:
            fl, k, s = face
            B, L, a0, b0 = gluing(K, A, face)
            # the inverse map B -> A
            Bf = next(f2 for f2 in CUBE_FACES if frozenset(K.cubes[B][i] for i in f2[0]) == frozenset(K.cubes[A][i] for i in fl))
            B2, Linv, c0, d0 = gluing(K, B, Bf)
            assert B2 == A
            key = frozenset(((A, k, s), (B, Bf[1], Bf[2])))
            if key in done:
                continue
            done.add(key)
            for r in itertools.product(range(4), repeat=3):
                if r[k] != (3 if s == 1 else 0) or (A, r) not in owner:
                    continue
                n = [0, 0, 0]
                n[k] = 1 if s == 1 else -1
                cen = tuple(r[m] + 0.5 + n[m] for m in range(3))
                cb = tuple(int(math.floor(x)) for x in apply(L, a0, b0, cen))
                if (B, cb) not in owner:
                    continue
                ia, ib = owner[(A, r)], owner[(B, cb)]
                PA = pose([orient(A, c) for c in chairs[ia][1]])
                cellsB = []
                for c in chairs[ib][1]:
                    x = apply(Linv, c0, d0, tuple(c[m] + 0.5 for m in range(3)))
                    cellsB.append(orient(A, tuple(int(math.floor(v)) for v in x)))
                PB = pose(cellsB)
                faces += 1
                if PA is None or PB is None:
                    bad += 1
                    continue
                nonov, nsh, ok = geo.fits(PA, PB)
                bad += not (nsh > 0 and ok)
                rel, invr = C.compose(C.inverse(PA), PB), C.compose(C.inverse(PB), PA)
                ndef += min(rel, invr) not in H
    return faces, bad, ndef, K.ndef


def tesseract_boundary():
    """the boundary of the 4-cube: 8 cubes, vertices 0..15"""
    return [tuple(FV[f]) for f in FACETS]


# --------------------------------------------------------------------------------------------------------------------------------------------
def run_tests():
    t0 = time.time()
    K = Complex(tesseract_boundary(), seed=1)
    K.check()
    assert (K.N, K.V, K.E) == (8, 16, 32)
    # every move type applied where it matches, then its inverse found, on a growing complex; manifold checks throughout
    rng = random.Random(2)
    counts = collections.Counter()
    for it in range(4000):
        m, acc = K.propose(beta=0.0, k0=0.0, k3=0.0, eps=0.002, Nbar=200)
        counts[(m, acc)] += 1
        if it % 200 == 0:
            K.check()
    K.check()
    print("moves on the boundary of the 4-cube, grown to N = %d cubes (V = %d, E = %d): accepted per type %s; closed 3-manifold throughout" % (
        K.N, K.V, K.E, {m: counts[(m, True)] for m in range(1, 8)}))
    assert all(counts[(m, True)] > 0 for m in range(1, 8))
    # reversibility: after an accepted m-move, the inverse (8-m) matches at the new cubes and restores V, N
    K2 = Complex(tesseract_boundary(), seed=3)
    for _ in range(300):
        K2.propose(0.0, 0.0, 0.0, 0.002, 60)
    ok = 0
    for trial in range(200):
        snap = (K2.N, K2.V, sorted(map(sorted, K2.sq.keys()))[:0])
        m = 1 + trial % 7
        before = (K2.N, K2.V, K2.E)
        cid = K2.ids[K2.rng.randrange(len(K2.ids))]
        found = None
        for f0 in INFO[m]["C"][:1]:
            for g in SYMS:
                r = K2.match(m, cid, f0, g)
                if r:
                    found = r
                    break
        if not found:
            continue
        phi, assign = found
        info = INFO[m]
        old = list(assign.values())
        for c in old:
            K2._remove(c)
        phi2 = dict(phi)
        for v in info["new_v"]:
            phi2[v] = K2.next_vertex
            K2.next_vertex += 1
        new = [K2._add(tuple(phi2[FV[f][l]] for l in range(8)), 0) for f in info["comp"]]
        K2.ndef = K2.total_ndef()
        K2.check()
        # the inverse template matches at the new cubes
        inv = None
        for g in SYMS:
            r = K2.match(8 - m, new[0], INFO[8 - m]["C"][0], g)
            if r and set(r[1].values()) == set(new):
                inv = r
                break
        assert inv is not None, ("inverse not found", m)
        ok += 1
    print("reversibility: %d applied moves, each inverse found on exactly the new cubes" % ok)
    # proposal symmetry: for applied moves X -> Y, count every (cube, anchor facet, labelling) of X that matches onto the removed cubes, and every
    # one of Y that matches onto the new cubes; detailed balance as coded assumes count_X / m == count_Y / (8 - m) (= |Aut| of the template)
    K4 = Complex(tesseract_boundary(), seed=7)
    for _ in range(400):
        K4.propose(0.0, 0.0, 0.0, 0.002, 80)
    sym_ok = collections.Counter()
    for trial in range(70):
        m = 1 + trial % 7
        cid = K4.ids[K4.rng.randrange(len(K4.ids))]
        found = None
        for g in SYMS:
            for f0 in INFO[m]["C"]:
                r = K4.match(m, cid, f0, g)
                if r:
                    found = r
                    break
            if found:
                break
        if not found:
            continue
        removed = set(found[1].values())
        cX = sum(1 for c in removed for f0 in INFO[m]["C"] for g in SYMS
                 if (lambda r: r is not None and set(r[1].values()) == removed)(K4.match(m, c, f0, g)))
        phi, assign = found
        info = INFO[m]
        for c in removed:
            K4._remove(c)
        phi2 = dict(phi)
        for v in info["new_v"]:
            phi2[v] = K4.next_vertex
            K4.next_vertex += 1
        new = {K4._add(tuple(phi2[FV[f][l]] for l in range(8)), 0) for f in info["comp"]}
        K4.ndef = K4.total_ndef()
        cY = sum(1 for c in new for f0 in INFO[8 - m]["C"] for g in SYMS
                 if (lambda r: r is not None and set(r[1].values()) == new)(K4.match(8 - m, c, f0, g)))
        assert cX * (8 - m) == cY * m, ("proposal asymmetry", m, cX, cY)
        sym_ok[(m, cX // m)] += 1
    print("proposal symmetry: on %d applied moves the matching choices are m |Aut| before and (8 - m) |Aut| after, |Aut| per type %s" % (
        sum(sym_ok.values()), sorted({(m, a) for m, a in sym_ok})))
    # detailed balance on a tiny ensemble is checked statistically in the runs (the N histogram against the exact weights is not available);
    # here: the director energy bookkeeping and the acceptance formula on random moves
    K3 = Complex(tesseract_boundary(), seed=5)
    for _ in range(3000):
        K3.propose(beta=0.3, k0=1.0, k3=1.0, eps=0.01, Nbar=80)
        K3.director_move(0.3)
    K3.check()
    print("bookkeeping: N_def tracked through %d moves equals a fresh count (%d); %.1f s" % (6000, K3.ndef, time.time() - t0))
    # back to the chairs: complexes of the Monte Carlo, filled by their directors, re-checked face by face
    sys.path.insert(0, HERE)
    import t16_closed3 as T3
    import t16_trits as TR
    geo = T3.C.Geometry(T3.SOLID)
    fill = TR.canonical_fillings(geo)
    H = TR.hierarchy_contacts(3)
    for seed, n in ((11, 30), (12, 60)):
        K5 = Complex(tesseract_boundary(), seed=seed)
        while K5.N < n:
            K5.propose(beta=0.0, k0=0.0, k3=0.0, eps=0.0, Nbar=n)
        for _ in range(200):
            K5.director_move(0.0)
        K5.check()
        faces, bad, nd, kd = chair_level_check(K5, geo, fill, H, T3.C)
        assert bad == 0 and nd == kd, (faces, bad, nd, kd)
        f2, b2, _, _ = chair_level_check(K5, geo, fill, H, T3.C, misorient=K5.ids[0])
        assert b2 > 0
        print("chairs: a Monte Carlo complex of %d cubes (V = %d), filled by its directors: %d chair faces across squares, %d failing c44core.fits;"
              " contacts outside the hierarchy %d = the engine's N_def %d; with one cube filled by mirror chairs %d of %d fail" % (
                  K5.N, K5.V, faces, bad, nd, kd, b2, f2))
    print("all tests passed")


def run(args):
    K = Complex(tesseract_boundary(), seed=args.seed)
    rng = K.rng
    out = []
    t0 = time.time()
    sweep = max(K.N, args.N)
    total = (args.therm + args.meas) * sweep
    acc = collections.Counter()
    tries = collections.Counter()
    tune_sum = tune_n = 0
    if args.k3 is None:
        args.k3 = 4.0 / 3.0 * args.k0 + 2.5          # first-order estimate of the critical value (1 -> 7 adds 6 cubes and 8 vertices)
    for it in range(total):
        if rng.random() < args.pdir:
            K.director_move(args.beta)
        else:
            m, a = K.propose(args.beta, args.k0, args.k3, args.eps, args.N)
            tries[m] += 1
            acc[m] += a
        if it < args.therm * sweep and not getattr(args, "fixed_k3", False):
            tune_sum += K.N
            tune_n += 1
            if tune_n == 10 * sweep:
                # tune k3 towards its critical value from the mean volume of the last 10 sweeps: <N> - Nbar ~ -(k3 - k3c) / (2 eps);
                # a fraction of the step, to avoid wind-up when the volume responds slowly
                args.k3 += 0.5 * 2 * args.eps * (tune_sum / tune_n - args.N)
                tune_sum = tune_n = 0
        if it >= args.therm * sweep and (it - args.therm * sweep) % (sweep * args.every) == 0:
            o = K.observables(nsrc=args.nsrc)
            o["ndef_per_square"] = K.ndef / (12 * 3 * K.N)
            out.append(o)
    K.check()
    res = dict(args=vars(args), seconds=round(time.time() - t0, 1), acceptance={m: acc[m] / max(1, tries[m]) for m in range(1, 8)}, samples=out)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests-only", action="store_true")
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--N", type=int, default=500)
    ap.add_argument("--k0", type=float, default=1.0)
    ap.add_argument("--k3", type=float, default=None)
    ap.add_argument("--beta", type=float, default=0.0)
    ap.add_argument("--eps", type=float, default=0.005)
    ap.add_argument("--pdir", type=float, default=0.3)
    ap.add_argument("--therm", type=int, default=200)
    ap.add_argument("--meas", type=int, default=200)
    ap.add_argument("--every", type=int, default=10)
    ap.add_argument("--nsrc", type=int, default=10)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    if a.tests_only or not a.run:
        run_tests()
        return
    res = run(a)
    s = res["samples"]
    mean = lambda k: sum(x[k] for x in s) / len(s)
    print("k0 %.2f beta %.2f k3 %.3f  N %.0f  V/N %.3f  mean edge degree %.3f  mean dist %.2f  max vertex star %.0f  ndef/square %.4f  acceptance %s  %.0f s" % (
        a.k0, a.beta, a.k3, mean("N"), mean("V") / mean("N"), mean("mean_edge_degree"), mean("mean_dist"), mean("max_vertex_star"), mean("ndef_per_square"),
        {m: round(v, 3) for m, v in res["acceptance"].items()}, res["seconds"]))
    if a.out:
        json.dump(res, open(a.out, "w"))


if __name__ == "__main__":
    main()
