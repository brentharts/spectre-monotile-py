#!/usr/bin/env python3
"""
toymodel_v21, stages S0 (definitions), S1 and S2: a graph with no lengths.

v20 ended at a lattice with lengths: the variable that answers the first-law value row by row, the scale of the
bonds along a cut, is given a mass by the matter, because a uniform stretch changes the Hamiltonian (v20
t20_bonds.py).  Here a bond has no scale.  The matter's H is minus the adjacency matrix, and the geometry is the
graph.

Definitions.
  Graph: sites with three neighbours each, kept in counterclockwise order, so that the faces can be followed.
  Honeycomb on a torus: Ly rows of Lx sites, neighbours along the row joined, every other site joined to the row
    above; `shift` re-joins the last row to the first displaced along the row.
  Flip: the bond i-j is turned a quarter.  With i's other neighbours a, b and j's other neighbours c, d (in order),
    i gives b to j and takes d.  Every site keeps three neighbours.
  Curvature of a face of n sides: (6 - n) pi / 3.
  Relabelling: the sites renamed by a permutation.
  A closed graph with curvature: the triangles of an icosahedron with every edge divided n times; a site for each
    triangle, a face for each corner.  Twelve faces have five sides and are n faces apart; the rest have six.
  Ball of radius r about a face: the sites all three of whose faces are within r faces of it.  Its count: the
    bonds from those sites to the others.

Kill conditions (PLAN.md, set before any run)
  S1  Bonds as relations do not escape the mass if the energy per site differs between shapes of the torus by an
      amount that does not fall with the size.
  S2  The kinematics fails if the change of the count is not proportional to the distance of the cut beyond the
      five-sided face, or depends on how the cut is drawn by more than a bounded amount.

Results (run of this file)
  S0  (Exact numerics) Honeycomb of 12 by 8: 96 sites, 144 bonds, 48 faces, all of six sides; sites - bonds +
      faces = 0, a torus.  A relabelling changes the levels by 7e-15.  One flip leaves faces of 5, 5, 7, 7 sides
      and the rest six, and moves a level by 0.40; the flip turned back gives the same graph.
  S1  (Numeric) Energy per site at half filling, five shapes from 1 : 4 to 4 : 1 and two shifts:
          576 sites    mean -0.786930    spread 1.44e-3
          2304 sites   mean -0.787254    spread 2.08e-4
      The spread falls by 6.9 for four times the sites.  A stretch made by re-joining has no cost per site: the
      kill condition is not met.  (v20: a uniform scale on the bonds along one direction cost 0.164 lambda^2 per
      site.)
  S2  (Exact) Icosahedral graph, n = 24: 11520 sites, 5762 faces, twelve of five sides.  Counts of balls of
      radius r = 1 to 11:
          about a face far from the five-sided ones    6 r
          about a five-sided face                      5 r
          about a face x faces from a five-sided one   6 r for r <= x,  6 r - (r - x) for r > x
      for x = 1, 2, 3, 4, 6, 8, at two places each (toward and away from the next five-sided face), with no
      exception.  The count of a cut is lowered by one for every face by which it lies beyond a five-sided face:
      curvature times distance.  The kill condition is not met.

Reading.  S1: the mass of v20 is gone, for the reason expected: a torus of another shape is the same graph
near every site.  S2: on a graph the change of a cut's count is the sum of the curvature inside it, each weighted
by its distance from the cut.  That is the same weighting as the first-law value (energy times distance from
the cut).  So if curvature were the energy, face by face, with one constant, the count of any cut would change
by that constant times the first-law value, and this would be counting, with no lapse and no equation to solve.
Whether curvature is the energy is S3 to S5.

Run:  python3 t21_graph.py    (`--tests-only` for the checks only; about a minute)
"""
import itertools
import json
import math
import os
import sys
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------------------------------------- the graph
class Graph:
    """Sites with three neighbours each, listed counterclockwise: a graph drawn on a surface without crossings."""

    def __init__(self, nbr):
        self.nbr = [list(v) for v in nbr]
        self.n = len(self.nbr)

    def copy(self):
        return Graph(self.nbr)

    def adjacency(self):
        A = np.zeros((self.n, self.n))
        for i, v in enumerate(self.nbr):
            for j in v:
                A[i, j] += 1.0
        return A

    def bonds(self):
        return sorted({(min(i, j), max(i, j)) for i, v in enumerate(self.nbr) for j in v})

    def faces(self):
        """Every face as the list of its sites in order.  A face is followed by turning the same way at every site."""
        seen, out = set(), []
        for i in range(self.n):
            for j in self.nbr[i]:
                if (i, j) in seen:
                    continue
                f, a, b = [], i, j
                while (a, b) not in seen:
                    seen.add((a, b))
                    f.append(a)
                    k = self.nbr[b][(self.nbr[b].index(a) - 1) % 3]
                    a, b = b, k
                out.append(f)
        return out

    def sides(self):
        return sorted(len(f) for f in self.faces())

    def flip(self, i, j, back=False):
        """Turn the bond i-j by a quarter: two faces lose a side and two gain one.  `back` turns it the other way."""
        ni, nj = self.nbr[i], self.nbr[j]
        pi, pj = ni.index(j), nj.index(i)
        a, b = ni[(pi + 1) % 3], ni[(pi + 2) % 3]
        c, d = nj[(pj + 1) % 3], nj[(pj + 2) % 3]
        if len({a, b, c, d, i, j}) < 6:
            raise ValueError("the four other neighbours must be different sites")
        if back:
            self.nbr[i], self.nbr[j] = [j, b, c], [i, d, a]
            self.nbr[a][self.nbr[a].index(i)] = j
            self.nbr[c][self.nbr[c].index(j)] = i
        else:
            self.nbr[i], self.nbr[j] = [j, d, a], [i, b, c]
            self.nbr[b][self.nbr[b].index(i)] = j
            self.nbr[d][self.nbr[d].index(j)] = i
        return self

    def relabelled(self, perm):
        """The same graph with site i renamed perm[i]."""
        nbr = [None] * self.n
        for i, v in enumerate(self.nbr):
            nbr[perm[i]] = [perm[j] for j in v]
        return Graph(nbr)

    def energy_per_site(self):
        """Half filling of H = - adjacency: the sum of the lower half of the levels, over the number of sites."""
        e = np.linalg.eigvalsh(-self.adjacency())
        return float(e[: self.n // 2].sum() / self.n)


def honeycomb(Lx, Ly, shift=0):
    """The honeycomb on a torus, as rows of Lx sites joined along the row, and every other site joined to the row above.
    Lx, Ly even; `shift` (even) re-joins the last row to the first displaced by that many sites."""
    if Lx % 2 or Ly % 2 or shift % 2:
        raise ValueError("Lx, Ly and shift must be even")
    idx = lambda x, y: (x % Lx) * Ly + y
    nbr = [None] * (Lx * Ly)
    for x in range(Lx):
        for y in range(Ly):
            if (x + y) % 2 == 0:
                up = idx(x + shift, 0) if y == Ly - 1 else idx(x, y + 1)
                nbr[idx(x, y)] = [idx(x + 1, y), up, idx(x - 1, y)]
            else:
                down = idx(x - shift, Ly - 1) if y == 0 else idx(x, y - 1)
                nbr[idx(x, y)] = [idx(x + 1, y), idx(x - 1, y), down]
    return Graph(nbr)


# ---------------------------------------------------------------------------------------------- a closed graph with twelve five-sided faces
def icosahedral(n):
    """Triangles of an icosahedron divided n times along every edge.  Returns (corners, triangles, neighbours of each
    corner).  The graph of the model is its dual: a site for every triangle, a face for every corner; twelve corners
    have five triangles and the others six."""
    g = (1 + math.sqrt(5)) / 2
    V = [np.array(v, float) for v in ((-1, g, 0), (1, g, 0), (-1, -g, 0), (1, -g, 0), (0, -1, g), (0, 1, g), (0, -1, -g), (0, 1, -g),
                                      (g, 0, -1), (g, 0, 1), (-g, 0, -1), (-g, 0, 1))]
    F = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8),
         (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    key, corners, tris = {}, [], []

    def corner(p):
        k = tuple(np.round(p, 9) + 0.0)
        if k not in key:
            key[k] = len(corners)
            corners.append(p)
        return key[k]
    for a, b, c in F:
        pt = lambda i, j: corner((V[a] * (n - i - j) + V[b] * i + V[c] * j) / n)
        for i in range(n):
            for j in range(n - i):
                tris.append((pt(i, j), pt(i + 1, j), pt(i, j + 1)))
                if i + j < n - 1:
                    tris.append((pt(i + 1, j), pt(i + 1, j + 1), pt(i, j + 1)))
    around = [set() for _ in corners]
    for t in tris:
        for u, v in itertools.permutations(t, 2):
            around[u].add(v)
    return corners, tris, [sorted(s) for s in around]


def subdivide(tris0, n):
    """Every triangle of a triangulation divided n times along each edge, by names alone (no coordinates).  Returns
    (triangles, neighbours of each corner).  Two corners of the first triangulation may share one edge at most."""
    name = {}

    def corner(key):
        if key not in name:
            name[key] = len(name)
        return name[key]

    def point(a, b, c, i, j):
        w = {a: n - i - j, b: i, c: j}
        on = sorted(v for v in w if w[v] > 0)
        if len(on) == 1:
            return corner(("v", on[0]))
        if len(on) == 2:
            return corner(("e", on[0], on[1], w[on[1]]))
        return corner(("f", a, b, c, i, j))
    tris = []
    for a, b, c in tris0:
        for i in range(n):
            for j in range(n - i):
                tris.append((point(a, b, c, i, j), point(a, b, c, i + 1, j), point(a, b, c, i, j + 1)))
                if i + j < n - 1:
                    tris.append((point(a, b, c, i + 1, j), point(a, b, c, i + 1, j + 1), point(a, b, c, i, j + 1)))
    around = [set() for _ in name]
    for t in tris:
        for u, v in itertools.permutations(t, 2):
            around[u].add(v)
    return tris, [sorted(x) for x in around]


def klein_triangles():
    """The 56 triangles on 24 corners, seven at each corner, of the regular map of genus 3 (Klein's): built from the
    168 fractional linear maps of the eight points 0..6, infinity, with R: z -> z + 1 and S: z -> -1/z."""
    inv = {1: 1, 2: 4, 3: 5, 4: 2, 5: 3, 6: 6}
    R = tuple([(z + 1) % 7 for z in range(7)] + [7])
    S = tuple([7] + [(-inv[z]) % 7 for z in range(1, 7)] + [0])
    mul = lambda a, b: tuple(b[a[i]] for i in range(8))
    ident = tuple(range(8))
    group, todo = {ident}, [ident]
    while todo:
        g = todo.pop()
        for h in (mul(g, R), mul(g, S)):
            if h not in group:
                group.add(h)
                todo.append(h)
    assert len(group) == 168
    vertex = {}
    for g in sorted(group):
        if g not in vertex:
            k, h = len(set(vertex.values())), g
            for _ in range(7):
                vertex[h] = k
                h = mul(h, R)
    seen, tris = set(), []
    for g in sorted(group):
        if g in seen:
            continue
        orbit, h = [], g
        while h not in seen:
            seen.add(h)
            orbit.append(h)
            h = mul(mul(h, S), R)
        assert len(orbit) == 3
        tris.append(tuple(vertex[h] for h in orbit))
    return tris


def klein(n):
    """A closed graph of genus 3 with 56 n^2 sites: 24 faces of seven sides, n faces apart, the rest of six.
    Returns (None, triangles, neighbours of each corner), as icosahedral() does."""
    tris, around = subdivide(klein_triangles(), n)
    return None, tris, around


def dual_bonds(tris):
    edge = {}
    for t, tri in enumerate(tris):
        for u, v in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
            edge.setdefault((min(u, v), max(u, v)), []).append(t)
    assert all(len(v) == 2 for v in edge.values())
    return list(edge.values())


def distances(around, start):
    d = [-1] * len(around)
    d[start] = 0
    q = deque([start])
    while q:
        u = q.popleft()
        for v in around[u]:
            if d[v] < 0:
                d[v] = d[u] + 1
                q.append(v)
    return d


def counts(tris, bonds, around, centre, rmax):
    """The count of the cut around the ball of radius r: bonds between the sites (triangles) whose three faces
    (corners) are all within r faces of the centre face, and the other sites."""
    d = distances(around, centre)
    depth = [max(d[u] for u in tri) for tri in tris]
    return [sum(1 for s, t in bonds if (depth[s] <= r) != (depth[t] <= r)) for r in range(1, rmax + 1)]


# ---------------------------------------------------------------------------------------------- S0, S1, S2
def definitions():
    g = honeycomb(12, 8)
    rng = np.random.default_rng(0)
    perm = rng.permutation(g.n)
    e0, e1 = np.linalg.eigvalsh(-g.adjacency()), np.linalg.eigvalsh(-g.relabelled(perm).adjacency())
    f = g.copy().flip(*g.bonds()[40])
    back = f.copy().flip(*g.bonds()[40], back=True)
    turn = lambda v: v[v.index(min(v)):] + v[:v.index(min(v))]              # the same order round a site, from its least name
    nf = len(g.faces())
    return {"sites": g.n, "bonds": len(g.bonds()), "faces": nf, "sites_minus_bonds_plus_faces": g.n - len(g.bonds()) + nf,
            "sides": sorted(set(g.sides())), "relabelling_changes_levels_by": float(np.abs(e0 - e1).max()),
            "sides_after_a_flip": [s for s in f.sides() if s != 6], "faces_after_a_flip": len(f.faces()),
            "flip_and_back_is_the_same_graph": [turn(v) for v in back.nbr] == [turn(v) for v in g.nbr],
            "levels_changed_by_a_flip": float(np.abs(e0 - np.linalg.eigvalsh(-f.adjacency())).max())}


def shapes():
    out = []
    for N, dims in ((576, ((12, 48), (16, 36), (24, 24), (36, 16), (48, 12))), (2304, ((24, 96), (32, 72), (48, 48), (72, 32), (96, 24)))):
        rows = [{"Lx": Lx, "Ly": Ly, "shift": 0, "energy_per_site": honeycomb(Lx, Ly).energy_per_site()} for Lx, Ly in dims]
        Lx, Ly = dims[2]
        rows += [{"Lx": Lx, "Ly": Ly, "shift": s, "energy_per_site": honeycomb(Lx, Ly, s).energy_per_site()} for s in (2, Lx // 2)]
        e = [r["energy_per_site"] for r in rows]
        out.append({"sites": N, "rows": rows, "spread": max(e) - min(e), "mean": float(np.mean(e))})
    return out


def cone(n=24, rmax=11):
    corners, tris, around = icosahedral(n)
    bonds = dual_bonds(tris)
    five = [i for i, a in enumerate(around) if len(a) == 5]
    assert len(five) == 12 and all(len(a) in (5, 6) for a in around)
    p = five[0]
    dp = distances(around, p)
    dmin = np.min(np.array([distances(around, q) for q in five]), axis=0)
    flat = int(np.argmax(dmin))
    out = {"n": n, "sites": len(tris), "faces": len(corners), "five_sided": len(five), "nearest_five_to_the_flat_centre": int(dmin[flat]),
           "flat": counts(tris, bonds, around, flat, min(rmax, int(dmin[flat]) - 1)), "on_the_five_sided_face": counts(tris, bonds, around, p, rmax),
           "offset": []}
    other = np.min(np.array([distances(around, q) for q in five[1:]]), axis=0)
    for x in (1, 2, 3, 4, 6, 8):
        cands = [i for i in range(len(around)) if dp[i] == x]
        for c in sorted(cands, key=lambda i: -other[i])[:1] + sorted(cands, key=lambda i: other[i])[:1]:
            r = min(rmax, int(other[c]) - 1)
            cs = counts(tris, bonds, around, c, r)
            out["offset"].append({"x": x, "nearest_other_five": int(other[c]), "counts": cs,
                                  "six_r_minus_count": [6 * (k + 1) - v for k, v in enumerate(cs)]})
    return out


def report():
    r = {"definitions": definitions(), "shapes": shapes(), "cone": cone()}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_definitions():
    d = rep()["definitions"]
    assert d["sides"] == [6] and d["sites_minus_bonds_plus_faces"] == 0 and d["faces"] == d["sites"] // 2
    assert d["relabelling_changes_levels_by"] < 1e-12 and d["sides_after_a_flip"] == [5, 5, 7, 7]
    assert d["flip_and_back_is_the_same_graph"] and d["faces_after_a_flip"] == d["faces"] and d["levels_changed_by_a_flip"] > 0.1


def test_a_stretch_by_re_joining_has_no_cost_per_site():
    a, b = rep()["shapes"]
    assert a["sites"] * 4 == b["sites"] and a["spread"] < 2e-3 and b["spread"] < a["spread"] / 5
    assert abs(b["mean"] + 0.78725) < 1e-4


def test_curvature_moves_the_count_by_its_distance_beyond():
    c = rep()["cone"]
    assert c["five_sided"] == 12 and c["flat"] == [6 * r for r in range(1, len(c["flat"]) + 1)]
    assert c["on_the_five_sided_face"] == [5 * r for r in range(1, len(c["on_the_five_sided_face"]) + 1)]
    assert len(c["offset"]) == 12
    for o in c["offset"]:
        assert o["six_r_minus_count"] == [max(0, r - o["x"]) for r in range(1, len(o["counts"]) + 1)]


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_graph.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
