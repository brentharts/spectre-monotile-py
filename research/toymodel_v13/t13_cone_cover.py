#!/usr/bin/env python3
"""
toymodel_v13, stage S7: can hats tile around a cone point of the kite grid, in particular the valence-8 vertex (cone angle 480, deficit -120) that S6 left open?

Set-up (**Exact** combinatorics; coordinates are floats used only as dictionary keys).  The kite grid of the hat (hexagons of side 2, six kites each) has three kinds of
vertex: V (hexagon centre, 6 kites of 60 degrees, rotation symmetry of order 6), C (hexagon corner, 3 kites of 120, order 3), M (edge midpoint, 4 kites of 90, order 2).
A flat cone that is locally this grid away from its apex must have a holonomy that is a symmetry of the grid about the apex, so it is n wedges of angle
360/m glued in a cycle (m = 6, 3, 2): cone angle 60 n at a V apex, 120 n at a C apex, 180 n at an M apex.  (This corrects S6: an M apex with 5 kites, 450 degrees, is not
such a cone; the possible cone angles are exactly the multiples of 60.)  The cone is built from the universal cover of the punctured plane: a kite is (planar kite, sector
mod n).  Every hat of the plane, of either hand, whose interior does not contain the apex lifts to the cone, in n / gcd(n, m) ways.

Questions, for each apex and n, with hats of one hand or of both:
  (a) FULL: is there a set of disjoint hats covering every kite within distance R of the apex (hats may stick out)?
  (b) HOLE: the same with the n kites at the apex left out as a hole (the Hat Trick's pentagons are the case V, n = 5).
  (c) RINGS: orbits of one hat under the rotation of the cone that are disjoint, avoid the hole and cover every kite sharing an edge with the hole.
The search is a complete depth-first exact cover (first uncovered kite by distance from the apex), so "none" is a proof for that R and "found" is a patch, not a tiling of the cone.

Run:  python3 t13_cone_cover.py      (`--tests-only` for the checks; the full run writes results_cone_cover.json)
"""
from __future__ import annotations

import cmath
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
S3 = math.sqrt(3.0)
DELTA = 0.1234567                               # generic offset of the wedge boundaries (radians)


def hexpt(x, y):
    return complex(x + 0.5 * y, S3 / 2 * y)


# the hat outline of Smith, Myers, Kaplan and Goodman-Strauss in hexagonal coordinates (edges of length 1 and sqrt 3)
HAT_OUTLINE = [hexpt(*p) for p in [(0, 0), (-1, -1), (0, -2), (2, -2), (2, -1), (4, -2), (5, -1), (4, 0), (3, 0), (2, 2), (0, 3), (0, 2), (-1, 2)]]


def key(z):
    return (round(z.real, 5), round(z.imag, 5))


def inside(poly, z):
    """point strictly inside polygon (ray casting)"""
    c = False
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        if (a.imag > z.imag) != (b.imag > z.imag):
            x = a.real + (z.imag - a.imag) / (b.imag - a.imag) * (b.real - a.real)
            if x > z.real:
                c = not c
    return c


def hex_kites(c, phi0):
    """the 6 kites of the hexagon with centre c: corners (centre, midpoint, corner, midpoint)"""
    out = []
    for k in range(6):
        v = c + 2 * cmath.exp(1j * (phi0 + k * math.pi / 3))
        m0 = c + S3 * cmath.exp(1j * (phi0 + k * math.pi / 3 - math.pi / 6))
        m1 = c + S3 * cmath.exp(1j * (phi0 + k * math.pi / 3 + math.pi / 6))
        out.append((c, m0, v, m1))
    return out


def lattice(phi0, rmax):
    """hexagon centres (triangular lattice of spacing 2 sqrt 3, first neighbour at angle phi0 + 30 degrees)"""
    a = 2 * S3 * cmath.exp(1j * (phi0 + math.pi / 6))
    b = a * cmath.exp(1j * math.pi / 3)
    n = int(rmax / 3) + 3
    return [i * a + j * b for i in range(-n, n + 1) for j in range(-n, n + 1) if abs(i * a + j * b) <= rmax]


_BASE = {}


def base_hat():
    """Align the outline with the grid: returns (phi0, list of the 8 kite centroids of the hat, with a hexagon centre at 0)."""
    if _BASE:
        return _BASE["v"]
    area = abs(sum((HAT_OUTLINE[i].conjugate() * HAT_OUTLINE[(i + 1) % 13]).imag for i in range(13))) / 2
    assert abs(area - 8 * S3) < 1e-9, area
    for phi0 in (0.0, math.pi / 6):
        for origin in HAT_OUTLINE:
            cents = []
            for c in lattice(phi0, 12):
                for kt in hex_kites(c + origin, phi0):
                    z = sum(kt) / 4
                    if inside(HAT_OUTLINE, z):
                        cents.append((z, kt))
            if len(cents) != 8:
                continue
            # every corner of the 8 kites lies in the closed polygon: test by nudging towards the centroid
            if all(inside(HAT_OUTLINE, p + 1e-6 * (z - p)) for z, kt in cents for p in kt):
                _BASE["v"] = (phi0, [z - origin for z, _ in cents])
                return _BASE["v"]
    raise RuntimeError("hat outline does not align with the kite grid")


class Cone:
    def __init__(self, apex="V", n=6, R=8.0, margin=9.0):
        self.apex, self.n, self.R = apex, n, R
        self.m = {"V": 6, "C": 3, "M": 2}[apex]
        self.omega = 2 * math.pi / self.m
        self.angle = 360 // self.m * n
        self.plane = n == self.m
        phi0, hat0 = base_hat()
        shift = {"V": 0j, "C": 2 * cmath.exp(1j * phi0), "M": S3 * cmath.exp(1j * (phi0 + math.pi / 6))}[apex]
        Rg = R + margin
        # planar kites around the apex
        self.cent, self.corners = [], []
        idx = {}
        for c in lattice(phi0, Rg + 6 + abs(shift)):
            for kt in hex_kites(c - shift, phi0):
                z = sum(kt) / 4
                if abs(z) <= Rg + 4:
                    idx[key(z)] = len(self.cent)
                    self.cent.append(z)
                    self.corners.append(kt)
        self.idx = idx
        self.at_apex = [i for i, kt in enumerate(self.corners) if min(abs(p) for p in kt) < 1e-9]
        assert len(self.at_apex) == {"V": 6, "C": 3, "M": 4}[apex]
        # edge adjacency
        cmap = {}
        for i, kt in enumerate(self.corners):
            for p in kt:
                cmap.setdefault(key(p), []).append(i)
        self.cmap = cmap
        # all planar hats (12 orientations x translations), as tuples of planar kite indices, with their hand
        hats = set()
        for hand in (0, 1):
            for r in range(6):
                rot = cmath.exp(1j * r * math.pi / 3)
                pts = [(z.conjugate() if hand else z) * rot for z in hat0]
                for t in lattice(phi0, Rg + 8 + abs(shift)):
                    ks = []
                    for z in pts:
                        k = idx.get(key(z + t - shift))
                        if k is None or abs(self.cent[k]) > Rg:
                            ks = None
                            break
                        ks.append(k)
                    if ks:
                        hats.add((hand, tuple(sorted(ks))))
        self.planar_hats = sorted(hats)
        self._lift()

    def _adjacent(self, i, j):
        return len({key(p) for p in self.corners[i]} & {key(p) for p in self.corners[j]}) == 2

    def cone_id(self, k, theta):
        q = math.floor((theta - DELTA) / self.omega)
        z0 = self.cent[k] * cmath.exp(-1j * q * self.omega)
        k0 = self.idx.get(key(z0))
        if k0 is None:
            return None
        return (k0, q % self.n)

    def _lift(self):
        n, m = self.n, self.m
        W = n // math.gcd(n, m)
        ids = {}
        self.kite_r = []
        self.kite_key = []

        def num(cid):
            if cid not in ids:
                ids[cid] = len(ids)
                self.kite_r.append(abs(self.cent[cid[0]]))
                self.kite_key.append(cid)
            return ids[cid]

        hats = {}
        for hand, ks in self.planar_hats:
            th = {ks[0]: cmath.phase(self.cent[ks[0]]) % (2 * math.pi)}
            todo = [ks[0]]
            while todo:
                a = todo.pop()
                for b in ks:
                    if b not in th and self._adjacent(a, b):
                        d = cmath.phase(self.cent[b] / self.cent[a])
                        th[b] = th[a] + d
                        todo.append(b)
            assert len(th) == 8
            ok = all(abs((th[b] - th[a]) - cmath.phase(self.cent[b] / self.cent[a])) < 1e-6
                     for a in ks for b in ks if a < b and self._adjacent(a, b))
            if not ok and not self.plane:
                continue                                   # the apex is inside this hat: it does not lift
            for w in range(W):
                cids = [self.cone_id(k, th[k] + 2 * math.pi * w) for k in ks]
                if any(c is None for c in cids):
                    continue
                if len(set(cids)) != 8:
                    continue
                hats[frozenset(num(c) for c in cids)] = hand
        self.ids = ids
        self.hats = [(h, sorted(s)) for s, h in hats.items()]
        self.hole = sorted(ids[c] for c in ids if c[0] in self.at_apex_reduced())
        self.must = sorted((i for i in range(len(ids)) if self.kite_r[i] <= self.R), key=lambda i: (self.kite_r[i], i))

    def at_apex_reduced(self):
        """planar kites at the apex whose centroid lies in the fundamental wedge"""
        out = set()
        for k in self.at_apex:
            th = cmath.phase(self.cent[k]) % (2 * math.pi)
            q = math.floor((th - DELTA) / self.omega)
            out.add(self.idx[key(self.cent[k] * cmath.exp(-1j * q * self.omega))])
        return out

    # -----------------------------------------------------------------------------------------
    def cover(self, hole=False, hands=(0, 1), node_limit=2_000_000):
        """Complete search for disjoint hats covering every must kite (minus the hole).  Returns dict(found, nodes, exhausted, hats)."""
        holemask = sum(1 << i for i in self.hole) if hole else 0
        must = [i for i in self.must if not (holemask >> i & 1)]
        by = {i: [] for i in must}
        for hand, ks in self.hats:
            if hand not in hands:
                continue
            mk = sum(1 << i for i in ks)
            if mk & holemask:
                continue
            for i in ks:
                if i in by:
                    by[i].append(mk)
        nodes = 0
        sol = []
        sys.setrecursionlimit(10000)

        def rec(pos, occ):
            nonlocal nodes
            while pos < len(must) and (occ >> must[pos]) & 1:
                pos += 1
            if pos == len(must):
                return True
            nodes += 1
            if nodes > node_limit:
                raise TimeoutError
            for mk in by[must[pos]]:
                if not (mk & occ):
                    sol.append(mk)
                    if rec(pos + 1, occ | mk):
                        return True
                    sol.pop()
            return False

        try:
            found = rec(0, holemask)
            exhausted = True
        except TimeoutError:
            found, exhausted = False, False
        return {"found": found, "nodes": nodes, "exhausted": exhausted, "n_must": len(must), "n_hats": len(sol) if found else 0,
                "solution": [[i for i in range(len(self.ids)) if mk >> i & 1] for mk in sol] if found else None}

    def rotate(self, ks):
        """the hat ks moved by one wedge"""
        out = []
        for i in ks:
            k0, q = self.kite_key[i]
            j = self.ids.get((k0, (q + 1) % self.n))
            if j is None:
                return None
            out.append(j)
        return sorted(out)

    def rings(self, hands=(0,)):
        """orbits of one hat under the rotation that are disjoint, avoid the hole, and cover all kites sharing an edge with the hole"""
        hole = set(self.hole)
        # neighbours of the hole: kites sharing an edge with an apex kite, taken in the fundamental wedge and rotated
        ap = self.at_apex_reduced()
        red_nb = set()
        for a in ap:
            for b in range(len(self.cent)):
                if b not in self.at_apex and abs(self.cent[b] - self.cent[a]) < 2.6 and self._adjacent(a, b):
                    red_nb.add(b)
        # b is adjacent to the wedge's apex kite across its outer edges: it lies in sector 0 (generic) -> orbit under rotation
        nbr = set()
        for b in red_nb:
            th = cmath.phase(self.cent[b]) % (2 * math.pi)
            cid = self.cone_id(b, th)
            for s in range(self.n):
                nbr.add(self.ids[(cid[0], (cid[1] + s) % self.n)])
        seen, out = set(), []
        for hand, ks in self.hats:
            if hand not in hands or hole & set(ks):
                continue
            orb = [ks]
            okay = True
            for _ in range(self.n - 1):
                nx = self.rotate(orb[-1])
                if nx is None:
                    okay = False
                    break
                orb.append(nx)
            if not okay:
                continue
            allk = [i for h in orb for i in h]
            if len(set(allk)) != 8 * self.n or not nbr <= set(allk):
                continue
            fk = frozenset(allk)
            tag = (frozenset(frozenset(h) for h in orb))
            if tag in seen:
                continue
            seen.add(tag)
            out.append({"hand": hand, "kites": sorted(fk)})
        return out


# ---------------------------------------------------------------------------------------------
def hat_vertex_counts():
    """How many kites of one hat meet at a grid vertex, by vertex type: {(type, count): number of such vertices of the hat}."""
    c = Cone("V", 6, R=4.0)
    from collections import Counter
    out = Counter()
    hand, ks = c.planar_hats[len(c.planar_hats) // 2]
    per = {}
    for k in ks:
        for p in c.corners[k]:
            per.setdefault(key(p), []).append(k)
    for kp, l in per.items():
        full = len(c.cmap[kp])
        if full in (3, 4, 6):                       # complete vertices only (the patch is large enough around this hat)
            out[({6: "V", 3: "C", 4: "M"}[full], len(l))] += 1
    return dict(out)


def lift_cover(quot, solution, cone):
    """Lift a cover of the quotient cone (same apex, n0 wedges, n0 | n) to `cone`: all hats of `cone` whose projection is a hat of the solution.
    Returns the list of hats; raises if the result is not a set of disjoint hats covering every must kite of `cone`."""
    assert quot.apex == cone.apex and cone.n % quot.n == 0 and abs(quot.R - cone.R) < 1e-9
    want = {frozenset(h) for h in solution}
    hats = []
    for hand, ks in cone.hats:
        proj = []
        for i in ks:
            k0, q = cone.kite_key[i]
            j = quot.ids.get((k0, q % quot.n))
            if j is None:
                proj = None
                break
            proj.append(j)
        if proj and len(set(proj)) == 8 and frozenset(proj) in want:
            hats.append((hand, ks))
    allk = [i for _, ks in hats for i in ks]
    if len(allk) != len(set(allk)) or not set(cone.must) <= set(allk):
        raise ValueError("lift is not a cover")
    return hats


def check_solution(cone, sol, hole=False):
    allk = [i for h in sol for i in h]
    known = {tuple(ks) for _, ks in cone.hats}
    must = set(cone.must) - (set(cone.hole) if hole else set())
    return len(allk) == len(set(allk)) and must <= set(allk) and all(tuple(h) in known for h in sol) and not (hole and set(allk) & set(cone.hole))


# ---------------------------------------------------------------------------------------------
def test_hat_is_eight_kites():
    phi0, hat0 = base_hat()
    assert len(hat0) == 8


def test_hat_meets_a_hexagon_centre_in_two_or_four_kites():
    """the hat is 4 + 2 + 2 kites of three hexagons: at a V vertex it has 2 or 4 kites, never an odd number"""
    hv = hat_vertex_counts()
    assert {k: v for k, v in hv.items() if k[0] == "V"} == {("V", 2): 2, ("V", 4): 1}, hv
    assert hv[("C", 3)] == 1 and hv[("M", 4)] == 1                  # one C vertex and one M vertex lie inside the hat


def test_plane_is_one_cone_for_all_three_apexes():
    for apex, n in (("V", 6), ("C", 3), ("M", 2)):
        c = Cone(apex, n, R=5.0)
        assert c.angle == 360 and c.plane
        r = c.cover(hands=(0, 1))
        assert r["found"] and check_solution(c, r["solution"]), (apex, r)                 # the plane has hat tilings


def test_cone_kite_counts():
    for apex, n in (("V", 5), ("V", 8), ("C", 4), ("M", 3)):
        c = Cone(apex, n, R=6.0)
        p = Cone(apex, c.m, R=6.0)
        assert len(c.must) * c.m == len(p.must) * n, (apex, n, len(c.must), len(p.must))      # n wedges against m
        assert len(c.hole) == n * {"V": 1, "C": 1, "M": 2}[apex]


def test_hat_trick_rings():
    """V apex with 5 wedges and the pentagon as a hole: exactly two rings of 5 hats of one hand, on the same 40 kites (v12, Result register).
    The same for 8 wedges: two rings of 8 hats on the same 64 kites around an octagon."""
    for n in (5, 8):
        c = Cone("V", n, R=6.0)
        for hand in (0, 1):
            r = c.rings(hands=(hand,))
            assert len(r) == 2 and r[0]["kites"] == r[1]["kites"] and len(r[0]["kites"]) == 8 * n, (n, hand, len(r))


def test_odd_valence_cone_points_cannot_be_covered():
    """V apex with 5, 7, 9 wedges, the apex kites to be covered: no cover, with both hands (the parity of the test above; here by exhausted search)."""
    for n in (5, 7, 9):
        r = Cone("V", n, R=6.0).cover(hole=False, hands=(0, 1))
        assert not r["found"] and r["exhausted"], (n, r)


def test_valence_8_vertex_is_covered_with_both_hands_and_not_with_one():
    c = Cone("V", 8, R=10.0)
    r = c.cover(hands=(0, 1))
    assert r["found"] and check_solution(c, r["solution"]) and r["n_must"] == 232
    apex = [len(set(h) & set(c.hole)) for h in r["solution"] if set(h) & set(c.hole)]
    assert sorted(apex) == [2, 2, 2, 2]                           # four hats, two apex kites each
    r1 = c.cover(hands=(0,))
    assert not r1["found"] and r1["exhausted"]


def test_lift_of_the_120_degree_cone_covers_the_480_degree_cone():
    q = Cone("V", 2, R=14.0)
    r = q.cover(hands=(0, 1))
    assert r["found"]
    for n in (4, 6, 8, 10):
        c = Cone("V", n, R=14.0)
        hats = lift_cover(q, r["solution"], c)
        assert len(hats) == r["n_hats"] * n // 2


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t0 = time.time()
        t()
        print("ok  ", t.__name__, f"({time.time() - t0:.1f}s)")
    print(f"{len(tests)} checks passed")


# ---------------------------------------------------------------------------------------------
def survey(R=10.0, limit=3_000_000):
    rows = []
    cases = [("V", n) for n in range(2, 13)] + [("C", n) for n in range(1, 6)] + [("M", 1), ("M", 2), ("M", 3)]
    for apex, n in cases:
        c = Cone(apex, n, R=R)
        row = {"apex": apex, "n": n, "cone_angle": c.angle, "deficit": 360 - c.angle, "R": R, "kites": len(c.must)}
        for hole in (False, True):
            for hands in ((0,), (0, 1)):
                r = c.cover(hole=hole, hands=hands, node_limit=limit)
                if r["found"]:
                    assert check_solution(c, r["solution"], hole)
                row[("hole" if hole else "full") + ("_1" if len(hands) == 1 else "_2")] = \
                    "found" if r["found"] else ("none" if r["exhausted"] else "undecided")
        if row["full_2"] == "undecided":                      # a rotation-symmetric cover lifted from the quotient cone, if there is one
            n0 = 2 if apex == "V" else 1
            if n % n0 == 0:
                q = Cone(apex, n0, R=R)
                rq = q.cover(hands=(0, 1), node_limit=limit)
                if rq["found"]:
                    lift_cover(q, rq["solution"], c)
                    row["full_2"] = "found*"
        row["rings_one_hand"] = len(c.rings(hands=(0,))) if apex == "V" else None
        rows.append(row)
    return rows


def quotient_radii(radii=(20.0, 40.0), limit=40_000_000):
    out = []
    for apex, n in (("V", 2), ("C", 1), ("M", 1)):
        for R in radii:
            c = Cone(apex, n, R=R)
            t0 = time.time()
            r = c.cover(hands=(0, 1), node_limit=limit)
            out.append({"apex": apex, "n": n, "cone_angle": c.angle, "R": R, "kites": r["n_must"], "found": r["found"], "exhausted": r["exhausted"],
                        "hats": r["n_hats"], "nodes": r["nodes"], "seconds": round(time.time() - t0, 1)})
            if not r["found"]:
                break
    return out


def unrolled(cone, i):
    """corners of cone kite i in the picture: polar angle scaled so that the whole cone fills 360 degrees (not an isometry)"""
    k0, q = cone.kite_key[i]
    z = cone.cent[k0]
    th0 = cmath.phase(z) % (2 * math.pi)
    if th0 < DELTA:
        th0 += 2 * math.pi
    pts = []
    for p in cone.corners[k0]:
        if abs(p) < 1e-9:
            pts.append(0j)
            continue
        th = th0 + cmath.phase(p / z) + q * cone.omega
        pts.append(abs(p) * cmath.exp(1j * th * 360.0 / cone.angle))
    return pts


def figure(path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    from matplotlib.collections import PatchCollection, LineCollection
    plt.rcParams.update({"font.size": 9, "axes.titlesize": 9, "legend.fontsize": 8, "savefig.dpi": 400, "savefig.bbox": "tight",
                         "axes.titleweight": "normal", "axes.titlelocation": "left", "legend.frameon": False})
    R = 9.0
    c = Cone("V", 8, R=R)
    full = c.cover(hands=(0, 1))
    holed = c.cover(hole=True, hands=(0, 1))
    ring = c.rings(hands=(0,))[0]["kites"]
    hand_of = {tuple(ks): h for h, ks in c.hats}
    col = {"plain": "#c9d6e3", "mirror": "#e69f00", "apex": "#1f4e79", "hole": "#ffffff"}
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.9))
    for ax, sol, kind in ((axes[0], full["solution"], "full"), (axes[1], holed["solution"], "hole")):
        patches, colors, segs = [], [], []
        for h in sol:
            hs = set(h)
            if kind == "full":
                focal = bool(hs & set(c.hole))
            else:
                focal = hs <= set(ring)
            colr = col["apex"] if focal else (col["mirror"] if hand_of[tuple(h)] else col["plain"])
            edges = {}
            for i in h:
                pts = unrolled(c, i)
                patches.append(Polygon([(p.real, p.imag) for p in pts], closed=True))
                colors.append(colr)
                for a in range(4):
                    e = tuple(sorted((key(pts[a]), key(pts[(a + 1) % 4]))))
                    edges[e] = edges.get(e, 0) + 1
            segs += [e for e, m in edges.items() if m == 1]
        ax.add_collection(PatchCollection(patches, facecolors=colors, edgecolors=colors, linewidths=0.2))
        ax.add_collection(LineCollection(segs, colors="#222222", linewidths=0.5))
        ax.plot([0], [0], "o", ms=3.0, color="#d62728", zorder=5)
        ax.set_xlim(-R - 6.5, R + 6.5); ax.set_ylim(-R - 6.5, R + 6.5)
        ax.set_aspect("equal"); ax.axis("off")
    axes[0].set_title("Four hats share a cone point of 480° (8 kites)")
    axes[1].set_title("Octagon left open: a ring of 8 hats closes around it")
    for ax, letter in zip(axes, "ab"):
        ax.text(-0.02, 1.04, letter, transform=ax.transAxes, fontsize=10, fontweight="bold", va="bottom", ha="right")
    from matplotlib.patches import Patch
    from matplotlib.lines import Line2D
    fig.legend(handles=[Patch(color=col["apex"], label="hats at the cone point (a) / ring of 8 (b)"), Patch(color=col["plain"], label="hat"),
                        Patch(color=col["mirror"], label="reflected hat"),
                        Line2D([], [], marker="o", ls="", color="#d62728", ms=4, label="cone point")],
               loc="lower center", ncol=4, fontsize=8, handlelength=1.2, columnspacing=1.4)
    fig.subplots_adjust(left=0.02, right=0.98, top=0.92, bottom=0.08, wspace=0.04)
    fig.savefig(path)
    return fig


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = {"hat_vertex_counts": {f"{k[0]}{k[1]}": v for k, v in hat_vertex_counts().items()}}
    print("kites of one hat at a grid vertex:", out["hat_vertex_counts"])
    rows = survey()
    out["survey"] = rows
    print("apex n  angle deficit kites | apex covered: 1 hand, 2 hands | apex kites as a hole: 1 hand, 2 hands | rings")
    for r in rows:
        print(f"  {r['apex']} {r['n']:2d}  {r['cone_angle']:4d}  {r['deficit']:+5d}  {r['kites']:4d} | {r['full_1']:9s} {r['full_2']:9s} | {r['hole_1']:9s} {r['hole_2']:9s} | {r['rings_one_hand']}")
    out["quotients"] = quotient_radii((20.0, 40.0, 60.0, 90.0) if "--deep" in argv else (20.0, 40.0))
    for q in out["quotients"]:
        print(f"  quotient cone {q['apex']}{q['n']} ({q['cone_angle']} deg): R = {q['R']:.0f}, {q['kites']} kites, {'found, ' + str(q['hats']) + ' hats' if q['found'] else ('none' if q['exhausted'] else 'undecided at the node limit')}"
              f" ({q['nodes']} nodes, {q['seconds']} s)")
    # the lift, checked at R = 18
    q = Cone("V", 2, R=18.0)
    r = q.cover(hands=(0, 1))
    lifted = {}
    for n in (4, 6, 8, 10, 12):
        lifted[n] = len(lift_cover(q, r["solution"], Cone("V", n, R=18.0)))
    out["lift_V2_R18"] = lifted
    print("lift of the V2 cover (R = 18) to n wedges, number of hats:", lifted)
    if "--deep" in argv:
        json.dump(out, open(os.path.join(HERE, "results_cone_cover_deep.json"), "w"), indent=1)
    else:
        json.dump(out, open(os.path.join(HERE, "results_cone_cover.json"), "w"), indent=1)
    if "--figure" in argv:
        figure(os.path.join(HERE, "fig_cone_480.png"))
        print("wrote fig_cone_480.png")


if __name__ == "__main__":
    main(sys.argv[1:])
