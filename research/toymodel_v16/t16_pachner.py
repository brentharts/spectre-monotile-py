#!/usr/bin/env python3
"""
toymodel_v16, Phase 1 of PLAN_2PLUS1_GRAVITY.md: the 2-2 Pachner flip acts on the register.

The register of toymodel_v13 (S9): cut every triangle of a closed oriented triangulated surface G into nine, leave the tiles at the vertices of G open,
and the one-handed hat tilings are exactly 2^|V(G)|, one bit per vertex (the state of the ring of deg(p) hats around the hole of deg(p) kites), with
V(sigma) = 7|F| - sum_<pq> sigma_p sigma_q vertices of the hat complex.  The holes are cone points of the flat kite metric, deficit 60 (6 - deg) degrees,
and the paper's main shortcoming is that they never move.

The 2-2 flip of an edge ab of G with faces abc, bad replaces them by adc, bcd (orientation kept).  deg a, deg b fall by one and deg c, deg d rise by one:
60 degrees of deficit move from c, d to a, b, and the total, 60 (6|V| - 2|E|) = 360 chi, is unchanged (Gauss-Bonnet).  A flip is legal here when cd is
not already an edge and a, b keep degree >= 3.

Kites are named combinatorially (a corner of the subdivision and its small triangle, by face and barycentric position), so a kite of a face that the flip
leaves alone has the same name on G and on G'.  For every legal flip of every surface tested, and every tiling T of G, the tilings T' of G' that induce
the same partition of those kites (hats cut to them, and the holes) are listed.  Results (**Exact**, exhaustive on the surfaces listed):

  (F1) the match is a bijection: every tiling of G agrees away from the two faces with exactly one tiling of G', and conversely, so a flip is a
       permutation of the register, i.e. a unitary between C^(2^|V|) and C^(2^|V|);
  (F2) it preserves every bit: sigma'_p = sigma_p for all p, the ring of p being read in any face of p that the flip keeps (a ring's two states differ
       in every hat, so one face decides it; a, b, c, d each keep at least one face);
  (F3) the vertex count changes by the two edges exchanged:  V'(sigma) - V(sigma) = sigma_a sigma_b - sigma_c sigma_d;
  (F4) deg a, deg b decrease and deg c, deg d increase by one; the sum of the deficits is 360 chi before and after.

So on the space  bigoplus_G C^(2^|V|)  the flip is  |G, sigma> -> |G', sigma>: the bits ride along, the cone angles move, and the coupling graph of the
vertex law is the triangulation itself.  This is a dynamical triangulation with an Ising spin on every vertex (Phase 2).

Run:  python3 t16_pachner.py              (all surfaces; the icosahedron and genus 2 take several minutes; writes results_pachner.json)
      python3 t16_pachner.py --tests-only (bipyramid, octahedron and 6 flips of the random 10-vertex sphere, about a minute)
"""
from __future__ import annotations

import collections
import itertools
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v13"))
import t13_square_sphere as SQ  # noqa: E402

N = 3


def point_keys(tris, n=N):
    """Index -> combinatorial key of every vertex of the (n, 0) subdivision, in the order of Surface.subdivided."""
    ids = {}

    def vid(k):
        if k not in ids:
            ids[k] = len(ids)
        return ids[k]

    def point(fi, f, i, j, k):
        A, B, C = f
        if i == n: return vid(("v", A))
        if j == n: return vid(("v", B))
        if k == n: return vid(("v", C))
        if k == 0: return vid(("e", min(A, B), max(A, B), i if A < B else j))
        if i == 0: return vid(("e", min(B, C), max(B, C), j if B < C else k))
        if j == 0: return vid(("e", min(A, C), max(A, C), i if A < C else k))
        return vid(("f", fi, i, j))

    for fi, f in enumerate(tris):
        for i in range(n):
            for j in range(n - i):
                k = n - 1 - i - j
                point(fi, f, i + 1, j, k); point(fi, f, i, j + 1, k); point(fi, f, i, j, k + 1)
                if k >= 1:
                    point(fi, f, i, j + 1, k); point(fi, f, i + 1, j, k); point(fi, f, i + 1, j + 1, k - 1)
    return {v: k for k, v in ids.items()}


def flip(tris, a, b):
    """The 2-2 flip of edge ab: (new triangle list, indices of the two faces, (a, b, c, d)) with abc, bad -> adc, bcd in place."""
    ia, ib = [i for i, t in enumerate(tris) if a in t and b in t]
    t = tris[ia]
    if t[(t.index(a) + 1) % 3] != b:
        ia, ib = ib, ia
    c = next(x for x in tris[ia] if x not in (a, b))
    d = next(x for x in tris[ib] if x not in (a, b))
    new = list(tris)
    new[ia], new[ib] = (a, d, c), (b, c, d)
    return new, (ia, ib), (a, b, c, d)


def edges_of(tris):
    return {frozenset(p) for t in tris for p in itertools.combinations(t, 2)}


def degrees(tris):
    return collections.Counter(v for t in tris for v in t)


def legal_flips(tris):
    E, deg = edges_of(tris), degrees(tris)
    out = []
    for e in sorted(E, key=sorted):
        a, b = sorted(e)
        _, _, (a, b, c, d) = flip(tris, a, b)
        if c != d and frozenset((c, d)) not in E and deg[a] > 3 and deg[b] > 3:
            out.append((a, b))
    return out


def register(tris, skip_faces=()):
    """All tilings of the register on tris: their restriction to the kites outside skip_faces (a partition of kite keys), bits and vertex counts."""
    S = SQ.Surface.subdivided(tris, N, "g")
    K = point_keys(tris)
    r = S.cover(hands=(0,), hole_tiles=S.original, cap=10 ** 6, keep=10 ** 6)
    assert r["exhausted"]
    rows = SQ.ring_states(S, r["solutions"], S.original)
    vmin = min(v for v, _ in rows)
    ref = next(st for v, st in rows if v == vmin)                   # the all-ones tiling (sum sigma sigma maximal)
    kkey = [(K[v], frozenset(K[x] for x in S.tri[ti]), ti // (N * N)) for v, ti in S.kite]
    out = []
    for sol, (V, st) in zip(r["solutions"], rows):
        part = {}
        for h, (mk, _) in enumerate(sol):
            for k in range(len(S.kite)):
                if mk >> k & 1:
                    part[k] = h
        blocks = collections.defaultdict(set)
        for k, kk in enumerate(kkey):
            if kk[2] not in skip_faces:
                blocks[part.get(k, "hole")].add(kk[:2])
        sigma = {p: int(st[S.orig_id[p]] == ref[S.orig_id[p]]) for p in S.orig_id}
        out.append(dict(restriction=frozenset(frozenset(b) for b in blocks.values()), sigma=sigma, V=V))
    return out


def flip_report(tris, a, b):
    G2, faces, (a, b, c, d) = flip(tris, a, b)
    R1, R2 = register(tris, faces), register(G2, faces)
    idx = collections.defaultdict(list)
    for j, t in enumerate(R2):
        idx[t["restriction"]].append(j)
    match = [idx.get(t["restriction"], []) for t in R1]
    bijection = all(len(m) == 1 for m in match) and len({m[0] for m in match if m}) == len(R2) == len(R1)
    bits_kept = law = True
    if bijection:
        for t, m in zip(R1, match):
            u = R2[m[0]]
            s = t["sigma"]
            bits_kept &= u["sigma"] == s
            law &= u["V"] - t["V"] == s[a] * s[b] - s[c] * s[d]
    d0, d1 = degrees(tris), degrees(G2)
    nV, nE = len(d0), len(edges_of(tris))
    chi = nV - nE + len(tris)
    deficit = lambda deg: sum(60 * (6 - deg[p]) for p in deg)
    return dict(edge=(a, b), abcd=(a, b, c, d), tilings=(len(R1), len(R2)), bijection=bool(bijection), bits_kept=bool(bits_kept),
                vertex_law=bool(law), degree_change=[d1[p] - d0[p] for p in (a, b, c, d)],
                deficit_total=(deficit(d0), deficit(d1), 360 * chi))


def survey(names, max_flips=None, verbose=True):
    ex = SQ.examples(big=True)
    out = {}
    for name in names:
        tris = ex[name]
        L = legal_flips(tris)
        t0 = time.time()
        reps = [flip_report(tris, a, b) for a, b in (L if max_flips is None else L[:max_flips])]
        out[name] = dict(vertices=len(degrees(tris)), legal_flips=len(L), tested=len(reps), reports=reps,
                         all_pass=all(r["bijection"] and r["bits_kept"] and r["vertex_law"] and r["degree_change"] == [-1, -1, 1, 1]
                                      and r["deficit_total"][0] == r["deficit_total"][1] == r["deficit_total"][2] for r in reps),
                         seconds=round(time.time() - t0, 1))
        if verbose:
            o = out[name]
            print(f"{name}: {o['tested']} of {o['legal_flips']} legal flips, all pass: {o['all_pass']} ({o['seconds']} s)", flush=True)
    return out


def run_tests():
    r = survey(["bipyramid", "octahedron"], verbose=False)
    r.update(survey(["random sphere (10 vertices)"], max_flips=6, verbose=False))
    for name, o in r.items():
        assert o["tested"] > 0 and o["all_pass"], (name, [x for x in o["reports"] if not x["bijection"]][:1])
    print("F1-F4: every legal flip tested (bipyramid %d, octahedron %d, random 10-vertex sphere %d of %d) is a bijection of the register, keeps every"
          " bit, changes V by sigma_a sigma_b - sigma_c sigma_d, moves 60 degrees of deficit from c, d to a, b and keeps the total at 360 chi"
          % (r["bipyramid"]["tested"], r["octahedron"]["tested"], r["random sphere (10 vertices)"]["tested"], r["random sphere (10 vertices)"]["legal_flips"]))
    print("all tests passed")
    return r


def main(argv):
    if "--tests-only" in argv:
        run_tests()
        return
    run_tests()
    names = ["bipyramid", "octahedron", "random sphere (10 vertices)", "torus (7 vertices)", "genus 2 (11 vertices)", "icosahedron"]
    r = survey(names)
    json.dump(r, open(os.path.join(HERE, "results_pachner.json"), "w"), indent=1, default=list)
    print("-> results_pachner.json")


if __name__ == "__main__":
    main(sys.argv)
