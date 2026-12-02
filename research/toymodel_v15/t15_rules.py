#!/usr/bin/env python3
"""toymodel_v15, S3 and S5: a local classical rule, and competing measurements, on the tile graph.

S3.  A cellular automaton on the Spectre tile graph (one bit per tile, neighbours = tiles sharing an edge).
     For the two linear rules
            P:  new bit = sum of the neighbours' bits (mod 2)
            Q:  new bit = own bit + sum of the neighbours' bits (mod 2)
     irreversibility is exact: one step loses as many bits as the nullity over F_2 of the adjacency matrix A
     (of A + 1), the share of configurations with no predecessor is 2^-nullity, and after t steps what is left
     is the rank of A^t.  Control: graphs with the same degrees, edges rewired at random.
     (Rules of the Life kind are not linear and are not treated here.)

S5.  Two Majorana modes on every tile.  Each step measures either the parity of the two modes of one tile
     (probability q) or the parity of one mode of each of two neighbouring tiles (probability 1 - q), all
     chosen at random.  The state stays a pairing (S1), so the entanglement of a disc is half a bit per pair
     cut.  The question: how the entanglement of a disc grows with the disc, as q varies.

    python3 t15_rules.py [--tests-only] [--level5]
"""
from __future__ import annotations

import json
import os
import random
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v14"))
import t14_collar as C  # noqa: E402


# ----------------------------------------------------------------------------------------------- S3
def packed(n, edges, diagonal=False):
    """adjacency matrix over F_2 as rows of 64-bit words"""
    w = (n + 63) // 64
    M = np.zeros((n, w), dtype=np.uint64)
    one = np.uint64(1)
    for a, b in edges:
        M[a, b // 64] ^= one << np.uint64(b % 64)
        M[b, a // 64] ^= one << np.uint64(a % 64)
    if diagonal:
        for i in range(n):
            M[i, i // 64] ^= one << np.uint64(i % 64)
    return M


def rank_f2(M, ncols):
    M = M.copy()
    r = 0
    one = np.uint64(1)
    for c in range(ncols):
        wi, bi = c // 64, np.uint64(c % 64)
        col = (M[r:, wi] >> bi) & one
        nz = np.nonzero(col)[0]
        if len(nz) == 0:
            continue
        p = r + int(nz[0])
        if p != r:
            M[[r, p]] = M[[p, r]]
        rows = r + 1 + np.nonzero(col[1:] if p == r else ((M[r + 1:, wi] >> bi) & one))[0]
        if len(rows):
            M[rows] ^= M[r]
        r += 1
        if r == len(M):
            break
    return r


def times_adjacency(nb, B, diagonal):
    """A B over F_2 for packed B: row i of the result is the sum of the rows of B at the neighbours of i"""
    out = B.copy() if diagonal else np.zeros_like(B)
    for i, ns in enumerate(nb):
        for j in ns:
            out[i] ^= B[j]
    return out


def neighbours(n, edges):
    nb = [[] for _ in range(n)]
    for a, b in edges:
        nb[a].append(b)
        nb[b].append(a)
    return nb


def rank_of_powers(n, edges, diagonal, tmax=60):
    """rank of A^t for t = 1, 2, ... until it stops falling"""
    nb = neighbours(n, edges)
    B = packed(n, edges, diagonal)
    out = [rank_f2(B, n)]
    for _ in range(tmax):
        B = times_adjacency(nb, B, diagonal)
        r = rank_f2(B, n)
        if r == out[-1]:
            break
        out.append(r)
    return out


def rewired(n, edges, rng, swaps_per_edge=10):
    """the same degrees, edges exchanged at random (no loops, no double edges)"""
    E = [tuple(e) for e in edges]
    S = set(E)
    m = len(E)
    done = 0
    while done < swaps_per_edge * m:
        i, j = rng.randrange(m), rng.randrange(m)
        (a, b), (c, d) = E[i], E[j]
        if rng.random() < 0.5:
            c, d = d, c
        if len({a, b, c, d}) < 4:
            continue
        e1, e2 = (min(a, d), max(a, d)), (min(c, b), max(c, b))
        if e1 in S or e2 in S:
            continue
        S.discard(E[i])
        S.discard(E[j])
        S.add(e1)
        S.add(e2)
        E[i], E[j] = e1, e2
        done += 1
    return E


# ----------------------------------------------------------------------------------------------- S5
def measure_run(n, edges, q, sweeps, rng, partner=None):
    """2n modes (2i, 2i + 1 on tile i).  Returns the pairing after `sweeps` sweeps of 2n random measurements."""
    p = partner if partner is not None else [i ^ 1 for i in range(2 * n)]
    m = len(edges)
    rr, ri = rng.random, rng.randrange
    for _ in range(sweeps * 2 * n):
        if rr() < q:
            i = ri(n)
            a, b = 2 * i, 2 * i + 1
        else:
            i, j = edges[ri(m)]
            a, b = 2 * i + (rr() < 0.5), 2 * j + (rr() < 0.5)
        if p[a] != b:
            c, d = p[a], p[b]
            p[a], p[b] = b, a
            p[c], p[d] = d, c
    return p


def disc_stats(pt, p, radii, centre):
    n = len(pt["cen"])
    dist = np.linalg.norm(pt["cen"] - pt["cen"][centre], axis=1)
    P = np.array(p)
    E = np.array(pt["edges"])
    out = []
    for r in radii:
        inside_tile = dist <= r
        inside = np.repeat(inside_tile, 2)
        out.append((int(np.sum(inside & ~inside[P])) / 2, int(np.sum(inside_tile[E[:, 0]] != inside_tile[E[:, 1]]))))
    cen2 = np.repeat(pt["cen"], 2, axis=0)
    length = np.linalg.norm(cen2 - cen2[P], axis=1)
    return out, float(np.mean(length)), float(np.mean(length > 100.0))


def competition(k, qs, radii, burn=60, samples=12, gap=3, seed=0):
    pt = C.patch(k)
    n = len(pt["cen"])
    edges = [tuple(e) for e in pt["edges"]]
    centre = int(np.argmin(np.linalg.norm(pt["cen"] - pt["cen"].mean(0), axis=1)))
    rows = []
    for q in qs:
        rng = random.Random(seed + int(1000 * q))
        p = measure_run(n, edges, q, burn, rng)
        S = np.zeros(len(radii))
        L, far, cut = 0.0, 0.0, None
        for _ in range(samples):
            p = measure_run(n, edges, q, gap, rng, p)
            st, ml, fr = disc_stats(pt, p, radii, centre)
            S += np.array([s for s, _ in st])
            cut = [c for _, c in st]
            L += ml
            far += fr
        S /= samples
        rows.append({"q": q, "bits": S.tolist(), "edges_cut": cut, "bits_per_edge_cut": (S / np.array(cut)).tolist(), "mean_pair_length": L / samples,
                     "share_of_modes_paired_further_than_100": far / samples})
    return {"tiles": n, "radii": list(radii), "rows": rows}


# ---------------------------------------------------------------------------------------------
def test_rank_over_f2():
    rng = np.random.default_rng(0)
    for n in (5, 70, 130):
        D = rng.integers(0, 2, size=(n, n))
        D = np.triu(D, 1)
        D = D + D.T
        edges = [(a, b) for a in range(n) for b in range(a + 1, n) if D[a, b]]
        M = packed(n, edges)
        # rank over F_2 by plain elimination
        A = D.copy() % 2
        r = 0
        for c in range(n):
            piv = [i for i in range(r, n) if A[i, c]]
            if not piv:
                continue
            A[[r, piv[0]]] = A[[piv[0], r]]
            for i in range(n):
                if i != r and A[i, c]:
                    A[i] ^= A[r]
            r += 1
        assert rank_f2(M, n) == r, (n, rank_f2(M, n), r)


def test_powers_and_predecessors_on_level_1():
    """9 tiles: the share of configurations with a predecessor is 2^(rank - 9), by exhaustion"""
    pt = C.patch(1)
    n = len(pt["cen"])
    assert n == 9
    nb = neighbours(n, pt["edges"])
    for diagonal in (False, True):
        images = set()
        for x in range(2 ** n):
            y = 0
            for i in range(n):
                b = ((x >> i) & 1) if diagonal else 0
                for j in nb[i]:
                    b ^= (x >> j) & 1
                y |= b << i
            images.add(y)
        assert len(images) == 2 ** rank_of_powers(n, pt["edges"], diagonal)[0]


def test_rewiring_keeps_degrees():
    pt = C.patch(2)
    n = len(pt["cen"])
    E = rewired(n, pt["edges"], random.Random(1))
    assert len(set(E)) == len(pt["edges"]) and np.array_equal(np.bincount(np.array(E).ravel(), minlength=n), np.bincount(np.array(pt["edges"]).ravel(), minlength=n))


def test_measurement_limits():
    pt = C.patch(2)
    n = len(pt["cen"])
    edges = [tuple(e) for e in pt["edges"]]
    p = measure_run(n, edges, 1.0, 5, random.Random(0))
    assert p == [i ^ 1 for i in range(2 * n)]                           # only on-tile measurements: every tile paired with itself, no entanglement
    p = measure_run(n, edges, 0.0, 5, random.Random(0))
    assert all(p[p[i]] == i and p[i] != i for i in range(2 * n))


def run_tests():
    tests = [v for n, v in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = {"linear": {}, "competition": {}}
    for k in (2, 3, 4):
        pt = C.patch(k)
        n = len(pt["cen"])
        res = {"tiles": n}
        for name, diag in (("P", False), ("Q", True)):
            ranks = rank_of_powers(n, pt["edges"], diag)
            res[name] = {"rank_of_powers": ranks, "bits_lost_in_one_step": n - ranks[0], "bits_lost_in_the_end": n - ranks[-1], "steps_until_nothing_more_is_lost": len(ranks)}
        rng = random.Random(100 + k)
        ctrl = {"P": [], "Q": []}
        for _ in range(20 if k < 4 else 8):
            E = rewired(n, pt["edges"], rng)
            for name, diag in (("P", False), ("Q", True)):
                ctrl[name].append(n - rank_f2(packed(n, E, diag), n))
        res["rewired_bits_lost_in_one_step"] = {name: [int(min(v)), float(np.median(v)), int(max(v))] for name, v in ctrl.items()}
        out["linear"][str(k)] = res
        print(f"level {k}, {n} tiles: rule P loses {res['P']['bits_lost_in_one_step']} bits in one step and {res['P']['bits_lost_in_the_end']} in the end ({res['P']['steps_until_nothing_more_is_lost']} steps);"
              f" rule Q {res['Q']['bits_lost_in_one_step']} and {res['Q']['bits_lost_in_the_end']} ({res['Q']['steps_until_nothing_more_is_lost']} steps);"
              f" rewired graphs (min, median, max): P {res['rewired_bits_lost_in_one_step']['P']}, Q {res['rewired_bits_lost_in_one_step']['Q']}", flush=True)
    if "--level5" in argv:
        pt = C.patch(5)
        n = len(pt["cen"])
        out["linear"]["5"] = {"tiles": n, "P": {"bits_lost_in_one_step": n - rank_f2(packed(n, pt["edges"]), n)}, "Q": {"bits_lost_in_one_step": n - rank_f2(packed(n, pt["edges"], True), n)}}
        print("level 5:", out["linear"]["5"], flush=True)

    qs = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9]
    for k, radii in ((4, (60, 100, 150, 220, 320, 470)), (5, (100, 220, 470, 700, 1000, 1400))):
        r = competition(k, qs, radii)
        out["competition"][str(k)] = r
        print(f"level {k} ({r['tiles']} tiles), discs of radius {list(radii)}:")
        for row in r["rows"]:
            print(f"   q = {row['q']:.1f}: bits {[round(x, 1) for x in row['bits']]}; bits per edge cut {[round(x, 3) for x in row['bits_per_edge_cut']]};"
                  f" mean pair length {row['mean_pair_length']:.1f}; paired further than 100: {row['share_of_modes_paired_further_than_100']:.4f}", flush=True)
    out["competition_fine_level_5"] = competition(5, [0.62, 0.64, 0.66, 0.68], (100, 220, 470, 700, 1000, 1400), seed=5)
    for row in out["competition_fine_level_5"]["rows"]:
        print(f"   q = {row['q']:.2f}: bits per edge cut {[round(x, 3) for x in row['bits_per_edge_cut']]}; mean pair length {row['mean_pair_length']:.1f}", flush=True)
    json.dump(out, open(os.path.join(HERE, "results_rules.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
