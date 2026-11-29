#!/usr/bin/env python3
"""
toymodel_v13, stage S1: the Z2 Gauss law of v12's joint model, tested exactly as a Pauli algebra.

Appendix D of `quantgravbits_arealaw.tex` promotes the edge pair qubits of the Hat Trick sphere to Z2 links with a vertex law

    G_p = (-1)^(1 - sigma_p) * prod_{e at p} tau^x_e  = +1,       (-1)^(1-sigma_p) = -Z_p on the bit qubit,

claims  dim H_phys = 2^(|E|+1)  and that the dressed ring flip  X~_p = X_p prod_{e at p} tau^z_e  commutes with every G_q.
Everything here is a statement about Pauli strings on 12 + 30 = 42 qubits, so it is decided by symplectic products:
no state vectors, no tolerance.  Qubits 0..11 are the bits sigma_p (icosahedron vertices), 12..41 the edge qubits.

Checks (all **Exact**):
  1. the 12 G_p commute and are independent, so dim = 2^(42-12) = 2^30 = 2^|E|, not 2^31;           (the count of the paper is off by 2)
  2. X_p anticommutes with G_p only; the dressed X~_p commutes with G_p and ANTICOMMUTES with G_q at the 5 neighbours q;
  3. no Pauli  X_p (tau^z string)  commutes with all 12 G_q: that needs a graph with odd degree at p and even elsewhere
     (handshake lemma); equivalently a single ring flip changes the global parity prod G_p = prod Z_p;
  4. what does commute: Y_pq = X_p X_q tau^z_pq on an edge (30 moves); they connect all 2048 even-parity tilings;
  5. with one vertex removed (a pentagon replaced by a gap: the seam of toymodel_v13 / qwla Stage 11) and its 5 edges left dangling,
     prod_{p in R} G_p = (-1)^{|R|} prod_{p in R} Z_p * prod_{e dangling} tau^x_e: the seam carries the flux, and a SINGLE
     flip X_p tau^z(path to the seam) is gauge invariant for every p.

Run:  python3 t13_gauss.py            (`--tests-only` runs the checks and stops)
"""
from __future__ import annotations

import itertools
import json
import os
import sys
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------------------------------------
# the icosahedron (no external code needed)
# ---------------------------------------------------------------------------------------------
def icosahedron():
    phi = (1 + 5 ** 0.5) / 2
    V = []
    for s1 in (1, -1):
        for s2 in (1, -1):
            V += [(0, s1, s2 * phi), (s1, s2 * phi, 0), (s2 * phi, 0, s1)]
    V = np.array(V, float)
    D = np.linalg.norm(V[:, None] - V[None], axis=2)
    a = D[D > 1e-9].min()
    edges = [(i, j) for i in range(12) for j in range(i + 1, 12) if abs(D[i, j] - a) < 1e-9]
    assert len(V) == 12 and len(edges) == 30
    return V, edges


# ---------------------------------------------------------------------------------------------
# Pauli strings as pairs of bit masks (x, z); phases are not needed for commutation
# ---------------------------------------------------------------------------------------------
class Pauli:
    __slots__ = ("x", "z")

    def __init__(self, x=0, z=0):
        self.x, self.z = x, z

    def __mul__(self, o):
        return Pauli(self.x ^ o.x, self.z ^ o.z)

    def anticommutes(self, o):
        return (bin(self.x & o.z).count("1") + bin(self.z & o.x).count("1")) % 2 == 1


def X(q): return Pauli(1 << q, 0)
def Z(q): return Pauli(0, 1 << q)


class Model:
    """Bits 0..nv-1, then one edge qubit per edge.  `dangling` edges have one end on the removed vertex (the seam)."""

    def __init__(self, vertices, edges, seam_edges=()):
        self.vertices = list(vertices)
        self.nv = max(vertices) + 1
        self.edges = list(edges) + list(seam_edges)
        self.seam = set(seam_edges)
        self.n = self.nv + len(self.edges)

    def tau(self, e):
        return self.nv + self.edges.index(e)

    def star(self, p):
        return [e for e in self.edges if p in e]

    def G(self, p):
        """G_p = (-Z_p) prod tau^x on the edges at p (the sign is irrelevant for commutation)."""
        g = Z(p)
        for e in self.star(p):
            g = g * X(self.tau(e))
        return g

    def flip_dressed(self, p):
        g = X(p)
        for e in self.star(p):
            g = g * Z(self.tau(e))
        return g

    def Gs(self):
        return [self.G(p) for p in self.vertices]


def f2_rank(rows):
    rows = list(rows)
    r = 0
    for bit in range(max((x.bit_length() for x in rows), default=0)):
        piv = next((i for i in range(r, len(rows)) if rows[i] >> bit & 1), None)
        if piv is None:
            continue
        rows[r], rows[piv] = rows[piv], rows[r]
        for i in range(len(rows)):
            if i != r and rows[i] >> bit & 1:
                rows[i] ^= rows[r]
        r += 1
    return r


def stabiliser_rank(paulis, n):
    return f2_rank([(p.x << n) | p.z for p in paulis])


def solve_f2(cols, target):
    """Is `target` (int mask over rows) a sum of columns?  cols are int masks.  Returns a subset (list of indices) or None."""
    basis = []                                   # (pivot value, combination mask)
    for k, c in enumerate(cols):
        v, comb = c, 1 << k
        for bv, bc in basis:
            if v ^ bv < v:
                v, comb = v ^ bv, comb ^ bc
        if v:
            basis.append((v, comb))
            basis.sort(reverse=True)
    v, comb = target, 0
    for bv, bc in basis:
        if v ^ bv < v:
            v, comb = v ^ bv, comb ^ bc
    return None if v else [k for k in range(len(cols)) if comb >> k & 1]


# ---------------------------------------------------------------------------------------------
# the checks
# ---------------------------------------------------------------------------------------------
def closed_sphere():
    V, edges = icosahedron()
    return Model(range(12), edges)


def check_count():
    M = closed_sphere()
    Gs = M.Gs()
    commute = all(not a.anticommutes(b) for a, b in itertools.combinations(Gs, 2))
    rank = stabiliser_rank(Gs, M.n)
    prod = Pauli()
    for g in Gs:
        prod = prod * g
    parity_is_prodZ = prod.x == 0 and prod.z == sum(1 << p for p in range(12))
    return {"commute": commute, "rank": rank, "n_qubits": M.n, "log2_dim": M.n - rank, "paper_log2_dim": len(M.edges) + 1,
            "product_is_prod_Z": parity_is_prodZ}


def check_dressed_flip():
    M = closed_sphere()
    Gs = M.Gs()
    out = {}
    for p in range(12):
        bare = [q for q in range(12) if X(p).anticommutes(Gs[q])]
        dressed = [q for q in range(12) if M.flip_dressed(p).anticommutes(Gs[q])]
        nb = sorted({a if b == p else b for (a, b) in M.star(p)})
        out[p] = {"bare": bare, "dressed": dressed, "neighbours": nb}
    return out


def check_no_single_flip(M):
    """Is there an edge set F with X_p prod_{e in F} tau^z_e commuting with every G_q?  F must have degree parity
    1 at p and 0 at every other vertex that carries a G.  Solve over F2."""
    res = {}
    for p in M.vertices:
        cols = []
        for e in M.edges:                            # column: the G's that tau^z_e anticommutes with
            cols.append(sum(1 << q for q in M.vertices if q in e))
        target = 1 << p
        sol = solve_f2(cols, target)
        res[p] = None if sol is None else [M.edges[k] for k in sol]
    return res


def check_pair_moves():
    M = closed_sphere()
    Gs = M.Gs()
    Y = {}
    for (a, b) in M.edges:
        y = X(a) * X(b) * Z(M.tau((a, b)))
        assert not any(y.anticommutes(g) for g in Gs)
        Y[(a, b)] = y
    # connectivity of the even-parity tilings under the 30 pair moves
    start = 0
    seen = {start}
    dq = deque([start])
    while dq:
        s = dq.popleft()
        for (a, b) in M.edges:
            t = s ^ (1 << a) ^ (1 << b)
            if t not in seen:
                seen.add(t); dq.append(t)
    return {"moves": len(Y), "all_commute": True, "reached": len(seen), "even_strings": sum(1 for s in range(4096) if bin(s).count("1") % 2 == 0)}


def seam_model(removed=0):
    V, edges = icosahedron()
    keep = [v for v in range(12) if v != removed]
    inner = [e for e in edges if removed not in e]
    seam = [e for e in edges if removed in e]
    return Model(keep, inner, seam), seam


def check_seam():
    M, seam = seam_model(0)
    Gs = [M.G(p) for p in M.vertices]
    prod = Pauli()
    for g in Gs:
        prod = prod * g
    want = Pauli(sum(1 << M.tau(e) for e in seam), sum(1 << p for p in M.vertices))
    flux_identity = prod.x == want.x and prod.z == want.z
    commute = all(not a.anticommutes(b) for a, b in itertools.combinations(Gs, 2))
    rank = stabiliser_rank(Gs, M.n)
    solvable = check_no_single_flip(M)
    assert all(v is not None for v in solvable.values())        # every single flip has some invariant dressing
    # shortest strings: breadth-first path from p to the seam (the removed vertex), along edges
    paths = {}
    for p in M.vertices:
        prev = {p: None}
        dq = deque([p])
        while dq and 0 not in prev:
            u = dq.popleft()
            for e in M.edges:
                if u in e:
                    w = e[0] if e[1] == u else e[1]
                    if w not in prev:
                        prev[w] = (u, e); dq.append(w)
        F, w = [], 0
        while prev[w] is not None:
            u, e = prev[w]; F.append(e); w = u
        paths[p] = F
    ok = {}
    for p, F in paths.items():
        y = X(p)
        for e in F:
            y = y * Z(M.tau(e))
        ok[p] = {"edges": len(F), "gauge_invariant": not any(y.anticommutes(g) for g in Gs)}
    spare = M.n - len(M.vertices) - len(M.edges)               # bit qubit of the removed vertex, unused
    return {"qubits": M.n - spare, "rank": rank, "log2_dim": M.n - spare - rank, "commute": commute, "flux_identity": flux_identity,
            "single_flips": ok}


# ---------------------------------------------------------------------------------------------
def test_count_is_2_to_E_not_E_plus_1():
    c = check_count()
    assert c["commute"] and c["rank"] == 12 and c["log2_dim"] == 30 and c["paper_log2_dim"] == 31 and c["product_is_prod_Z"], c


def test_dressed_flip_fails_at_neighbours():
    d = check_dressed_flip()
    for p, r in d.items():
        assert r["bare"] == [p]
        assert r["dressed"] == r["neighbours"] and len(r["neighbours"]) == 5 and p not in r["dressed"], (p, r)


def test_no_single_flip_on_the_closed_sphere():
    V, edges = icosahedron()
    res = check_no_single_flip(closed_sphere())
    assert all(v is None for v in res.values()), res


def test_pair_moves_connect_even_tilings():
    r = check_pair_moves()
    assert r["moves"] == 30 and r["reached"] == r["even_strings"] == 2048, r


def test_seam_carries_the_flux_and_allows_single_flips():
    s = check_seam()
    assert s["commute"] and s["flux_identity"] and s["rank"] == 11 and s["qubits"] == 41 and s["log2_dim"] == 30, s
    assert all(v["gauge_invariant"] for v in s["single_flips"].values()) and len(s["single_flips"]) == 11
    # a neighbour of the seam needs one string edge, the others a path to it (icosahedron: distances 1, 2)
    assert sorted(v["edges"] for v in s["single_flips"].values()) == [1] * 5 + [2] * 5 + [3], s["single_flips"]


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(f"{len(tests)} checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = {"count": check_count(), "pair_moves": check_pair_moves(), "seam": check_seam(),
           "dressed_flip_example": check_dressed_flip()[0]}
    print(json.dumps({k: v for k, v in out.items() if k != "seam"}, indent=1))
    print("seam: log2 dim", out["seam"]["log2_dim"], "flux identity", out["seam"]["flux_identity"],
          "single flip string lengths", sorted(v["edges"] for v in out["seam"]["single_flips"].values()))
    json.dump(out, open(os.path.join(HERE, "results_gauss.json"), "w"), indent=1, default=int)


if __name__ == "__main__":
    main(sys.argv[1:])
