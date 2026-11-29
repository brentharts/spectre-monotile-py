#!/usr/bin/env python3
"""
toymodel_v13, stage S2: a gauge-invariant Hamiltonian for the joint model.

v12's joint model has four terms:  ring flip  X_p,  cost  g (1-sigma_p),  slot field  J n_e tau^x_e,  dipole  kappa n_e n_e' W tau^z_e tau^z_e'.
With the Z2 vertex law of S1,  G_p = (-Z_p) prod_{e at p} tau^x_e,  a term is allowed iff it commutes with every G_p.  Everything is
decided on Pauli strings (presence projectors n_e = (1+Z_p)(1+Z_q)/4 are expanded into strings).

Results (**Exact**):
  1. g, J and the presence projectors commute with the law; the ring flip X_p does not (S1).  The pair move Y_pq = X_p X_q tau^z_pq does.
  2. The dipole term tau^z_e tau^z_e' anticommutes with the law at every endpoint of e and e' that is not shared, for every pair
     e != e' (adjacent: 2 vertices; disjoint: 4).  So the term of v12 cannot be kept.  Two gauge-invariant replacements:
       (a) the same dipole sum with tau^x tau^x (diagonal in the electric basis, Definition),
       (b) closed strings of tau^z: the 20 triangles B_f of the icosahedron (19 independent: the cycle space).
  3. Completeness: Z_p, tau^x_e, the 19 cycle strings and the 30 pair moves generate all of the normaliser of the 12 laws
     (symplectic rank 72 = 2*42 - 12), i.e. every gauge-invariant Pauli operator is a product of the terms below.  So

        H_gauge = -Gamma sum_pq  Y_pq  + g sum_p (1-sigma_p) - J sum_e n_e tau^x_e - K sum_f B_f - kappa sum_{e<e'} n_e n_e' W_ee' tau^x_e tau^x_e'

     is, up to the choice of coefficients and of the tau^x tau^x form of the dipole, the most general model with the symmetries and the moves of v12.
  4. On the complete graph K4 (4 bits, 6 links, 10 qubits) the matrix of H_gauge commutes with all four laws to 1e-12, the physical space has
     dimension 2^6 = 64, and the v12 form (single flip, tau^z tau^z dipole) does not commute (commutator norm printed).

Run:  python3 t13_gauge_h.py    (`--tests-only` for the checks only)
"""
from __future__ import annotations

import itertools
import json
import os
import sys
from functools import reduce

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t13_gauss as G   # noqa: E402


# ---------------------------------------------------------------------------------------------
# Pauli-level terms
# ---------------------------------------------------------------------------------------------
def presence_strings(M, verts):
    """Expand prod_{v in verts} (1+Z_v)/2 into Pauli strings (without coefficients)."""
    out = []
    for r in range(len(verts) + 1):
        for sub in itertools.combinations(sorted(verts), r):
            p = G.Pauli()
            for v in sub:
                p = p * G.Z(v)
            out.append(p)
    return out


def triangles(M):
    es = set(M.edges)
    tri = []
    for a, b, c in itertools.combinations(M.vertices, 3):
        if (a, b) in es and (b, c) in es and (a, c) in es:
            tri.append([(a, b), (b, c), (a, c)])
    return tri


def terms(M):
    """name -> list of Pauli strings (every string of the expansion), for the gauge-invariant H and the v12 terms."""
    T = {}
    T["pair_move"] = [G.X(a) * G.X(b) * G.Z(M.tau((a, b))) for (a, b) in M.edges]
    T["g_cost"] = [G.Z(p) for p in M.vertices]
    T["J_slot"] = [s * G.X(M.tau(e)) for e in M.edges for s in presence_strings(M, set(e))]
    T["plaquette"] = [reduce(lambda x, y: x * y, [G.Z(M.tau(e)) for e in f]) for f in triangles(M)]
    T["dipole_xx"] = [s * G.X(M.tau(e)) * G.X(M.tau(f)) for e, f in itertools.combinations(M.edges, 2)
                      for s in presence_strings(M, set(e) | set(f))]
    # the terms of v12
    T["v12_ring_flip"] = [G.X(p) for p in M.vertices]
    T["v12_dressed_flip"] = [M.flip_dressed(p) for p in M.vertices]
    T["v12_dipole_zz"] = [s * G.Z(M.tau(e)) * G.Z(M.tau(f)) for e, f in itertools.combinations(M.edges, 2)
                          for s in presence_strings(M, set(e) | set(f))]
    return T


def violations(M, strings):
    """How many (string, law) pairs anticommute."""
    Gs = M.Gs()
    return sum(1 for s in strings for g in Gs if s.anticommutes(g))


def dipole_zz_pattern(M):
    """For each pair e != e': the set of laws that tau^z_e tau^z_e' anticommutes with."""
    Gs = M.Gs()
    out = {}
    for e, f in itertools.combinations(M.edges, 2):
        s = G.Z(M.tau(e)) * G.Z(M.tau(f))
        out[(e, f)] = sorted(p for p in M.vertices if s.anticommutes(Gs[M.vertices.index(p)]))
    return out


def generator_rank(M):
    """Symplectic rank of the gauge-invariant generators; the normaliser of r independent laws on n qubits has rank 2n - r."""
    gens = []
    gens += [G.Z(p) for p in M.vertices]
    gens += [G.X(M.tau(e)) for e in M.edges]
    gens += [reduce(lambda x, y: x * y, [G.Z(M.tau(e)) for e in f]) for f in triangles(M)]
    gens += [G.X(a) * G.X(b) * G.Z(M.tau((a, b))) for (a, b) in M.edges]
    n = M.n
    return G.f2_rank([(p.x << n) | p.z for p in gens]), len(gens)


def cycle_rank(M):
    n = M.n
    return G.f2_rank([reduce(lambda x, y: x * y, [G.Z(M.tau(e)) for e in f]).z for f in triangles(M)])


# ---------------------------------------------------------------------------------------------
# K4 by matrices
# ---------------------------------------------------------------------------------------------
def pauli_matrix(p, n):
    I = np.eye(2); Xm = np.array([[0, 1], [1, 0]]); Zm = np.diag([1., -1.])
    Ym = np.array([[0, -1j], [1j, 0]])
    mats = []
    for q in range(n):
        x, z = p.x >> q & 1, p.z >> q & 1
        mats.append(I if not (x or z) else Xm if (x and not z) else Zm if (z and not x) else Ym)
    return reduce(np.kron, mats)


def op(d, n):
    """Product of single-qubit matrices {qubit: 2x2} as an n-qubit matrix (qubit 0 is the first Kronecker factor)."""
    I = np.eye(2)
    return reduce(np.kron, [d.get(q, I) for q in range(n)])


def k4_hamiltonians(Gam=1.0, g=0.5, J=1.0, K=0.4, kappa=0.3):
    verts = list(range(4))
    edges = list(itertools.combinations(verts, 2))
    M = G.Model(verts, edges)
    n = M.n
    Xm = np.array([[0, 1], [1, 0]], float); Zm = np.diag([1., -1.])
    Zq = lambda q: op({q: Zm}, n); Xq = lambda q: op({q: Xm}, n)
    one = np.eye(2 ** n)
    pres = lambda e: (one + Zq(e[0])) @ (one + Zq(e[1])) / 4          # (1-sigma_p)(1-sigma_q)
    # tetrahedron edge midpoints -> a simple distance-based W (a Definition, max entry 1)
    P = np.array([(1, 1, 1), (1, -1, -1), (-1, 1, -1), (-1, -1, 1)], float)
    mid = {e: (P[e[0]] + P[e[1]]) / 2 for e in edges}
    W = {(e, f): 1 / np.linalg.norm(mid[e] - mid[f]) for e, f in itertools.combinations(edges, 2)}
    sc = max(W.values())
    W = {k: v / sc for k, v in W.items()}
    Gm = [pauli_matrix(M.G(p), n) for p in verts]
    # the law has the factor -1 : (-Z_p) prod X ; pauli_matrix gives Z_p prod X, so multiply by -1
    Gm = [-g_ for g_ in Gm]
    Y = [Xq(a) @ Xq(b) @ Zq(M.tau((a, b))) for (a, b) in edges]
    Zt = lambda e: Zq(M.tau(e)); Xt = lambda e: Xq(M.tau(e))
    gauge = (-Gam * sum(Y) + g * sum((one + Zq(p)) / 2 for p in verts)
             - J * sum(pres(e) @ Xt(e) for e in edges)
             - K * sum(Zt(a) @ Zt(b) @ Zt(c) for a, b, c in [((0, 1), (1, 2), (0, 2)), ((0, 1), (1, 3), (0, 3)),
                                                              ((0, 2), (2, 3), (0, 3)), ((1, 2), (2, 3), (1, 3))])
             - kappa * sum(W[(e, f)] * pres(e) @ pres(f) @ Xt(e) @ Xt(f) for e, f in itertools.combinations(edges, 2)))
    v12 = (-Gam * sum(Xq(p) for p in verts) + g * sum((one + Zq(p)) / 2 for p in verts)
           - J * sum(pres(e) @ Xt(e) for e in edges)
           - kappa * sum(W[(e, f)] * pres(e) @ pres(f) @ Zt(e) @ Zt(f) for e, f in itertools.combinations(edges, 2)))
    return {"M": M, "G": Gm, "gauge": gauge, "v12": v12, "n": n}


def comm_norm(A, B):
    return float(np.linalg.norm(A @ B - B @ A))


def k4_report():
    d = k4_hamiltonians()
    Gm, H, H12, n = d["G"], d["gauge"], d["v12"], d["n"]
    comm_g = max(comm_norm(H, g) for g in Gm)
    comm_12 = max(comm_norm(H12, g) for g in Gm)
    Pphys = reduce(lambda A, B: A @ B, [(np.eye(2 ** n) + g) / 2 for g in Gm])
    dim = int(round(np.trace(Pphys).real))
    # restrict H to the physical space
    w, v = np.linalg.eigh(Pphys)
    B = v[:, w > 0.5]
    Hp = B.conj().T @ H @ B
    ev = np.linalg.eigvalsh((Hp + Hp.conj().T) / 2)
    return {"commutator_gauge": comm_g, "commutator_v12": comm_12, "phys_dim": dim, "ground": float(ev[0]), "gap": float(ev[1] - ev[0]),
            "low": [round(float(x), 6) for x in ev[:6]]}


# ---------------------------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------------------------
def test_gauge_terms_commute_icosahedron():
    M = G.closed_sphere()
    T = terms(M)
    for name in ("pair_move", "g_cost", "J_slot", "plaquette", "dipole_xx"):
        assert violations(M, T[name]) == 0, name
    assert len(T["plaquette"]) == 20 and len(T["pair_move"]) == 30
    assert violations(M, T["v12_ring_flip"]) == 12 and violations(M, T["v12_dressed_flip"]) == 12 * 5   # one law / five laws per flip


def test_dipole_zz_never_commutes():
    M = G.closed_sphere()
    pat = dipole_zz_pattern(M)
    assert len(pat) == 30 * 29 // 2
    for (e, f), laws in pat.items():
        want = sorted(set(e) ^ set(f))                       # unshared endpoints
        assert laws == want and len(laws) in (2, 4), (e, f, laws)
    adjacent = sum(1 for (e, f) in pat if set(e) & set(f))
    assert adjacent == 12 * 10 and sum(len(l) == 2 for l in pat.values()) == 120 and sum(len(l) == 4 for l in pat.values()) == 315


def test_cycle_space_and_completeness():
    M = G.closed_sphere()
    assert cycle_rank(M) == 30 - 12 + 1 == 19                  # 20 triangles, 19 independent
    r, n_gen = generator_rank(M)
    assert r == 2 * M.n - 12 == 72, (r, n_gen)                 # the generators span the whole normaliser


def test_k4_matrices():
    r = k4_report()
    assert r["commutator_gauge"] < 1e-12 and r["phys_dim"] == 64 and r["commutator_v12"] > 1.0, r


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
    M = G.closed_sphere()
    T = terms(M)
    out = {"violations": {k: violations(M, v) for k, v in T.items()}, "strings": {k: len(v) for k, v in T.items()},
           "generator_rank": generator_rank(M), "k4": k4_report()}
    print(json.dumps(out, indent=1))
    json.dump(out, open(os.path.join(HERE, "results_gauge_h.json"), "w"), indent=1, default=int)


if __name__ == "__main__":
    main(sys.argv[1:])
