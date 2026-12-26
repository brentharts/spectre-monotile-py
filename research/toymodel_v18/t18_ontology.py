#!/usr/bin/env python3
"""
toymodel_v18, stage S0: the ontology audit on the gauged K4 register.

Penrose's objection to decoherence: one starts with a state vector, replaces it by a density matrix, diagonalises, and
reads the diagonal as a probability mixture of state vectors.  The object changes twice.  The gauged register of
toymodel_v13 is a place where this can be done exactly, because the Gauss law makes every reduced state diagonal in
the tiling basis without any environment.

Objects (Definition), for the ground state psi of H_gauge on K4 (4 bits, 6 links, 10 qubits, 64 physical states):
    A   the state vector psi                                   (one object)
    B   the dephased density matrix  rho_C = sum_s P_s psi psi^+ P_s,  P_s the projector on tiling s
    C   the ensemble: tiling s with probability p_s, in the state P_s psi / sqrt(p_s)
B and C are the same matrix; they differ in what is said to exist.  The audit asks what separates A from B = C.

Results, default couplings (Gam = 1, g = 0.5, J = 1, K = 0.4, kappa = 0.3); the Exact ones hold on the whole grid of 12
coupling sets in `grid()`:
  1. (Exact) Tracing out the bits, or tracing out the links, gives the same matrix from A and from B.  The reduced state
     of the bits is diagonal with entries p_s.  Nobody who sees bits only, or links only, can tell A from C.
  2. (Exact) The bits are a copy.  On the physical space the six pair moves Y_pq and the six tau^x_e are six independent
     qubits (Y_pq anticommutes with tau^x_pq and commutes with everything else).  The register is six ordinary qubits,
     and "tiling" is the vertex parity of their x components.  The diagonal form of 1 comes from tracing one copy of a
     quantity while the other copy is kept.  No dynamics is involved and nothing has reduced.
  3. (Exact) Of the 4096 gauge-invariant Pauli operators, 512 do not change the tiling, and A and B agree on all of them.
     The other 3584 change it; B gives 0 for every one.
  4. (Numeric) A gives a non-zero value for 1792 of the 3584.  The largest is 0.9805, reached by each of the six pair
     moves.  The ground state is close to the uniform superposition of the 8 even tilings (Shannon entropy 2.0699 against
     ln 8 = 2.0794).  The trace distance between A and B is 0.8729; the purity of B is 0.1274.
  5. (Numeric) Energy: <H>_A = -6.7736, <H>_B = -0.8904.  The difference, -5.8832, is -Gam sum <Y_pq> (Exact): the
     pair-move term is the only one that sees the superposition.  A mixture of tilings is not a stationary state.
  6. (Exact, from v14 S2, not recomputed) with a pair move the timelike correlator is 2 sqrt 2, with tilings only at most 2.

So in this model the superposition of geometries is observable, by an observer who can apply a pair move, and the
"decoherence" of v13 (Shannon entropy of the tiling distribution) is step one of the cheat with no step two available:
the model has no rule that turns B into C.  Requirement R1 of PLAN.md is not empty here.

Run:  python3 t18_ontology.py    (`--tests-only` for the checks only)
"""
from __future__ import annotations

import itertools
import json
import os
import sys
from functools import reduce

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v13"))
import t13_gauss as G        # noqa: E402
import t13_gauge_h as GH     # noqa: E402

_CACHE = {}
NB = 4                       # bit qubits 0..3 (the first Kronecker factors)


def setup(**kw):
    d = GH.k4_hamiltonians(**kw)
    M, n, H = d["M"], d["n"], d["gauge"]
    one = np.eye(2 ** n)
    Pphys = reduce(lambda a, b: a @ b, [(one + g) / 2 for g in d["G"]])
    w, v = np.linalg.eigh((Pphys + Pphys.conj().T) / 2)
    B = v[:, w > 0.5]                                  # 1024 x 64 isometry onto the physical space
    Hp = B.conj().T @ H @ B
    Hp = (Hp + Hp.conj().T) / 2
    ev, U = np.linalg.eigh(Hp)
    psi = B @ U[:, 0]
    return {"M": M, "n": n, "H": H, "B": B, "psi": psi, "gap": float(ev[1] - ev[0]), "kw": kw}


def tiling_index(n):
    """For each basis state of the 10 qubits, the 4-bit tiling (qubit 0 is the most significant Kronecker factor)."""
    idx = np.arange(2 ** n)
    return idx >> (n - NB)


def dephase(rho, n):
    t = tiling_index(n)
    return rho * (t[:, None] == t[None, :])


def partial_traces(rho, n):
    T = rho.reshape(2 ** NB, 2 ** (n - NB), 2 ** NB, 2 ** (n - NB))
    bits = np.einsum("aibi->ab", T)
    links = np.einsum("aiaj->ij", T)
    return bits, links


def generators(M, n):
    """Gauge-invariant Pauli generators as (Pauli, matrix): Z_p, tau^x_e, triangle strings, pair moves."""
    out = []
    for p in M.vertices:
        out.append(("Z%d" % p, G.Z(p)))
    for e in M.edges:
        out.append(("X%d%d" % e, G.X(M.tau(e))))
    for f in GH.triangles(M):
        out.append(("B", reduce(lambda a, b: a * b, [G.Z(M.tau(e)) for e in f])))
    for (a, b) in M.edges:
        out.append(("Y%d%d" % (a, b), G.X(a) * G.X(b) * G.Z(M.tau((a, b)))))
    return out


def independent(gens, M, n):
    """A subset independent modulo the Gauss laws (F2 rank on the symplectic vectors)."""
    vec = lambda P: (P.x << n) | P.z
    base = [vec(M.G(p)) for p in M.vertices]
    r = G.f2_rank(base)
    keep = []
    for name, P in gens:
        if G.f2_rank(base + [vec(q) for _, q in keep] + [vec(P)]) > r + len(keep):
            keep.append((name, P))
    return keep


def audit(**kw):
    key = tuple(sorted(kw.items()))
    if key not in _CACHE:
        _CACHE[key] = _audit(**kw)
    return _CACHE[key]


def _audit(**kw):
    s = setup(**kw)
    M, n, B, psi = s["M"], s["n"], s["B"], s["psi"]
    rhoA = np.outer(psi, psi.conj())
    rhoB = dephase(rhoA, n)
    bA, lA = partial_traces(rhoA, n)
    bB, lB = partial_traces(rhoB, n)
    p = np.real(np.diag(bA))
    shannon = float(-sum(x * np.log(x) for x in p if x > 1e-15))
    wl = np.linalg.eigvalsh((lA + lA.conj().T) / 2)
    s_links = float(-sum(x * np.log(x) for x in wl if x > 1e-15))

    keep = independent(generators(M, n), M, n)
    mats = [B.conj().T @ GH.pauli_matrix(P, n) @ B for _, P in keep]
    flips = [P.x & ((1 << NB) - 1) for _, P in keep]
    a64 = B.conj().T @ psi
    rB64 = B.conj().T @ rhoB @ B
    # all 2^k products as (first half) @ (second half); expectations are inner products of 64 x 64 vectors
    k = len(keep)
    h = k // 2

    def half(ms, fs, nm):
        O, F, N = [np.eye(B.shape[1], dtype=complex)], [0], [[]]
        for m, f, name in zip(ms, fs, nm):
            O, F, N = O + [o @ m for o in O], F + [x ^ f for x in F], N + [x + [name] for x in N]
        return O, np.array(F), N
    names = [nm for nm, _ in keep]
    L, FL, NL = half(mats[:h], flips[:h], names[:h])
    R, FR, NR = half(mats[h:], flips[h:], names[h:])
    tb = tiling_index(n)
    parts = [B.conj().T @ np.where(tb == t, psi, 0) for t in range(2 ** NB)]
    parts = [q for q in parts if np.linalg.norm(q) > 1e-12]

    def table(vec):
        u = np.array([o.conj().T @ vec for o in L])
        w = np.array([o @ vec for o in R])
        return u.conj() @ w.T
    VA = table(a64)
    VB = sum(table(q) for q in parts)
    F = FL[:, None] ^ FR[None, :]
    same = F == 0
    n_same, n_flip = int(same.sum()), int((~same).sum())
    agree_diag = bool(np.abs(VA - VB)[same].max() < 1e-10)
    flipB_zero = bool(np.abs(VB)[~same].max() < 1e-10)
    n_seen = int((np.abs(VA)[~same] > 1e-9).sum())
    absA = np.where(same, 0, np.abs(VA))
    i, j = np.unravel_index(np.argmax(absA), absA.shape)
    best = (float(absA[i, j]), "*".join(NL[i] + NR[j]))
    k = len(keep)

    # the six logical qubits: Y_e and tau^x_e on the physical space
    Ym = [B.conj().T @ GH.pauli_matrix(G.X(a) * G.X(b) * G.Z(M.tau((a, b))), n) @ B for (a, b) in M.edges]
    Xm = [B.conj().T @ GH.pauli_matrix(G.X(M.tau(e)), n) @ B for e in M.edges]
    alg = 0.0
    for i in range(6):
        for j in range(6):
            c = Ym[i] @ Xm[j] + (1 if i == j else -1) * Xm[j] @ Ym[i]      # anticommute iff i == j
            alg = max(alg, np.linalg.norm(c), np.linalg.norm(Ym[i] @ Ym[j] - Ym[j] @ Ym[i]),
                      np.linalg.norm(Xm[i] @ Xm[j] - Xm[j] @ Xm[i]))
    Gam = kw.get("Gam", 1.0)
    EA = float(np.real(psi.conj() @ s["H"] @ psi))
    EB = float(np.real(np.trace(rhoB @ s["H"])))
    ysum = float(np.real(sum(a64.conj() @ y @ a64 for y in Ym)))
    tr = float(0.5 * np.abs(np.linalg.eigvalsh(rhoA - rhoB)).sum())
    return {
        "couplings": kw, "gap": s["gap"],
        "bits_equal": float(np.abs(bA - bB).max()), "links_equal": float(np.abs(lA - lB).max()),
        "bits_offdiag": float(np.abs(bA - np.diag(np.diag(bA))).max()),
        "shannon": shannon, "S_links": s_links, "tilings_with_weight": int((p > 1e-12).sum()),
        "independent_generators": k, "operators": 2 ** k, "tiling_preserving": n_same, "tiling_changing": n_flip,
        "A_equals_B_on_preserving": bool(agree_diag), "B_zero_on_changing": bool(flipB_zero),
        "changing_seen_by_A": n_seen, "largest": best[0], "largest_operator": best[1],
        "pair_moves": [float(np.real(a64.conj() @ y @ a64)) for y in Ym],
        "logical_algebra_defect": float(alg),
        "E_A": EA, "E_B": EB, "E_diff": EA - EB, "minus_Gam_sum_Y": -Gam * ysum,
        "trace_distance": tr, "purity_B": float(np.real(np.trace(rhoB @ rhoB))),
    }


def grid(Gams=(0.2, 1.0, 3.0), kappas=(0.0, 0.3), gs=(0.0, 0.5)):
    out = []
    for Gam, kappa, g in itertools.product(Gams, kappas, gs):
        out.append(audit(Gam=Gam, kappa=kappa, g=g))
    return out


# ---------------------------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------------------------
def test_reduced_states_do_not_see_the_superposition():
    r = audit()
    assert r["bits_equal"] < 1e-12 and r["links_equal"] < 1e-12 and r["bits_offdiag"] < 1e-12
    assert abs(r["shannon"] - r["S_links"]) < 1e-9          # v13 S3: geometry-matter entropy is the Shannon entropy


def test_operator_count_and_split():
    r = audit()
    assert r["independent_generators"] == 12 and r["operators"] == 4096
    assert r["tiling_preserving"] == 512 and r["tiling_changing"] == 3584
    assert r["A_equals_B_on_preserving"] and r["B_zero_on_changing"]


def test_the_superposition_is_observable():
    r = audit()
    assert r["changing_seen_by_A"] > 0 and r["largest"] > 0.1
    assert r["trace_distance"] > 0.5


def test_bits_are_a_copy():
    assert audit()["logical_algebra_defect"] < 1e-10


def test_energy_difference_is_the_pair_move_term():
    for r in grid(Gams=(0.2, 3.0), kappas=(0.3,), gs=(0.0,)):
        assert abs(r["E_diff"] - r["minus_Gam_sum_Y"]) < 1e-9
        assert r["bits_equal"] < 1e-12 and r["links_equal"] < 1e-12
        assert r["A_equals_B_on_preserving"] and r["B_zero_on_changing"] and r["logical_algebra_defect"] < 1e-10


def run_tests():
    tests = [test_reduced_states_do_not_see_the_superposition, test_operator_count_and_split,
             test_the_superposition_is_observable, test_bits_are_a_copy, test_energy_difference_is_the_pair_move_term]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    r = audit()
    for k, v in r.items():
        print("%-28s %s" % (k, v))
    rows = grid()
    print("\nexact statements on all %d coupling sets: %s" % (len(rows), all(
        q["bits_equal"] < 1e-12 and q["links_equal"] < 1e-12 and q["A_equals_B_on_preserving"] and q["B_zero_on_changing"]
        and q["logical_algebra_defect"] < 1e-10 and abs(q["E_diff"] - q["minus_Gam_sum_Y"]) < 1e-9 for q in rows)))
    print("grid: Gam, kappa, g -> shannon, largest, trace distance, E_A - E_B")
    for q in rows:
        c = q["couplings"]
        print("  %.1f %.1f %.1f   %.4f  %.4f  %.4f  %+.4f   seen %d" % (c["Gam"], c["kappa"], c["g"], q["shannon"], q["largest"],
                                                                q["trace_distance"], q["E_diff"], q["changing_seen_by_A"]))
    with open(os.path.join(HERE, "results_ontology.json"), "w") as f:
        json.dump({"default": r, "grid": rows}, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
