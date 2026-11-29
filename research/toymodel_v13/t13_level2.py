#!/usr/bin/env python3
"""
toymodel_v13, stage S5: the seam at level 2 and in the classical limit.  Does a pentagon replaced by a gap behave as a 12th spin-1/2 puncture?

The 12 punctures are the vertices of the icosahedron.  With one vertex (the seam) removed 11 remain, on 25 edges; their 5 neighbours still form a
5-cycle, the rim of the gap.  Three exact comparisons:

  (a) Fusion counts (SU(2)_k).  The number of paths of 11 spin-1/2 punctures to total spin 1/2 equals that of 12 punctures to 0, for every level k
      (the last step of a path to 0 comes from 1/2), and is 1, 32, 89, 122, 131, 132 for k = 1..6 (and 132 for k >= 6).  So "11 punctures with the seam
      carrying spin 1/2" has the same space as the closed sphere; this is bookkeeping, not a Hamiltonian statement.
  (b) Classical limit (k -> infinity).  The antiferromagnetic Heisenberg model on the 11 spins of icosahedron minus a vertex (2^11 states) resolved by total spin S:
      which boundary spin does the Hamiltonian choose, and what does it cost?  Coupling a 12th spin back with strength J_s gives the closed model at J_s = 1.
  (c) Level 2.  Uniform flux A (A^2 = -5 I on the icosahedron) restricted to 11 sites is odd-dimensional and skew, so it has an exact zero mode: an unpaired
      Majorana at the gap.  The 11-Majorana algebra has two irreducible representations of dimension 2^5 = 32 (the sign of the central element
      i^5 gamma_1...gamma_11), and H_2 has the same spectrum in both: an exact two-fold degeneracy that is the analogue of the seam doublet of S4.

Run:  python3 t13_level2.py    (`--tests-only` for the checks; the full run writes results_level2.json)
"""
from __future__ import annotations

import itertools
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t13_gauss as GA            # noqa: E402

SEAM = 0


# ---------------------------------------------------------------------------------------------
# (a) fusion counts
# ---------------------------------------------------------------------------------------------
def paths(n, k=None):
    """Counts of paths of n spin-1/2 insertions: dict {2j: count}; k = level (None = SU(2) classical)."""
    cur = {0: 1}
    for _ in range(n):
        nxt = {}
        for a, c in cur.items():
            for b in (a + 1, a - 1):
                if b < 0 or (k is not None and b > k):
                    continue
                nxt[b] = nxt.get(b, 0) + c
        cur = nxt
    return cur


# ---------------------------------------------------------------------------------------------
# (b) Heisenberg on 11 spins resolved by total spin
# ---------------------------------------------------------------------------------------------
def icosa():
    V, edges = GA.icosahedron()
    return V, edges


def heis_matrices(n, edges, weights=None):
    """Return H = sum w_e S_i.S_j and S^2 on n spins (dense; n <= 12)."""
    N = 2 ** n
    H = np.zeros((N, N))
    idx = np.arange(N)
    for k, (i, j) in enumerate(edges):
        w = 1.0 if weights is None else weights[k]
        bi, bj = (idx >> i) & 1, (idx >> j) & 1
        same = bi == bj
        H[idx, idx] += w * np.where(same, 0.25, -0.25)
        flip = idx ^ ((1 << i) | (1 << j))
        H[flip[~same], idx[~same]] += w * 0.5
    # S^2 = (sum S)^2 = 3n/4 + 2 sum_{i<j} S_i.S_j
    S2 = np.zeros((N, N))
    for i in range(n):
        for j in range(i + 1, n):
            bi, bj = (idx >> i) & 1, (idx >> j) & 1
            same = bi == bj
            S2[idx, idx] += 2 * np.where(same, 0.25, -0.25)
            flip = idx ^ ((1 << i) | (1 << j))
            S2[flip[~same], idx[~same]] += 1.0
    S2[idx, idx] += 0.75 * n
    return H, S2


def by_spin(H, S2, nlev=4):
    """Lowest energies in each total-spin sector (H and S2 commute): returns {2S: [E...]}."""
    w, v = np.linalg.eigh(H + 0.0123 * S2)
    s2 = (v * (S2 @ v)).sum(0)
    e = (v * (H @ v)).sum(0)
    out = {}
    for E, q in zip(e, s2):
        S = (-1 + math.sqrt(1 + 4 * q)) / 2
        key = int(round(2 * S))
        out.setdefault(key, []).append(float(E))
    return {k: sorted(x)[:nlev * (k + 1)] for k, x in sorted(out.items())}


_CACHE = {}


def heisenberg_report():
    if "h" in _CACHE:
        return _CACHE["h"]
    V, edges = icosa()
    inner = [(a - 1, b - 1) for a, b in edges if SEAM not in (a, b)]          # relabel 1..11 -> 0..10
    nb = [a if b == SEAM else b for a, b in edges if SEAM in (a, b)]
    H11, S11 = heis_matrices(11, inner)
    s11 = by_spin(H11, S11)
    ground_by_S = {k: v[0] for k, v in s11.items()}
    # the closed 12-spin model, and the coupling of the seam spin to its five neighbours with strength Js
    edges12 = inner + [(p - 1, 11) for p in nb]
    out = {"E11_by_2S": ground_by_S, "levels11": {k: v[:3] for k, v in s11.items()}, "Js": {}}
    for Js in (0.0, 0.25, 0.5, 1.0):
        w = [1.0] * len(inner) + [Js] * len(nb)
        H12, S12 = heis_matrices(12, edges12, w)
        s12 = by_spin(H12, S12, 1)
        e0 = min(v[0] for v in s12.values())
        out["Js"][Js] = {"E0": e0, "S": [k / 2 for k, v in s12.items() if abs(v[0] - e0) < 1e-9], "singlet": s12[0][0]}
    _CACHE["h"] = out
    return out


# ---------------------------------------------------------------------------------------------
# (c) level 2: uniform flux and the Majorana model
# ---------------------------------------------------------------------------------------------
def uniform_flux_signs():
    """s_pq = -s_qp = +-1 on the icosahedron with s_ab s_bc s_ca equal on every outward-oriented face (Phi uniform); verified by A^2 = -5 I."""
    V, edges = icosa()
    eidx = {e: i for i, e in enumerate(edges)}
    faces = []
    for a, b, c in itertools.combinations(range(12), 3):
        if all(tuple(sorted(p)) in eidx for p in ((a, b), (b, c), (a, c))):
            n = np.cross(V[b] - V[a], V[c] - V[a])
            faces.append((a, b, c) if n @ (V[a] + V[b] + V[c]) > 0 else (a, c, b))
    assert len(faces) == 20
    for target in (0, 1):
        cols = [0] * len(edges)                     # column e: faces containing edge e
        rhs = 0
        for fi, (a, b, c) in enumerate(faces):
            rev = 0
            for (p, q) in ((a, b), (b, c), (c, a)):
                e = eidx[tuple(sorted((p, q)))]
                cols[e] |= 1 << fi
                rev ^= p > q
            rhs |= (rev ^ target) << fi
        sol = GA.solve_f2(cols, rhs)
        if sol is None:
            continue
        A = np.zeros((12, 12))
        for k, (p, q) in enumerate(edges):
            t = -1 if k in sol else 1
            A[p, q], A[q, p] = t, -t
        if np.allclose(A @ A, -5 * np.eye(12)):
            return A, faces
    raise RuntimeError("no uniform-flux sign pattern with A^2 = -5")


def majorana_report():
    A, faces = uniform_flux_signs()
    keep = [p for p in range(12) if p != SEAM]
    A11 = A[np.ix_(keep, keep)]
    sv = np.sort(np.linalg.svd(A11, compute_uv=False))[::-1]
    # zero mode: a real null vector of the odd skew matrix
    w, v = np.linalg.eigh(A11 @ A11.T)
    zero = v[:, 0]
    E_const = -25 / 4
    modes = [float(x) for x in sv[:10:2]]               # 5 nonzero singular values come in equal pairs (skew)
    # many-body levels: -25/4 - 1/2 sum_j eps_j (1 - 2 n_j), n_j in {0,1}, 5 modes, 2^5 states per irrep
    levels = sorted(E_const - 0.5 * sum(e * (1 - 2 * n) for e, n in zip(modes, ns)) for ns in itertools.product((0, 1), repeat=5))
    # closed model: six modes of sqrt 5
    closed = sorted(-7.5 - 0.5 * sum(math.sqrt(5) * (1 - 2 * n) for n in ns) for ns in itertools.product((0, 1), repeat=6))
    rim = [p for p in range(12) if A[SEAM, p] != 0]
    wt = {int(keep[i]): float(zero[i] ** 2) for i in range(11)}
    return {"sv11": [float(x) for x in sv], "modes": modes, "zero_mode_residual": float(np.linalg.norm(A11 @ zero)),
            "zero_mode_weight_on_rim": float(sum(wt[p] for p in rim)), "zero_mode_weight": wt,
            "levels11": levels, "ground11": levels[0], "ground12": closed[0], "fluxes_on_remaining_faces": None,
            "n_pairs_with_nonzero": int(np.sum(sv > 1e-9) // 2)}


# ---------------------------------------------------------------------------------------------
def test_path_counts():
    for k in range(1, 9):
        assert paths(12, k).get(0, 0) == paths(11, k).get(1, 0)             # 12 -> 0 equals 11 -> 1/2
    assert [paths(12, k).get(0, 0) for k in range(1, 7)] == [1, 32, 89, 122, 131, 132]
    assert paths(12, 20)[0] == paths(11, 20)[1] == paths(12)[0] == 132
    assert paths(11, 2) == {1: 32}                                           # level 2: only spin 1/2, 2^5 states


def test_spin_resolved_ground_states():
    h = heisenberg_report()
    assert abs(h["Js"][1.0]["E0"] + 6.1879) < 5e-4 and h["Js"][1.0]["S"] == [0.0], h["Js"][1.0]
    assert all(m >= 1 for m in (int(k) for k in h["E11_by_2S"])) and set(h["E11_by_2S"]) <= {1, 3, 5, 7, 9, 11}   # odd number of spins: half-integer S


def test_uniform_flux_and_zero_mode():
    A, faces = uniform_flux_signs()
    assert np.allclose(A, -A.T) and np.allclose(A @ A, -5 * np.eye(12))
    m = majorana_report()
    assert m["zero_mode_residual"] < 1e-9 and m["n_pairs_with_nonzero"] == 5 and abs(m["sv11"][-1]) < 1e-9
    assert len(m["levels11"]) == 32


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
    out = {}
    out["paths"] = {str(k): {"12->0": paths(12, k).get(0, 0), "11->1/2": paths(11, k).get(1, 0)} for k in range(1, 9)}
    out["paths_classical"] = {"12->0": paths(12).get(0, 0), "11->1/2": paths(11).get(1, 0)}
    print("fusion counts, level k: 12->0 and 11->1/2:", {k: (v["12->0"], v["11->1/2"]) for k, v in out["paths"].items()},
          " k=inf:", out["paths_classical"])
    h = heisenberg_report()
    out["heisenberg"] = h
    print("Heisenberg, icosahedron minus a vertex (11 spins): lowest energy by total spin S:",
          {k / 2: round(v, 5) for k, v in h["E11_by_2S"].items()})
    for Js, r in h["Js"].items():
        print(f"   seam spin coupled with J_s = {Js}: E0 = {r['E0']:.5f}  S = {r['S']}  singlet level {r['singlet']:.5f}")
    m = majorana_report()
    out["majorana"] = m
    print("level 2: singular values of A on 11 sites:", [round(x, 4) for x in m["sv11"]])
    print(f"   zero-mode residual {m['zero_mode_residual']:.1e}, its weight on the 5 rim sites {m['zero_mode_weight_on_rim']:.4f}")
    print(f"   ground energy 11 sites {m['ground11']:.5f}  (closed model {m['ground12']:.5f});  32 levels per irrep, lowest 6:", [round(x, 4) for x in m["levels11"][:6]])
    json.dump(out, open(os.path.join(HERE, "results_level2.json"), "w"), indent=1, default=float)


if __name__ == "__main__":
    main(sys.argv[1:])
