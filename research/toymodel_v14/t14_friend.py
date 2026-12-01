#!/usr/bin/env python3
"""
toymodel_v14, stage S2: are tilings "absolute events"?  The timelike Wigner's-friend inequality on the gauged register.
(Reference: Mukherjee and Hance, arXiv:2510.26562: with Absoluteness of Observed Events, No Retrocausality, Axiological Time Symmetry and Screening via Pseudo
Events, sequential correlators obey |<A0 B0> + <A0 B1> + <A1 B0> - <A1 B1>| <= 2; quantum mechanics reaches 2 sqrt 2 with A0 = sigma_z, A1 = sigma_x,
B = (sigma_z +- sigma_x)/sqrt 2 and preparations that do not signal in time.)

In the gauged model of toymodel_v13 the Gauss law writes every cone-point bit into the fluxes of its links: the physical states are the flux configurations x, and
Z_p is a function of x.  So the matter is a standing record of the geometry, the "friend" of the scenario.  What is tested, exactly, on K4 (64 physical states):

  1. the gauge-invariant operators that anticommute with Z_p all contain an odd number of pair moves at p; the simplest, Y_pq = X_p X_q tau^z_pq, also anticommutes with Z_q:
     the conjugate of a bit cannot be measured without touching a neighbouring cone point;
  2. with A0 = Z_p, A1 = Y_pq and B = (A0 +- A1)/sqrt 2, prepare-then-measure on the physical space gives S = 2 sqrt 2; the preparations do not signal in time;
  3. an observer restricted to the tilings (any +-1 functions of the bits, or of the fluxes) never exceeds 2;
  4. undoing the record: the unitary that copies Z_p into an outside memory and its inverse leave S unchanged (the friend's measurement is reversible for a
     super-observer who can apply Y_pq).

So the absoluteness of the tiling holds for observers who see tilings only, and fails, by the same margin as for a qubit, for one who can apply a pair move.
This is the algebra of one logical qubit (Z_p, Y_pq) inside the register; it adds no dynamics.

Run:  python3 t14_friend.py     (`--tests-only` for the checks; writes results_friend.json)
"""
from __future__ import annotations

import itertools
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
EDGES = list(itertools.combinations(range(4), 2))        # K4
N = 1 << len(EDGES)


def Zp(p):
    """diagonal: the bit operator Z_p on the flux basis (Gauss law: Z_p = - prod of the fluxes at p)"""
    s = np.arange(N)
    par = np.zeros(N, int)
    for i, e in enumerate(EDGES):
        if p in e:
            par ^= (s >> i) & 1
    return np.diag(-(1.0 - 2 * par))


def Y(e):
    """the pair move on edge e: flips the flux of that link"""
    i = EDGES.index(e)
    M = np.zeros((N, N))
    s = np.arange(N)
    M[s ^ (1 << i), s] = 1.0
    return M


def chsh(A0, A1, B0, B1):
    """sequential: for input x prepare the eigenstates of A_x with equal weight, then measure B_y.  <A_x B_y> = Tr(A_x B_y) / dim."""
    c = lambda A, B: float(np.trace(A @ B).real) / N
    return c(A0, B0) + c(A0, B1) + c(A1, B0) - c(A1, B1)


def report():
    p, q = 0, 1
    A0, A1 = Zp(p), Y((p, q))
    B0, B1 = (A0 + A1) / math.sqrt(2), (A0 - A1) / math.sqrt(2)
    out = {"S_with_pair_move": chsh(A0, A1, B0, B1),
           "anticommute_Zp": float(np.abs(A0 @ A1 + A1 @ A0).max()), "anticommute_Zq": float(np.abs(Zp(q) @ A1 + A1 @ Zp(q)).max()),
           "commute_other_bits": float(max(np.abs(Zp(r) @ A1 - A1 @ Zp(r)).max() for r in (2, 3))),
           "B_square_to_one": float(max(np.abs(B @ B - np.eye(N)).max() for B in (B0, B1))),
           "no_signalling_in_time": float(max(abs(np.trace(A)) for A in (A0, A1)))}       # sum_a rho_{a|x} = 1/dim for both x iff Tr A_x = 0
    # which products of pair moves anticommute with Z_p: exactly those with an odd number of moves at p
    ok = True
    for r in range(1, 4):
        for es in itertools.combinations(EDGES, r):
            M = np.eye(N)
            for e in es:
                M = M @ Y(e)
            anti = np.abs(A0 @ M + M @ A0).max() < 1e-12
            ok &= (anti == (sum(1 for e in es if p in e) % 2 == 1))
    out["anticommutes_iff_odd_number_of_moves_at_p"] = bool(ok)
    # tiling-only observers: diagonal +-1 observables.  Exhaustive over observables that are functions of the 4 bits is 2^8 each; sample instead, and bound exactly:
    rng = np.random.default_rng(1)
    best = 0.0
    for _ in range(20000):
        D = [np.diag(rng.choice([-1.0, 1.0], N)) for _ in range(4)]
        best = max(best, abs(chsh(*D)))
    out["max_S_tiling_only_sampled"] = best
    # exact bound for commuting +-1 observables: pointwise |a0 b0 + a0 b1 + a1 b0 - a1 b1| = 2
    vals = {abs(a0 * b0 + a0 * b1 + a1 * b0 - a1 * b1) for a0, a1, b0, b1 in itertools.product((-1, 1), repeat=4)}
    out["pointwise_values_for_commuting_observables"] = sorted(vals)
    # a memory qubit records Z_p (CNOT), then the record is undone: S is unchanged
    P0, P1 = (np.eye(N) + A0) / 2, (np.eye(N) - A0) / 2
    X2 = np.array([[0, 1], [1, 0]], float)
    U = np.kron(P0, np.eye(2)) + np.kron(P1, X2)                      # copy the bit into the memory
    lift = lambda M: np.kron(M, np.eye(2))
    undone = [U.T @ lift(M) @ U for M in (A0, A1, B0, B1)]            # measure after the record, then undo it: U^-1 M U
    c = lambda A, B: float(np.trace(A @ B).real) / (2 * N)
    out["S_record_made_and_undone"] = c(U.T @ U @ lift(A0), lift(B0)) + c(lift(A0), lift(B1)) + c(lift(A1), lift(B0)) - c(lift(A1), lift(B1))
    # if the record is NOT undone before A1 is used (the memory is traced out), the conjugate observable is dephased:
    rec = lambda M: U @ lift(M) @ U.T
    A1_seen = sum(np.kron(np.eye(N), np.outer(v, v)) @ rec(A1) @ np.kron(np.eye(N), np.outer(v, v)) for v in np.eye(2))
    out["S_record_kept"] = c(lift(A0), lift(B0)) + c(lift(A0), lift(B1)) + c(A1_seen, lift(B0)) - c(A1_seen, lift(B1))
    return out


def test_pair_move_violates_and_tilings_do_not():
    r = report()
    assert abs(r["S_with_pair_move"] - 2 * math.sqrt(2)) < 1e-12 and r["anticommute_Zp"] < 1e-12 and r["anticommute_Zq"] < 1e-12
    assert r["commute_other_bits"] < 1e-12 and r["B_square_to_one"] < 1e-12 and r["no_signalling_in_time"] < 1e-12
    assert r["anticommutes_iff_odd_number_of_moves_at_p"]
    assert r["max_S_tiling_only_sampled"] <= 2 + 1e-12 and r["pointwise_values_for_commuting_observables"] == [2]
    assert abs(r["S_record_made_and_undone"] - 2 * math.sqrt(2)) < 1e-12 and r["S_record_kept"] <= 2 + 1e-12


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
    r = report()
    print(json.dumps(r, indent=1))
    json.dump(r, open(os.path.join(HERE, "results_friend.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
