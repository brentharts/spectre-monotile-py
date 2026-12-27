#!/usr/bin/env python3
"""
toymodel_v18, stage S21: two pairs under Rule F.  Signalling, the Bell value, and what the rule cools towards.

S4: under Rule D two pairs in their joint ground state (Bell value 2.454 with the read-out visibility) lose the
violation after a time 0.54 / E_Delta, and nothing signals.  S17 to S20 added friction.  Here the same two pairs.

Definitions (hbar = 1).  H = -Gamma (X_1 + X_2) - K Z_1 Z_2, Gamma = 0.2231, K = 1 (the pair qubits at tau = 0, as in S4).
kappa = G R h^2 is the strength of the rule on each pair, E_Delta = 4 kappa.  Rule F acts on each pair with
L_j = Z_j + i tf dZ_j/dt = Z_j - i a Y_j, a = 2 Gamma tf (tf is the friction time; the coupling K commutes with Z_j and
does not enter L_j).

Results
  1. (Exact numerics) No signalling.  Two entangled pairs with no coupling; B is under Rule F, or under no rule, or
     triples its tunnelling (and with it its own friction a).  The reduced state of A changes by less than 1e-15.
  2. (Numeric) The Bell value is still lost in a time of order 1 / E_Delta.  T_2 x E_Delta, the time for which the
     value stays above 2:
            a = 2 Gamma tf       0        0.1      0.2      0.4      0.7      1
            kappa = 0.2 Gamma    0.535    0.610    0.663    0.634    0.515    0.426
            kappa = 2 Gamma      0.556    0.547    0.510    0.409    0.285    0.206
            kappa = 20 Gamma     0.557    0.541    0.501    0.401    0.282    0.205
     A weak rule with a little friction holds the violation up to 24% longer; a strong one, or more friction, loses it
     sooner.  No steady state violates the inequality: the largest steady value is 1.81 (kappa = 0.2 Gamma, a = 0.2).
  3. (Numeric) What the rule cools towards.  Under Rule D the steady state is the fully mixed one: 1.095 above the
     ground energy, overlap 0.25 with the ground state, no entanglement.  Under Rule F with kappa = 0.2 Gamma, a = 0.2
     it is 0.046 above the ground energy with <Z_1 Z_2> = 0.95: the pairs agree, as in the ground state, but the
     overlap with the ground state is 0.54 only.  The ground state is a superposition of "both one way" and "both the
     other", split from its partner by an energy of order Gamma^2 / K; the rule cools the energy and still removes the
     phase between the two, which is what reducing means.
  4. (Numeric) The steady state of Rule F can be entangled: negativity 0.018 (kappa = 0.2 Gamma, a = 0.2), 0.126
     (kappa = 2 Gamma, a = 1), 0.052 (kappa = 20 Gamma, a = 1), against 0.457 for the ground state and 0 under Rule D.
     For a weak rule the steady state depends on a alone (kappa = 0.002, 0.02, 0.2 Gamma at a = 0.7 agree to 0.004).
  5. (Reading) Friction changes nothing about locality and little about how fast a Bell violation goes.  It changes
     where the pairs end: near the ground energy, correlated, with the superposition between the two correlated
     tilings removed.  That is a reduced state that is also cold, which Rule D could not give.

Not done: correlated noise between the two pairs (C_AB different from 0); pairs away from tau = 0.

Run:  python3 t18_bellf.py    (`--tests-only` for the checks only; a second)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
from scipy.linalg import expm

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_reduction as R  # noqa: E402

X = np.array([[0, 1], [1, 0]], dtype=complex)
Y = np.array([[0, -1j], [1j, 0]], dtype=complex)
Z = np.array([[1, 0], [0, -1]], dtype=complex)
I2 = np.eye(2, dtype=complex)
I4 = np.eye(4, dtype=complex)


def two(a, b):
    return np.kron(a, b)


def setup():
    psi, Gam, K = R.t7.two_pair_state(0.0)
    H = R.t0.effective_hamiltonian(Gam, K)
    return psi, Gam, K, H


def liouvillian(H, kappa, a, pairs=(0, 1)):
    """Rule F on the listed pairs (row-major vec)."""
    Lv = -1j * (np.kron(H, I4) - np.kron(I4, H.T))
    for j in pairs:
        L1 = Z - 1j * a * Y
        L = two(L1, I2) if j == 0 else two(I2, L1)
        LdL = L.conj().T @ L
        Lv = Lv + kappa * (np.kron(L, L.conj()) - 0.5 * np.kron(LdL, I4) - 0.5 * np.kron(I4, LdL.T))
    return Lv


def steady(Lv):
    A = Lv.copy()
    A[0, :] = 0
    A[0, np.arange(4) * 5] = 1
    b = np.zeros(16, dtype=complex)
    b[0] = 1
    rho = np.linalg.solve(A, b).reshape(4, 4)
    return (rho + rho.conj().T) / 2


def negativity(rho):
    pt = rho.reshape(2, 2, 2, 2).transpose(0, 3, 2, 1).reshape(4, 4)
    w = np.linalg.eigvalsh((pt + pt.conj().T) / 2)
    return float(-w[w < 0].sum())


def evolve(Lv, rho, t):
    return (expm(Lv * t) @ rho.reshape(-1)).reshape(4, 4)


def hold(G, a):
    """How long the Bell value stays above 2, and the state the rule leads to."""
    psi, Gam, K, H = setup()
    kappa = G * R.R_PAIR * R.t0.h(0.0) ** 2
    Lv = liouvillian(H, kappa, a)
    rho0 = np.outer(psi, psi.conj())
    f = lambda T: R.bell_value(evolve(Lv, rho0, T)) - 2
    ss = steady(Lv)
    out = {"G": G, "a": a, "kappa": kappa, "kappa_over_Gamma": kappa / Gam, "value_at_0": R.bell_value(rho0),
           "steady_value": R.bell_value(ss), "steady_negativity": negativity(ss), "ground_negativity": negativity(rho0),
           "steady_overlap_with_ground": float(np.real(psi.conj() @ ss @ psi)),
           "steady_energy_above_ground": float(np.real(np.trace(H @ ss)) - np.linalg.eigvalsh(H)[0]),
           "steady_x": float(np.real(np.trace(two(X, I2) @ ss))), "steady_zz": float(np.real(np.trace(two(Z, Z) @ ss)))}
    if f(1e6) > 0:
        out["T2"] = None
        return out
    lo, hi = 0.0, 1e-3
    while f(hi) > 0:
        hi *= 2
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if f(mid) > 0 else (lo, mid)
    out["T2"] = (lo + hi) / 2
    out["T2_times_E_Delta"] = out["T2"] * 4 * kappa
    return out


def no_signalling(a=0.5, kappa=0.5, t=3.0):
    """Two pairs with no coupling, entangled.  B is under Rule F, or under no rule, or has another tunnelling rate.
    The reduced state of A must be the same."""
    Gam = 0.223
    HA = -Gam * two(X, I2)
    rng = np.random.default_rng(4)
    v = rng.standard_normal(4) + 1j * rng.standard_normal(4)
    v /= np.linalg.norm(v)
    rho0 = np.outer(v, v.conj())
    red = lambda r: r.reshape(2, 2, 2, 2).trace(axis1=1, axis2=3)
    base = red(evolve(liouvillian(HA - Gam * two(I2, X), kappa, a, (0, 1)), rho0, t))
    d1 = red(evolve(liouvillian(HA - Gam * two(I2, X), kappa, a, (0,)), rho0, t))            # no rule on B
    d2 = red(evolve(liouvillian(HA - 3 * Gam * two(I2, X), kappa, a, (0, 1)), rho0, t))      # B changes its tunnelling
    # B's friction read with B's own Hamiltonian: a_B changes with it
    Lv = liouvillian(HA - 3 * Gam * two(I2, X), kappa, a, (0,))
    L1 = Z - 1j * 3 * a * Y
    Lb = two(I2, L1)
    LdL = Lb.conj().T @ Lb
    Lv = Lv + kappa * (np.kron(Lb, Lb.conj()) - 0.5 * np.kron(LdL, I4) - 0.5 * np.kron(I4, LdL.T))
    d3 = red(evolve(Lv, rho0, t))
    return float(max(np.abs(base - d).max() for d in (d1, d2, d3)))


def report():
    out = {"no_signalling": no_signalling()}
    out["hold"] = [hold(G, a) for G in (0.1, 1.0, 10.0) for a in (0.0, 0.1, 0.2, 0.4, 0.7, 1.0)]
    out["weak_rule"] = [hold(G, 0.7) for G in (0.001, 0.01, 0.1)]
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def pick(G, a):
    return [x for x in rep()["hold"] if x["G"] == G and x["a"] == a][0]


def test_no_signalling():
    assert rep()["no_signalling"] < 1e-12


def test_tau_zero_is_s4():
    for G in (0.1, 1.0, 10.0):
        x = pick(G, 0.0)
        assert abs(x["value_at_0"] - 2.4543) < 1e-3 and 0.53 < x["T2_times_E_Delta"] < 0.56
        assert abs(x["steady_overlap_with_ground"] - 0.25) < 1e-9 and x["steady_negativity"] < 1e-12


def test_bell_value_is_lost_under_rule_f_too():
    for x in rep()["hold"]:
        assert x["T2"] is not None and x["steady_value"] < 2 and 0.2 < x["T2_times_E_Delta"] < 0.7
    assert pick(0.1, 0.2)["T2_times_E_Delta"] > 1.2 * pick(0.1, 0.0)["T2_times_E_Delta"]
    assert pick(10.0, 1.0)["T2_times_E_Delta"] < 0.5 * pick(10.0, 0.0)["T2_times_E_Delta"]


def test_rule_f_cools_the_energy_and_not_the_phase():
    x = pick(0.1, 0.2)
    assert x["steady_energy_above_ground"] < 0.05 and x["steady_zz"] > 0.94 and x["steady_overlap_with_ground"] < 0.6
    assert pick(1.0, 1.0)["steady_negativity"] > 0.1 and x["steady_negativity"] > 0.01
    w = [y["steady_overlap_with_ground"] for y in rep()["weak_rule"]]
    assert max(w) - min(w) < 0.005


def run_tests():
    tests = [test_no_signalling, test_tau_zero_is_s4, test_bell_value_is_lost_under_rule_f_too, test_rule_f_cools_the_energy_and_not_the_phase]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    fmt = lambda d: {a: (float("%.4g" % b) if isinstance(b, float) else b) for a, b in d.items()}
    print("no signalling", r["no_signalling"])
    for k in ("hold", "weak_rule"):
        for x in r[k]:
            print(k, fmt(x))
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_bellf.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
