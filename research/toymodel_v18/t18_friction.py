#!/usr/bin/env python3
"""
toymodel_v18, stage S17: a reduction rule with friction, on Lockwood's strip.

S11, S13 and S15 found that Rule D heats: on the strip the vacuum loses its polarisation at G M_0 / 2 whatever the
gap, and the steady state is maximally mixed.  Here the rule is given the one-parameter change that dissipative
collapse models use: each operator of the rule gets a part proportional to its own velocity.

Definitions (hbar = 1).
  Rule F      d rho/dt = -i [H, rho] + sum_jk C_jk ( L_j rho L_k^dag - (1/2) { L_k^dag L_j, rho } ),   C = (G/4) M,
              L_j = Z_j + i tau dZ_j/dt,   dZ_j/dt = i [H, Z_j].
              tau = 0 is Rule D.  The rule is linear in rho (no signalling, as S4) and has one new constant, a time.
  on the strip   H = - sum J_k Z Z - g sum X gives dZ_j/dt = -2 g Y_j, so L_j = Z_j - i a Y_j with a = 2 g tau.

Results
  1. (Exact algebra, checked to 1e-10) One diamond.  The steady polarisation is <X> = 2a / (1 + a^2) (Rule D: 0), the
     populations of the two levels of -g X are as (1 + a)^2 to (1 - a)^2, so the steady state is thermal with
     beta = ln((1 + a)/(1 - a)) / g, which is 4 tau for small a.  A coherence between flipped and not flipped decays
     at (G M_0 / 2)(1 + a^2 / 2).  The rule cools towards the ground state of the tunnelling term, which is a
     superposition of flipped and not flipped: for a body with g tau << 1 it is Rule D and reduces; for g tau of
     order 1 it cools instead and the body stays quantum.
  2. (Numeric, ring of 6, g = 1, G = 0.5) tau = 0 gives the maximally mixed state (S15).  For kappa = 0 the steady
     state is within 0.0008, 0.003, 0.009, 0.011 (trace distance) of the thermal state at the one-diamond beta, for
     tau = 0.05, 0.1, 0.2, 0.35.  With kappa = 0.6 or 1 and tau <= 0.1 it is within 0.006 of a thermal state whose
     beta, fitted by the energy, is 4 tau to 5%.  For larger tau it is not thermal (0.03 to 0.16).
  3. (Numeric) The strip mode in the steady state, C(t) = sum_j Tr[Z_j e^{Lt}(Z_0 rho_ss)]:
            g = kappa = 1       G = 0.5                              G = 0.1
            tau             0.1       0.2       0.35             0.1       0.2       0.35
            omega           0.290     0.296     0.299            0.269     0.270     0.270     (closed gap 0.297, 0.270)
            gamma           0.070     0.0186    0.0259           0.0148    0.0038    0.0065
            omega / gamma   4.2       15.9      11.6             18.1      70.7      41.3
            fit residual    0.087     0.011     0.006            0.055     0.014     0.007
     Under Rule D the same ratio was 1.4 and 5.9 (S15, ring of 8).  For tau <= 0.05 the state is hot and one damped
     cosine does not fit (residuals 0.02 to 0.4); those rows are not used.  At kappa = 0.6, tau = 0.35 the ratio is 65
     (G = 0.5) and 224 (G = 0.1).
  4. (Reading) The heating of S11, S13 and S15 is a property of Rule D, not of reduction by the field as such.  One
     more constant, a time, turns "heats without bound" into "heats to k T = hbar / (4 tau)", and Lockwood's mode is
     then a particle at the massless point of a ring of 6: the width is about nine times smaller than under Rule D
     (ring of 8).  Of the times tried, tau = 0.2 / g is the best: a longer one makes the noise act on the velocity
     and broadens the mode again.
     The price: the rule now contains H (through dZ/dt), so the reduction rule is no longer independent of the
     dynamics; and it cools small systems to superpositions, so what is reduced depends on g tau.

Not done: the unravelling of Rule F as a state-vector rule and its Born weights (S4's martingale test); Rule F on
the falling probe of S11 (L = x + i tau v); what fixes tau (S10's argument with a detector of finite bandwidth);
rings long enough to see the gap close.

Run:  python3 t18_friction.py    (`--tests-only` for the checks only; about 2 minutes)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import scipy.sparse as sp
from scipy.linalg import expm
from scipy.sparse.linalg import expm_multiply

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_strip  # noqa: E402

M_STRIP = [0.5640088758230821, -0.24396449670767084, -0.03023175133562478, -0.005305669524804213]   # t18_strip.gram(), S15


def site_ops(N):
    D = 2 ** N
    s = np.arange(D)
    Z, Y, X = [], [], []
    for j in range(N):
        z = 1 - 2 * ((s >> j) & 1)
        Z.append(sp.diags(z.astype(complex)))
        x = sp.csr_matrix((np.ones(D), (s ^ (1 << j), s)), shape=(D, D), dtype=complex)
        X.append(x)
        Y.append((1j * x @ Z[-1]).tocsr())                     # Y = i X Z
    return Z, Y, X


def liouvillian(N, g, kappa, G, tau, M=M_STRIP):
    """Sparse superoperator on vec(rho) (row-major), and H."""
    H = t18_strip.hamiltonian(N, g, kappa, G, M)
    Z, Y, X = site_ops(N)
    a = 2 * g * tau
    Ls = [(Z[j] - 1j * a * Y[j]).tocsr() for j in range(N)]
    C = (G / 4) * t18_strip.ring_gram(N, M)
    c, v = np.linalg.eigh(C)
    assert c.min() > -1e-12
    I = sp.identity(2 ** N, dtype=complex, format="csr")
    Hs = sp.csr_matrix(H.astype(complex))
    Lv = -1j * (sp.kron(Hs, I) - sp.kron(I, Hs.T))
    for m in range(N):
        if c[m] < 1e-14:
            continue
        A = sum(v[j, m] * Ls[j] for j in range(N)).tocsr()
        AdA = (A.conj().T @ A).tocsr()
        Lv = Lv + c[m] * (sp.kron(A, A.conj()) - 0.5 * sp.kron(AdA, I) - 0.5 * sp.kron(I, AdA.T))
    return Lv.tocsc(), H


def steady_state(Lv, D):
    A = Lv.toarray()
    A[0, :] = 0
    A[0, np.arange(D) * (D + 1)] = 1.0
    b = np.zeros(D * D, dtype=complex)
    b[0] = 1.0
    rho = np.linalg.solve(A, b).reshape(D, D)
    return (rho + rho.conj().T) / 2


def gibbs(H, beta):
    w, V = np.linalg.eigh(H)
    p = np.exp(-beta * (w - w[0]))
    return (V * (p / p.sum())) @ V.conj().T


def trace_distance(A, B):
    return float(0.5 * np.abs(np.linalg.eigvalsh(A - B)).sum())


def beta_one_diamond(g, tau):
    a = 2 * g * tau
    return math.log((1 + a) / (1 - a)) / g if a < 1 else math.inf


def steady_report(N, g, kappa, G, tau):
    Lv, H = liouvillian(N, g, kappa, G, tau)
    D = 2 ** N
    rho = steady_state(Lv, D)
    Z, Y, X = site_ops(N)
    w = np.linalg.eigvalsh(H)
    beta = beta_one_diamond(g, tau)
    out = {"N": N, "g": g, "kappa": kappa, "G": G, "tau": tau, "a": 2 * g * tau,
           "x": float(np.real((X[0] @ rho).trace())), "x_ground": None,
           "energy_above_ground_per_site": float((np.real(np.trace(H @ rho)) - w[0]) / N),
           "residual": float(np.abs(Lv @ rho.reshape(-1)).max()), "min_eigenvalue": float(np.linalg.eigvalsh(rho).min()),
           "beta_one_diamond": beta,
           "distance_to_gibbs": trace_distance(rho, gibbs(H, beta)) if math.isfinite(beta) else None}
    V = np.linalg.eigh(H)[1][:, 0]
    out["x_ground"] = float(np.real(V.conj() @ (X[0] @ V)))
    # the best inverse temperature, by the energy
    lo, hi = 1e-3, 200.0
    E = float(np.real(np.trace(H @ rho)))
    for _ in range(60):
        mid = math.sqrt(lo * hi)
        if np.real(np.trace(H @ gibbs(H, mid))) > E:
            lo = mid
        else:
            hi = mid
    out["beta_fit"] = math.sqrt(lo * hi)
    out["distance_to_gibbs_fit"] = trace_distance(rho, gibbs(H, out["beta_fit"]))
    return out, Lv, H, rho


def mode(N, g, kappa, G, tau, T=40.0, steps=400):
    out, Lv, H, rho = steady_report(N, g, kappa, G, tau)
    Z, Y, X = site_ops(N)
    D = 2 ** N
    v0 = (Z[0] @ rho).reshape(-1)
    zt = sum(Z).diagonal().real / N
    traj = expm_multiply(Lv, v0, start=0.0, stop=T, num=steps + 1)
    idx = np.arange(D) * (D + 1)
    C = np.real(traj[:, idx] @ zt)
    ts = np.linspace(0, T, steps + 1)
    E0 = t18_strip.gap(N, g, kappa, G, M_STRIP)
    kind, w, gam, res = t18_strip.fit_mode(ts, C, max(E0, 1e-2), max(G * M_STRIP[0] / 4, 1e-3))
    out.update({"gap_closed": E0, "kind": kind, "omega": w, "gamma": gam, "fit_residual": res,
                "sharpness": (w / gam if gam > 0 else math.inf)})
    return out


def one_diamond(g=1.0, G=0.5, tau=0.1):
    """Exact numbers for one diamond: the steady polarisation against 2a/(1+a^2), and the rate at which a
    superposition of flipped and not flipped loses its coherence, against (G M_0 / 2)(1 + a^2)."""
    Lv, H = liouvillian(1, g, 0.0, G, tau, [M_STRIP[0]])
    rho = steady_state(Lv, 2)
    a = 2 * g * tau
    r0 = np.array([[0.5, 0.5], [0.5, 0.5]], dtype=complex)                    # Z-basis coherence 1/2... the state |+>
    r1 = np.array([[0, 1], [0, 0]], dtype=complex)                             # the coherence itself
    d = (Lv @ r1.reshape(-1)).reshape(2, 2)
    return {"a": a, "x": float(np.real(rho[0, 1] + rho[1, 0])), "x_predicted": 2 * a / (1 + a * a),
            "coherence_rate": float(-np.real(d[0, 1])), "coherence_rate_D": G * M_STRIP[0] / 2,
            "coherence_rate_predicted": G * M_STRIP[0] / 2 * (1 + a * a / 2)}


def report():
    out = {"one_diamond": [one_diamond(tau=t) for t in (0.0, 0.05, 0.1, 0.25)]}
    out["mode"] = [mode(6, 1.0, kappa, G, tau) for G in (0.5, 0.1) for kappa in (0.6, 1.0) for tau in (0.0, 0.05, 0.1, 0.2, 0.35)]
    out["steady_kappa0"] = [steady_report(6, 1.0, 0.0, 0.5, tau)[0] for tau in (0.05, 0.1, 0.2, 0.35)]
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def pick(G, kappa, tau):
    return [x for x in rep()["mode"] if x["G"] == G and x["kappa"] == kappa and abs(x["tau"] - tau) < 1e-9][0]


def test_one_diamond():
    for x in rep()["one_diamond"]:
        assert abs(x["x"] - x["x_predicted"]) < 1e-10 and abs(x["coherence_rate"] / x["coherence_rate_predicted"] - 1) < 1e-10


def test_tau_zero_is_rule_d():
    for G in (0.5, 0.1):
        for kappa in (0.6, 1.0):
            x = pick(G, kappa, 0.0)
            assert abs(x["x"]) < 1e-9 and x["distance_to_gibbs"] < 1e-9              # the maximally mixed state (S15)


def test_steady_state_is_close_to_thermal():
    for x in rep()["steady_kappa0"]:
        assert x["distance_to_gibbs"] < 0.02 and x["min_eigenvalue"] > -1e-12 and abs(x["beta_fit"] / x["beta_one_diamond"] - 1) < 0.01
    for x in rep()["mode"]:
        if 0 < x["tau"] <= 0.1:
            assert x["distance_to_gibbs_fit"] < 0.01 and abs(x["beta_fit"] / (4 * x["tau"]) - 1) < 0.06, x


def test_mode_is_sharp_at_the_massless_point():
    for G, least in ((0.5, 10.0), (0.1, 40.0)):
        x = pick(G, 1.0, 0.2)
        assert x["kind"] == "oscillating" and x["fit_residual"] < 0.02 and x["sharpness"] > least
        assert abs(x["omega"] / x["gap_closed"] - 1) < 0.02


def test_there_is_a_best_time():
    for G in (0.5, 0.1):
        assert pick(G, 1.0, 0.35)["gamma"] > pick(G, 1.0, 0.2)["gamma"]
        assert pick(G, 1.0, 0.35)["distance_to_gibbs_fit"] > 0.1                     # and the state is no longer thermal


def run_tests():
    tests = [test_one_diamond, test_tau_zero_is_rule_d, test_steady_state_is_close_to_thermal,
             test_mode_is_sharp_at_the_massless_point, test_there_is_a_best_time]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    fmt = lambda d: {a: (float("%.5g" % b) if isinstance(b, float) else b) for a, b in d.items()}
    for k in ("one_diamond", "steady_kappa0", "mode"):
        for x in r[k]:
            print(k, fmt(x))
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_friction.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
