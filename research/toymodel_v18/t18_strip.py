#!/usr/bin/env python3
"""
toymodel_v18, stage S15: Lockwood's strip with v18's kernel and rule (LOCKWOOD_MONOTILE_MASS.md, C4 to C6).

J. Lockwood's note (26 Dec 2026, page 2) puts one bit on each diamond of a triangulated strip, with
H = kappa Q - g sum X, Q the sum of squared deficits; it is an Ising chain in a transverse field with
E(p)^2 = 4 (g - kappa)^2 + 16 g kappa sin^2(p/2), massless at g = kappa.  v18 has a field energy with the kernel L^+
(S3, S8) and a reduction rule built on the same kernel (S4, Rule D).  Here both are put on the strip.

Definitions (hbar = 1).
  flip j      charges +1 at (0, j), (1, j) and -1 at (0, j+1), (1, j-1) of the triangular lattice (the note's quadrilateral)
  M_k         q_0 K q_k for two flips k diamonds apart; K = identity gives the note's Q, K = L^+ gives v18's
  H           - sum_k J_k sum_j Z_j Z_{j+k} - g sum_j X_j on a ring, J_1 = kappa + (G/4) M_1, J_k = (G/4) M_k for k > 1
              (the energy of the charges in their own sourced field is -(G/2) q K q, S8; its terms linear in Z cancel
              by the sum rule M_0 + 2 sum M_k = 0)
  Rule D      d rho/dt = -i [H, rho] - (G/8) sum_jk M_jk [Z_j, [Z_k, rho]]   (S4, with C = (G/4) M)

Results
  1. (Exact numerics) M_k.  K = identity: 4, -2, 0.  K = L^+: 0.56401, -0.24396, -0.03023, -0.00531, -0.00140,
     -0.00052 for k = 0 to 5.  With v18's kernel J_1 = kappa - 0.0610 G and J_2 = -0.0076 G.
  2. (Numeric) Without the rule the massless point moves and stays sharp.  From the crossing of N x gap on rings of
     8 and 10 diamonds (kappa = 1):
            G                 0         0.5       1         2
            g_c               1.0009    0.9610    0.9210    0.8409
            J_1 + 2 J_2       1         0.9620    0.9239    0.8478
     so g_c = kappa - 0.080 G to this accuracy.  S8's gravity lowers the stiffness, as C4 said, by 0.080 and not
     0.061, because the second coupling counts twice.
  3. (Exact algebra) With the rule on, one diamond obeys  z'' + (G M_0 / 2) z' + 4 g^2 z = 0  (S4's equation), because
     the rule leaves Z alone and damps X and Y at G M_0 / 2 (checked: 2e-6).  Two consequences for the strip:
     (a) the vacuum is not stationary.  From the ground state, <X_j> starts to decay at exactly G M_0 / 2 = 0.282 G
         (measured 0.9992 to 0.9999 of it), whatever the gap.  After t = 10/g it has fallen to 0.75 (G = 0.1) and 0.24
         (G = 0.5) of its value at kappa = 0, and to 0.81 and 0.30 at kappa = 0.6.
     (b) the rule's operators are Hermitian, so the maximally mixed state is stationary for every g and kappa: the
         steady state has no massless point.
  4. (Numeric) The mode.  C(t) = sum_j Tr[Z_j e^{Lt} (Z_0 rho_ground)] on a ring of 8, g = 1, fitted by one damped
     cosine (gamma_1 = G M_0 / 4 is the one-diamond value):
            G = 0.5    kappa        0       0.3     0.6     0.8     0.9     0.95    1.0
                       closed gap   1.946   1.472   0.878   0.509   0.355   0.290   0.233
                       omega        2.031   1.548   0.932   0.547   0.383   0.313   0.253
                       gamma        0.081   0.183   0.229   0.221   0.204   0.193   0.180
                       gamma_1      0.0705
            G = 0.1    kappa                        0.6             0.9     0.95    1.0
                       closed gap                   0.820           0.315   0.255   0.204
                       omega                        0.820           0.315   0.255   0.204
                       gamma                        0.063           0.042   0.038   0.035
                       gamma_1      0.0141
     With G = 0 the fit returns the closed gap and gamma = 0.  With kappa = 0 it returns the one-diamond width.  With
     kappa > 0 the width is 2.5 to 4.5 times the one-diamond value and is not proportional to G, and the frequency
     lies above the closed gap: the mode moves on a vacuum that is losing its polarisation (3a), so its frequency
     drifts and a single damped cosine fits to 0.02% to 2% only.  The gap on a ring of 8 does not close (0.20 at
     g = kappa), so these rows do not reach the massless point itself.
  5. (Reading; Negative for C6's kill test) At g = kappa and G = kappa / 2 the width is 0.71 of the frequency on a ring
     whose gap is still 0.23; at G = kappa / 10 it is 0.17.  On the infinite strip the gap goes to zero and the width
     does not, so near the massless point the mode is not a particle.  This is S4's crossover again, and it is
     stronger than C6 guessed: the rule does not only broaden the particle, it heats the state the particle is an
     excitation of, at a rate that does not know the gap.  For Lockwood's mode to be a particle under this rule,
     G M_0 must be small against its gap, or the rule must be changed (a smearing length reduces M_0 from 0.564 to
     0.0118 at ell = 1), or something must cool the vacuum.

Not done: rings long enough to see the gap close; the momentum dependence of the width; a rule with a bath.

Run:  python3 t18_strip.py    (`--tests-only` for the checks only; about 2 minutes)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
from scipy.linalg import expm
from scipy.optimize import brentq, least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_smear  # noqa: E402


# ---------------------------------------------------------------------------------------------
# the Gram numbers
# ---------------------------------------------------------------------------------------------
def flip_charges(j):
    """(position (a, b) = a e1 + b e2, charge): rows b = 0, 1; e1 along the strip."""
    return [((j, 0), 1.0), ((j, 1), 1.0), ((j + 1, 0), -1.0), ((j - 1, 1), -1.0)]


def gram(kmax=5, ell=0.0):
    R = t18_smear.tri_resistance(ell)
    out = []
    for k in range(kmax + 1):
        m = 0.0
        for (p, qa) in flip_charges(0):
            for (r, qb) in flip_charges(k):
                m += -0.5 * qa * qb * R[(r[0] - p[0]) % R.shape[0], (r[1] - p[1]) % R.shape[1]]
        out.append(float(m))
    return out


def gram_identity(kmax=3):
    out = []
    for k in range(kmax + 1):
        a, b = dict(flip_charges(0)), dict(flip_charges(k))
        out.append(float(sum(a[p] * b.get(p, 0.0) for p in a)))
    return out


# ---------------------------------------------------------------------------------------------
# the ring
# ---------------------------------------------------------------------------------------------
def zvals(N):
    s = np.arange(2 ** N)
    return np.array([1 - 2 * ((s >> j) & 1) for j in range(N)], dtype=float)          # Z_j on each basis state


def ring_gram(N, M):
    """M_jk on a ring of N diamonds from the strip's M_k (distances beyond the list are dropped)."""
    A = np.zeros((N, N))
    for j in range(N):
        for k in range(N):
            d = min((j - k) % N, (k - j) % N)
            if d < len(M):
                A[j, k] = M[d]
    return A


def hamiltonian(N, g, kappa, G, M):
    z = zvals(N)
    A = ring_gram(N, M)
    diag = -kappa * sum(z[j] * z[(j + 1) % N] for j in range(N))
    for j in range(N):
        for k in range(j + 1, N):
            diag = diag - (G / 4) * A[j, k] * z[j] * z[k]
    H = np.diag(diag).astype(float)
    s = np.arange(2 ** N)
    for j in range(N):
        H[s ^ (1 << j), s] += -g
    return H


def gap(N, g, kappa, G, M):
    w = np.linalg.eigvalsh(hamiltonian(N, g, kappa, G, M))
    return float(w[1] - w[0])


def critical_g(kappa, G, M, N1=8, N2=10):
    f = lambda g: N1 * gap(N1, g, kappa, G, M) - N2 * gap(N2, g, kappa, G, M)
    J1 = kappa + (G / 4) * M[1]
    return float(brentq(f, 0.6 * J1, 1.4 * J1, xtol=1e-6))


# ---------------------------------------------------------------------------------------------
# Rule D on the ring: the mode's frequency and width
# ---------------------------------------------------------------------------------------------
def mode_correlation(N, g, kappa, G, M, T, steps):
    """C(t) = sum_j Tr[Z_j e^{Lt} (Z_0 rho_g)] / N: the p = 0 mode made by one flip operator on the ground state."""
    H = hamiltonian(N, g, kappa, G, M)
    w, V = np.linalg.eigh(H)
    psi = V[:, 0]
    z = zvals(N)
    A = (z[0] * psi)[:, None] * psi[None, :].conj()
    dz = z[:, :, None] - z[:, None, :]                                               # N x D x D
    rate = (G / 8) * np.einsum("jab,jk,kab->ab", dz, ring_gram(N, M), dz)
    dt = T / steps
    U = expm(-1j * H * dt)
    half = np.exp(-rate * dt / 2)
    zt = z.sum(axis=0) / N
    ts, C = [0.0], [float(np.real(np.sum(zt * np.diag(A))))]
    for n in range(steps):
        A = half * (U @ (half * A) @ U.conj().T)
        ts.append((n + 1) * dt)
        C.append(float(np.real(np.sum(zt * np.diag(A)))))
    return np.array(ts), np.array(C)


def vacuum_decay(N, g, kappa, G, M, T=10.0, steps=1000):
    """<X_0>(t) from the ground state under Rule D.  Returns the initial rate over (G M_0 / 2) and <X_0>(T) / <X_0>(0)."""
    H = hamiltonian(N, g, kappa, G, M)
    w, V = np.linalg.eigh(H)
    psi = V[:, 0]
    A = psi[:, None] * psi[None, :].conj()
    z = zvals(N)
    dz = z[:, :, None] - z[:, None, :]
    rate = (G / 8) * np.einsum("jab,jk,kab->ab", dz, ring_gram(N, M), dz)
    s_ = np.arange(2 ** N)
    X0 = np.zeros((2 ** N, 2 ** N))
    X0[s_ ^ 1, s_] = 1.0
    dt = T / steps
    U = expm(-1j * H * dt)
    half = np.exp(-rate * dt / 2)
    xs = [float(np.real(np.trace(X0 @ A)))]
    for n in range(steps):
        A = half * (U @ (half * A) @ U.conj().T)
        xs.append(float(np.real(np.trace(X0 @ A))))
    r0 = -(xs[1] - xs[0]) / dt / xs[0]
    return {"kappa": kappa, "G": G, "x0": xs[0], "initial_rate_over_GM0_half": float(r0 / (G * M[0] / 2)), "x_T_over_x_0": xs[-1] / xs[0], "T": T,
            "energy_gain": float(np.real(np.trace(H @ A)) - w[0])}


def fit_mode(ts, C, w0, gam0):
    """C = a e^{-gam t} cos(w t + phi), or two decays when that fits better.  Returns (kind, w, gam, residual)."""
    def osc(p):
        return p[0] * np.exp(-p[2] * ts) * np.cos(p[1] * ts + p[3]) - C
    def two(p):
        return p[0] * np.exp(-p[1] * ts) + p[2] * np.exp(-p[3] * ts) - C
    best = None
    for w in (w0, 0.5 * w0 + 1e-3, 1.5 * w0 + 1e-3):
        r = least_squares(osc, [C[0], w, gam0, 0.0])
        if best is None or r.cost < best.cost:
            best = r
    r2 = least_squares(two, [C[0] * 1.5, gam0 * 0.5, -C[0] * 0.5, gam0 * 1.5])
    scale = float(np.sum(C ** 2))
    if r2.cost < best.cost or abs(best.x[1]) < 1e-3:
        return "overdamped", 0.0, float(min(abs(r2.x[1]), abs(r2.x[3]))), float(2 * r2.cost / scale)
    return "oscillating", float(abs(best.x[1])), float(best.x[2]), float(2 * best.cost / scale)


def mode_table(N, g, G, M, kappas, T=40.0, steps=2000):
    out = []
    for kappa in kappas:
        ts, C = mode_correlation(N, g, kappa, G, M, T, steps)
        E0 = gap(N, g, kappa, G, M)
        gam_pred = G * M[0] / 4
        kind, w, gam, res = fit_mode(ts, C, max(E0, 1e-2), gam_pred if G > 0 else 1e-3)
        out.append({"kappa": kappa, "G": G, "gap_closed": E0, "kind": kind, "omega": w, "gamma": gam, "residual": res,
                    "gamma_predicted": gam_pred,
                    "omega_predicted": math.sqrt(max(E0 * E0 - gam_pred ** 2, 0.0))})
    return out


def single_diamond(g=1.0, G=1.0, M0=0.56401, T=20.0, steps=4000):
    """One diamond: z(t) under Rule D against the solution of z'' + (G M0/2) z' + 4 g^2 z = 0."""
    ts, C = mode_correlation(1, g, 0.0, G, [M0], T, steps)
    k = G * M0 / 4
    w = math.sqrt(4 * g * g - k * k)
    exact = np.exp(-k * ts) * (np.cos(w * ts) + k / w * np.sin(w * ts))
    return float(np.abs(C - exact).max())


def report():
    M = gram(5)
    out = {"M_identity": gram_identity(), "M": M, "sum_rule": float(M[0] + 2 * sum(M[1:])),
           "M_ell1": gram(3, 1.0), "single_diamond_defect": single_diamond(M0=M[0])}
    out["critical"] = [{"G": G, "g_c": critical_g(1.0, G, M), "J1": 1.0 + (G / 4) * M[1], "J1_plus_2J2": 1.0 + (G / 4) * (M[1] + 2 * M[2])}
                       for G in (0.0, 0.5, 1.0, 2.0)]
    out["mode_G0"] = mode_table(8, 1.0, 0.0, M, (0.0, 0.5))
    out["mode"] = mode_table(8, 1.0, 0.5, M, (0.0, 0.3, 0.6, 0.8, 0.9, 0.95, 1.0))
    out["vacuum"] = [vacuum_decay(8, 1.0, k, G, M) for G in (0.1, 0.5) for k in (0.0, 0.6)]
    out["mode_weak"] = mode_table(8, 1.0, 0.1, M, (0.6, 0.9, 0.95, 1.0))
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_gram_numbers_and_sum_rule():
    r = rep()
    assert r["M_identity"][:3] == [4.0, -2.0, 0.0]
    assert abs(r["M"][0] - 0.56401) < 1e-4 and abs(r["M"][1] + 0.24396) < 1e-4
    assert abs(r["sum_rule"]) < 0.01 * r["M"][0]


def test_massless_point_without_the_rule():
    c = rep()["critical"]
    assert abs(c[0]["g_c"] - 1.0) < 0.01                                            # the note's g = kappa
    for x in c[1:]:
        assert x["g_c"] < c[0]["g_c"]                                                # S8's gravity lowers the stiffness


def test_one_diamond_obeys_s4s_equation():
    assert rep()["single_diamond_defect"] < 1e-4


def test_width_of_the_mode():
    r = rep()
    for x in r["mode_G0"]:
        assert x["kind"] == "oscillating" and abs(x["gamma"]) < 1e-3
    k0 = r["mode"][0]
    assert abs(k0["gamma"] / k0["gamma_predicted"] - 1) < 0.25                       # kappa = 0: one diamond's equation
    for x in r["mode"][1:] + r["mode_weak"]:
        assert 1.5 < x["gamma"] / x["gamma_predicted"] < 6 and x["omega"] > 0.98 * x["gap_closed"], x
    assert r["mode"][-1]["gamma"] / r["mode"][-1]["omega"] > 0.5                     # at g = kappa, G = kappa / 2: not sharp


def test_the_vacuum_is_not_stationary():
    for x in rep()["vacuum"]:
        assert abs(x["initial_rate_over_GM0_half"] - 1) < 0.02 and x["x_T_over_x_0"] < 0.95 and x["energy_gain"] > 0


def run_tests():
    tests = [test_gram_numbers_and_sum_rule, test_massless_point_without_the_rule, test_one_diamond_obeys_s4s_equation,
             test_width_of_the_mode, test_the_vacuum_is_not_stationary]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    for k in ("M_identity", "M", "sum_rule", "M_ell1", "single_diamond_defect"):
        print(k, r[k])
    for k in ("critical", "mode_G0", "mode", "mode_weak", "vacuum"):
        for x in r[k]:
            print(k, {a: (round(b, 5) if isinstance(b, float) else b) for a, b in x.items()})
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_strip.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
