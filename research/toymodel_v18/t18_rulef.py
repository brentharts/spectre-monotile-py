#!/usr/bin/env python3
"""
toymodel_v18, stage S18: Rule F on the state vector.  Born's weights, the pointer, and the arrow.

S17 defined Rule F as an equation for the average.  R1 asks for a rule on the state vector.  One pair, H = -Gamma tau^x,
kappa the strength of the rule (S4, S5: under Rule D, z'' + 2 kappa z' + 4 Gamma^2 z = 0), a = 2 Gamma tau.

Definition (Rule F on psi; tau = 0 is Rule D of S4).  With L = Z - i a Y and z = <psi|Z|psi>,
    d psi = [ -i H - (kappa/2)( L^dag L - 2 z L + z^2 ) ] psi dt + sqrt(kappa) (L - z) psi dW .
The noise is still the record of Z (the Hermitian part of L).  The anti-Hermitian part is that record applied back to
the pair through F = a Y = -tau dZ/dt: in the language of measurement with feedback (Wiseman and Milburn), L = Z - i F.

Results
  1. (Exact, checked to 1e-15 against the generator) The average obeys
         dx/dt = 4 kappa a - 2 kappa (1 + a^2) x,    dy/dt = -2 kappa y + 2 Gamma z,    dz/dt = -2 Gamma y - 2 a^2 kappa z.
     The mean of 40000 films from one initial state agrees with it to 0.004 at t = 1.5 (kappa = 1, a = 0.3).
  2. (Exact) Born's weights.  With Gamma = 0, a = 0 and the rule is Rule D: the weight of a tiling is a martingale (S4,
     S5).  With tunnelling, the friction adds a decay -2 a^2 kappa z of the mean weight, of second order in Gamma tau.
     Born's weights hold for a body to the extent that (Gamma tau)^2 kappa t is small over the time t it is watched.
  3. (Exact, checked) The pointer.  A strongly reduced pair forgets which tiling it is in at the rate
     2 Gamma^2 (1/kappa + 4 tau^2 kappa).  Under Rule D (tau = 0) a stronger rule holds the pointer longer without
     limit (the Zeno form of S4, S7).  Under Rule F the rate has a floor 8 Gamma^2 tau, reached at kappa = 1/(2 tau):
     measured minima 0.1603, 0.4040, 0.8333 for tau = 0.02, 0.05, 0.1 against 0.16, 0.4, 0.8.  A rule stronger than
     1/(2 tau) flips the pointer faster, because the feedback acts on what the record says.
  4. (Numeric) The film, stationary, Gamma = 1, kappa = 2 (3000 films):
            a = 2 Gamma tau      0         0.1       0.2       0.4       0.7       1         -0.2
            lean E[z y]          0.2137    0.2046    0.1799    0.1083    0.0236    0         0.1799
            E[z^2]               0.801     0.769     0.684     0.430     0.102     0         0.684
            E[x]                 0.000     0.198     0.384     0.689     0.939     1         -0.384
     E[x] is 2a/(1 + a^2) to 0.001.  The lean falls with |a| and vanishes at a = 1, where the film is pinned on the
     ground state of the tunnelling term and nothing is reduced (E[z^2] = 0).  The identity of S5,
     E[z y] = (kappa/Gamma) E[y^4], holds at a = 0 (0.2137 against 0.2159) and fails otherwise (0.2046 against 0.1764
     at a = 0.1).
  5. (Reading) Two arrows, and two input bits.  The lean of S5 survives and does not see the sign of tau: the films at
     a = 0.2 and a = -0.2 have the same lean.  The sign of tau is seen by the average instead: tau > 0 cools
     (E[x] > 0), tau < 0 inverts the populations (E[x] < 0).  So S5's statement that the arrow is in the film and
     absent from the density matrix is a statement about Rule D.  With friction the average has an arrow too, the
     ordinary one of a body in a cold bath, and its direction is a second input: input (vii), the sign of tau.
  6. (Argument) What Rule F is.  In the form L = Z - i F it is continuous measurement of Z with the record applied back
     through F = -tau dZ/dt.  S10 read the sourced field as a record that acts on other bodies; Rule F lets the same
     record act on the body it came from, through its velocity.  The friction is a self-force.

Not done: an identity for the lean at a > 0; two pairs (no-signalling is exact by linearity, Bell value under Rule F);
the falling probe; what fixes tau and its sign.

Run:  python3 t18_rulef.py    (`--tests-only` for the checks only; about 80 s)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

X = np.array([[0, 1], [1, 0]], dtype=complex)
Y = np.array([[0, -1j], [1j, 0]], dtype=complex)
Z = np.array([[1, 0], [0, -1]], dtype=complex)
I2 = np.eye(2, dtype=complex)


def liouvillian(Gam, kappa, a):
    """4 x 4 generator on vec(rho), row-major."""
    H = -Gam * X
    L = Z - 1j * a * Y
    LdL = L.conj().T @ L
    return (-1j * (np.kron(H, I2) - np.kron(I2, H.T))
            + kappa * (np.kron(L, L.conj()) - 0.5 * np.kron(LdL, I2) - 0.5 * np.kron(I2, LdL.T)))


def bloch_matrix(Gam, kappa, a):
    """d(x, y, z)/dt = B (x, y, z) + c, read off the generator."""
    Lv = liouvillian(Gam, kappa, a)
    P = [X, Y, Z]
    B = np.zeros((3, 3))
    c = np.zeros(3)
    for j, pj in enumerate(P):
        d = (Lv @ (pj / 2).reshape(-1)).reshape(2, 2)
        for i, pi in enumerate(P):
            B[i, j] = np.real(np.trace(pi @ d))
    d0 = (Lv @ (I2 / 2).reshape(-1)).reshape(2, 2)
    for i, pi in enumerate(P):
        c[i] = np.real(np.trace(pi @ d0))
    return B, c


def bloch_predicted(Gam, kappa, a):
    B = np.array([[-2 * kappa * (1 + a * a), 0, 0], [0, -2 * kappa, 2 * Gam], [0, -2 * Gam, -2 * a * a * kappa]])
    return B, np.array([4 * kappa * a, 0, 0])


def pointer_rate(Gam, kappa, tau):
    """The slow decay rate of z (how fast a reduced pair forgets which tiling it is in), and its strong-rule form."""
    a = 2 * Gam * tau
    B, c = bloch_matrix(Gam, kappa, a)
    ev = np.linalg.eigvals(B[1:, 1:])
    return float(-np.real(ev).max()), 2 * Gam * Gam * (1 / kappa + 4 * tau * tau * kappa)


def film(Gam, kappa, a, ntraj=3000, T=40.0, burn=20.0, dt=2e-3, every=25, seed=5):
    """Stationary film of the Bloch vector under Rule F on psi (Euler-Maruyama with renormalisation)."""
    rng = np.random.default_rng(seed)
    psi = np.zeros((ntraj, 2), dtype=complex)
    psi[:, 0] = 1.0
    L = Z - 1j * a * Y
    LdL = L.conj().T @ L
    H = -Gam * X
    A0 = (-1j * H - 0.5 * kappa * LdL).T
    LT = L.T
    xs, ys, zs = [], [], []
    n = int(T / dt)
    for k in range(n):
        z = (np.abs(psi[:, 0]) ** 2 - np.abs(psi[:, 1]) ** 2)[:, None]
        Lpsi = psi @ LT
        dW = rng.normal(0.0, math.sqrt(dt), (ntraj, 1))
        psi = psi + (psi @ A0 + kappa * z * Lpsi - 0.5 * kappa * z * z * psi) * dt + math.sqrt(kappa) * (Lpsi - z * psi) * dW
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
        if k * dt >= burn and k % every == 0:
            c = psi[:, 0].conj() * psi[:, 1]
            xs.append(2 * c.real)
            ys.append(2 * c.imag)
            zs.append(np.abs(psi[:, 0]) ** 2 - np.abs(psi[:, 1]) ** 2)
    return np.array(xs), np.array(ys), np.array(zs)


def film_stats(Gam, kappa, a, **kw):
    x, y, z = film(Gam, kappa, a, **kw)
    per = (z * y).mean(axis=0)
    out = {"Gamma": Gam, "kappa": kappa, "a": a, "lean": float(per.mean()), "lean_err": float(per.std() / math.sqrt(len(per))),
           "x_mean": float(x.mean()), "x_predicted": 2 * a / (1 + a * a), "y_mean": float(y.mean()), "z_mean": float(z.mean()),
           "z2": float((z * z).mean()), "y4": float((y ** 4).mean()), "lean_rule_D_identity": float(kappa / Gam * (y ** 4).mean())}
    return out


def average_check(Gam=1.0, kappa=1.0, a=0.3, T=1.5, ntraj=40000, dt=1e-3, seed=3):
    """The mean of the film against the equation for the average, from one initial state."""
    rng = np.random.default_rng(seed)
    psi = np.zeros((ntraj, 2), dtype=complex)
    psi[:, 0] = math.cos(0.4)
    psi[:, 1] = math.sin(0.4) * np.exp(0.7j)
    L = Z - 1j * a * Y
    LdL = L.conj().T @ L
    A0 = (-1j * (-Gam * X) - 0.5 * kappa * LdL).T
    LT = L.T
    for k in range(int(T / dt)):
        z = (np.abs(psi[:, 0]) ** 2 - np.abs(psi[:, 1]) ** 2)[:, None]
        Lpsi = psi @ LT
        dW = rng.normal(0.0, math.sqrt(dt), (ntraj, 1))
        psi = psi + (psi @ A0 + kappa * z * Lpsi - 0.5 * kappa * z * z * psi) * dt + math.sqrt(kappa) * (Lpsi - z * psi) * dW
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
    c = psi[:, 0].conj() * psi[:, 1]
    sim = np.array([2 * c.real.mean(), 2 * c.imag.mean(), (np.abs(psi[:, 0]) ** 2 - np.abs(psi[:, 1]) ** 2).mean()])
    B, cc = bloch_matrix(Gam, kappa, a)
    r0 = np.array([math.sin(0.8) * math.cos(0.7), math.sin(0.8) * math.sin(0.7), math.cos(0.8)])
    M = np.zeros((4, 4))
    M[:3, :3] = B
    M[:3, 3] = cc
    from scipy.linalg import expm
    exact = (expm(M * T) @ np.append(r0, 1.0))[:3]
    return {"simulated": sim.tolist(), "exact": exact.tolist(), "defect": float(np.abs(sim - exact).max()), "ntraj": ntraj}


def report():
    out = {"bloch_defect": max(float(np.abs(bloch_matrix(1.0, k, a)[0] - bloch_predicted(1.0, k, a)[0]).max()
                                     + np.abs(bloch_matrix(1.0, k, a)[1] - bloch_predicted(1.0, k, a)[1]).max())
                               for k in (0.5, 2.0) for a in (-0.3, 0.0, 0.2, 1.0, 1.7)),
           "average": average_check()}
    out["pointer"] = []
    for tau in (0.0, 0.05, 0.2):
        for kappa in (2.0, 5.0, 10.0, 20.0, 50.0, 200.0):
            r, approx = pointer_rate(1.0, kappa, tau)
            out["pointer"].append({"tau": tau, "kappa": kappa, "rate": r, "strong_form": approx})
    out["pointer_floor"] = [{"tau": tau, "min_rate_on_grid": min(pointer_rate(1.0, k, tau)[0] for k in np.geomspace(1, 1000, 601)),
                             "floor_8_Gamma2_tau": 8 * tau} for tau in (0.02, 0.05, 0.1)]
    out["films"] = [film_stats(1.0, 2.0, a) for a in (0.0, 0.1, 0.2, 0.4, 0.7, 1.0, -0.2)]
    out["films_weak"] = [film_stats(1.0, 0.5, a) for a in (0.0, 0.2, 0.7)]
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_bloch_equations_and_the_average_of_the_film():
    r = rep()
    assert r["bloch_defect"] < 1e-12 and r["average"]["defect"] < 0.015


def test_pointer_rate_has_a_floor():
    r = rep()
    for x in r["pointer"]:
        if x["kappa"] >= 20:
            assert abs(x["rate"] / x["strong_form"] - 1) < 0.01, x
    d = [x["rate"] for x in r["pointer"] if x["tau"] == 0.0]
    assert all(a > b for a, b in zip(d[:-1], d[1:]))                                  # Rule D: stronger rule, longer hold
    for x in r["pointer_floor"]:
        assert 1.0 <= x["min_rate_on_grid"] / x["floor_8_Gamma2_tau"] < 1.05


def test_film_has_the_average_s_polarisation():
    for x in rep()["films"] + rep()["films_weak"]:
        assert abs(x["x_mean"] - x["x_predicted"]) < 0.005 and abs(x["y_mean"]) < 0.02 and abs(x["z_mean"]) < 0.04


def test_lean_survives_falls_with_friction_and_ignores_its_sign():
    f = {x["a"]: x for x in rep()["films"]}
    assert abs(f[0.0]["lean"] / f[0.0]["lean_rule_D_identity"] - 1) < 0.03          # S5's identity at tau = 0
    assert abs(f[0.1]["lean"] / f[0.1]["lean_rule_D_identity"] - 1) > 0.1           # and not otherwise
    leans = [f[a]["lean"] for a in (0.0, 0.1, 0.2, 0.4, 0.7, 1.0)]
    assert all(a > b for a, b in zip(leans[:-1], leans[1:])) and leans[-1] < 1e-6 and f[1.0]["z2"] < 1e-6
    assert abs(f[-0.2]["lean"] - f[0.2]["lean"]) < 0.005 and f[-0.2]["x_mean"] < -0.3 < 0.3 < f[0.2]["x_mean"]


def run_tests():
    tests = [test_bloch_equations_and_the_average_of_the_film, test_pointer_rate_has_a_floor,
             test_film_has_the_average_s_polarisation, test_lean_survives_falls_with_friction_and_ignores_its_sign]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    fmt = lambda d: {a: (float("%.5g" % b) if isinstance(b, float) else b) for a, b in d.items()}
    print("bloch defect", r["bloch_defect"])
    print("average", r["average"])
    for k in ("pointer", "pointer_floor", "films", "films_weak"):
        for x in r[k]:
            print(k, fmt(x))
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_rulef.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
