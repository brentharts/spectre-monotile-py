#!/usr/bin/env python3
"""
toymodel_v18, stage S19: Rule F on a falling probe.  Friction has a rest frame.

S11: Rule D on a falling probe commutes with free fall exactly, and heats.  S17, S18: Rule F bounds the heating of a
pair and of a strip.  Here Rule F is put on a probe that falls.

Definitions (hbar = 1).
  probe       one band with a rest energy, H = N(x) h(k), h = M + 2 t (1 - cos k), M = 1, t = 2, N = 1 + alpha x: at rest
              it falls at -2 t M N N' (S1), 4 alpha, with inertial mass 1/(2 t) = 1/4, as the probe of S11.
  Rule F      L_x = n_x + i tau dn_x/dt = n_x - tau [H, n_x],  kernel C(x - y) = -(G M^2 / 2) R(|x - y|)  (S11's, S5's):
              d rho/dt = -i [H, rho] + sum_xy C_xy ( L_x rho L_y^dag - (1/2) { L_y^dag L_x, rho } ).   tau = 0 is S11.
  second probe  the two-band chain of S1 and S11 (H = N (M sigma_z + 2 t sin k sigma_x)), to see what friction does
              to a particle with a negative-energy band.

Results (alpha = 5e-4, a free fall of 9.94 sites in a time 100, packet width 12)
  1. (Numeric) Friction lets the probe fall more, not less, at these strengths.  Fall over free fall, and the state of
     the same probe in a flat clock at the same time:
            G M^2 = 0.02      tau       0         0.05      0.1       0.2
                              fall      0.714     0.774     0.815     0.835
                              width     41.9      39.4      37.4      35.6
                              kinetic   1.136     0.651     0.339     0.250     (flat clock)
                              purity    0.225     0.283     0.332     0.372     (flat clock)
            G M^2 = 0.005     tau       0                   0.1
                              fall      0.917               0.949
                              kinetic   0.323               0.096
     Under Rule D the fall is short because the probe is heated out of the bottom of its band (S11).  Friction cools
     it and gives back part of the fall; it also reduces it somewhat less (the purity is higher).
  2. (Exact, numerics) Friction has a rest frame.  The reduction part of Rule D commutes with a boost exp(i u x) to
     1e-13.  That of Rule F does not: the defect is 0.011, 0.033, 0.111 at tau = 0.1 for u = 0.031, 0.094, 0.314,
     linear in u and in tau.  dn/dt is the divergence of a current, and a boost changes the current.
  3. (Numeric) The drag itself is small here.  A packet coasting at speed 1.18 in a flat clock keeps 0.9499 of its
     speed after a time 40 under Rule D (a lattice effect: the noise spreads it over a band that is not a parabola)
     and 0.9517, 0.9501, 0.9368 under Rule F at tau = 0.05, 0.1, 0.2.  The extra loss appears at tau = 0.2.
  3a. (Exact algebra; Numeric) The drag depends on the mass.  With a quadratic kernel -(Lam/2)(x - y)^2 the mean
     velocity of a slow probe decays at Lam/2 under Rule D (the lattice effect) and at 2 Lam tau / m more under
     Rule F, m the inertial mass: measured 0.987 to 0.990 of that for Lam = 1e-4 and 2e-4, tau = 0.1 and 0.2, and
     m = 1/4 and 1/2.  Lam is G times the square of the rest mass times the curvature of the kernel, so the drag
     per unit of velocity grows as G m tau: a heavier body is dragged more.  Under Rule F against the lattice,
     bodies of different mass do not fall alike once they move.
  4. (Negative, Numeric) The two-band probe of S1 and S11 is drained.  In a flat clock, after a time 30 at
     G M^2 = 0.02, its weight in the negative-energy band is 2.7% under Rule D and 4.4% under Rule F (tau = 0.1), and
     its energy has fallen from 0.999 to 0.938 of its rest energy.  Friction cools towards the lowest states, and
     for one particle of a two-band chain those are the negative band.
  5. (Reading) R2 and friction do not agree exactly.  Rule D's reduction is the same in every frame (S11), which is
     why it could be removed together with a uniform field.  Rule F's is not: its velocity is a velocity against the
     lattice, the frame in which the field's kernel is at rest.  At the strengths tried the cooling outweighs the
     drag and the probe falls better than under Rule D, so the violation of R2 is small, but it is of first order in
     tau and it is there.  And the rule needs matter whose lowest state is a vacuum: the strip of S17 is such matter
     (a filled band), one particle of a two-band chain is not.

Not done: the drag in a regime where it dominates (terminal velocity); friction measured against the source of the
field and not against the lattice; the planar matter of S14 as a many-body state under Rule F.

Run:  python3 t18_probef.py    (`--tests-only` for the checks only; about 6 minutes)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import scipy.sparse as sp

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_equivalence as EQ     # noqa: E402
import t18_timelines as TL       # noqa: E402

L, M, TS, SIGMA = 200, 1.0, 2.0, 12.0


def band_chain(alpha):
    x = np.arange(L) - L / 2
    n = 1 + alpha * x
    H = np.diag((M + 2 * TS) * n).astype(complex)
    nb = 1 + alpha * (x[:-1] + x[1:]) / 2
    j = np.arange(L - 1)
    H[j + 1, j] = -TS * nb
    H[j, j + 1] = -TS * nb
    return H, x


def kernel(g2, orbitals=1):
    r = np.array([TL.R((d, 0)) for d in range(L)])
    idx = np.arange(L)
    C = -0.5 * g2 * r[np.abs(idx[:, None] - idx[None, :])]
    return np.kron(C, np.ones((orbitals, orbitals)))


class RuleF:
    """The generator, using sum_xy C_xy n_x A n_y = C o A (elementwise).  rho is kept Hermitian, H is sparse."""

    def __init__(self, H, C, tau):
        self.Hs = sp.csr_matrix(H)
        self.C, self.tau = C, tau
        I = np.eye(H.shape[0])
        A = I - tau * H                                        # L_x = A n_x + tau n_x H ,  L_y^dag = tau H n_y + n_y A
        t = tau
        K = t * H @ (C * A) + t * t * H @ (C * I) @ H + C * (A @ A) + t * (C * A) @ H
        self.K = (K + K.conj().T) / 2

    def __call__(self, rho):
        Hs, C, t = self.Hs, self.C, self.tau
        Hr = Hs @ rho                                          # H rho ;  rho H = (H rho)^dag
        out = -1j * (Hr - Hr.conj().T)
        if t == 0.0:
            S = C * rho
        else:
            X = C * rho
            Y = C * Hr                                         # C o (H rho) ;  C o (rho H) = Y^dag
            AX = X - t * (Hs @ X)                              # A X
            AXA = AX - t * (Hs @ AX.conj().T).conj().T         # A X A
            YA = Y - t * (Hs @ Y.conj().T).conj().T            # Y A
            HrH = (Hs @ Hr.conj().T).conj().T                  # H rho H
            S = AXA + t * (YA + YA.conj().T) + t * t * (C * HrH)
        Kr = self.K @ rho
        return out + S - 0.5 * (Kr + Kr.conj().T)


def evolve(gen, rho, T, dt):
    n = int(round(T / dt))
    for _ in range(n):
        k1 = gen(rho)
        k2 = gen(rho + 0.5 * dt * k1)
        k3 = gen(rho + 0.5 * dt * k2)
        k4 = gen(rho + dt * k3)
        rho = rho + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return rho


def packet(Hf, x):
    psi = np.exp(-x ** 2 / (4 * SIGMA ** 2)).astype(complex)
    return psi / np.linalg.norm(psi)


def moments(rho, x, Hf):
    p = np.real(np.diag(rho))
    m = float((p * x).sum() / p.sum())
    return {"trace": float(p.sum()), "mean": m, "width": float(math.sqrt((p * (x - m) ** 2).sum() / p.sum())),
            "kinetic": float(np.real(np.trace(rho @ Hf)) - M), "purity": float(np.real(np.trace(rho @ rho))),
            "min_eigenvalue": float(np.linalg.eigvalsh((rho + rho.conj().T) / 2).min())}


def fall(alpha, g2, tau, T, dt=0.1):
    H, x = band_chain(alpha)
    Hf, _ = band_chain(0.0)
    psi = packet(Hf, x)
    rho = np.outer(psi, psi.conj())
    rho = evolve(RuleF(H, kernel(g2), tau), rho, T, dt)
    return moments(rho, x, Hf)


def boost_defect(tau, u, g2=0.02):
    """Does the reduction part commute with a boost?  Periodic flat chain and periodic kernel; a random state.
    Returns | D[W rho W^dag] - W D[rho] W^dag | / | D[rho] | with W = exp(i u x)."""
    x = np.arange(L)
    H = np.diag(np.full(L, M + 2 * TS)).astype(complex)
    j = np.arange(L)
    H[(j + 1) % L, j] += -TS
    H[j, (j + 1) % L] += -TS
    r = np.array([TL.R((min(d, L - d), 0)) for d in range(L)])
    C = -0.5 * g2 * r[(j[:, None] - j[None, :]) % L]
    rng = np.random.default_rng(0)
    A = rng.standard_normal((L, L)) + 1j * rng.standard_normal((L, L))
    rho = A @ A.conj().T
    rho /= np.trace(rho).real
    gen = RuleF(H, C, tau)
    D = lambda a: gen(a) + 1j * (H @ a - a @ H)
    k = 2 * np.pi * round(u * L / (2 * np.pi)) / L                # a boost the ring allows
    W = np.exp(1j * k * x)
    lhs = D(W[:, None] * rho * W.conj()[None, :])
    rhs = W[:, None] * D(rho) * W.conj()[None, :]
    return {"tau": tau, "u": float(k), "defect": float(np.linalg.norm(lhs - rhs) / np.linalg.norm(rhs))}


def coasting(g2, tau, k0=0.3, T=40.0, dt=0.1):
    """Flat clock, a packet moving at h'(k0): its mean velocity after a time T over its velocity at the start."""
    H, x = band_chain(0.0)
    psi = np.exp(-(x + 40.0) ** 2 / (4 * SIGMA ** 2) + 1j * k0 * x)
    psi /= np.linalg.norm(psi)
    rho = np.outer(psi, psi.conj())
    V = 1j * (H * (x[None, :] - x[:, None]))                       # i [H, x]
    v0 = float(np.real(np.trace(rho @ V)))
    rho = evolve(RuleF(H, kernel(g2), tau), rho, T, dt)
    v1 = float(np.real(np.trace(rho @ V)))
    return {"g2": g2, "tau": tau, "v0": v0, "v_ratio": v1 / v0, "rate": -math.log(v1 / v0) / T}


def drag(Lam, tau, ts, k0=0.1, T=40.0, dt=0.1):
    """A quadratic kernel, C(x - y) = -(Lam/2)(x - y)^2.  This is the single operator L = x + i tau v at rate Lam
    together with a term -i (Lam tau / 2) [ {x, v}, rho ] that the x^2 part of the kernel brings.
    Returns the decay rate of the mean velocity of a slow packet in a flat clock."""
    x = np.arange(L) - L / 2
    H = np.diag(np.full(L, M + 2 * ts)).astype(complex)
    j = np.arange(L - 1)
    H[j + 1, j] = -ts
    H[j, j + 1] = -ts
    psi = np.exp(-(x + 10.0) ** 2 / (4 * SIGMA ** 2) + 1j * k0 * x)
    psi /= np.linalg.norm(psi)
    rho = np.outer(psi, psi.conj())
    V = 1j * (H * (x[None, :] - x[:, None]))
    C = -0.5 * Lam * (x[:, None] - x[None, :]) ** 2
    v0 = float(np.real(np.trace(rho @ V)))
    rho = evolve(RuleF(H, C, tau), rho, T, dt)
    return -math.log(float(np.real(np.trace(rho @ V))) / v0) / T


def drag_table():
    out = []
    for ts, Lam in ((2.0, 1e-4), (2.0, 2e-4), (1.0, 1e-4)):
        base = drag(Lam, 0.0, ts)
        for tau in (0.1, 0.2):
            r = drag(Lam, tau, ts)
            out.append({"hopping": ts, "inertial_mass": 1 / (2 * ts), "Lambda": Lam, "tau": tau, "rate_rule_D": base, "extra_rate": r - base,
                        "predicted": 2 * Lam * tau * 2 * ts, "ratio": (r - base) / (2 * Lam * tau * 2 * ts)})
    return out


def rule_d_check(g2=0.02, T=5.0):
    """tau = 0 against the closed form of S11 (rho times a decay) with H = 0."""
    H, x = band_chain(0.0)
    psi = packet(H, x)
    rho0 = np.outer(psi, psi.conj())
    rho = evolve(RuleF(0 * H, kernel(g2), 0.0), rho0, T, 0.05)
    return float(np.abs(rho - rho0 * np.exp(kernel(g2) * T)).max())


def dirac_probe(g2, tau, T=30.0, dt=0.1):
    """The two-band probe of S11, flat clock: weight in the negative-energy band after a time T."""
    Hf, x = EQ.dirac_chain(lambda y: 1 + 0 * y, L, M)
    psi0 = EQ.Evolver(Hf).positive(EQ.dirac_packet(x, 0.0, 0.0, SIGMA, M))
    rho = np.outer(psi0, psi0.conj())
    rho = evolve(RuleF(Hf, kernel(g2, 2), tau), rho, T, dt)
    w, V = np.linalg.eigh(Hf)
    neg = float(np.real(np.einsum("ij,ji->", V[:, w < 0].conj().T @ rho, V[:, w < 0])))
    return {"g2": g2, "tau": tau, "negative_band_weight": neg, "energy": float(np.real(np.trace(rho @ Hf))), "trace": float(np.real(np.trace(rho)))}


def report(alpha=5e-4, T=100.0):
    out = {"T": T, "rule_d_check": rule_d_check(), "free_fall": fall(alpha, 0.0, 0.0, T)}
    out["falls"] = []
    for g2, taus in ((0.02, (0.0, 0.05, 0.1, 0.2)), (0.005, (0.0, 0.1))):
        for tau in taus:
            f = fall(alpha, g2, tau, T)
            r = fall(0.0, g2, tau, T)
            out["falls"].append({"g2": g2, "tau": tau, "fall": -f["mean"], "fall_over_free": f["mean"] / out["free_fall"]["mean"],
                                 "width": f["width"], "kinetic_flat": r["kinetic"], "width_flat": r["width"], "drift_flat": r["mean"],
                                 "purity_flat": r["purity"], "trace": f["trace"], "min_eigenvalue": f["min_eigenvalue"]})
            print("falls", {a: (float("%.5g" % b) if isinstance(b, float) else b) for a, b in out["falls"][-1].items()}, flush=True)
    out["boost"] = [boost_defect(tau, u) for tau in (0.0, 0.1) for u in (0.03, 0.1, 0.3)]
    out["coasting"] = [coasting(0.02, tau) for tau in (0.0, 0.05, 0.1, 0.2)]
    out["drag"] = drag_table()
    out["dirac"] = [dirac_probe(0.02, tau) for tau in (0.0, 0.1)]
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def falls(g2):
    return {x["tau"]: x for x in rep()["falls"] if x["g2"] == g2}


def test_tau_zero_is_s11s_rule():
    r = rep()
    assert r["rule_d_check"] < 1e-12
    for x in r["falls"]:
        assert abs(x["trace"] - 1) < 1e-9 and x["min_eigenvalue"] > -1e-9


def test_friction_cools_and_restores_part_of_the_fall():
    for g2 in (0.02, 0.005):
        f = falls(g2)
        taus = sorted(f)
        for a, b in zip(taus[:-1], taus[1:]):
            assert f[b]["fall_over_free"] > f[a]["fall_over_free"] and f[b]["kinetic_flat"] < f[a]["kinetic_flat"]
            assert f[b]["purity_flat"] > f[a]["purity_flat"]
        assert f[taus[-1]]["fall_over_free"] < 0.96


def test_friction_has_a_rest_frame():
    b = rep()["boost"]
    for x in b:
        if x["tau"] == 0.0:
            assert x["defect"] < 1e-10
    d = [x for x in b if x["tau"] > 0]
    assert d[0]["defect"] > 0.005 and abs(d[2]["defect"] / d[0]["defect"] / (d[2]["u"] / d[0]["u"]) - 1) < 0.05


def test_drag_is_small_here():
    c = {x["tau"]: x["v_ratio"] for x in rep()["coasting"]}
    assert abs(c[0.1] - c[0.0]) < 0.005 and c[0.2] < c[0.0] - 0.005


def test_drag_is_two_lambda_tau_over_m():
    for x in rep()["drag"]:
        assert abs(x["ratio"] - 1) < 0.03 and abs(x["rate_rule_D"] / (x["Lambda"] / 2) - 1) < 0.01, x


def test_two_band_probe_is_drained():
    d = {x["tau"]: x for x in rep()["dirac"]}
    assert d[0.1]["negative_band_weight"] > 1.3 * d[0.0]["negative_band_weight"] and d[0.1]["energy"] < d[0.0]["energy"] - 0.03


def run_tests():
    tests = [test_tau_zero_is_s11s_rule, test_friction_cools_and_restores_part_of_the_fall, test_friction_has_a_rest_frame,
             test_drag_is_small_here, test_drag_is_two_lambda_tau_over_m, test_two_band_probe_is_drained]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    fmt = lambda d: {a: (float("%.5g" % b) if isinstance(b, float) else b) for a, b in d.items()}
    print("rule D check", r["rule_d_check"], "free", fmt(r["free_fall"]))
    for k in ("boost", "coasting", "drag", "dirac"):
        for x in r[k]:
            print(k, fmt(x))
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_probef.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
