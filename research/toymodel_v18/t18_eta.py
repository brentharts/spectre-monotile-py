#!/usr/bin/env python3
"""
toymodel_v18, stage S10: what fixes eta.  The field as a record.

S9 left the noise factor eta open (the threshold for entanglement is eta / sqrt(1 + eta^2)).  S5 left the noise of Rule D
without an owner.  S3 and S4 found that the mean field of a state (Schroedinger-Newton) gives the right stationary states
and signals.  One construction answers all three (Kafri, Taylor and Milburn; Tilloy and Diosi; here on the toy's kernel).

Construction (Definition).  The mass density is monitored continuously with strength Gamma_m = 2 lam G K (lam > 0), giving
a classical record  dS = <m> dt + noise.  The clock field is sourced by the record, phi = -G K dS/dt, and acts back on the
masses through their rest energy.  What exists: one state vector and one classical field.

For two two-state bodies (Z_A, with C = G d K d as in S8):
        measurement      -(lam / 4) sum C_AB [Z_A, [Z_B, rho]]
        feedback         the pair potential  -C_AB Z_A Z_B  (in full, with Newton's constant)  and
                         -(1 / (4 lam)) sum C_AB [Z_A, [Z_B, rho]]
        together         Rule D of S4 and S8 with      eta = (lam + 1 / lam) / 2  >=  1.

Results
  1. (Exact numerics) The master equation built from the measurement and feedback operators (Wiseman and Milburn's form,
     two channels) equals the Rule D generator with eta = (lam + 1/lam)/2 and H = -C_AB Z_A Z_B to 1e-15, for lam = 0.5,
     1, 2, 3.  The pair potential is not put in: it is the mean of the feedback.
  2. (Exact) eta >= 1, with equality at lam = 1 (Gamma_m = 2 G K): the principle of least decoherence of Tilloy and Diosi,
     on the toy.  So if the field is one classical thing sourced by the matter, eta = 1 is the least noise there can be,
     and S4's convention was that minimum.  eta < 1 with the full pair potential is not a classical field: the coupling
     would then be a quantum one, put in beside the noise.
  3. (Exact) The threshold for entanglement is therefore at least 1 / sqrt 2 for any such field, and is 1 / sqrt 2 only at
     least decoherence: 0.7071, 0.7809, 0.8575 for lam = 1, 2 (or 1/2), 3.
  4. (Numeric) One ontology.  4000 trajectories of the state vector with its record and feedback, two bodies, lam = 1 and
     lam = 2: their average equals the master equation to 0.004 and 0.008 in every matrix element; every trajectory is a
     unit vector.
  5. (Exact) The owner of the noise (S5) and the cure of S4's negative.  In a trajectory the field is the mean field of the
     state plus white noise of covariance (2 lam G K)^-1 in the record.  Without the noise it is the Schroedinger-Newton
     field, which signals (S4).  With it the average is linear.  The noise of Rule D is the price of sourcing a classical
     field from a state vector, and its size is not free.

Sources: Tilloy's review arXiv 1903.01823 (its eq. 57 has the same two decoherence terms, Gamma / 8 and 1 / (2 Gamma)),
read through a summary; Wiseman and Milburn's Markovian feedback equation, from memory.  Neither was read in full.

Run:  python3 t18_eta.py    (`--tests-only` for the checks only)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import scipy.linalg as sl

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_reduction as RD     # noqa: E402

SZ, I2 = RD.SZ, RD.I2
Z = [np.kron(SZ, I2), np.kron(I2, SZ)]
I4 = np.eye(4)


def lindblad(c):
    """D[c] rho = c rho c^+ - (c^+ c rho + rho c^+ c) / 2 as a superoperator."""
    cd = c.conj().T
    return RD.sup(c, cd) - 0.5 * (RD.sup(cd @ c, I4) + RD.sup(I4, cd @ c))


def hybrid_generator(kappa, c, lam):
    """Measurement of Z_A with rate matrix Gamma_Z = 2 lam C, record fed back through F_A = -sum_B C_AB Z_B."""
    C = np.array([[kappa, c], [c, kappa]])
    GZ = 2 * lam * C
    S = np.real(sl.sqrtm(GZ / 4))                     # S^T S = Gamma_Z / 4;  channels c_k = sum_A S_kA Z_A
    Sinv2 = np.linalg.inv(2 * S)                      # dS = (2 S)^-1 dy
    FS = [-(C[a, 0] * Z[0] + C[a, 1] * Z[1]) for a in range(2)]
    L = np.zeros((16, 16), dtype=complex)
    for k in range(2):
        ck = S[k, 0] * Z[0] + S[k, 1] * Z[1]
        Fk = Sinv2[0, k] * FS[0] + Sinv2[1, k] * FS[1]
        L += lindblad(ck) + lindblad(Fk)
        L += -1j * (RD.sup(Fk @ ck, I4) + RD.sup(Fk, ck.conj().T) - RD.sup(ck, Fk) - RD.sup(I4, ck.conj().T @ Fk))
    return L


def rule_d_generator(kappa, c, eta):
    H = -c * Z[0] @ Z[1] - kappa * I4                  # the constant is the self term and does nothing
    return RD.liouvillian_D(H, [[eta * kappa, eta * c], [eta * c, eta * kappa]])


def eta_of(lam):
    return (lam + 1 / lam) / 2


def generator_difference(kappa=1.0, c=0.6):
    return {str(lam): float(np.abs(hybrid_generator(kappa, c, lam) - rule_d_generator(kappa, c, eta_of(lam))).max())
            for lam in (0.5, 1.0, 2.0, 3.0)}


def trajectories(kappa, c, lam, T=1.0, dt=1e-3, ntraj=4000, seed=4):
    """The state vector with its record: measure, then feed the record back.  Returns the average and the record's mean."""
    rng = np.random.default_rng(seed)
    C = np.array([[kappa, c], [c, kappa]])
    Cm = lam / 2 * C                                   # the innovation has covariance Cm dt
    chol = np.linalg.cholesky(Cm)
    Cm_inv = np.linalg.inv(Cm)
    zd = np.array([np.real(np.diag(Z[0])), np.real(np.diag(Z[1]))])       # (2, 4)
    psi0 = np.array([0.6, 0.3, -0.5, 0.55], dtype=complex)
    psi0 /= np.linalg.norm(psi0)
    psi = np.tile(psi0, (ntraj, 1))
    Ssum = np.zeros((ntraj, 2))
    for _ in range(int(round(T / dt))):
        z = (np.abs(psi) ** 2) @ zd.T
        dxi = rng.standard_normal((ntraj, 2)) @ chol.T * math.sqrt(dt)
        dev = zd[None, :, :] - z[:, :, None]
        Q = np.einsum("ab,tad,tbd->td", Cm, dev, dev)
        psi = psi * np.exp(np.einsum("ta,tad->td", dxi, dev) - Q * dt)
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
        dS = z * dt + 0.5 * dxi @ Cm_inv.T               # the record
        Ssum += dS
        phase = np.einsum("ta,ab,bd->td", dS, C, zd)     # -i F.dS with F_A = -sum_B C_AB Z_B
        psi = psi * np.exp(1j * phase)
    rho = np.einsum("ti,tj->ij", psi, psi.conj()) / ntraj
    return rho, psi0, float(np.abs(np.linalg.norm(psi, axis=1) - 1).max())


def trajectory_check(lam, kappa=1.0, c=0.6, T=1.0):
    rho, psi0, nerr = trajectories(kappa, c, lam, T)
    L = hybrid_generator(kappa, c, lam)
    ref = RD.evolve(L, np.outer(psi0, psi0.conj()), T)
    return {"lam": lam, "max_difference": float(np.abs(rho - ref).max()), "norm_error": nerr,
            "purity_of_average": float(np.real(np.trace(ref @ ref)))}


def report():
    return {"generator": generator_difference(), "eta": {str(l): eta_of(l) for l in (0.25, 0.5, 1.0, 2.0, 3.0)},
            "threshold": {str(l): eta_of(l) / math.sqrt(1 + eta_of(l) ** 2) for l in (1.0, 2.0, 3.0)},
            "trajectories": [trajectory_check(1.0), trajectory_check(2.0)]}


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_measurement_and_feedback_is_rule_d():
    assert max(rep()["generator"].values()) < 1e-12
    # with the wrong eta it is not
    assert np.abs(hybrid_generator(1.0, 0.6, 2.0) - rule_d_generator(1.0, 0.6, 1.0)).max() > 0.1


def test_eta_is_at_least_one():
    for lam in np.linspace(0.05, 20, 400):
        assert eta_of(lam) >= 1 - 1e-15
    assert eta_of(1.0) == 1.0 and abs(eta_of(2.0) - eta_of(0.5)) < 1e-15


def test_pair_potential_is_the_mean_of_the_feedback():
    # measurement alone has no Hamiltonian part; the feedback adds exactly -c Z_A Z_B
    L = hybrid_generator(1.0, 0.6, 1.0)
    anti = (L - L.conj()) / 2                          # for real diagonal operators the Hamiltonian part is the imaginary part
    H = -0.6 * Z[0] @ Z[1]
    ref = -1j * (RD.sup(H, I4) - RD.sup(I4, H))
    assert np.abs(anti - ref).max() < 1e-12


def test_trajectories_average_to_the_master_equation():
    for t in rep()["trajectories"]:
        assert t["max_difference"] < 0.04 and t["norm_error"] < 1e-9 and t["purity_of_average"] < 0.95


def run_tests():
    tests = [test_measurement_and_feedback_is_rule_d, test_eta_is_at_least_one, test_pair_potential_is_the_mean_of_the_feedback,
             test_trajectories_average_to_the_master_equation]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    for k, v in r.items():
        print(k, v)
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_eta.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
