#!/usr/bin/env python3
"""
toymodel_v18, stage S9: the entanglement threshold of S8, derived, and checked against the literature.

S8 found numerically that the sourced gravity of the toy entangles two two-state bodies if and only if the cosine m of
their dipole fields exceeds eta / sqrt(1 + eta^2).  Here that is proved in a more general form, and compared with what is
published on the Diosi-Penrose model.

Setting.  Two qubits,  H = -c Z_A Z_B,  and noise  -(1/2) sum C_AB [Z_A, [Z_B, rho]]  with  C = [[D, chi], [chi, D]]:
D is the local dephasing rate of each body and chi the cross-correlation of the two noises (|chi| <= D).  Start in |+ +>.

THEOREM (Exact; proof below, checked numerically).  The state is entangled at some time if and only if

                c^2 + chi^2 > D^2 .

    Proof.  Everything is diagonal in z, so rho_ss'(t) = (1/4) exp(-i (E_s - E_s') t - g_ss' t).  With a = exp(-2 D t),
    u = exp(-4 (D + chi) t), v = exp(-4 (D - chi) t), theta = 2 c t, the partial transpose splits into two 2 x 2 blocks.  The
    symmetric block is positive (its determinant is (1 + u)(1 + v) - 4 a^2 cos^2 theta >= (1 + a^2)^2 - 4 a^2 >= 0, using
    u v = a^4).  The antisymmetric block has a negative eigenvalue iff (1 - u)(1 - v) < 4 a^2 sin^2 theta.  Dividing by
    2 a^2 this reads

                cosh(4 D t) - cosh(4 chi t) < 1 - cos(4 c t).

    The left side is at least 8 (D^2 - chi^2) t^2 (every term of its series is >= 0) and the right side is at most 8 c^2 t^2.
    So if D^2 - chi^2 >= c^2 it never holds.  If D^2 - chi^2 < c^2 it holds for small t.  For two qubits a negative
    partial transpose is the same as entanglement (Peres, Horodecki).                                                  QED

Consequences.
  1. (Exact) S8: D = eta kappa, chi = eta c, c = m kappa gives m > eta / sqrt(1 + eta^2).  The cross-correlation of the
     noise helps: with chi = 0 the condition would be m > eta.
  2. (Exact) A classical channel in the sense of Kafri, Taylor and Milburn has local noise only, chi = 0, with D = |c|:
     it sits exactly on the boundary and never entangles.  Their abstract states the same for their model.
  3. (Exact) Entanglement has a finite life: the left side grows exponentially and the right side is bounded.  For
     m = 0.9, eta = 1 the state is entangled until kappa t = 0.676.  Trillo and Navascues report the same course for
     the Diosi-Penrose model (it grows, falls back to zero and stays there).
  4. (Numeric, 387 random cases) The partial transpose of the numerically integrated master equation is negative at some
     time exactly when c^2 + chi^2 > D^2.
  5. (Numeric) Agreement with Trillo and Navascues (arXiv 2411.02287), who treat two particles, each in two places, in
     the Diosi-Penrose model with Gaussian smearing sigma.  Their condition E_- < 0, for both of their geometries, is
     m > 1 / sqrt 2 in the notation here (algebra: their bracket is R / 2 - |M| / sqrt 2 with the smeared kernel).  Solving
     m = 1 / sqrt 2 with that kernel gives the critical distances 0.850872 sigma (in line, short arms) and
     2.210928 sigma (side by side, long arms); they give 0.850872 and 2.21093.  So eta = 1, the convention of S4, is the
     Diosi-Penrose model as they write it, and the threshold of S8 is their result, not a new one.
  6. (Reading) What the toy adds is the form: the condition is a cosine between two dipole fields against a number set by
     the ratio of noise to coupling, valid on any substrate.  On a lattice the smearing length is one site, which is why
     point masses on the cubic lattice never get there (S8: 0.334) and the Spectre's pairs do not either (0.091, 0.283).

Open (taken up in t18_eta.py, S10: eta = 1 is the least a classical field can have).  eta.  Tilloy's review (arXiv 1903.01823) gives the least-decoherence model of Tilloy and Diosi a total kernel twice
the Diosi-Penrose one of his eq. (50).  Whether eta = 1 here is that model or half of it was not settled from the
summaries read; the threshold would be 0.894 for eta = 2 and 0.447 for eta = 1/2.  The proof is for the state |+ +> and
no tunnelling; other product states and Gamma > 0 were only searched numerically (S8).

Run:  python3 t18_threshold.py    (`--tests-only` for the checks only)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import scipy.linalg as sl
from scipy.optimize import brentq
from scipy.special import erf

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_reduction as RD     # noqa: E402


def gap(t, c, D, chi):
    """cosh(4 D t) - cosh(4 chi t) - (1 - cos(4 c t)); entangled at time t iff negative."""
    return math.cosh(4 * D * t) - math.cosh(4 * chi * t) - (1 - math.cos(4 * c * t))


def negativity(rho):
    T = rho.reshape(2, 2, 2, 2).transpose(0, 3, 2, 1).reshape(4, 4)
    w = np.linalg.eigvalsh((T + T.conj().T) / 2)
    return float(-w[w < 0].sum())


def integrate(c, D, chi, T, n):
    H = RD.h_eff(2, 0.0, [[0, c], [c, 0]])
    L = RD.liouvillian_D(H, [[D, chi], [chi, D]])
    psi = np.ones(4, dtype=complex) / 2
    rho = np.outer(psi, psi.conj()).reshape(-1)
    U = sl.expm(L * T / n)
    out = []
    for k in range(1, n + 1):
        rho = U @ rho
        out.append((k * T / n, negativity(rho.reshape(4, 4))))
    return out


def random_cases(n=400, seed=1):
    rng = np.random.default_rng(seed)
    agree = both = 0
    worst_formula = 0.0
    for _ in range(n):
        D = rng.uniform(0.2, 2.0)
        chi = rng.uniform(-1, 1) * D
        c = rng.uniform(0.05, 2.5)
        margin = (c * c + chi * chi - D * D) / (D * D)
        if abs(margin) < 0.05:
            continue
        both += 1
        traj = integrate(c, D, chi, T=2.0 / max(D, c), n=200)
        ent = max(v for _, v in traj) > 1e-9
        agree += ent == (margin > 0)
        # the closed form against the numerical partial transpose, time by time
        for t, v in traj[::20]:
            worst_formula = max(worst_formula, float((gap(t, c, D, chi) < 0) != (v > 1e-12)))
    return {"cases": both, "agree": agree, "formula_mismatches": worst_formula}


def lifetime(m, eta=1.0):
    f = lambda t: gap(t, m, eta, eta * m)
    if m <= eta / math.sqrt(1 + eta * eta):
        return 0.0
    return brentq(f, 1e-6, 50.0)


# ---------------------------------------------------------------------------------------------
# the geometry of Trillo and Navascues: Gaussian smearing sigma, kernel f(z) = erf(z / 2 sigma) / z
# ---------------------------------------------------------------------------------------------
def K(z, sigma=1.0):
    z = abs(z)
    return 1 / (math.sqrt(math.pi) * sigma) if z < 1e-12 else erf(z / (2 * sigma)) / z


def cosine_in_line(d, L):
    """Bodies at (0, L) and (d + L, d + 2 L) on one line."""
    M = K(d) + K(d + 2 * L) - 2 * K(d + L)
    return abs(M) / (2 * (K(0) - K(L)))


def cosine_side_by_side(d, L):
    """Two parallel arms of length L at distance d."""
    M = 2 * (K(d) - K(math.hypot(L, d)))
    return M / (2 * (K(0) - K(L)))


def e_minus_in_line(d, L):
    return K(0) - K(L) - abs(K(d + 2 * L) + K(d) - 2 * K(d + L)) / math.sqrt(2)


def e_minus_side_by_side(d, L):
    return K(0) - K(L) - math.sqrt(2) * (K(d) - K(math.hypot(L, d)))


def critical_distances():
    """Solve m = 1 / sqrt 2 in the two limits of Trillo and Navascues: arms -> 0 in line, arms -> infinity side by side."""
    s = 1 / math.sqrt(2)
    h = 1e-3
    K2 = lambda z: (K(z + h) - 2 * K(z) + K(z - h)) / h ** 2
    K2_0 = -1 / (6 * math.sqrt(math.pi))                       # K''(0) for sigma = 1, from the series of erf
    d1 = brentq(lambda d: abs(K2(d)) / abs(K2_0) - s, 0.2, 2.0)    # M -> K''(d) L^2,  R -> -K''(0) L^2
    d2 = brentq(lambda d: K(d) / K(0) - s, 0.5, 5.0)               # M -> 2 K(d),      R -> 2 K(0)
    finite = brentq(lambda d: cosine_in_line(d, 0.001) - s, 0.2, 2.0)
    rng = np.random.default_rng(0)
    same = 0
    n = 2000
    for _ in range(n):
        d, L = rng.uniform(0.05, 6), rng.uniform(0.05, 8)
        same += int((e_minus_in_line(d, L) < 0) == (cosine_in_line(d, L) > s))
        same += int((e_minus_side_by_side(d, L) < 0) == (cosine_side_by_side(d, L) > s))
    return {"in_line_short_arms": d1, "published_in_line": 0.850872, "in_line_arm_0.001": finite, "side_by_side_long_arms": d2,
            "published_side_by_side": 2.21093, "criteria_agree": same, "of": 2 * n}


def report():
    return {"random": random_cases(), "thresholds": {str(e): e / math.sqrt(1 + e * e) for e in (0.5, 1.0, 2.0)},
            "ktm_boundary": max(v for _, v in integrate(1.0, 1.0, 0.0, 6.0, 600)),
            "ktm_just_inside": max(v for _, v in integrate(1.05, 1.0, 0.0, 6.0, 600)),
            "lifetime_m0.9": lifetime(0.9), "literature": critical_distances()}


# ---------------------------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------------------------
_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_the_inequality_behind_the_theorem():
    rng = np.random.default_rng(3)
    for _ in range(20000):
        D = rng.uniform(0.01, 3)
        chi = rng.uniform(-1, 1) * D
        c = rng.uniform(0, 1) * math.sqrt(D * D - chi * chi)            # c^2 + chi^2 <= D^2
        t = rng.uniform(0, 3)
        assert gap(t, c, D, chi) >= -1e-12
    for _ in range(2000):
        D = rng.uniform(0.01, 3)
        chi = rng.uniform(-1, 1) * D
        c = math.sqrt(D * D - chi * chi) * rng.uniform(1.01, 3)
        assert gap(1e-3 / max(D, c), c, D, chi) < 0


def test_theorem_against_the_integrated_master_equation():
    r = rep()["random"]
    assert r["cases"] > 300 and r["agree"] == r["cases"] and r["formula_mismatches"] == 0


def test_classical_channel_sits_on_the_boundary():
    assert rep()["ktm_boundary"] < 1e-12 and rep()["ktm_just_inside"] > 1e-6


def test_entanglement_has_a_finite_life():
    t = rep()["lifetime_m0.9"]
    assert 0.1 < t < 5 and gap(0.9 * t, 0.9, 1.0, 0.9) < 0 < gap(1.1 * t, 0.9, 1.0, 0.9)
    assert max(v for tt, v in integrate(0.9, 1.0, 0.9, 3 * t, 300) if tt > 1.05 * t) < 1e-12


def test_published_critical_distances_are_reproduced():
    l = rep()["literature"]
    assert abs(l["in_line_short_arms"] - l["published_in_line"]) < 5e-6
    assert abs(l["side_by_side_long_arms"] - l["published_side_by_side"]) < 5e-6
    assert l["criteria_agree"] == l["of"]


def run_tests():
    tests = [test_the_inequality_behind_the_theorem, test_theorem_against_the_integrated_master_equation,
             test_classical_channel_sits_on_the_boundary, test_entanglement_has_a_finite_life,
             test_published_critical_distances_are_reproduced]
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
        with open(os.path.join(HERE, "results_threshold.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
