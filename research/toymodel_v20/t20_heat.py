#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (first test): do the free bits of a region respond to energy, and with what temperature.

S6 (t20_area.py): the formed end has an area law.  Jacobson's argument needs more: heat crossing a boundary must
change the boundary's entropy, dS = dQ / T, with a temperature tied to acceleration.  The weakest form that can be
tested on a lattice: for a region A of a ground state write rho_A = exp(-K_A) / Z.  Then for any small change of
the state, dS(A) = d<K_A> (the first law of entanglement).  The questions are what K_A is, and whether it is a
local energy with a local temperature.

Kill condition (set before the run): S7 stops here if, in the formed states of this toymodel, S(A) does not
respond at first order to energy put in at the boundary of A.

Definitions.  Stabilizer Hamiltonian: H = - sum of the fixed operators; its eigenstates are the sign patterns.
Ising chain: H = - sum_j s^x_j s^x_j+1 - h sum_j s^z_j, open, N sites; agreement of neighbours (the first term)
against a single-site term that does not commute with it.  h > 1 here (one ground state).  A is the right half.
The local-energy form of K_A, with distance measured from the cut:
        K(c) = c * [ sum_j (j - m + 1/2) (- h s^z_j) + sum_j (j - m + 1) (- s^x_j s^x_j+1) ] ,   j >= m ,
that is, K = sum_x beta(x) h_x with beta(x) = c x: a temperature T(x) = 1 / (c x).

Exact statements
  E1  (Negative)  In a stabilizer state rho_A is flat: all its nonzero eigenvalues are equal, K_A is a constant on
      its support, and S(A) is the same in every eigenstate of H.  The free bits of a region do not respond to
      energy at all.  There is no temperature in the stabilizer world: the kill condition is met there.
  E2  dS(A) = d<K_A> to first order, for any state and any region (it is the definition of K_A).

Results
  1. (Exact numerics) E1: cluster chain of 10 qubits, A the right 5.  Ground state and the eigenstates with 1, 2,
     3 flipped signs (energies -10, -8, -6, -4): S(A) = 1 bit in all, and the two nonzero eigenvalues of rho_A
     are 1/2 and 1/2 in all.
  2. (Numeric) Ising chain, N = 240, A the right 120 sites.  The local-energy form reproduces the state of A:
            h                              1.05      1.25      1.5       2         3
            S(A), bits                     0.577     0.330     0.221     0.128     0.062
            fitted c h                     3.2187    3.5015    3.8085    4.3130    5.0573
            2 K'(1/h)                      3.2187    3.5015    3.8085    4.3130    5.0573
            largest error of a correlation 6e-7      3e-7      4e-7      4e-7      4e-7
     (errors over the 60 sites next to the cut; the one-parameter fit of c has a resolution of 1e-5).  The fitted
     c h equals 2 K'(1/h), K' the complete elliptic integral of the complementary modulus, to 1e-5 (a value found
     here; the reference below gives the levels and not this constant).  It tends to pi at h = 1, which is 2 pi / v for the speed v = 2 of the excitations
     of H / h.  At the far end of A, the open end of the chain, the form is off by 4e-4 to 1e-5 (about 1 / distance).
  3. (Numeric) The first law with that K, h = 1.25, the field raised by d on the 4 sites of A next to the cut:
            d                   0.004        0.002        0.001
            dS (bits)           -0.001209    -0.000606    -0.000303
            d<K> (bits)         -0.001135    -0.000587    -0.000298
            d<K> - dS           7.4e-5       1.9e-5       4.6e-6
     The difference is positive (it is the relative entropy of the new state to the old) and falls by 4 when d
     halves: second order.
  4. (Numeric) The levels of K_A for one excitation, N = 240, in units of pi K'(k) / K(k), k = 1/h:
            h = 1.25, 1.5:  1.00000  3.00000  5.00000  7.00000        h = 2:  1, 3, 5, 6.99982        h = 3:  1, 3, 5.00001
     These are the levels (2j+1) pi K'/K of the corner transfer matrix of the two-dimensional Ising model (Peschel,
     Kaulke and Legeza 1999, their equations 11 to 15, read 2026-12-28), whose logarithm has linearly rising
     coefficients as K(c) has.

Reading.  In the stabilizer world, where everything so far was computed, a region's free bits are blind to
energy and S7 is killed.  One step outside it (agreement against a term that does not commute, unequal weights)
the region's state is a local energy at a temperature that falls as one over the distance from the boundary,
T(x) = 1 / (c x), and the free bits respond to energy at first order.  Towards h = 1 this is the Unruh form,
T = v / (2 pi x), with the excitation speed in place of the speed of light.  This is known lattice physics, reproduced here because it is
what the proposal needs next; it is not yet gravity.  Missing still: a boundary that moves in response to the
energy (an area that changes), and a coefficient that does not depend on the lattice.

Run:  python3 t20_heat.py    (`--tests-only` for the checks only; a few seconds)
"""
import itertools
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LN2 = math.log(2)


# ---------------------------------------------------------------------------------------------- E1 stabilizer
def cluster_spectrum(n=10):
    I2 = np.eye(2)
    X = np.array([[0, 1], [1, 0]], dtype=float)
    Z = np.diag([1.0, -1.0])

    def op(ps):
        m = np.array([[1.0]])
        for k in range(n):
            m = np.kron(m, ps.get(k, I2))
        return m

    gens = []
    for j in range(n):
        ps = {j: X}
        if j > 0:
            ps[j - 1] = Z
        if j < n - 1:
            ps[j + 1] = Z
        gens.append(op(ps))
    out = []
    for flips in ((), (2,), (2, 6), (1, 4, 7)):
        P = np.eye(2 ** n)
        for j, g in enumerate(gens):
            P = P @ (np.eye(2 ** n) + (-1 if j in flips else 1) * g) / 2
        rho = P / np.trace(P)
        energy = -sum(float(np.trace(rho @ g)) for g in gens)
        d = 2 ** (n // 2)
        rA = np.trace(rho.reshape(d, d, d, d), axis1=0, axis2=2)       # right half
        ev = np.linalg.eigvalsh(rA)
        nz = ev[ev > 1e-12]
        out.append({"flipped": len(flips), "energy": round(energy, 9), "S": float(-np.sum(nz * np.log2(nz))),
                    "nonzero_eigenvalues": [round(float(x), 12) for x in nz]})
    return out


# ---------------------------------------------------------------------------------------------- Ising chain
def ising_A(N, h):
    """H = (i/4) sum A_ab g_a g_b in Majorana operators; h may be an array of N site fields."""
    hs = np.broadcast_to(np.asarray(h, dtype=float), (N,))
    A = np.zeros((2 * N, 2 * N))
    for j in range(N):
        A[2 * j, 2 * j + 1] = 2 * hs[j]
        if j < N - 1:
            A[2 * j + 1, 2 * j + 2] = 2.0
    return A - A.T


def gaussian(W, beta=None):
    """Covariance G_ab = (i/2) <[g_a, g_b]> of exp(-(i/4) g W g) / Z, or of the ground state if beta is None."""
    e, U = np.linalg.eigh(1j * W)
    f = np.sign(e) if beta is None else np.tanh(beta * e / 2)
    return np.real(1j * (U * f) @ U.conj().T)


def entropy_bits(G):
    nu = np.linalg.eigvalsh(1j * G)
    nu = np.clip(nu[nu > 0], 0, 1)
    p = (1 + nu) / 2
    q = 1 - p
    s = np.zeros_like(p)
    for x in (p, q):
        m = x > 1e-300
        s[m] -= x[m] * np.log2(x[m])
    return float(s.sum())


def bw_matrix(N, m, h):
    """The local-energy form K(1) restricted to sites m .. N-1, as a Majorana matrix (coefficient c = 1)."""
    n = N - m
    W = np.zeros((2 * n, 2 * n))
    for j in range(n):
        W[2 * j, 2 * j + 1] = 2 * h * (j + 0.5)
        if j < n - 1:
            W[2 * j + 1, 2 * j + 2] = 2.0 * (j + 1)
    return W - W.T


def ellipk(k):
    a, b = 1.0, math.sqrt(1 - k * k)
    for _ in range(40):
        a, b = (a + b) / 2, math.sqrt(a * b)
    return math.pi / (2 * a)


def fit_c(N, h):
    m = N // 2
    G = gaussian(ising_A(N, h))[2 * m:, 2 * m:]
    W1 = bw_matrix(N, m, h)
    e, U = np.linalg.eigh(1j * W1)

    win = 2 * ((N - m) // 2)                                       # compared on the half of A next to the cut; see the note below

    def diff(c):
        return np.abs(np.real(1j * (U * np.tanh(c * e / 2)) @ U.conj().T) - G)

    def err(c):
        return float(diff(c)[:win, :win].max())

    lo, hi = 1.0, 8.0
    for _ in range(4):                                             # a scan refined four times
        cs = np.linspace(lo, hi, 41)
        es = [err(c) for c in cs]
        k = int(np.argmin(es))
        lo, hi = cs[max(k - 1, 0)], cs[min(k + 1, 40)]
    c = float(cs[k])
    # At the far end of A, which is the open end of the chain, K(c) and the state differ by about 1 / (4 x): there the
    # form describes a chain that ends differently.  It does not affect the half next to the cut.
    return {"h": h, "S": entropy_bits(G), "c": c, "error": es[k], "error_far_end": float(diff(c).max()),
            "two_K_prime_over_h": 2 * ellipk(math.sqrt(1 - 1 / h ** 2)) / h}


def first_law(N=240, h=1.25, sites=4, ds=(0.004, 0.002, 0.001)):
    m = N // 2
    c = fit_c(N, h)["c"]
    W = c * bw_matrix(N, m, h)
    G0 = gaussian(ising_A(N, h))[2 * m:, 2 * m:]
    S0 = entropy_bits(G0)
    rows = []
    for d in ds:
        hs = np.full(N, h)
        hs[m:m + sites] += d
        G = gaussian(ising_A(N, hs))[2 * m:, 2 * m:]
        dK = 0.25 * float(np.sum(W * (G - G0))) / LN2               # <K> = (1/4) sum W_ab G_ab + const, in bits
        rows.append({"d": d, "dS": entropy_bits(G) - S0, "dK": dK})
    for r in rows:
        r["difference"] = r["dK"] - r["dS"]                        # the relative entropy of the new state to the old: >= 0
    return rows


def levels(N, h, count=4):
    """The lowest single-particle levels of K_A = -ln rho_A (A the right half), in units of pi K'(k) / K(k), k = 1/h."""
    G = gaussian(ising_A(N, h))[N:, N:]
    nu = np.sort(np.abs(np.linalg.eigvalsh(1j * G)))[::2]
    nu = nu[nu < 1 - 1e-12]
    e = np.sort(np.log((1 + nu) / (1 - nu)))[:count]
    unit = math.pi * ellipk(math.sqrt(1 - 1 / h ** 2)) / ellipk(1 / h)
    return {"h": h, "unit": unit, "levels_over_unit": [float(x) for x in e / unit]}


# ---------------------------------------------------------------------------------------------- report
def report(N=240):
    r = {"cluster": cluster_spectrum(), "ising": [fit_c(N, h) for h in (1.05, 1.25, 1.5, 2.0, 3.0)],
         "first_law": first_law(N), "levels": [levels(N, h, 3 if h > 2.5 else 4) for h in (1.25, 1.5, 2.0, 3.0)]}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_stabilizer_regions_are_blind_to_energy():
    c = rep()["cluster"]
    assert [x["energy"] for x in c] == [-10, -8, -6, -4]
    assert all(abs(x["S"] - 1) < 1e-9 and x["nonzero_eigenvalues"] == [0.5, 0.5] for x in c)


def test_the_region_is_a_local_energy_at_a_temperature_one_over_distance():
    for x in rep()["ising"]:
        assert x["error"] < 1e-6
        assert abs(x["c"] - x["two_K_prime_over_h"]) < 2e-3 * x["c"]
    ch = [x["c"] * x["h"] for x in rep()["ising"]]
    assert all(ch[i] < ch[i + 1] for i in range(4)) and math.pi < ch[0] < 3.3


def test_first_law():
    f = rep()["first_law"]
    assert all(0 < x["difference"] < 0.08 * abs(x["dS"]) for x in f)
    assert 3 < f[0]["difference"] / f[1]["difference"] < 5 and 3 < f[1]["difference"] / f[2]["difference"] < 5


def test_the_levels_are_those_of_the_corner_transfer_matrix():
    for x in rep()["levels"]:
        assert all(abs(v - (2 * j + 1)) < 2e-3 for j, v in enumerate(x["levels_over_unit"]))


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_heat.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
