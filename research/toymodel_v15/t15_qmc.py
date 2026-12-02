#!/usr/bin/env python3
"""toymodel_v15, S2f: the Ising model of the register beyond 20 bits, by Monte Carlo.

H = -sum_<pq> Z_p Z_q - h sum_p X_p on a triangulated sphere (the register graph; h = g / 2, Gamma = 1).
Exact diagonalisation stops near 20 bits (S2e).  Here the ground state is sampled through the Suzuki-Trotter
mapping to a classical Ising model on (register) x (imaginary time), with Swendsen-Wang cluster updates:

    couplings  K_space = dt  on the links of every time slice,   K_time = -(1/2) ln tanh(dt h)  between slices,
    beta = M dt, periodic in time.

Measured: the second and fourth moments of the magnetisation m of a time slice, and the Binder ratio
U = 1 - <m^4> / (3 <m^2>^2), which tends to 2/3 where the spins order and to 0 where they do not.  The h at
which the curves of two sizes cross is the usual estimate of the transition.

Checked against exact diagonalisation at 12 and 20 bits.  Definitions: dt = 0.05, beta = 8 (the result at
12 bits is compared with the exact ground state to see what these cost).

    python3 t15_qmc.py [--tests-only]
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sla
from scipy.sparse.csgraph import connected_components

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v13"))
import t13_square_sphere as SQ  # noqa: E402


def edges_of(tri):
    return sorted({tuple(sorted((t[i], t[(i + 1) % 3]))) for t in tri for i in range(3)})


def exact_moments(nv, E, h):
    """<m^2>, <m^4> of the magnetisation per spin in the ground state (even sector; spin 0 up labels the pair of configurations)"""
    dim = 2 ** (nv - 1)
    idx = np.arange(dim)
    spin = lambda p: np.ones(dim) if p == 0 else 1.0 - 2 * ((idx >> (p - 1)) & 1)
    zz = np.zeros(dim)
    mag = np.zeros(dim)
    for p in range(nv):
        mag += spin(p)
    for a, b in E:
        zz += spin(a) * spin(b)
    masks = [dim - 1] + [1 << (p - 1) for p in range(1, nv)]

    def mv(v):
        out = -zz * v
        for m in masks:
            out -= h * v[idx ^ m]
        return out
    if dim <= 2048:
        w, v = np.linalg.eigh(np.array([mv(e) for e in np.eye(dim)]))
        psi = v[:, 0]
    else:
        w, v = sla.eigsh(sla.LinearOperator((dim, dim), matvec=mv, dtype=float), k=1, which="SA", tol=1e-10)
        psi = v[:, 0]
    pr = psi ** 2
    m = mag / nv
    return float(pr @ m ** 2), float(pr @ m ** 4)


def binder(m2, m4):
    return 1 - m4 / (3 * m2 ** 2)


class Trotter:
    def __init__(self, nv, E, h, dt=0.05, beta=8.0, seed=0):
        self.nv, self.M = nv, int(round(beta / dt))
        self.rng = np.random.default_rng(seed)
        self.s = np.ones((self.M, nv), dtype=np.int8)
        E = np.array(E)
        t = np.arange(self.M)[:, None]
        self.sa = (t * nv + E[:, 0][None, :]).ravel()                  # space bonds
        self.sb = (t * nv + E[:, 1][None, :]).ravel()
        i = np.arange(nv)[None, :]
        self.ta = (t * nv + i).ravel()                                  # time bonds
        self.tb = (((t + 1) % self.M) * nv + i).ravel()
        self.ps = 1 - math.exp(-2 * dt)
        self.pt = 1 - math.exp(-2 * (-0.5 * math.log(math.tanh(dt * h))))
        self.n = self.M * nv

    def sweep(self):
        s = self.s.ravel()
        ks = (s[self.sa] == s[self.sb]) & (self.rng.random(len(self.sa)) < self.ps)
        kt = (s[self.ta] == s[self.tb]) & (self.rng.random(len(self.ta)) < self.pt)
        a = np.concatenate([self.sa[ks], self.ta[kt]])
        b = np.concatenate([self.sb[ks], self.tb[kt]])
        g = sp.coo_matrix((np.ones(len(a), dtype=np.int8), (a, b)), shape=(self.n, self.n))
        nc, lab = connected_components(g, directed=False)
        flip = self.rng.integers(0, 2, nc).astype(np.int8) * 2 - 1
        self.s = (s * flip[lab]).reshape(self.M, self.nv)

    def run(self, burn, sweeps, bins=10):
        for _ in range(burn):
            self.sweep()
        m2, m4 = [], []
        for _ in range(sweeps):
            self.sweep()
            m = self.s.mean(1)
            m2.append(float(np.mean(m ** 2)))
            m4.append(float(np.mean(m ** 4)))
        m2, m4 = np.array(m2), np.array(m4)
        U = binder(m2.mean(), m4.mean())
        k = len(m2) // bins
        Ub = [binder(np.delete(m2, slice(i * k, (i + 1) * k)).mean(), np.delete(m4, slice(i * k, (i + 1) * k)).mean()) for i in range(bins)]
        err = math.sqrt((bins - 1) / bins * np.sum((np.array(Ub) - np.mean(Ub)) ** 2))             # jackknife over blocks
        return float(m2.mean()), float(m4.mean()), float(U), float(err)


def crossing(hs, U1, U2):
    """the h at which two Binder curves cross (the first sign change of their difference, linear interpolation)"""
    d = np.array(U2) - np.array(U1)
    for i in range(len(hs) - 1):
        if d[i] > 0 >= d[i + 1]:
            return float(hs[i] + (hs[i + 1] - hs[i]) * d[i] / (d[i] - d[i + 1]))
    return None


# ---------------------------------------------------------------------------------------------
def test_exact_moments_limits():
    S = SQ.Surface("icosahedron", 1, 0)
    E = edges_of(S.tri)
    m2, m4 = exact_moments(12, E, 1e-6)
    assert abs(m2 - 1) < 1e-6 and abs(binder(m2, m4) - 2 / 3) < 1e-6        # all spins aligned
    m2, m4 = exact_moments(12, E, 1e4)
    assert abs(m2 - 1 / 12) < 1e-3                                           # independent spins: <m^2> = 1 / N


def test_monte_carlo_against_exact_at_12_bits():
    S = SQ.Surface("icosahedron", 1, 0)
    E = edges_of(S.tri)
    for h in (2.0, 4.0):
        m2, m4 = exact_moments(12, E, h)
        q2, q4, U, err = Trotter(12, E, h, seed=1).run(200, 3000)
        assert abs(q2 - m2) < 0.02 and abs(U - binder(m2, m4)) < max(5 * err, 0.02), (h, m2, q2, binder(m2, m4), U, err)


def test_crossing():
    hs = [1.0, 2.0, 3.0]
    assert abs(crossing(hs, [0.6, 0.4, 0.2], [0.65, 0.4, 0.1]) - 2.0) < 1e-9


def run_tests():
    tests = [v for n, v in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    hs = [round(x, 2) for x in np.arange(3.0, 6.01, 0.2)]
    out = {"h": hs, "dt": 0.05, "beta": 8.0, "sizes": []}
    for name, a, b, method in (("icosahedron", 1, 0, "exact"), ("tetrahedron", 3, 0, "exact"), ("icosahedron", 1, 0, "monte carlo"), ("tetrahedron", 3, 0, "monte carlo"),
                               ("icosahedron", 2, 0, "monte carlo"), ("icosahedron", 3, 0, "monte carlo"), ("icosahedron", 4, 0, "monte carlo")):
        S = SQ.Surface(name, a, b)
        E = edges_of(S.tri)
        row = {"register": f"{name} ({a},{b})", "bits": S.nv, "method": method, "m2": [], "U": [], "U_error": []}
        for i, h in enumerate(hs):
            if method == "exact":
                m2, m4 = exact_moments(S.nv, E, h)
                row["m2"].append(m2)
                row["U"].append(binder(m2, m4))
                row["U_error"].append(0.0)
            else:
                m2, m4, U, err = Trotter(S.nv, E, h, seed=1000 * S.nv + i).run(300, 1500)
                row["m2"].append(m2)
                row["U"].append(U)
                row["U_error"].append(err)
        out["sizes"].append(row)
        print(f"{row['register']}, {S.nv} bits, {method}: U = {[round(x, 3) for x in row['U']]}" + ("" if method == "exact" else f"; largest error {max(row['U_error']):.3f}"), flush=True)
    by = {(r["bits"], r["method"]): r for r in out["sizes"]}
    out["monte_carlo_minus_exact"] = {str(n): float(np.max(np.abs(np.array(by[(n, 'monte carlo')]["U"]) - np.array(by[(n, 'exact')]["U"])))) for n in (12, 20)}
    print("largest difference of U between Monte Carlo and exact:", out["monte_carlo_minus_exact"])
    chain = [by[(12, "exact")], by[(42, "monte carlo")], by[(92, "monte carlo")], by[(162, "monte carlo")]]
    out["crossings"] = []
    for r1, r2 in zip(chain[:-1], chain[1:]):
        c = crossing(hs, r1["U"], r2["U"])
        out["crossings"].append({"sizes": [r1["bits"], r2["bits"]], "h": c, "g_over_Gamma": None if c is None else 2 * c})
        print(f"Binder curves of {r1['bits']} and {r2['bits']} bits cross at h = {c}")
    json.dump(out, open(os.path.join(HERE, "results_qmc.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
