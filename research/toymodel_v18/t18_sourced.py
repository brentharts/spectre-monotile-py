#!/usr/bin/env python3
"""
toymodel_v18, stage S8: the field that masses source.  One kernel for attraction, for reduction, and for v1's density.

Until here the clock field was given (S1, S2) or only its noise was used (S4, S5).  v1 puts its density in by hand.  Here
the clock is sourced (Definition): on a substrate with Laplacian L and kernel K = L^+,

        N = 1 + phi,      phi = -G K rho          (rho the masses; phi is lowest at a mass, so clocks there are slow).

The interaction energy of two bodies is then U = -G rho_A K rho_B, and the reduction of S4 uses the same kernel and the
same G: C = G rho K rho for the differences.  For two two-state bodies A, B with dipoles d_A, d_B (the difference of their
two mass distributions, halved):

        H = -sum_{A<B} C_AB Z_A Z_B  - Gamma sum X,          reduction  -(eta / 2) sum_AB C_AB [Z_A, [Z_B, rho]],
        C_AB = G d_A K d_B,     C_AA = kappa,     m = C_AB / sqrt(C_AA C_BB)  (the cosine of the two dipole fields).

eta = 1 is S4's convention (coherence decays at E_Delta / 2).

PART A.  Attraction.
  A1 (Numeric) A massive probe (S1 B2, M = 4) on a chain with one source falls to the source, passes it and comes back:
      a bound orbit.  Released at rest 200 sites away with gamma = 4 t^2 (G m / 2) = 1e-4, it crosses the source at 2035
      (Newton: 2000), turns at -191 and is back at 168 after 8080 (Newton: 8000).  The sign comes from two things only:
      the source lowers the clock (Definition) and a mass falls to slow clocks (S1).  The agreement needs the momentum to
      stay small against the lattice (a heavier, faster probe is late: 16% at M = 8, gamma = 5e-4).
  A2 (Exact, by the definitions) For pair qubits the same kernel gives v6's Ising coupling: K_AB = C_AB = G q^2 M_AB.  v6
      fixed K_0 = 1 by hand; here it is G times a number of the tile graph, at most 0.09 of the pair's own kappa (S3).

PART B.  Can this gravity entangle two bodies before it reduces them?
  B1 (Numeric) Two bodies from a product state, Gamma = 0.  Entanglement (negativity) appears at some time if and only if
      the cosine m exceeds m* = 0.4472, 0.7071, 0.8945 for eta = 0.5, 1, 2.  These are eta / sqrt(1 + eta^2) to 1e-4
      (proved in t18_threshold.py, S9, where it turns out to be a published result): for eta = 1, m* = 1 / sqrt 2.  The answer does not depend on G: both the coupling and the
      reduction are proportional to it.  With tunnelling (Gamma up to 2 kappa) and from 300 random product states,
      nothing is entangled at m = 0.65.
  B2 (Numeric) The tile does not reach it.  Largest |m| between two flat pairs: 0.091 (S3).  Between any two disjoint
      pairs of neighbouring tiles of the level-3 patch (364 interior dipoles): 0.283; for two that share a tile, 0.581.
      So on the Spectre's tile graph this gravity reduces before it entangles, at every G.
  B3 (Numeric) Size helps in the plane and not in space.  Two parallel side-by-side dipoles of length l on the
      triangular lattice have m = 0.154, 0.474, 0.623, 0.693, 0.707, 0.734, 0.766 at l = 1, 5, 20, 60, 80, 150, 400: the
      threshold is reached at about 80 sites.  On the cubic lattice m rises to 0.334 and stays there (the limit is
      K(1) / K(0)): a point mass of the lattice is too concentrated, at any separation of its two places.

PART C.  v1's density, sourced.
  C1 (Numeric) On the cubic grid the density of v1 is rho = 1 / N = 1 + G m / (4 pi r): differences of the kernel are 1.07,
      1.03, 1.01 of the differences of 1 / (4 pi r) for r = (3, 6), (4, 8), (6, 12).  v1 put in a Lorentzian in the index
      of the timeline.  On the plane the field of a source grows as a logarithm and there is no far region where N = 1.
  C2 (Numeric) v1's grid rule (a node copies its spatial neighbour at the rate 1 / rho, S1) delays a signal that passes a
      mass at distance b by the sum of (rho - 1) along its path.  On the cubic grid the difference between two paths is
      (G m / 2 pi) ln(b_2 / b_1) to 3% (b from 2 to 12, path of 81 sites): the logarithm of the Shapiro delay.  It is the
      clock half only (v3: a clock alone gives half the bending).

Run:  python3 t18_sourced.py    (`--tests-only` for the checks only; about 15 s)
"""
from __future__ import annotations

import itertools
import json
import math
import os
import sys

import numpy as np
import scipy.linalg as sl

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_equivalence as EQ     # noqa: E402
import t18_reduction as RD       # noqa: E402
import t18_timelines as TL       # noqa: E402

PE = RD.PE


# ---------------------------------------------------------------------------------------------
# PART A
# ---------------------------------------------------------------------------------------------
def orbit(L=800, M=4.0, g=2.5e-5, x0=200.0, sigma=40.0, T=8400.0, steps=420):
    """Probe released at rest x0 to the right of a source at 0 on a chain: phi = g (|x| - x0), N = 1 + phi."""
    H, x = EQ.dirac_chain(lambda y: 1 + g * (np.abs(y) - x0), L, M)
    ev = EQ.Evolver(H)
    psi0 = ev.positive(EQ.dirac_packet(x, x0, 0.0, sigma, M))
    ts = np.linspace(0, T, steps + 1)
    xs = []
    for t in ts:
        p = np.abs(ev.at(psi0, t)) ** 2
        xs.append(float(((p[0::2] + p[1::2]) * x).sum()))
    xs = np.array(xs)
    gam = 4 * g                                   # 4 t^2 N N' with t = 1, N = 1 at the start
    k = int(np.argmin(xs))
    j = k + int(np.argmax(xs[k:]))                # the return: the first maximum after the far turning point
    c = int(np.argmax(xs < 0))                    # first crossing of the source, by linear interpolation
    t_cross = float(ts[c - 1] + (ts[c] - ts[c - 1]) * xs[c - 1] / (xs[c - 1] - xs[c]))
    return {"gamma": gam, "newton_crossing": math.sqrt(2 * x0 / gam), "newton_period": 4 * math.sqrt(2 * x0 / gam), "crossing_time": t_cross, "far_turn": float(xs[k]),
            "time_far_turn": float(ts[k]), "return_time": float(ts[j]), "return_position": float(xs[j]), "start": float(xs[0])}


# ---------------------------------------------------------------------------------------------
# PART B
# ---------------------------------------------------------------------------------------------
def negativity(rho):
    T = rho.reshape(2, 2, 2, 2).transpose(0, 3, 2, 1).reshape(4, 4)
    w = np.linalg.eigvalsh((T + T.conj().T) / 2)
    return float(-w[w < 0].sum())


def max_negativity(m, eta=1.0, Gam=0.0, psi0=None, T=4.0, n=400):
    c = m                                             # kappa = 1
    H = RD.h_eff(2, Gam, [[0, c], [c, 0]])
    L = RD.liouvillian_D(H, [[eta, eta * c], [eta * c, eta]])
    if psi0 is None:
        psi0 = np.ones(4, dtype=complex) / 2
    rho = np.outer(psi0, psi0.conj()).reshape(-1)
    U = sl.expm(L * T / n)
    best = 0.0
    for _ in range(n):
        rho = U @ rho
        best = max(best, negativity(rho.reshape(4, 4)))
    return best


def threshold(eta=1.0):
    lo, hi = 0.0, 1.0
    for _ in range(22):
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if max_negativity(mid, eta) > 1e-10 else (mid, hi)
    return (lo + hi) / 2


def below_threshold_search(m=0.65, tries=300, seed=0):
    rng = np.random.default_rng(seed)
    best = max(max_negativity(m, Gam=g) for g in (0.25, 0.5, 1.0, 2.0))
    for _ in range(tries):
        a = rng.standard_normal(2) + 1j * rng.standard_normal(2)
        b = rng.standard_normal(2) + 1j * rng.standard_normal(2)
        p = np.kron(a / np.linalg.norm(a), b / np.linalg.norm(b))
        best = max(best, max_negativity(m, Gam=rng.uniform(0, 2), psi0=p, T=3.0, n=120))
    return best


def tile_cosines(level=3, depth_min=6.0):
    s = PE.substrate(level)
    n = s["n"]
    W = s["W"].toarray()
    Lap = np.diag(W.sum(axis=1)) - W
    Kp = np.linalg.inv(Lap + np.ones((n, n)) / n) - np.ones((n, n)) / n
    deg = W.sum(axis=1)
    rim = s["C"][deg < 14]
    depth = np.array([np.linalg.norm(rim - c, axis=1).min() for c in s["C"]])
    ii, jj = np.nonzero(np.triu(W, 1))
    keep = (depth[ii] >= depth_min) & (depth[jj] >= depth_min)
    ii, jj = ii[keep], jj[keep]
    D = Kp[ii] - Kp[jj]                                   # rows: potentials of the dipoles
    Gm = D[:, ii] - D[:, jj]                              # Gram matrix d_A K d_B
    r = np.sqrt(np.diag(Gm))
    cos = Gm / np.outer(r, r)
    disjoint = (ii[:, None] != ii[None, :]) & (ii[:, None] != jj[None, :]) & (jj[:, None] != ii[None, :]) & (jj[:, None] != jj[None, :])
    return {"dipoles": int(len(ii)), "max_abs_cos_disjoint": float(np.abs(cos[disjoint]).max()),
            "max_abs_cos_sharing_a_tile": float(np.abs(cos[~disjoint & ~np.eye(len(ii), dtype=bool)]).max())}


def parallel_cosine_tri(l):
    """Dipoles (0,0)-(l,0) and (0,1)-(l,1) on the triangular lattice."""
    Rf = lambda d: TL.R(d)
    M = 0.5 * (Rf((l, 1)) + Rf((-l, 1)) - 2 * Rf((0, 1)))
    return M / Rf((l, 0))


_K3 = {}


def cubic_kernel(n=96):
    if n not in _K3:
        k = 2 * np.pi * np.fft.fftfreq(n)
        k1, k2, k3 = np.meshgrid(k, k, k, indexing="ij")
        lam = 6 - 2 * np.cos(k1) - 2 * np.cos(k2) - 2 * np.cos(k3)
        lam[0, 0, 0] = 1.0
        inv = 1.0 / lam
        inv[0, 0, 0] = 0.0
        _K3[n] = np.real(np.fft.ifftn(inv))
    return _K3[n]


def parallel_cosine_cubic(l):
    K = cubic_kernel()
    M = K[0, 1, 0] - K[l, 1, 0]                          # (K(a1,b1) + K(a2,b2) - K(a1,b2) - K(a2,b1)) / 2, by symmetry
    return float(M / (K[0, 0, 0] - K[l, 0, 0]))


def part_b():
    TL._RT.clear()
    TL.resistance_table(2048)                              # long dipoles need a large torus
    TL._RT[512] = TL._RT[2048]
    K = cubic_kernel()
    out = {"threshold": {str(e): threshold(e) for e in (0.5, 1.0, 2.0)}, "below": below_threshold_search(),
           "tile": tile_cosines(), "flat_pairs": PE.rep()["mutual"]["largest_over_R"],
           "triangular": [{"l": l, "m": parallel_cosine_tri(l)} for l in (1, 5, 20, 60, 80, 100, 150, 400)],
           "cubic": [{"l": l, "m": parallel_cosine_cubic(l)} for l in (1, 5, 20, 40)],
           "cubic_limit": float(K[0, 1, 0] / K[0, 0, 0])}
    return out


# ---------------------------------------------------------------------------------------------
# PART C
# ---------------------------------------------------------------------------------------------
def part_c(Gm=0.05, n=96, half=40):
    K = cubic_kernel(n)
    prof = [{"r1": a, "r2": b, "ratio": float((K[a, 0, 0] - K[b, 0, 0]) / ((1 / a - 1 / b) / (4 * math.pi)))} for a, b in ((3, 6), (4, 8), (6, 12))]
    # delay of a signal along x at impact parameter b: sum over the path of (1/N - 1), N = 1 - Gm (K - K_far)
    far = K[n // 2, n // 2, n // 2]
    xs = np.arange(-half, half + 1)
    delay = {}
    for b in (2, 3, 4, 6, 8, 12):
        N = 1 - Gm * (K[xs % n, b, 0] - far)
        delay[b] = float((1 / N - 1).sum())
    pairs = [(2, 4), (3, 6), (4, 8), (6, 12), (2, 12)]
    ratios = [{"b1": a, "b2": b, "ratio": (delay[a] - delay[b]) / (Gm / (2 * math.pi) * math.log(b / a))} for a, b in pairs]
    return {"profile": prof, "delay": delay, "ratios": ratios}


def report():
    return {"A": orbit(), "B": part_b(), "C": part_c()}


# ---------------------------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------------------------
_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_a_mass_falls_to_the_source_and_orbits():
    a = rep()["A"]
    assert abs(a["crossing_time"] / a["newton_crossing"] - 1) < 0.05
    assert a["far_turn"] < -0.8 * a["start"] and a["return_position"] > 0.7 * a["start"]
    assert abs(a["return_time"] / a["newton_period"] - 1) < 0.03


def test_entanglement_needs_a_cosine_above_a_threshold():
    b = rep()["B"]
    t = b["threshold"]
    assert t["0.5"] < t["1.0"] < t["2.0"] < 1 and 0.5 < t["1.0"] < 0.9
    for e in (0.5, 1.0, 2.0):
        assert abs(t[str(e)] - e / math.sqrt(1 + e * e)) < 2e-3            # the closed form, proved in S9
    assert max_negativity(t["1.0"] + 0.03) > 1e-6 and max_negativity(t["1.0"] - 0.03) < 1e-12
    assert b["below"] < 1e-10


def test_the_tile_graph_stays_below_the_threshold():
    b = rep()["B"]
    assert b["flat_pairs"] < 0.1 and b["tile"]["max_abs_cos_disjoint"] < b["threshold"]["1.0"] - 0.2


def test_size_helps_in_the_plane_and_not_in_space():
    b = rep()["B"]
    tri = [x["m"] for x in b["triangular"]]
    assert all(x < y for x, y in zip(tri, tri[1:])) and tri[0] < b["threshold"]["1.0"] < tri[-1]
    cub = [x["m"] for x in b["cubic"]]
    assert max(cub) < b["cubic_limit"] + 0.01 < b["threshold"]["1.0"] - 0.2


def test_sourced_density_and_logarithmic_delay():
    c = rep()["C"]
    for p in c["profile"]:
        assert abs(p["ratio"] - 1) < 0.08
    for r in c["ratios"]:
        assert abs(r["ratio"] - 1) < 0.08


def run_tests():
    tests = [test_a_mass_falls_to_the_source_and_orbits, test_entanglement_needs_a_cosine_above_a_threshold,
             test_the_tile_graph_stays_below_the_threshold, test_size_helps_in_the_plane_and_not_in_space,
             test_sourced_density_and_logarithmic_delay]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    print("A", r["A"])
    for k, v in r["B"].items():
        print("B", k, v)
    print("C", r["C"])
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_sourced.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
