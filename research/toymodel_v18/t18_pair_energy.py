#!/usr/bin/env python3
"""
toymodel_v18, stage S3: E_Delta from the tile, and the pair that reduces.

S2 fixed the invariant of two field configurations: E_Delta = G sum over edges of (g_1 - g_2)^2.  Here it is computed for
the pair qubit of toymodel_v6 on the Spectre's own tile graph and compared with the pair's tunnelling.

Definitions
  D1  Substrate.  Nodes are the tiles of a Spectre patch, one unit conductance per seam (shared edge; `Patch.edge_pairs`).
      The field of a charge distribution rho is the gradient of the potential L phi = rho (L the graph Laplacian).
  D2  Charges, as v5 and v6 (D6.5): a pair in state tau^z = +-1 carries +-q on its first tile and -+q on its second,
      q = h(tau_flow) = tan(60 deg (1 - tau_flow)), the jump of the 14th vertex (edge length a = 1).
  D3  E_Delta of two configurations = G (rho_1 - rho_2) L^+ (rho_1 - rho_2).  For the two states of one pair (i, j) this is
      4 G q^2 R_ij, with R_ij the effective resistance between the two tiles.  G is the one free constant; J0 = 1 (v6).
  D4  Tunnelling Gamma = J0 c, c = exp(-h^2 / 2) (v6 D6.3).
  D5  Stationary states in the sense Penrose asks for (Schroedinger-Newton, mean field): eigenstates of
      H[z] = -Gamma tau^x - (E_Delta / 4) z tau^z with z = <tau^z> of the state itself.

Results
  1. (Exact) The difference of two tilings is neutral, so E_Delta is finite on a planar graph: no logarithm.  The two
     eigenstates of tunnelling, (|+-> +- |-+>)/sqrt 2, have the same mean charge (zero), so E_Delta between them is 0.
  2. (Numeric) R_ij over the flat pairs of the level-4 patch (804 pairs, 4401 tiles, 29208 seams).  The two tiles of
     every flat pair share exactly two seams.  For the 318 pairs at least 15 from the rim, R is between 0.1489 and 0.1531,
     mean 0.1508; near the rim it rises to 0.185.  The level-3 patch gives 0.1516 for its 12 deepest pairs.  R = 0.1508 below.
  3. (Exact, given D2 to D4) E_Delta = 4 G R h^2 falls strictly along the flow, from 12 G R = 1.809 G at the Spectre to 0
     at the Hat; Gamma rises from 0.223 to 1.  Plan C5 holds, by the definition of the charge and not as a finding.
  4. (Exact algebra, D5; checked by iteration) Localised stationary states exist iff E_Delta > 4 Gamma.  Then
     z = +- sqrt(1 - (4 Gamma / E_Delta)^2), and E_Delta between the two is E_Delta - 16 Gamma^2 / E_Delta.  Below the
     threshold the only stationary state is the symmetric one and there is nothing to reduce to.
  5. (Exact, given the Definitions) The threshold E_Delta = 4 Gamma is crossed once along the flow, at tau* with
     G R h^2 exp(h^2 / 2) = 1.  There is a classical stretch at the Spectre end iff G > G_min = 1 / (3 R e^1.5) = 0.4934.
     tau* = 0.001, 0.066, 0.205, 0.598 for G = 0.5, 1, 3, 30.  One constant (G / J0) decides; plan C6 holds.
  6. (Numeric) Two pairs.  E_Delta of flipping pairs A and B together is 4 G q^2 (R_A + R_B + 2 s M_AB).  On the planar
     graph the rms of M_AB falls as distance^-2.1 between 10 and 60 (300 pairs, 44850 pairs of pairs; half of each sign;
     the largest is 0.09 R).  v6 put in the three-dimensional r^-3; the planar graph's own form is close to r^-2.
  7. (Exact, given v2 C8's assumption) Up the inflation ladder, with q_j = lambda^(2j) q, the same R and
     c_j = c^(lambda^(2j)), the ratio E_Delta / 4 Gamma grows by lambda^(4j) c^(1 - lambda^(2j)): at tau = 0.9 it is
     64 times larger at level 1 and 5.4e3 times at level 2.  Large tiles are on the classical side.
  8. (Exact) Other substrates: adjacent sites of the cubic lattice have R = 1/3 (0.3333 on a 12^3 torus, minus 1/n).  On
     the register of v13 E_Delta is not defined by D3: a pair move changes two bits by the same sign (not neutral on a
     closed surface) and the fluxes there are Z2-valued.  Not done.

Run:  python3 t18_pair_energy.py    (`--tests-only` for the checks only)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sla

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v6"))
import t6_pair as t0      # noqa: E402
import t6_patch as t6     # noqa: E402

LAMBDA2 = 4 + math.sqrt(15)          # lambda^2, the area factor of the Spectre inflation
_C = {}


def substrate(level):
    if level not in _C:
        pr, C, P = t6.geometry(level, 1.0)
        ep = np.asarray(P.edge_pairs())
        n = P.n_tiles
        i, j = ep[:, 0], ep[:, 2]
        W = sp.coo_matrix((np.ones(len(ep)), (i, j)), shape=(n, n))
        W = (W + W.T).tocsr()
        Lap = sp.diags(np.asarray(W.sum(axis=1)).ravel()) - W
        # ground one tile far from everything of interest: neutral sources make the answer independent of it
        keep = np.arange(1, n)
        solve = sla.factorized(Lap[keep][:, keep].tocsc())
        # distance of each tile from the rim (tiles with fewer seams than a full outline are on the rim)
        ctr = C.mean(axis=0)
        rad = np.linalg.norm(C - ctr, axis=1)
        _C[level] = {"pairs": pr, "C": C, "n": n, "seams": len(ep), "solve": solve, "rad": rad, "W": W}
    return _C[level]


def potential(level, rho):
    s = substrate(level)
    phi = np.zeros(s["n"])
    phi[1:] = s["solve"](rho[1:])
    return phi


def pair_resistances(level):
    s = substrate(level)
    out = []
    for (i, j) in s["pairs"]:
        rho = np.zeros(s["n"])
        rho[i], rho[j] = 1.0, -1.0
        phi = potential(level, rho)
        out.append(phi[i] - phi[j])
    return np.array(out)


def depth(level):
    """Distance of each pair's midpoint from the nearest rim tile."""
    s = substrate(level)
    mid = np.array([0.5 * (s["C"][a] + s["C"][b]) for a, b in s["pairs"]])
    # a tile with fewer than 14 seams has an outline edge on the rim of the patch
    deg = np.asarray(s["W"].sum(axis=1)).ravel()
    rim = s["C"][deg < 14]
    d = np.array([np.linalg.norm(rim - m, axis=1).min() for m in mid])
    return d, mid


def mutual(level, npairs=120):
    """M_AB = (e_i - e_j) L^+ (e_k - e_l) for the pairs nearest the centre, against the distance of the midpoints."""
    s = substrate(level)
    d, mid = depth(level)
    order = np.argsort(-d)[:npairs]
    phis = []
    for a in order:
        i, j = s["pairs"][a]
        rho = np.zeros(s["n"])
        rho[i], rho[j] = 1.0, -1.0
        phis.append(potential(level, rho))
    dist, M = [], []
    for x, a in enumerate(order):
        for y, b in enumerate(order):
            if y <= x:
                continue
            k, l = s["pairs"][b]
            M.append(phis[x][k] - phis[x][l])
            dist.append(np.linalg.norm(mid[a] - mid[b]))
    return np.array(dist), np.array(M)


# ---------------------------------------------------------------------------------------------
# the pair along the flow
# ---------------------------------------------------------------------------------------------
def gamma(tau):
    return math.exp(-t0.h(tau) ** 2 / 2)


def e_delta(tau, G, R):
    return 4 * G * R * t0.h(tau) ** 2


def ratio(tau, G, R):
    return e_delta(tau, G, R) / (4 * gamma(tau))


def tau_star(G, R):
    if ratio(0.0, G, R) <= 1:
        return None
    lo, hi = 0.0, 1.0
    for _ in range(80):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if ratio(mid, G, R) > 1 else (lo, mid)
    return (lo + hi) / 2


def sn_stationary(Gam, ED, z0=0.9, iters=4000):
    """Fixed point of z -> <tau^z> in the ground state of -Gam tau^x - (ED/4) z tau^z."""
    z = z0
    for _ in range(iters):
        B = ED / 4 * z
        z = B / math.sqrt(Gam * Gam + B * B)
    return z


def ladder(tau, levels=(1, 2)):
    c = gamma(tau)
    return [LAMBDA2 ** (2 * j) * c ** (1 - LAMBDA2 ** j) for j in levels]


def cubic_resistance(n=12):
    idx = lambda x, y, z: (x % n) * n * n + (y % n) * n + (z % n)
    rows, cols = [], []
    for x in range(n):
        for y in range(n):
            for z in range(n):
                for dx, dy, dz in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
                    rows.append(idx(x, y, z)); cols.append(idx(x + dx, y + dy, z + dz))
    N = n ** 3
    W = sp.coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(N, N))
    W = (W + W.T).tocsr()
    Lap = sp.diags(np.asarray(W.sum(axis=1)).ravel()) - W
    keep = np.arange(1, N)
    rho = np.zeros(N)
    a, b = idx(5, 5, 5), idx(6, 5, 5)
    rho[a], rho[b] = 1, -1
    phi = np.zeros(N)
    phi[1:] = sla.spsolve(Lap[keep][:, keep].tocsc(), rho[1:])
    return float(phi[a] - phi[b])


def report():
    out = {}
    for level in (3, 4):
        R = pair_resistances(level)
        d, _ = depth(level)
        s = substrate(level)
        deep = R[d >= 15] if level == 4 else R[d >= 10]
        out["level%d" % level] = {"tiles": s["n"], "seams": s["seams"], "pairs": len(R), "foster": (s["n"] - 1) / s["seams"],
                                  "R_all": [float(R.min()), float(R.mean()), float(R.max())],
                                  "deep_pairs": int(len(deep)), "R_deep": [float(deep.min()), float(deep.mean()), float(deep.max())],
                                  "seams_in_a_pair": sorted(set(int(s["W"][a, b]) for a, b in s["pairs"]))}
    R = out["level4"]["R_deep"][1]
    out["R"] = R
    out["G_min"] = 1 / (R * t0.h(0.0) ** 2 * math.exp(t0.h(0.0) ** 2 / 2))
    out["flow"] = [{"tau": t, "h": t0.h(t), "gamma": gamma(t), "e_delta_over_G": e_delta(t, 1.0, R)} for t in np.linspace(0, 1, 11)]
    out["tau_star"] = {str(G): tau_star(G, R) for G in (0.3, 0.5, 1.0, 3.0, 30.0)}
    dist, M = mutual(4, 300)
    edges = np.geomspace(10, 60, 9)
    bins = [(math.sqrt(lo * hi), float(np.sqrt((M[(dist >= lo) & (dist < hi)] ** 2).mean()))) for lo, hi in zip(edges[:-1], edges[1:])]
    slope = float(np.polyfit(np.log([b[0] for b in bins]), np.log([b[1] for b in bins]), 1)[0])
    out["mutual"] = {"n": int(len(M)), "rms_by_distance": bins, "slope_beyond_10": slope, "positive_fraction": float((M > 0).mean()),
                     "largest_over_R": float(np.abs(M).max() / R)}
    out["ladder_tau_0.9"] = ladder(0.9)
    out["cubic"] = cubic_resistance()
    return out


# ---------------------------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------------------------
_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_energy_is_the_dirichlet_sum_and_independent_of_the_ground():
    s = substrate(3)
    i, j = s["pairs"][10]
    rho = np.zeros(s["n"])
    rho[i], rho[j] = 1.0, -1.0
    phi = potential(3, rho)
    W = s["W"].tocoo()
    dirichlet = 0.5 * float((W.data * (phi[W.row] - phi[W.col]) ** 2).sum())
    assert abs(dirichlet - (phi[i] - phi[j])) < 1e-9
    phi2 = phi - phi[200]                      # another ground
    assert abs((phi2[i] - phi2[j]) - (phi[i] - phi[j])) < 1e-12


def test_interior_pairs_have_nearly_one_resistance():
    r = rep()["level4"]
    assert r["deep_pairs"] > 100 and r["R_deep"][2] - r["R_deep"][0] < 5e-3
    assert abs(rep()["level3"]["R_deep"][1] - r["R_deep"][1]) < 2e-3
    assert r["seams_in_a_pair"] == [2]


def test_tunnelling_eigenstates_are_not_distinguished():
    # mean charge of (|+-> +- |-+>)/sqrt 2 is zero on both tiles: tau^z has zero mean in both tau^x eigenstates
    for sgn in (1, -1):
        v = np.array([1.0, sgn]) / math.sqrt(2)
        assert abs(v @ np.diag([1.0, -1.0]) @ v) < 1e-15


def test_localised_stationary_states_iff_e_delta_exceeds_four_gamma():
    for Gam, ED in ((1.0, 3.9), (1.0, 4.1), (0.3, 5.0), (0.5, 1.0)):
        z = sn_stationary(Gam, ED)
        if ED > 4 * Gam:
            assert abs(z - math.sqrt(1 - (4 * Gam / ED) ** 2)) < 1e-6
        else:
            assert abs(z) < 1e-3 if ED < 3.95 * Gam else abs(z) < 0.2


def test_one_crossing_along_the_flow():
    R = rep()["R"]
    for G in (0.5, 1.0, 3.0, 30.0):
        vals = [ratio(t, G, R) for t in np.linspace(0, 1, 400)]
        assert all(a > b for a, b in zip(vals, vals[1:]))          # strictly falling
        ts = tau_star(G, R)
        assert ts is not None and abs(ratio(ts, G, R) - 1) < 1e-9
    assert tau_star(0.9 * rep()["G_min"], R) is None and tau_star(1.1 * rep()["G_min"], R) is not None


def test_mutual_term_is_two_dimensional():
    assert -2.6 < rep()["mutual"]["slope_beyond_10"] < -1.8


def test_cubic_lattice():
    assert abs(rep()["cubic"] - (1 / 3) * (1 - 1 / 12 ** 3)) < 1e-9


def run_tests():
    tests = [test_energy_is_the_dirichlet_sum_and_independent_of_the_ground, test_interior_pairs_have_nearly_one_resistance,
             test_tunnelling_eigenstates_are_not_distinguished, test_localised_stationary_states_iff_e_delta_exceeds_four_gamma,
             test_one_crossing_along_the_flow, test_mutual_term_is_two_dimensional, test_cubic_lattice]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    for k in ("level3", "level4"):
        print(k, r[k])
    print("R = %.4f   G_min = %.4f" % (r["R"], r["G_min"]))
    for f in r["flow"]:
        print("  tau %.1f  h %.3f  Gamma %.3f  E_Delta/G %.3f" % (f["tau"], f["h"], f["gamma"], f["e_delta_over_G"]))
    print("tau*:", r["tau_star"])
    print("mutual:", r["mutual"])
    print("ladder at tau 0.9:", r["ladder_tau_0.9"])
    print("cubic R:", r["cubic"])
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_pair_energy.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
