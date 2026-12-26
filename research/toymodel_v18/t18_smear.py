#!/usr/bin/env python3
"""
toymodel_v18, stage S13: a smearing length.

Two negatives of the earlier stages have one cause.  The rule heats a lattice probe as much as it reduces it (S11), and
point masses never reach the cosine 1/sqrt 2 at which this gravity can entangle (S8, S9): in both the kernel K = L^+ acts
at a single site.  The published models regularise with a smearing length (S9, S10).  Here the mass of a body is spread
over the substrate before it sources anything.

Definition.  A mass distribution rho is smeared to S rho with S = (1 + l^2 L)^-1 (L the graph Laplacian): S keeps the
total mass, is positive, and spreads a point over a distance of about l links.  Every use of the kernel becomes
K_l = S K S: the field energy E_Delta, the noise of Rule D, and the pair potential alike (S10: they are one kernel).

Results
  1. (Numeric) The Spectre's pairs (level-4 tile graph, 310 interior flat pairs).  The resistance of a pair falls with l:
         l             0        0.5      1        2        3        4
         R_l           0.1508   0.0167   0.0044   0.0012   0.0006   0.0004
     so E_Delta = 4 G q^2 R_l falls by a factor 34 at one tile, and the least G with a classical stretch at the Spectre
     end (S3) rises from 0.49 to 4.5, 17, 60, 115 and 179.
  2. (Numeric) The cosine between two bodies rises with l and crosses 1/sqrt 2.  Largest cosine between two interior flat
     pairs: 0.090, 0.320, 0.530, 0.810, 0.905, 0.943 at the l above; between any two disjoint pairs of neighbouring tiles
     (3086 of them): 0.275, 0.726, 0.885, 0.967, 0.986, 0.992.  With a smearing of half a tile the gravity of S8 can
     entangle neighbouring dipoles of the tile graph, and with between one and two tiles the Spectre's own pairs.  The
     negative of S8 (the tile never reaches 1/sqrt 2) is a statement about l = 0.
  3. (Numeric) Space as well as the plane.  On the cubic lattice two parallel neighbouring dipoles with arms of 40 sites
     have the cosine 0.334, 0.645, 0.846, 0.952, 0.977 at l = 0, 0.5, 1, 2, 3: above 1/sqrt 2 from l = 0.61.  This is the
     critical distance of Trillo and Navascues in lattice form: a separation below about 1.6 l.
  4. (Numeric) Heating against reduction for the probe of S11.  The rule's short-range strength is R_l(1), its strength at
     range twenty is R_l(20).  Their ratio falls from 0.377 to 0.127, 0.044, 0.015, 0.0088, 0.0065 at the l above: heating
     falls faster than reduction, so the kill condition of the paper's first open question is not met.
  5. (Numeric) The probe itself, at the same reduction at range twenty (G M^2 R_l(20) held at its l = 0 value for
     G M^2 = 0.02), a fall of 10 sites:
         l                        0        2        4
         width after the fall     39.0     31.6     28.3      (20.4 with no noise)
         negative-band weight     8.5%     1.6%     0.9%
         mean fall                6.74     8.98     9.28      (9.78 with no noise)
         purity                   0.22     0.34     0.37
     The probe keeps more of its fall and of its band as l grows.  It is not left alone: the width still grows by 8 sites
     at l = 4, because a reduction at range twenty is itself a spread in momentum of order 1/20.
  6. (Reading) One length now sets three things together: how much a small body is reduced (falling steeply with l),
     whether two bodies can be entangled by gravity (rising towards 1), and how much a probe is heated (falling faster
     than it is reduced).  A model with l = 0 is the extreme case for all three.  What l is, the toy does not say; one
     tile is the natural unit and already changes the answers.  It also moves the constant: with l of one tile the pair
     of S3 needs G above 17, not 0.49, to have a classical stretch at all.

Not done.  A smearing derived from the tile's own shape (mass spread over the area of a tile, not over the graph); the
register and the timelines with a smearing; the threshold of S3 and the lean of S5 redone at l > 0.

Run:  python3 t18_smear.py    (`--tests-only` for the checks only; about two minutes, most of it one eigendecomposition of the level-4 tile graph)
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
import t18_equivalence as EQ      # noqa: E402
import t18_pair_energy as PE      # noqa: E402
import t18_probe as PR            # noqa: E402

ELLS = (0.0, 0.5, 1.0, 2.0, 3.0, 4.0)
_T = {}


# ---------------------------------------------------------------------------------------------
# the tile graph
# ---------------------------------------------------------------------------------------------
def tile_graph(level=4):
    if level not in _T:
        s = PE.substrate(level)
        W = s["W"].toarray()
        Lap = np.diag(W.sum(axis=1)) - W
        lam, V = np.linalg.eigh(Lap)
        deg = W.sum(axis=1)
        rim = s["C"][deg < 14]
        depth = np.array([np.linalg.norm(rim - c, axis=1).min() for c in s["C"]])
        _T[level] = {"lam": lam, "V": V, "W": W, "depth": depth, "pairs": s["pairs"], "C": s["C"]}
    return _T[level]


def gram(dip_i, dip_j, ell, level=4):
    """Gram matrix d_A K_l d_B of the dipoles e_i - e_j, K_l = S L^+ S."""
    g = tile_graph(level)
    lam, V = g["lam"], g["V"]
    w = np.zeros_like(lam)
    ok = lam > 1e-9
    w[ok] = 1.0 / (lam[ok] * (1 + ell * ell * lam[ok]) ** 2)
    DV = V[dip_i] - V[dip_j]
    return (DV * w) @ DV.T


def tile_report(level=4, depth_min=15.0):
    g = tile_graph(level)
    pr = [(a, b) for a, b in g["pairs"] if min(g["depth"][a], g["depth"][b]) >= depth_min]
    pi, pj = np.array([a for a, b in pr]), np.array([b for a, b in pr])
    ii, jj = np.nonzero(np.triu(g["W"], 1))
    keep = (g["depth"][ii] >= depth_min + 4) & (g["depth"][jj] >= depth_min + 4)
    ii, jj = ii[keep], jj[keep]
    disjoint = (ii[:, None] != ii[None, :]) & (ii[:, None] != jj[None, :]) & (jj[:, None] != ii[None, :]) & (jj[:, None] != jj[None, :])
    h0 = PE.t0.h(0.0)
    rows = []
    for ell in ELLS:
        Gp = gram(pi, pj, ell, level)
        r = np.sqrt(np.diag(Gp))
        cos = Gp / np.outer(r, r)
        np.fill_diagonal(cos, 0.0)
        Gd = gram(ii, jj, ell, level)
        rd = np.sqrt(np.diag(Gd))
        cd = Gd / np.outer(rd, rd)
        R = float(np.diag(Gp).mean())
        rows.append({"ell": ell, "R": R, "max_cos_flat_pairs": float(np.abs(cos).max()),
                     "max_cos_disjoint_neighbours": float(np.abs(cd[disjoint]).max()),
                     "G_min": 1.0 / (R * h0 ** 2 * math.exp(h0 ** 2 / 2))})
    return {"flat_pairs": len(pr), "neighbour_dipoles": int(len(ii)), "rows": rows}


# ---------------------------------------------------------------------------------------------
# lattices
# ---------------------------------------------------------------------------------------------
def tri_resistance(ell, N=512):
    k = 2 * np.pi * np.fft.fftfreq(N)
    k1, k2 = np.meshgrid(k, k, indexing="ij")
    lam = 6 - 2 * np.cos(k1) - 2 * np.cos(k2) - 2 * np.cos(k2 - k1)
    lam[0, 0] = 1.0
    inv = 1.0 / (lam * (1 + ell * ell * lam) ** 2)
    inv[0, 0] = 0.0
    g = np.real(np.fft.ifft2(inv))
    return 2 * (g[0, 0] - g)


def cubic_ratio(ell, n=96):
    k = 2 * np.pi * np.fft.fftfreq(n)
    k1, k2, k3 = np.meshgrid(k, k, k, indexing="ij")
    lam = 6 - 2 * np.cos(k1) - 2 * np.cos(k2) - 2 * np.cos(k3)
    lam[0, 0, 0] = 1.0
    inv = 1.0 / (lam * (1 + ell * ell * lam) ** 2)
    inv[0, 0, 0] = 0.0
    K = np.real(np.fft.ifftn(inv))
    far = K[n // 2, 0, 0]
    return float((K[0, 1, 0] - K[40, 1, 0]) / (K[0, 0, 0] - K[40, 0, 0]))       # arms of length 40


def lattice_report():
    out = {"heating_over_reduction": [], "cubic": []}
    for ell in ELLS:
        T = tri_resistance(ell)
        out["heating_over_reduction"].append({"ell": ell, "R1": float(T[1, 0]), "R20": float(T[20, 0]), "ratio": float(T[1, 0] / T[20, 0])})
    for ell in (0.0, 0.5, 1.0, 2.0, 3.0):
        out["cubic"].append({"ell": ell, "cosine": cubic_ratio(ell)})
    lo, hi = 0.0, 3.0
    for _ in range(18):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if cubic_ratio(mid) < 1 / math.sqrt(2) else (lo, mid)
    out["cubic_crossing"] = (lo + hi) / 2
    return out


# ---------------------------------------------------------------------------------------------
# the probe of S11 with a smeared kernel
# ---------------------------------------------------------------------------------------------
def probe(ell, g2_at_zero=0.02, alpha=5e-4, T=100.0, dt=1.0):
    L, M = PR.L, PR.M
    T0, Tl = tri_resistance(0.0), tri_resistance(ell)
    g2 = g2_at_zero * T0[20, 0] / Tl[20, 0]                   # the same reduction at range twenty
    r = np.array([Tl[d, 0] for d in range(L)])
    idx = np.arange(L)
    rates = np.kron(0.5 * g2 * r[np.abs(idx[:, None] - idx[None, :])], np.ones((2, 2)))
    H, x = EQ.dirac_chain(lambda y: 1 + alpha * y, L, M)
    Hf, _ = EQ.dirac_chain(lambda y: 1 + 0 * y, L, M)
    psi0 = EQ.Evolver(Hf).positive(EQ.dirac_packet(x, 0.0, 0.0, PR.SIGMA, M))
    out = {"ell": ell, "g2": g2}
    D = np.exp(-rates * dt)
    for name, Ham in (("flat", Hf), ("field", H)):
        rho = np.outer(psi0, psi0.conj())
        U = sl.expm(-1j * Ham * dt)
        for _ in range(int(round(T / dt))):
            rho = (U @ rho @ U.conj().T) * D
        rs = PR.site_matrix(rho)
        w, m = PR.width(rs, x)
        if name == "flat":
            ev, V = np.linalg.eigh(Hf)
            out["width"] = w
            out["purity"] = float(np.real(np.trace(rho @ rho)))
            out["negative_band_weight"] = float(np.real(np.einsum("ij,ji->", V[:, ev < 0].conj().T @ rho, V[:, ev < 0])))
        else:
            out["mean_fall"] = -m
    return out


def report():
    return {"tile": tile_report(), "lattice": lattice_report(), "probe": [probe(e) for e in (0.0, 2.0, 4.0)]}


# ---------------------------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------------------------
_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_smearing_keeps_mass_and_is_positive():
    g = tile_graph(4)
    lam, V = g["lam"], g["V"]
    assert abs(lam[0]) < 1e-8 and lam[1] > 1e-6                       # one zero mode: the graph is connected
    e = np.zeros(len(lam)); e[100] = 1.0
    s = V @ ((V.T @ e) / (1 + 4.0 * lam))                              # S e at l = 2
    assert abs(s.sum() - 1) < 1e-9 and s.min() > -1e-12


def test_unsmeared_values_are_those_of_s3_and_s8():
    r0 = rep()["tile"]["rows"][0]
    assert abs(r0["R"] - 0.1508) < 5e-4 and abs(r0["max_cos_flat_pairs"] - 0.091) < 5e-3
    assert abs(r0["max_cos_disjoint_neighbours"] - 0.283) < 0.02 and abs(r0["G_min"] - 0.4934) < 3e-3


def test_resistance_falls_and_cosines_cross_the_threshold():
    rows = rep()["tile"]["rows"]
    assert all(a["R"] > b["R"] for a, b in zip(rows, rows[1:]))
    for key in ("max_cos_flat_pairs", "max_cos_disjoint_neighbours"):
        v = [r[key] for r in rows]
        assert all(a < b for a, b in zip(v, v[1:])) and v[0] < 1 / math.sqrt(2) < v[-1]
    c = rep()["lattice"]
    assert c["cubic"][0]["cosine"] < 0.35 and c["cubic"][-1]["cosine"] > 0.9 and 0.3 < c["cubic_crossing"] < 1.5


def test_heating_falls_faster_than_reduction():
    h = [x["ratio"] for x in rep()["lattice"]["heating_over_reduction"]]
    assert all(a > b for a, b in zip(h, h[1:])) and h[-1] < 0.1 * h[0]
    p = rep()["probe"]
    assert p[0]["width"] > p[1]["width"] > p[2]["width"]
    assert p[0]["negative_band_weight"] > p[1]["negative_band_weight"] > p[2]["negative_band_weight"]
    assert p[0]["mean_fall"] < p[1]["mean_fall"] < p[2]["mean_fall"] < 9.8
    assert abs(p[0]["width"] - 39.05) < 0.1 and abs(p[0]["mean_fall"] - 6.74) < 0.02          # S11's numbers


def run_tests():
    tests = [test_smearing_keeps_mass_and_is_positive, test_unsmeared_values_are_those_of_s3_and_s8,
             test_resistance_falls_and_cosines_cross_the_threshold, test_heating_falls_faster_than_reduction]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    print("tile:", r["tile"]["flat_pairs"], "flat pairs,", r["tile"]["neighbour_dipoles"], "neighbour dipoles")
    for row in r["tile"]["rows"]:
        print("  ", {k: round(v, 4) for k, v in row.items()})
    for row in r["lattice"]["heating_over_reduction"]:
        print("  heating/reduction", {k: round(v, 4) for k, v in row.items()})
    print("  cubic", [(c["ell"], round(c["cosine"], 4)) for c in r["lattice"]["cubic"]], "crossing", round(r["lattice"]["cubic_crossing"], 3))
    for p in r["probe"]:
        print("  probe", {k: round(v, 4) for k, v in p.items()})
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_smear.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
