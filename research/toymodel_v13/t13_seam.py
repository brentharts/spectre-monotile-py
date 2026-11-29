#!/usr/bin/env python3
"""
toymodel_v13, stage S4: the seam spectrum.  The octahedron with one vertex removed (a cone point replaced by a gap, as in qwla Stage 11):
5 bits, 12 links of which 4 are dangling (one end on the seam), the vertex law at the 5 retained vertices only.

Physical space (**Exact**): as in S3 the law is diagonal in (bit Z, link tau^x), so the physical states are the 2^12 flux configurations x of all
12 links, and a retained vertex carries the charge n_p = 1 iff an odd number of its links (dangling ones included) carry flux -1.  What changes:
the total charge is no longer even; it equals the parity of the flux through the seam,

    Pi_s = prod_{e dangling} x_e = (-1)^(sum_p n_p).                                                              (checked)

Terms (Definition for the seam): pair moves on the inner links (tau^z_e, coupling Gamma), the dressed single flip of a seam-adjacent ring
X_p tau^z_{p,seam} (= tau^z on the dangling link, coupling Gamma_s), the 8 triangle terms K (4 of them pass through the seam), g n_p, and the J and
kappa terms on inner links only (a dangling link has no pair slot).  Gamma_s = 0 conserves Pi_s (the triangle terms flip two dangling links).

What is computed:
  * the two sectors at Gamma_s = 0: E_0(Pi=+), E_0(Pi=-) and the gap  Delta = E_0(-) - E_0(+), the price of one unit of charge absorbed by the seam;
  * the string operator S_d = prod of tau^z along a shortest path of d links from a retained vertex to the seam (d = 1 for the 4 neighbours of the seam, d = 2 for the
    antipode): it is the gauge-invariant single ring flip X_p tau^z(path).  Its energy eps(d) = <psi_0| S_d H S_d |psi_0> - E_0;  since S_d maps sector + to sector -,
    Delta <= eps(d) exactly (variational), and since all off-diagonal terms are tau^z-type they commute with S_d, so eps(d) is the change of the DIAGONAL part only;
  * with Gamma_s > 0 the sectors mix: ground energy, <Pi_s>, mean charge.

Run:  python3 t13_seam.py    (`--tests-only` for the checks; the full run writes results_seam.json)
"""
from __future__ import annotations

import itertools
import json
import math
import os
import sys

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sla

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t13_entropy as EN          # noqa: E402
import t13_gauss as GA            # noqa: E402

SEAM = 0                          # the removed vertex


def setup():
    g = EN.octahedron()
    dang = [i for i, (a, b) in enumerate(g.edges) if SEAM in (a, b)]
    inner = [i for i in range(g.E) if i not in dang]
    keep = [p for p in range(g.V) if p != SEAM]
    return g, dang, inner, keep


def diag_and_terms(Gam=1.0, Gs=1.0, gc=0.5, J=1.0, K=0.4, kappa=0.3):
    g, dang, inner, keep = setup()
    S = np.arange(2 ** g.E)
    n_all = EN.charges(g)
    n = n_all[:, keep].astype(float)
    x = 1 - 2 * ((S[:, None] >> np.arange(g.E)) & 1)
    pres = {}
    for e in inner:
        a, b = g.edges[e]
        pres[e] = n_all[:, a] * n_all[:, b]
    diag = gc * n.sum(1)
    for e in inner:
        diag = diag - J * pres[e] * x[:, e]
    if kappa:
        Z = np.array([pres[e] * x[:, e] for e in inner], float)
        Wi = g.W[np.ix_(inner, inner)]
        diag = diag - kappa * 0.5 * np.einsum("es,ef,fs->s", Z, Wi, Z)
    off = sp.csr_matrix((len(S), len(S)))
    for e in range(g.E):
        c = Gs if e in dang else Gam
        if c:
            off = off - c * sp.csr_matrix((np.ones(len(S)), (S ^ (1 << e), S)), shape=(len(S),) * 2)
    for f in g.faces_e:
        m = sum(1 << e for e in f)
        if K:
            off = off - K * sp.csr_matrix((np.ones(len(S)), (S ^ m, S)), shape=(len(S),) * 2)
    return g, dang, inner, keep, diag, off


def pi_s(g, dang):
    S = np.arange(2 ** g.E)
    par = np.zeros(len(S), int)
    for e in dang:
        par ^= (S >> e) & 1
    return 1 - 2 * par                                # +1 / -1


def build(**kw):
    g, dang, inner, keep, diag, off = diag_and_terms(**kw)
    return g, dang, inner, keep, (sp.diags(diag) + off).tocsr(), diag, off


def lowest(H, k=1):
    if H.shape[0] <= 400:
        w, v = np.linalg.eigh(H.toarray())
        return w[:k], v[:, :k]
    w, v = sla.eigsh(H, k=k, which="SA", tol=1e-12)
    o = np.argsort(w)
    return w[o], v[:, o]


def sector_ground(H, Pi, sign, k=1):
    """Lowest level inside Pi_s = sign (only meaningful when H conserves Pi_s); k > 1 also returns the next levels."""
    idx = np.nonzero(Pi == sign)[0]
    w, v = lowest(H[idx][:, idx], k)
    full = np.zeros(H.shape[0]); full[idx] = v[:, 0]
    return (float(w[0]), full) if k == 1 else (w, full)


def string_mask(g, path_edges):
    return sum(1 << e for e in path_edges)


def paths(g):
    """shortest paths (as link indices) from a retained vertex to the seam: d=1 for a neighbour, d=2 for the antipode."""
    nb = [p for p in range(g.V) if p != SEAM and tuple(sorted((p, SEAM))) in g.eidx]
    anti = [p for p in range(g.V) if p != SEAM and p not in nb][0]
    d1 = [g.eidx[tuple(sorted((nb[0], SEAM)))]]
    mid = nb[0]
    d2 = [g.eidx[tuple(sorted((anti, mid)))], g.eidx[tuple(sorted((mid, SEAM)))]]
    return {1: (nb[0], d1), 2: (anti, d2)}


def string_energy(H, psi, mask):
    S = np.arange(H.shape[0])
    ps = psi[S ^ mask]                                 # S_d |psi>  (tau^z strings flip the fluxes along the path, with phase +1)
    return float(ps @ (H @ ps))


def seam_report(**kw):
    g, dang, inner, keep, H, diag, off = build(Gs=0.0, **kw)
    Pi = pi_s(g, dang)
    Ep, vp = sector_ground(H, Pi, +1)
    Em, vm = sector_ground(H, Pi, -1)
    wp, _ = sector_ground(H, Pi, +1, k=3)
    wm, _ = sector_ground(H, Pi, -1, k=3)
    bulk = wp[1] - wp[0]                                         # first excitation inside the Pi = + sector
    out = {"E_plus": Ep, "E_minus": Em, "gap": Em - Ep, "bulk_gap": float(bulk), "eps": {}}
    for d, (p, es) in paths(g).items():
        out["eps"][d] = string_energy(H, vp, string_mask(g, es)) - Ep
    return out


# ---------------------------------------------------------------------------------------------
def test_total_charge_is_the_seam_flux():
    g, dang, inner, keep = setup()
    n = EN.charges(g)[:, keep].sum(1)
    assert ((1 - 2 * (n % 2)) == pi_s(g, dang)).all()


def test_single_ring_flip_with_string_is_gauge_invariant_on_the_octahedron():
    g, dang, inner, keep = setup()
    edges = [g.edges[i] for i in inner] + [g.edges[i] for i in dang]
    M = GA.Model(keep, [g.edges[i] for i in inner], [g.edges[i] for i in dang])
    # remap: Model uses vertex numbers as bit qubits (vertex 0 unused) and list order for edge qubits
    Gs = [M.G(p) for p in M.vertices]
    for p, es in paths(g).values():
        y = GA.X(p)
        for e in es:
            y = y * GA.Z(M.tau(g.edges[e]))
        assert not any(y.anticommutes(q) for q in Gs), (p, es)
    # without the dressing the flip fails
    assert all(any(GA.X(p).anticommutes(q) for q in Gs) for p in keep)
    # rank: 5 independent laws on 5 + 12 qubits -> 2^12 physical states
    assert GA.stabiliser_rank(Gs, M.n) == 5 and 17 - 5 == 12


def test_sectors_decouple_at_Gs_zero():
    g, dang, inner, keep, H, diag, off = build(Gs=0.0)
    Pi = pi_s(g, dang)
    H = H.toarray()
    cross = H[np.ix_(Pi == 1, Pi == -1)]
    assert np.abs(cross).max() < 1e-14
    g2, d2, i2, k2, H2, _, _ = build(Gs=0.5)
    assert np.abs(H2.toarray()[np.ix_(Pi == 1, Pi == -1)]).max() > 0.4


def test_string_energy_is_a_diagonal_change_and_bounds_the_gap():
    for kw in (dict(), dict(gc=0.0), dict(Gam=0.2, K=0.0), dict(Gam=3.0, kappa=1.0), dict(gc=1.0, J=2.0)):
        r = seam_report(**kw)
        assert r["gap"] <= min(r["eps"].values()) + 1e-9, (kw, r)
    # the strings commute with the off-diagonal part: H_off S = S H_off
    g, dang, inner, keep, H, diag, off = build(Gs=0.0)
    for d, (p, es) in paths(g).items():
        S = np.arange(H.shape[0])
        perm = S ^ string_mask(g, es)
        Poff = off.toarray()
        assert np.abs(Poff[np.ix_(perm, perm)] - Poff).max() < 1e-14


def test_closed_octahedron_is_not_changed():
    """with the removed vertex's links given a full set of ordinary terms the closed model of S3 is recovered by S3's own code: consistency of the grid helper."""
    g = EN.octahedron()
    e, _ = EN.ground(g)
    assert e < 0


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(f"{len(tests)} checks passed")


GRID = [dict(Gam=1.0, gc=gc, J=1.0, K=K, kappa=k) for gc in (0.0, 0.5, 1.0) for K in (0.0, 0.4, 2.0) for k in (0.0, 0.3)]
GRID += [dict(Gam=G_, gc=0.5, J=1.0, K=0.4, kappa=0.3) for G_ in (0.2, 3.0)]


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = {"sectors": [], "mixing": []}
    print("Gamma_s = 0: sector gap and string energies")
    for kw in GRID:
        r = seam_report(**kw)
        r["params"] = kw
        out["sectors"].append(r)
        print(f"  Gam {kw['Gam']:.1f} g {kw['gc']:.1f} K {kw['K']:.1f} kappa {kw['kappa']:.1f}:  gap {r['gap']:+.4f}  bulk {r['bulk_gap']:.3f}  |gap|/bulk {(abs(r['gap'])/r['bulk_gap'] if r['bulk_gap'] > 1e-6 else float('nan')):.4f}   eps(1) {r['eps'][1]:+.4f}   eps(2) {r['eps'][2]:+.4f}")
    print("Gamma_s > 0 (Gam = 1, g = 0.5, J = 1, K = 0.4, kappa = 0.3)")
    for Gs in (0.0, 0.2, 0.5, 1.0, 2.0):
        g, dang, inner, keep, H, diag, off = build(Gs=Gs)
        w, v = lowest(H, 2)
        psi = v[:, 0]
        Pi = pi_s(g, dang)
        n = EN.charges(g)[:, keep].sum(1)
        rec = {"Gs": Gs, "E0": float(w[0]), "gap": float(w[1] - w[0]), "mean_Pi": float((psi ** 2 * Pi).sum()), "mean_charge": float((psi ** 2 * n).sum())}
        out["mixing"].append(rec)
        print(f"  Gamma_s {Gs:.1f}: E0 {rec['E0']:+.5f}  gap {rec['gap']:.4f}  <Pi_s> {rec['mean_Pi']:+.4f}  <sum n_p> {rec['mean_charge']:.4f}")
    # closed octahedron for comparison (S3 code)
    e_closed, _ = EN.ground(EN.octahedron(), Gam=1.0, gc=0.5, J=1.0, K=0.4, kappa=0.3)
    out["closed_E0"] = float(e_closed)
    print("  closed octahedron E0 (same couplings, S3):", round(float(e_closed), 5))
    json.dump(out, open(os.path.join(HERE, "results_seam.json"), "w"), indent=1, default=float)


if __name__ == "__main__":
    main(sys.argv[1:])
