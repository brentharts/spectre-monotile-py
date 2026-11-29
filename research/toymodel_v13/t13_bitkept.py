#!/usr/bin/env python3
"""
toymodel_v13, S4 and S5 again with the bit of the replaced pentagon KEPT (variant B).  S4 and S5 (variant A) dropped that bit: the seam replaced a vertex.
Here every pentagon keeps its ring and its bit (the register is {0,1}^12, S6) and the seam is an extra object attached to the replaced pentagon p0 by ONE link
(the hole boundary as a single flux channel), so the law at p0 has one more factor:

        G_{p0} = -Z_{p0} * prod_{5 links at p0} tau^x * tau^x_seam .

Gauge-invariant moves are those of S2.  The seam link s has no pair slot.  Everything is exact on the octahedron (6 bits, 12 links + 1 seam link, 2^13 physical flux
configurations) for the gauge model, and on the icosahedron for the spin and Majorana models.

S4B (gauge model):  total charge parity = seam flux  Pi_s = x_seam  (checked).  At Gamma_s = 0 the seam flux is conserved, the sector Pi = + is EXACTLY the closed model
of S3 (same ground energy, checked) and Pi = - is the same model with odd total charge.  Gap Delta = E_0(-) - E_0(+); string energies eps(d) for d = 1 (the replaced pentagon itself),
2 (its neighbours), 3 (the antipode), with Delta <= eps(d) (variational, checked).
S5B (punctures):  the 12 punctures are unchanged, the seam is a 13th site coupled to p0 only.
  * fusion: 13 spin-1/2 -> total 1/2 has 429 paths (classical), 64 at level 2; variant A had 132 and 32;
  * Heisenberg: 12-spin icosahedron plus a seam spin attached to p0 with J_s: lowest energy by total spin (S_z = 1/2 sector, 1716 states);
  * level 2: the 13-site uniform-flux Majorana matrix (the closed A with one pendant site) has an exact zero mode; with A^2 = -5 I it sits on the seam site (weight 5/6) and on the
    5 neighbours of p0 (1/6 together), and the other 12 singular values are not sqrt 5 any more.

Run:  python3 t13_bitkept.py   (`--tests-only` for the checks; writes results_bitkept.json)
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
import t13_level2 as L2           # noqa: E402

P0 = 0


# ---------------------------------------------------------------------------------------------
# S4B: the gauge model with 6 bits and a seam link on p0
# ---------------------------------------------------------------------------------------------
def build(Gam=1.0, Gs=0.0, gc=0.5, J=1.0, K=0.4, kappa=0.3):
    g = EN.octahedron()
    Ee = g.E                                   # 12 links; link index 12 = the seam link
    n_bits = Ee + 1
    S = np.arange(2 ** n_bits)
    n = np.zeros((len(S), g.V))
    for p in range(g.V):
        par = np.zeros(len(S), int)
        for e in g.star(p):
            par ^= (S >> e) & 1
        if p == P0:
            par ^= (S >> Ee) & 1
        n[:, p] = par
    x = 1 - 2 * ((S[:, None] >> np.arange(Ee)) & 1)
    pres = np.array([n[:, a] * n[:, b] for (a, b) in g.edges]).T
    diag = gc * n.sum(1) - J * (pres * x).sum(1)
    if kappa:
        Z = pres * x
        diag = diag - kappa * 0.5 * np.einsum("se,ef,sf->s", Z, g.W, Z)
    off = sp.csr_matrix((len(S), len(S)))
    for e in range(Ee):
        off = off - Gam * sp.csr_matrix((np.ones(len(S)), (S ^ (1 << e), S)), shape=(len(S),) * 2)
    if Gs:
        off = off - Gs * sp.csr_matrix((np.ones(len(S)), (S ^ (1 << Ee), S)), shape=(len(S),) * 2)
    if K:
        for f in g.faces_e:
            m = sum(1 << e for e in f)
            off = off - K * sp.csr_matrix((np.ones(len(S)), (S ^ m, S)), shape=(len(S),) * 2)
    return g, S, n, (sp.diags(diag) + off).tocsr(), diag


def pi_seam(S, Ee):
    return 1 - 2 * ((S >> Ee) & 1)


def lowest(M, k=1):
    if M.shape[0] <= 400:
        w, v = np.linalg.eigh(M.toarray())
        return w[:k], v[:, :k]
    w, v = sla.eigsh(M, k=k, which="SA", tol=1e-12)
    o = np.argsort(w)
    return w[o], v[:, o]


def sector(H, Pi, sign, k=1):
    idx = np.nonzero(Pi == sign)[0]
    w, v = lowest(H[idx][:, idx], k)
    full = np.zeros(H.shape[0]); full[idx] = v[:, 0]
    return w, full


def string_masks(g):
    """seam link = index g.E.  d=1: p0 itself; d=2: a neighbour a of p0; d=3: the antipode."""
    Ee = g.E
    nb = [p for p in range(g.V) if p != P0 and tuple(sorted((p, P0))) in g.eidx]
    anti = [p for p in range(g.V) if p != P0 and p not in nb][0]
    a = nb[0]
    return {1: 1 << Ee,
            2: (1 << g.eidx[tuple(sorted((a, P0)))]) | (1 << Ee),
            3: (1 << g.eidx[tuple(sorted((anti, a)))]) | (1 << g.eidx[tuple(sorted((a, P0)))]) | (1 << Ee)}


def report(**kw):
    g, S, n, H, diag = build(Gs=0.0, **kw)
    Pi = pi_seam(S, g.E)
    wp, vp = sector(H, Pi, +1, 3)
    wm, vm = sector(H, Pi, -1, 3)
    out = {"E_plus": float(wp[0]), "E_minus": float(wm[0]), "gap": float(wm[0] - wp[0]), "bulk_gap": float(wp[1] - wp[0]), "eps": {}}
    for d, m in string_masks(g).items():
        ps = vp[S ^ m]
        out["eps"][d] = float(ps @ (H @ ps)) - out["E_plus"]
    return out


# ---------------------------------------------------------------------------------------------
# S5B: spins and Majoranas with the seam as a 13th site
# ---------------------------------------------------------------------------------------------
def heis_sector_matrix(n, edges, weights, nup):
    """H = sum w S_i.S_j and S^2 in the basis of bit strings with `nup` ones (S_z = nup - n/2)."""
    states = [s for s in range(2 ** n) if bin(s).count("1") == nup]
    ix = {s: i for i, s in enumerate(states)}
    N = len(states)
    H = np.zeros((N, N)); S2 = np.zeros((N, N))
    for s in states:
        i = ix[s]
        for k, (a, b) in enumerate(edges):
            same = ((s >> a) & 1) == ((s >> b) & 1)
            H[i, i] += weights[k] * (0.25 if same else -0.25)
            if not same:
                H[ix[s ^ ((1 << a) | (1 << b))], i] += weights[k] * 0.5
        for a in range(n):
            for b in range(a + 1, n):
                same = ((s >> a) & 1) == ((s >> b) & 1)
                S2[i, i] += 2 * (0.25 if same else -0.25)
                if not same:
                    S2[ix[s ^ ((1 << a) | (1 << b))], i] += 1.0
        S2[i, i] += 0.75 * n
    return H, S2


def spin_report(Js_list=(0.0, 0.25, 0.5, 1.0)):
    V, edges = L2.icosa()
    out = {}
    for Js in Js_list:
        E = [tuple(e) for e in edges] + [(P0, 12)]
        w = [1.0] * 30 + [Js]
        H, S2 = heis_sector_matrix(13, E, w, 7)           # S_z = +1/2
        ev, v = np.linalg.eigh(H + 0.0123 * S2)
        e = (v * (H @ v)).sum(0)
        q = (v * (S2 @ v)).sum(0)
        by = {}
        for En, qq in zip(e, q):
            Sx = (-1 + math.sqrt(1 + 4 * qq)) / 2
            by.setdefault(int(round(2 * Sx)), []).append(float(En))
        out[Js] = {k: min(v_) for k, v_ in sorted(by.items())}
    return out


def majorana_report(t=1.0):
    A, _ = L2.uniform_flux_signs()
    B = np.zeros((13, 13)); B[:12, :12] = A
    B[P0, 12], B[12, P0] = t, -t
    sv = np.linalg.svd(B, compute_uv=False)
    w, v = np.linalg.eigh(B @ B.T)
    zero = v[:, 0]
    pos = sorted(float(x) for x in sv if x > 1e-9)[::2]           # one of each pair
    nb = [p for p in range(12) if A[P0, p] != 0]
    levels = sorted(-31 / 4 - 0.5 * sum(e * (1 - 2 * nn) for e, nn in zip(pos, ns)) for ns in itertools.product((0, 1), repeat=len(pos)))
    return {"t": t, "modes": pos, "zero_residual": float(np.linalg.norm(B @ zero)), "w_seam": float(zero[12] ** 2),
            "w_neighbours": float(sum(zero[p] ** 2 for p in nb)), "w_p0": float(zero[P0] ** 2), "ground": levels[0], "n_levels": len(levels)}


# ---------------------------------------------------------------------------------------------
def test_seam_flux_is_total_charge_parity():
    g, S, n, H, diag = build()
    par = n.sum(1).astype(int) % 2
    assert ((1 - 2 * par) == pi_seam(S, g.E)).all()


def test_even_sector_is_the_closed_model():
    for kw in (dict(), dict(gc=0.0, K=2.0), dict(Gam=3.0, kappa=1.0)):
        g, S, n, H, diag = build(Gs=0.0, **kw)
        wp, _ = sector(H, pi_seam(S, g.E), +1)
        e_closed, _ = EN.ground(EN.octahedron(), **kw)
        assert abs(wp[0] - e_closed) < 1e-8, (kw, wp[0], e_closed)


def test_gap_bounded_by_strings():
    for kw in (dict(), dict(gc=0.0), dict(Gam=0.2, K=0.0), dict(gc=1.0, K=2.0)):
        r = report(**kw)
        assert r["gap"] <= min(r["eps"].values()) + 1e-9, (kw, r)


def test_fusion_and_zero_mode():
    assert L2.paths(13)[1] == 429 and L2.paths(13, 2)[1] == 64 and L2.paths(11)[1] == 132
    m = majorana_report()
    assert m["zero_residual"] < 1e-9 and abs(m["w_seam"] - 5 / 6) < 1e-9 and abs(m["w_neighbours"] - 1 / 6) < 1e-9 and m["w_p0"] < 1e-12
    assert len(m["modes"]) == 6 and m["n_levels"] == 64
    for t in (0.25, 0.5, 3.0, 10.0):                         # the zero mode moves from the seam onto the rim as the bond grows: variant A is t -> infinity
        mt = majorana_report(t)
        assert abs(mt["w_seam"] - 5 / (5 + t * t)) < 1e-9 and abs(mt["w_neighbours"] - t * t / (5 + t * t)) < 1e-9, (t, mt)
        assert abs(mt["modes"][-1] - math.sqrt(5 + t * t)) < 1e-9 and all(abs(x - math.sqrt(5)) < 1e-9 for x in mt["modes"][:-1])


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
    print("S4B, Gamma_s = 0: odd-charge gap and string energies (d = 1 is the replaced pentagon, 2 its neighbours, 3 the antipode)")
    for kw in GRID:
        r = report(**kw)
        r["params"] = kw
        out["sectors"].append(r)
        print(f"  Gam {kw['Gam']:.1f} g {kw['gc']:.1f} K {kw['K']:.1f} kappa {kw['kappa']:.1f}:  gap {r['gap']:+.4f}  bulk {r['bulk_gap']:.3f}"
              f"   eps(1) {r['eps'][1]:+.4f}  eps(2) {r['eps'][2]:+.4f}  eps(3) {r['eps'][3]:+.4f}")
    print("S4B, Gamma_s > 0 (Gam = 1, g = 0.5, J = 1, K = 0.4, kappa = 0.3)")
    for Gs in (0.0, 0.2, 0.5, 1.0, 2.0):
        g, S, n, H, diag = build(Gs=Gs)
        w, v = lowest(H, 2)
        psi = v[:, 0]
        rec = {"Gs": Gs, "E0": float(w[0]), "gap": float(w[1] - w[0]), "mean_Pi": float((psi ** 2 * pi_seam(S, g.E)).sum()), "mean_charge": float((psi ** 2 * n.sum(1)).sum())}
        out["mixing"].append(rec)
        print(f"  Gamma_s {Gs:.1f}: E0 {rec['E0']:+.5f}  gap {rec['gap']:.4f}  <Pi_s> {rec['mean_Pi']:+.4f}  <sum n_p> {rec['mean_charge']:.4f}")
    print("S5B: 13 punctures")
    print("  paths to total spin 1/2: classical", L2.paths(13)[1], " level 2:", L2.paths(13, 2)[1], "(variant A: 132, 32)")
    sp_ = spin_report()
    out["spin"] = sp_
    for Js, d in sp_.items():
        print(f"  seam spin on p0, J_s = {Js}: lowest energy by 2S", {k: round(v, 5) for k, v in d.items() if k <= 5})
    out["majorana"] = []
    for t in (0.25, 0.5, 1.0):
        m = majorana_report(t)
        out["majorana"].append(m)
        print(f"  level 2, seam bond t = {t}: modes {[round(x, 4) for x in m['modes']]}  zero mode weight: seam {m['w_seam']:.4f}, neighbours of p0 {m['w_neighbours']:.4f}, p0 {m['w_p0']:.1e};  ground {m['ground']:.4f}")
    json.dump(out, open(os.path.join(HERE, "results_bitkept.json"), "w"), indent=1, default=float)


if __name__ == "__main__":
    main(sys.argv[1:])
