#!/usr/bin/env python3
"""
toymodel_v13, stage S3: exact entanglement of the gauge-invariant model on small graphs (K4, the octahedron).

Reduction (**Exact**).  In the basis |z_p> (bits) x |x_e> (links in the tau^x basis) the law G_p = -Z_p prod x_e is diagonal, so the physical space is
spanned by the 2^|E| flux configurations x in {+1,-1}^E, with the bits fixed by them:  z_p = -prod_{e at p} x_e,  i.e.  a cone point carries the
Z2 charge n_p = 1 - sigma_p = 1  iff an odd number of its links have flux -1.  In this basis the terms of H_gauge are

    pair move Y_pq  ->  tau^z_e   (flips x_e, and the two bits follow)      plaquette B_f  ->  flips the three links of the face
    g n_p, J n_e x_e, kappa W n_e n_e' x_e x_e'  ->  diagonal                (n_e = n_p n_q)

so  H_gauge = -Gamma sum_e tau^z_e - K sum_f B_f + (diagonal in x),  a 2^|E| problem (4096 for the octahedron).  The bits carry no information beyond x.

What is measured.  For every vertex set R (all subsets) and every state below the entropy of the subsystem
   A = { bits of R, links with both ends in R }  (+ the cut links ("boundary links") in one variant),
and the entropy of the links of R alone (everything else, bits included, traced out).  They are compared with the bound of
`quantgravbits_arealaw.tex` Eq. app-area-gauss,   S_matter(R) <= (|dR| - 1) ln 2,   |dR| = number of cut links.
The states: ground states of H_gauge on a grid of couplings, and a Haar-random physical state (the control: the gauge law alone gives no bound).

Run:  python3 t13_entropy.py    (`--tests-only` for the checks; the full run writes results_entropy.json)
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
import t13_gauss as G            # noqa: E402
import t13_gauge_h as GH         # noqa: E402


# ---------------------------------------------------------------------------------------------
# graphs
# ---------------------------------------------------------------------------------------------
class Graph:
    def __init__(self, name, P, edges, faces):
        self.name, self.P, self.edges, self.faces = name, np.array(P, float), list(edges), list(faces)
        self.V, self.E = len(P), len(edges)
        self.eidx = {e: i for i, e in enumerate(self.edges)}
        self.faces_e = [[self.eidx[tuple(sorted(p))] for p in ((a, b), (b, c), (a, c))] for a, b, c in faces]
        mid = np.array([(self.P[a] + self.P[b]) / 2 for a, b in self.edges])
        D = np.linalg.norm(mid[:, None] - mid[None], axis=2)
        W = np.zeros_like(D)
        nz = D > 1e-12
        W[nz] = 1 / D[nz]
        self.W = W / W.max()

    def star(self, p):
        return [i for i, e in enumerate(self.edges) if p in e]


def k4():
    P = [(1, 1, 1), (1, -1, -1), (-1, 1, -1), (-1, -1, 1)]
    edges = list(itertools.combinations(range(4), 2))
    faces = [t for t in itertools.combinations(range(4), 3)]
    return Graph("K4", P, edges, faces)


def octahedron():
    P = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]
    edges = [(i, j) for i in range(6) for j in range(i + 1, 6) if i // 2 != j // 2]
    faces = [(a, b, c) for a in (0, 1) for b in (2, 3) for c in (4, 5)]
    return Graph("octahedron", P, edges, faces)


# ---------------------------------------------------------------------------------------------
# the physical space: flux configurations
# ---------------------------------------------------------------------------------------------
def bits_of(s, n):
    return (s >> np.arange(n)) & 1


def charges(g):
    """n[s, p] = 1 iff an odd number of links at p carry flux -1 (bit e of s set = x_e = -1)."""
    S = np.arange(2 ** g.E)
    n = np.zeros((len(S), g.V), np.int8)
    for p in range(g.V):
        par = np.zeros(len(S), np.int8)
        for e in g.star(p):
            par ^= ((S >> e) & 1).astype(np.int8)
        n[:, p] = par
    return n


def hamiltonian(g, Gam=1.0, gc=0.5, J=1.0, K=0.4, kappa=0.3):
    S = np.arange(2 ** g.E)
    n = charges(g)
    ne = np.array([n[:, a] * n[:, b] for (a, b) in g.edges]).T          # n_e = n_p n_q
    x = 1 - 2 * ((S[:, None] >> np.arange(g.E)) & 1)                    # +-1
    diag = gc * n.sum(1) - J * (ne * x).sum(1)
    if kappa:
        Z = ne * x
        diag = diag - kappa * 0.5 * np.einsum("se,ef,sf->s", Z, g.W, Z)
    H = sp.diags(diag.astype(float))
    off = sp.csr_matrix((len(S), len(S)))
    for e in range(g.E):
        off = off - Gam * sp.csr_matrix((np.ones(len(S)), (S ^ (1 << e), S)), shape=(len(S),) * 2)
    for f in g.faces_e:
        m = sum(1 << e for e in f)
        off = off - K * sp.csr_matrix((np.ones(len(S)), (S ^ m, S)), shape=(len(S),) * 2)
    return (H + off).tocsr()


def ground(g, **kw):
    H = hamiltonian(g, **kw)
    if H.shape[0] <= 300:
        w, v = np.linalg.eigh(H.toarray())
        return w[0], v[:, 0]
    w, v = sla.eigsh(H, k=1, which="SA", tol=1e-12)
    return w[0], v[:, 0]


def embed(g, psi):
    """psi over flux configurations -> amplitude array over (bits sigma_0.., link qubits x_0..): index = z-bits then x-bits (axis order)."""
    n = charges(g)
    T = np.zeros((2,) * (g.V + g.E))
    for s in np.nonzero(np.abs(psi) > 1e-15)[0]:
        sig = tuple(int(1 - n[s, p]) for p in range(g.V))                # sigma = 1 - n
        xs = tuple(int(b) for b in bits_of(s, g.E))
        T[sig + xs] = psi[s]
    return T


def entropy_of(T, keep):
    """von Neumann entropy (nats) of the marginal of the pure state tensor T on the qubit axes `keep`."""
    nax = T.ndim
    rest = [a for a in range(nax) if a not in keep]
    M = np.transpose(T, list(keep) + rest).reshape(2 ** len(keep), -1)
    s = np.linalg.svd(M, compute_uv=False) ** 2
    s = s[s > 1e-14]
    return float(-(s * np.log(s)).sum())


def cut_data(g, R):
    R = set(R)
    inner = [i for i, (a, b) in enumerate(g.edges) if a in R and b in R]
    cut = [i for i, (a, b) in enumerate(g.edges) if (a in R) != (b in R)]
    return inner, cut


def entropies(g, T, R):
    inner, cut = cut_data(g, R)
    bitsR = [p for p in range(g.V) if p in R]
    ax = lambda es: [g.V + e for e in es]
    out = {
        "cut": len(cut),
        "bits_inner": entropy_of(T, bitsR + ax(inner)),                       # R's bits and interior links
        "bits_inner_cut": entropy_of(T, bitsR + ax(inner + cut)),             # ... and the cut links
        "links_inner": entropy_of(T, ax(inner)) if inner else 0.0,            # matter inside R only
        "links_inner_cut": entropy_of(T, ax(inner + cut)),
    }
    return out


def geometry_matter(g, T):
    """entropy between all bits and all links = Shannon entropy of P(sigma) (bits are a function of the fluxes)."""
    S = entropy_of(T, list(range(g.V)))
    # Shannon entropy of the bit distribution
    M = T.reshape(2 ** g.V, -1)
    P = (M ** 2).sum(1)
    P = P[P > 1e-15]
    return S, float(-(P * np.log(P)).sum())


def random_physical(g, seed=1):
    rng = np.random.default_rng(seed)
    v = rng.normal(size=2 ** g.E)
    return v / np.linalg.norm(v)


def subsets(g):
    for r in range(1, g.V):
        for R in itertools.combinations(range(g.V), r):
            yield R


def scan(g, state, quantities=("bits_inner", "bits_inner_cut", "links_inner", "links_inner_cut")):
    T = embed(g, state)
    rows = []
    for R in subsets(g):
        d = entropies(g, T, R)
        d["R"] = list(R)
        bound = max(d["cut"] - 1, 0) * math.log(2)
        d["bound"] = bound
        rows.append(d)
    return rows


def worst_ratio(rows, q):
    """max over R of S/(bound) where the bound is positive; and the max excess S - bound."""
    r = [(x[q] / x["bound"]) for x in rows if x["bound"] > 0]
    ex = [(x[q] - x["bound"]) for x in rows]
    return (max(r) if r else float("nan")), max(ex)


# ---------------------------------------------------------------------------------------------
def test_reduction_matches_the_pauli_model_on_k4():
    g = k4()
    e, _ = ground(g)
    ref = GH.k4_report()["ground"]
    assert abs(e - ref) < 1e-9, (e, ref)
    # the lowest levels agree too
    H = hamiltonian(g).toarray()
    w = np.linalg.eigvalsh(H)
    assert np.allclose(w[:6], GH.k4_report()["low"], atol=2e-6), (w[:6], GH.k4_report()["low"])


def test_charge_parity_and_dimension():
    for g in (k4(), octahedron()):
        n = charges(g)
        assert n.shape[0] == 2 ** g.E and (n.sum(1) % 2 == 0).all()          # an even number of charges in every physical state
        assert len({tuple(r) for r in n}) == 2 ** (g.V - 1)                  # every even charge pattern occurs: 2^(V-1) tilings
        for i, (a, b) in enumerate(g.edges):
            assert abs(g.W[i, i]) == 0


def test_geometry_matter_entropy_is_shannon():
    g = k4()
    for seed in (1, 2, 3):
        T = embed(g, random_physical(g, seed))
        S, H = geometry_matter(g, T)
        assert abs(S - H) < 1e-10, (S, H)
    e, v = ground(g)
    S, H = geometry_matter(g, embed(g, v))
    assert abs(S - H) < 1e-10 and S > 0


def test_complement_and_purity():
    g = k4()
    T = embed(g, ground(g)[1])
    # the bit/link bipartition of R and of its complement agree when the cut links go to the same side
    inner_R, cut = cut_data(g, (0,))
    a = entropy_of(T, [0])                                                   # bit 0 alone
    comp = entropy_of(T, [1, 2, 3] + [g.V + i for i in range(g.E)])
    assert abs(a - comp) < 1e-10


def sector_entropies(g, T, R, with_cut=True):
    """Charge-resolved entropies.  The charge of R, Q_R = sum_{p in R} n_p mod 2, is a function of R's bits, so rho_A is block diagonal in it and
    S(A) = H(P_Q) + sum_Q P_Q S_Q  (checked).  Returns (S, H(P_Q), {Q: (P_Q, S_Q)})."""
    inner, cut = cut_data(g, R)
    bitsR = sorted(R)
    keepA = bitsR + [g.V + e for e in inner + (cut if with_cut else [])]
    idx = np.indices((2,) * len(bitsR)).reshape(len(bitsR), -1).T
    Sq = {}
    for Q in (0, 1):
        T2 = T.copy()
        for sig in idx:
            if (len(bitsR) - int(sig.sum())) % 2 != Q:                  # n_p = 1 - sigma_p
                sl = [slice(None)] * T.ndim
                for a, b in zip(bitsR, sig):
                    sl[a] = int(b)
                T2[tuple(sl)] = 0
        P = float((T2 ** 2).sum())
        if P > 1e-14:
            Sq[Q] = (P, entropy_of(T2 / math.sqrt(P), keepA))
    H = -sum(p * math.log(p) for p, _ in Sq.values())
    S = entropy_of(T, keepA)
    assert abs(S - (H + sum(p * s for p, s in Sq.values()))) < 1e-9
    return S, H, Sq


def bound_report(g, state):
    """Over all R: the largest excess of S over (|dR|-1) ln2 (the bound as written), of the sector entropies S_Q over it, and of S over |dR| ln2."""
    T = embed(g, state)
    ex_total = ex_sector = ex_cut = -9.0
    where = []
    for R in subsets(g):
        _, cut = cut_data(g, R)
        S, H, Sq = sector_entropies(g, T, R)
        b = max(len(cut) - 1, 0) * math.log(2)
        ex_total = max(ex_total, S - b)
        ex_cut = max(ex_cut, S - len(cut) * math.log(2))
        ex_sector = max(ex_sector, max(s for _, s in Sq.values()) - b)
        if S - b > 1e-9:
            where.append((len(R), len(cut)))
    return {"excess_stated_bound": ex_total, "excess_sector_bound": ex_sector, "excess_cut_bound": ex_cut, "violating_R": sorted(set(where))}


def test_stated_bound_fails_for_the_uniform_state():
    """Gamma -> infinity (no other term): the uniform superposition of all flux configurations.  For one vertex R = {p}, A = its bit and its links:
    S = |dR| ln 2 exactly, one ln 2 above the bound of the paper."""
    for g in (k4(), octahedron()):
        v = np.ones(2 ** g.E) / math.sqrt(2 ** g.E)
        T = embed(g, v)
        d = entropies(g, T, (0,))
        assert d["cut"] == len(g.star(0))
        assert abs(d["bits_inner_cut"] - len(g.star(0)) * math.log(2)) < 1e-10
        r = bound_report(g, v)
        assert r["excess_stated_bound"] > 0.69 and r["violating_R"] == [(1, len(g.star(0)))], r


def test_charge_resolved_bound_on_ground_states():
    """For every R and every ground state of the grid, each charge sector has S_Q <= (|dR|-1) ln 2 (so S <= (|dR|-1) ln 2 + H(P_Q) <= |dR| ln 2)."""
    g = k4()
    for kw in GRID[::7]:
        r = bound_report(g, ground(g, **kw)[1])
        assert r["excess_sector_bound"] < 1e-9 and r["excess_cut_bound"] < 1e-9, (kw, r)


def test_sector_bound_is_not_a_consequence_of_the_law_alone():
    """A random physical state of the octahedron breaks the sector bound: the gauge law alone gives no area law."""
    g = octahedron()
    r = bound_report(g, random_physical(g, 7))
    assert r["excess_sector_bound"] > 0.3, r


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(f"{len(tests)} checks passed")


GRID = [dict(Gam=G_, gc=g_, J=1.0, K=K_, kappa=k_) for G_ in (0.2, 1.0, 3.0) for g_ in (0.0, 0.5) for K_ in (0.0, 0.4, 2.0)
        for k_ in (0.0, 0.3, 1.0)]


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = {}
    for g in (k4(), octahedron()):
        res = {"states": []}
        for kw in GRID:
            e, v = ground(g, **kw)
            T = embed(g, v)
            S_gm, H_sh = geometry_matter(g, T)
            rec = {"params": kw, "E0": float(e), "S_geom_matter": S_gm, "shannon": H_sh}
            rec.update(bound_report(g, v))
            res["states"].append(rec)
        res["random"] = bound_report(g, random_physical(g, 7))
        rows = scan(g, random_physical(g, 7))
        res["random_rows"] = rows
        res["uniform"] = bound_report(g, np.ones(2 ** g.E) / math.sqrt(2 ** g.E))
        out[g.name] = res
        st = res["states"]
        viol = [x for x in st if x["excess_stated_bound"] > 1e-9]
        print(f"{g.name}: {len(st)} ground states of the grid")
        print(f"   bound as stated, S(A) <= (|dR|-1) ln2 : violated in {len(viol)}, worst excess {max(x['excess_stated_bound'] for x in st):.4f}"
              f" (ln2 = {math.log(2):.4f}), at R of (size, cut) = {sorted({w for x in viol for w in x['violating_R']})}")
        print(f"   per charge sector, S_Q <= (|dR|-1) ln2 : worst excess {max(x['excess_sector_bound'] for x in st):+.2e}")
        print(f"   S(A) <= |dR| ln2                       : worst excess {max(x['excess_cut_bound'] for x in st):+.2e}")
        print(f"   uniform state: stated-bound excess {res['uniform']['excess_stated_bound']:.4f}; random state: sector-bound excess {res['random']['excess_sector_bound']:+.4f}")
        print(f"   geometry-matter entropy equals Shannon entropy of P(sigma) in all {len(st)}: {all(abs(x['S_geom_matter']-x['shannon'])<1e-9 for x in st)}")
    json.dump(out, open(os.path.join(HERE, "results_entropy.json"), "w"), indent=1, default=float)


if __name__ == "__main__":
    main(sys.argv[1:])
