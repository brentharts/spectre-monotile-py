#!/usr/bin/env python3
"""toymodel_v15, S6 to S9 of PLAN.md.

S6.  Two layers.  One Majorana mode per tile of two consecutive levels of the Spectre substitution, coupled
     between the layers by the area of their overlap (v14 S9, spectre_overlap.py) with the bond pointing from
     the older level to the newer.  Question: does "which layer is the older" give a quantity that is odd
     under complex conjugation?

S7.  A drive that is odd under time reversal.  On the Ising form of the gauged model (S2c) on the icosahedron:
     H0 = -sum Z Z - (g/2) sum X, the hand chi4 (the paper's four-bit term; a bit is X here), a drive
     D = sum_<pq> (Y_p Z_q + Z_p Y_q) on links and D2 = sum over faces and corners X_a (Y_b Z_c + Z_b Y_c)
     (gauge-invariant, even under reflections, odd under conjugation: pair moves with a phase set by the
     bits), and the circulation J = sum over faces of the triple product of the three spins (odd under
     both).  Which expectation values respond to which fields.

S8.  One state space for links and Majoranas, on K4.  Operators S_pq on the six link fluxes with the algebra
     of the bilinears i g_p g_q: the pair move times fluxes of neighbouring links.

S9.  Two holes.  Energy of two holes against two single holes, and the splitting of their two unpaired modes,
     against the distance: the level-2 Majorana model on icosahedral registers of 12 to 162 bits, and the
     gauged model on the octahedron.

    python3 t15_s6_s9.py [--tests-only]
"""
from __future__ import annotations

import itertools
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sla

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v13"))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v14"))
sys.path.insert(0, HERE)
import t13_square_sphere as SQ  # noqa: E402
import t13_majorana_gap as MG  # noqa: E402
import t13_entropy as V13  # noqa: E402


def edges_of(tri):
    return sorted({tuple(sorted((t[i], t[(i + 1) % 3]))) for t in tri for i in range(3)})


# ----------------------------------------------------------------------------------------------- S6
def bilayer(k, rule="trace", seed=0, inter=1.0):
    """skew matrix of the two layers of step k: old tiles first, then new.  Within a layer: tiles sharing an edge, oriented by `rule`
    ("trace": from the earlier tile to the later; "random").  Between layers: overlap area / tile area, from old to new, times `inter`."""
    import t14_overlap as OV
    from scipy.spatial import cKDTree
    rows = OV.displacements(k)
    polys = [[np.array(V, float) for _, V in OV.SO.patch(kk)] for kk in (k, k + 1)]
    na, nb = len(polys[0]), len(polys[1])
    A = np.zeros((na + nb, na + nb))
    rng = np.random.default_rng(seed)
    for off, P in ((0, polys[0]), (na, polys[1])):
        mids, owner = [], []
        for i, V in enumerate(P):
            mids.append(0.5 * (V + np.roll(V, -1, axis=0)))
            owner += [i] * len(V)
        mids = np.vstack(mids)
        owner = np.array(owner)
        for a, b in {tuple(sorted(x)) for x in owner[cKDTree(mids).query_pairs(1e-6, output_type="ndarray")] if x[0] != x[1]}:
            s = 1.0 if rule == "trace" else float(rng.choice([-1, 1]))
            A[off + a, off + b], A[off + b, off + a] = s, -s
    area = abs(0.5 * np.sum(polys[0][0][:, 0] * np.roll(polys[0][0][:, 1], -1) - polys[0][0][:, 1] * np.roll(polys[0][0][:, 0], -1)))
    W = np.zeros((na, nb))
    unpaired_old, unpaired_new = set(), set()
    for r in rows:
        W[r[4], r[5]] += r[0] / area
        if r[3] != 0:
            unpaired_old.add(r[4])
            unpaired_new.add(r[5])
    A[:na, na:] = inter * W
    A[na:, :na] = -inter * W.T
    return A, na, nb, W, unpaired_old, unpaired_new


def triangle_fluxes(A, na):
    """i^3 times the product of the signs round every triangle with tiles of both layers: {triangle: +1 or -1} (the flux is this times i)"""
    n = len(A)
    nz = [set(np.nonzero(A[i])[0]) for i in range(n)]
    out = {}
    for a in range(na):
        for b in nz[a]:
            if b < na:
                continue
            for c in nz[a] & nz[b]:
                if c > a and c < na or c > b:
                    t = tuple(sorted((a, b, c)))
                    x, y, z = t
                    out[t] = int(np.sign(A[x, y] * A[y, z] * A[z, x]))
    return out


def bilayer_report(k):
    A, na, nb, W, uo, un = bilayer(k)
    n = na + nb
    out = {"step": k, "old_tiles": na, "new_tiles": nb, "interlayer_bonds": int(np.count_nonzero(W)), "old_tiles_touching_unpaired_fragments": len(uo), "new_tiles_touching_unpaired_fragments": len(un)}
    # interlayer coupling alone: gauge-equivalent to a real symmetric matrix
    B = np.zeros((n, n))
    B[:na, na:], B[na:, :na] = W, -W.T
    D = np.diag(np.concatenate([np.ones(na), 1j * np.ones(nb)]))
    M = D @ (1j * B) @ D.conj().T
    out["interlayer_alone_is_real_after_a_change_of_phase"] = bool(np.allclose(M.imag, 0))
    # exchanging older and newer (reversing every interlayer bond) is the change of sign of one layer
    res = {}
    for rule in ("trace", "random"):
        A1 = bilayer(k, rule, seed=3)[0]
        A2 = bilayer(k, rule, seed=3, inter=-1.0)[0]
        G = np.diag(np.concatenate([np.ones(na), -np.ones(nb)]))
        f1, f2 = triangle_fluxes(A1, na), triangle_fluxes(A2, na)
        res[rule] = {"reversed_is_a_gauge_change": bool(np.allclose(G @ A1 @ G, A2)), "mixed_triangles": len(f1), "fluxes_unchanged": f1 == f2,
                     "share_of_mixed_triangles_with_flux_plus_i": float(np.mean([v > 0 for v in f1.values()])) if f1 else None,
                     "spectrum_unchanged": bool(np.allclose(np.sort(np.linalg.svd(A1, compute_uv=False)), np.sort(np.linalg.svd(A2, compute_uv=False))))}
    out["rules"] = res
    # where the low modes sit
    w, v = np.linalg.eigh(1j * A)
    low = np.argsort(np.abs(w))[:10]
    wt = (np.abs(v[:, low]) ** 2).mean(1)
    idx = sorted(uo) + [na + j for j in un]
    out["share_of_tiles_on_the_unpaired_frontier"] = len(idx) / n
    out["weight_of_the_ten_lowest_modes_there"] = float(wt[idx].sum())
    return out


# ----------------------------------------------------------------------------------------------- S7
class Icosa:
    def __init__(self):
        S = SQ.Surface("icosahedron", 1, 0)
        self.nv, self.tri = S.nv, S.tri
        self.P = np.array(S.pos, float)[:S.nv]
        self.E = edges_of(S.tri)
        dim = 2 ** self.nv
        self.dim = dim
        idx = np.arange(dim)
        self.X = [sp.csr_matrix((np.ones(dim), (idx ^ (1 << p), idx)), shape=(dim, dim)) for p in range(self.nv)]
        self.Z = [sp.diags(1.0 - 2 * ((idx >> p) & 1)).tocsr() for p in range(self.nv)]
        self.Y = [(1j * self.X[p] @ self.Z[p]).tocsr() for p in range(self.nv)]
        self.adj = defaultdict(set)
        for a, b in self.E:
            self.adj[a].add(b)
            self.adj[b].add(a)

    def h0(self, g):
        H = sp.csr_matrix((self.dim, self.dim))
        for a, b in self.E:
            H = H - self.Z[a] @ self.Z[b]
        for p in range(self.nv):
            H = H - 0.5 * g * self.X[p]
        return H

    def paths(self):
        """paths a-b-c-d from a vertex to its antipode, with +1 if the path turns left at b (seen from outside) and -1 if right"""
        out = []
        for a in range(self.nv):
            d = int(np.argmin(self.P @ self.P[a]))
            for b in self.adj[a]:
                for c in self.adj[b] & self.adj[d]:
                    out.append((a, b, c, d, int(np.sign(np.linalg.det(np.array([self.P[b], self.P[a] - self.P[b], self.P[c] - self.P[b]]))))))
        return out

    def chi4(self):
        H = sp.csr_matrix((self.dim, self.dim))
        for a, b, c, d, h in self.paths():
            H = H + h * self.X[a] @ self.X[b] @ self.X[c] @ self.X[d]
        return H

    def drive(self):
        H = sp.csr_matrix((self.dim, self.dim), dtype=complex)
        for a, b in self.E:
            H = H + self.Y[a] @ self.Z[b] + self.Z[a] @ self.Y[b]
        return H

    def drive2(self):
        """sum over faces and their three corners a of X_a (Y_b Z_c + Z_b Y_c): a pair move on bc with a phase that also depends on the bit at a"""
        H = sp.csr_matrix((self.dim, self.dim), dtype=complex)
        X, Y, Z = self.X, self.Y, self.Z
        for t in self.tri:
            for a, b, c in ((t[0], t[1], t[2]), (t[1], t[2], t[0]), (t[2], t[0], t[1])):
                H = H + X[a] @ (Y[b] @ Z[c] + Z[b] @ Y[c])
        return H

    def rotated_real_form(self, g, lam):
        """-sum (a Z Z + b Y Y) - (g/2) sum X with a, b the eigenvalues of [[1, -lam], [-lam, 0]]: what h0 + lam * drive is after a rotation of every spin about X"""
        a, b = np.linalg.eigvalsh(np.array([[1.0, -lam], [-lam, 0.0]]))[::-1]
        H = sp.csr_matrix((self.dim, self.dim), dtype=complex)
        for p, q in self.E:
            H = H - a * self.Z[p] @ self.Z[q] - b * self.Y[p] @ self.Y[q]
        for p in range(self.nv):
            H = H - 0.5 * g * self.X[p]
        return H

    def circulation(self):
        H = sp.csr_matrix((self.dim, self.dim), dtype=complex)
        X, Y, Z = self.X, self.Y, self.Z
        for t in self.tri:
            a, b, c = t
            if np.linalg.det(self.P[[a, b, c]]) < 0:
                b, c = c, b
            H = H + X[a] @ (Y[b] @ Z[c] - Z[b] @ Y[c]) + Y[a] @ (Z[b] @ X[c] - X[b] @ Z[c]) + Z[a] @ (X[b] @ Y[c] - Y[b] @ X[c])
        return H

    def reflection(self):
        """the permutation of the configurations induced by a mirror of the icosahedron"""
        n = np.cross(self.P[0], self.P[min(self.adj[0])])
        n = n / np.linalg.norm(n)
        Qp = self.P @ (np.eye(3) - 2 * np.outer(n, n)).T
        perm = [int(np.argmin(np.linalg.norm(self.P - q, axis=1))) for q in Qp]
        idx = np.arange(self.dim)
        new = np.zeros(self.dim, dtype=np.int64)
        for p in range(self.nv):
            new |= ((idx >> p) & 1) << perm[p]
        return sp.csr_matrix((np.ones(self.dim), (new, idx)), shape=(self.dim, self.dim))


def ground(H, P):
    """ground state in the sector where the flip of all spins is +1"""
    w, v = sla.eigsh((P.T @ H @ P).astype(complex), k=3, which="SA", tol=1e-12)
    o = np.argsort(w)
    return float(w[o[0]]), P @ v[:, o[0]], float(w[o[1]] - w[o[0]])


def drive_report(g=2.0):
    from t15_open import even_projector
    ic = Icosa()
    P = even_projector(ic.nv)
    H0, chi, D, D2, J, R = ic.h0(g), ic.chi4(), ic.drive(), ic.drive2(), ic.circulation(), ic.reflection()
    ev = lambda O, psi: float(np.real(np.vdot(psi, O @ psi)))
    out = {"g": g, "paths": len(ic.paths()), "symmetries": {
        "chi4_odd_under_the_mirror": bool(abs(R @ chi @ R.T + chi).max() < 1e-9),
        "link_drive_even_under_the_mirror": bool(abs(R @ D @ R.T - D).max() < 1e-9), "link_drive_imaginary": bool(abs(D.real).max() < 1e-12),
        "face_drive_even_under_the_mirror": bool(abs(R @ D2 @ R.T - D2).max() < 1e-9), "face_drive_imaginary": bool(abs(D2.real).max() < 1e-12),
        "circulation_odd_under_the_mirror": bool(abs(R @ J @ R.T + J).max() < 1e-9), "circulation_imaginary": bool(abs(J.real).max() < 1e-12)}, "link_drive": [], "face_drive": []}
    lam = 0.3
    w1 = np.sort(sla.eigsh((P.T @ (H0 + lam * D) @ P).astype(complex), k=6, which="SA", tol=1e-12)[0])
    w2 = np.sort(sla.eigsh((P.T @ ic.rotated_real_form(g, lam) @ P).astype(complex), k=6, which="SA", tol=1e-12)[0])
    out["link_drive_is_a_rotation_of_the_spins"] = bool(np.allclose(w1, w2, atol=1e-8))
    for name, Dr in (("link_drive", D), ("face_drive", D2)):
        for mu, la in ((0, 0.1), (0.05, 0), (0.05, 0.1), (-0.05, 0.1), (0.05, -0.1), (0.025, 0.1), (0.05, 0.05)):
            E0, psi, gap = ground(H0 + mu * chi + la * Dr, P)
            out[name].append({"mu": mu, "lambda": la, "gap": gap, "chi4": ev(chi, psi), "circulation": ev(J, psi)})
    return out


# ----------------------------------------------------------------------------------------------- S8
def unify_k4():
    nv = 4
    E = [(a, b) for a in range(4) for b in range(a + 1, 4)]
    m = len(E)
    dim = 2 ** m
    idx = np.arange(dim)
    x = [np.diag(1.0 - 2 * ((idx >> e) & 1)) for e in range(m)]                 # flux of link e
    F = []
    for e in range(m):                                                           # the pair move: flip of link e
        f = np.zeros((dim, dim))
        f[idx ^ (1 << e), idx] = 1
        F.append(f)
    adjacent = lambda e, f: e != f and len(set(E[e]) & set(E[f])) == 1
    dress = {e: [f for f in range(m) if adjacent(e, f) and f < e] for e in range(m)}
    S = []
    for e in range(m):
        s = F[e].copy()
        for f in dress[e]:
            s = s @ x[f]
        S.append(s)
    out = {"dressing": {str(E[e]): [str(E[f]) for f in dress[e]] for e in range(m)}}
    out["hermitian_and_square_to_one"] = bool(all(np.allclose(s, s.T) and np.allclose(s @ s, np.eye(dim)) for s in S))
    ok = True
    for e in range(m):
        for f in range(e + 1, m):
            sign = -1 if adjacent(e, f) else 1
            ok = ok and np.allclose(S[e] @ S[f], sign * S[f] @ S[e])
    out["anticommute_exactly_when_the_links_share_a_vertex"] = bool(ok)
    # triangle constraints: for a < b < c the Majoranas give (i g_a g_b)(i g_b g_c)(i g_a g_c) = +i
    ix = {e: i for i, e in enumerate(E)}
    Mf, faces = [], list(itertools.combinations(range(nv), 3))
    for a, b, c in faces:
        W = S[ix[(a, b)]] @ S[ix[(b, c)]] @ S[ix[(a, c)]]
        Mf.append(-1j * W)                                                         # should be +1
    out["constraints_hermitian_commuting_central"] = bool(all(np.allclose(M, M.conj().T) and np.allclose(M @ M, np.eye(dim)) for M in Mf)
                                                          and all(np.allclose(M @ N, N @ M) for M in Mf for N in Mf) and all(np.allclose(M @ s, s @ M) for M in Mf for s in S))
    P = np.eye(dim, dtype=complex)
    for M in Mf:
        P = P @ (np.eye(dim) + M) / 2
    out["dimension_of_the_constrained_space"] = int(round(np.trace(P).real))
    # each constraint as (plaquette flip) x (fluxes) x phase
    desc = []
    for (a, b, c), M in zip(faces, Mf):
        flip = F[ix[(a, b)]] @ F[ix[(b, c)]] @ F[ix[(a, c)]]
        Dg = flip.T @ M                                                            # diagonal
        d = np.diag(Dg)
        assert np.allclose(Dg, np.diag(d))
        which = [str(E[e]) for e in range(m) if not np.isclose(d[1 << e] / d[0], 1)]
        desc.append({"face": [a, b, c], "phase": [float(np.real(d[0])), float(np.imag(d[0]))], "fluxes": which})
    out["constraints_as_plaquette_flip_times_fluxes"] = desc
    # compare with the Majoranas
    from t15_more import gammas
    g = gammas(4)
    T = [1j * g[a] @ g[b] for a, b in E]
    same = True
    w, v = np.linalg.eigh((P + P.conj().T) / 2)
    Qc = v[:, w > 0.5]
    dc = Qc.shape[1]
    Sc = [Qc.conj().T @ s @ Qc for s in S]
    for mask in range(2 ** m):
        a, b = np.eye(dc, dtype=complex), np.eye(4, dtype=complex)
        for e in range(m):
            if (mask >> e) & 1:
                a, b = a @ Sc[e], b @ T[e]
        if abs(np.trace(a) / dc - np.trace(b) / 4) > 1e-9:
            same = False
    out["same_traces_of_all_64_products_as_the_bilinears"] = same
    A = np.array(MG.kasteleyn([(0, 1, 2), (0, 3, 1), (1, 3, 2), (0, 2, 3)], 4), float)
    Hm = sum(-0.5 * A[a, b] * T[i] for i, (a, b) in enumerate(E))
    Hl = sum(-0.5 * A[a, b] * Sc[i] for i, (a, b) in enumerate(E))
    em, el = np.linalg.eigvalsh(Hm), np.linalg.eigvalsh(Hl)
    out["majorana_levels"] = sorted(set(np.round(em, 6).tolist()))
    out["link_levels_on_the_constrained_space"] = sorted(set(np.round(el, 6).tolist()))
    out["spectra_agree_up_to_multiplicity"] = bool(set(np.round(em, 6)) == set(np.round(el, 6)) and all(np.isclose(np.sum(np.isclose(el, x)) / dc, np.sum(np.isclose(em, x)) / 4) for x in set(np.round(em, 6))))
    return out


# ----------------------------------------------------------------------------------------------- S9
def majorana_energy(A, holes=()):
    keep = [p for p in range(len(A)) if p not in holes]
    s = np.linalg.svd(A[np.ix_(keep, keep)], compute_uv=False)
    return -0.25 * float(s.sum()), float(s.min())


def graph_distance(nv, E):
    D = np.full((nv, nv), 1e9)
    np.fill_diagonal(D, 0)
    for a, b in E:
        D[a, b] = D[b, a] = 1
    for k in range(nv):
        D = np.minimum(D, D[:, [k]] + D[[k], :])
    return D.astype(int)


def two_holes_majorana(a, b=0, pairs=400, seed=0):
    S = SQ.Surface("icosahedron", a, b)
    nv = S.nv
    E = edges_of(S.tri)
    A = np.array(MG.kasteleyn(S.tri, nv), float)
    D = graph_distance(nv, E)
    E0, _ = majorana_energy(A)
    one = {p: majorana_energy(A, (p,))[0] for p in range(nv)}
    rng = np.random.default_rng(seed)
    allpairs = [(p, q) for p in range(nv) for q in range(p + 1, nv)]
    if len(allpairs) > pairs:
        near = [x for x in allpairs if D[x] <= 2]
        far = [allpairs[i] for i in rng.choice(len(allpairs), pairs, replace=False)]
        allpairs = sorted(set(near[:pairs] + far))
    by = defaultdict(list)
    for p, q in allpairs:
        e2, smin = majorana_energy(A, (p, q))
        by[int(D[p, q])].append((e2 - one[p] - one[q] + E0, smin))
    return {"bits": nv, "energy_closed": E0, "cost_of_one_hole_min_max": [float(min(one.values()) - E0), float(max(one.values()) - E0)],
            "by_distance": {str(d): {"pairs": len(v), "binding_mean": float(np.mean([x[0] for x in v])), "binding_min": float(min(x[0] for x in v)), "binding_max": float(max(x[0] for x in v)),
                                     "splitting_mean": float(np.mean([x[1] for x in v])), "splitting_max": float(max(x[1] for x in v))} for d, v in sorted(by.items())}}


def two_holes_gauge(**kw):
    from t15_open import lowest
    g = V13.octahedron()

    def H(holes):
        S = np.arange(2 ** g.E)
        n = V13.charges(g).astype(float)
        for r in holes:
            n[:, r] = 0
        ne = np.array([n[:, a] * n[:, b] for (a, b) in g.edges]).T
        x = 1 - 2 * ((S[:, None] >> np.arange(g.E)) & 1)
        diag = kw["gc"] * n.sum(1) - kw["J"] * (ne * x).sum(1)
        if kw["kappa"]:
            Zm = ne * x
            diag = diag - kw["kappa"] * 0.5 * np.einsum("se,ef,sf->s", Zm, g.W, Zm)
        M = sp.diags(diag.astype(float)).tocsr()
        for e in range(g.E):
            M = M - kw["Gam"] * sp.csr_matrix((np.ones(len(S)), (S ^ (1 << e), S)), shape=(len(S),) * 2)
        for f in g.faces_e:
            m_ = sum(1 << e for e in f)
            M = M - kw["K"] * sp.csr_matrix((np.ones(len(S)), (S ^ m_, S)), shape=(len(S),) * 2)
        return float(lowest(M.tocsr())[0][0])
    E0, E1 = H(()), H((0,))
    adj = g.edges[0]
    opp = (0, 1)                                          # vertices 2k and 2k + 1 are opposite in t13_entropy.octahedron
    nb = (0, 2)
    assert tuple(sorted(nb)) in [tuple(sorted(e)) for e in g.edges] and tuple(sorted(opp)) not in [tuple(sorted(e)) for e in g.edges]
    return {"couplings": kw, "closed": E0, "one_hole": E1, "binding_neighbours": H(nb) - 2 * E1 + E0, "binding_opposite": H(opp) - 2 * E1 + E0}


# ---------------------------------------------------------------------------------------------
def test_bilayer_older_and_newer_is_a_gauge_choice():
    r = bilayer_report(1)
    assert r["interlayer_alone_is_real_after_a_change_of_phase"]
    for rule in ("trace", "random"):
        assert r["rules"][rule]["reversed_is_a_gauge_change"] and r["rules"][rule]["fluxes_unchanged"] and r["rules"][rule]["spectrum_unchanged"] and r["rules"][rule]["mixed_triangles"] > 0


def test_link_drive_is_removable_and_face_drive_is_not():
    r = drive_report(8.0)
    assert all(r["symmetries"].values()) and r["link_drive_is_a_rotation_of_the_spins"]
    assert all(abs(x["circulation"]) < 1e-7 for x in r["link_drive"])
    f = {(x["mu"], x["lambda"]): x["circulation"] for x in r["face_drive"]}
    assert abs(f[(0, 0.1)]) < 1e-7 and abs(f[(0.05, 0)]) < 1e-7 and abs(f[(0.05, 0.1)]) > 1e-5
    assert abs(f[(0.05, 0.1)] + f[(-0.05, 0.1)]) < 1e-8 and abs(f[(0.05, 0.1)] + f[(0.05, -0.1)]) < 1e-8


def test_icosahedron_operators():
    ic = Icosa()
    assert len(ic.paths()) == 120 and sum(h for *_, h in ic.paths()) == 0
    R = ic.reflection()
    assert abs(R @ ic.h0(1.0) @ R.T - ic.h0(1.0)).max() < 1e-9


def test_links_carry_the_bilinear_algebra_on_k4():
    r = unify_k4()
    assert r["hermitian_and_square_to_one"] and r["anticommute_exactly_when_the_links_share_a_vertex"] and r["constraints_hermitian_commuting_central"]
    assert r["dimension_of_the_constrained_space"] > 0 and r["same_traces_of_all_64_products_as_the_bilinears"] and r["spectra_agree_up_to_multiplicity"], r


def test_majorana_energies():
    S = SQ.Surface("icosahedron", 1, 0)
    A = np.array(MG.kasteleyn(S.tri, S.nv), float)
    assert abs(majorana_energy(A)[0] + 3 * math.sqrt(5)) < 1e-9 and abs(majorana_energy(A, (0,))[0] + 2.5 * math.sqrt(5)) < 1e-9


def run_tests():
    tests = [v for n, v in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__, flush=True)
    print(len(tests), "checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = {"S6": [bilayer_report(k) for k in (1, 2)]}
    for r in out["S6"]:
        print("S6:", r, flush=True)
    out["S7"] = drive_report()
    out["S7_g8"] = drive_report(8.0)
    for key in ("S7", "S7_g8"):
        r7 = out[key]
        print(f"S7 (g = {r7['g']}): symmetries {r7['symmetries']}; the link drive is a rotation of the spins: {r7['link_drive_is_a_rotation_of_the_spins']}")
        for name in ("link_drive", "face_drive"):
            for r in r7[name]:
                ratio = "" if r["mu"] * r["lambda"] == 0 else f", circulation / (mu lambda) = {r['circulation'] / (r['mu'] * r['lambda']):+.4f}"
                print(f"   {name}: mu = {r['mu']:+.3f}, lambda = {r['lambda']:+.2f}: chi4 = {r['chi4']:+.5f}, circulation = {r['circulation']:+.7f}{ratio}", flush=True)
    out["S8"] = unify_k4()
    print("S8:", {k: v for k, v in out["S8"].items()}, flush=True)
    out["S9"] = {"majorana": [two_holes_majorana(a) for a in (1, 2, 3, 4)],
                 "gauge": [two_holes_gauge(Gam=1.0, gc=0.5, J=1.0, K=0.4, kappa=0.3), two_holes_gauge(Gam=1.0, gc=4.0, J=0.0, K=0.4, kappa=0.0), two_holes_gauge(Gam=0.2, gc=2.0, J=1.0, K=0.4, kappa=0.3)]}
    for r in out["S9"]["majorana"]:
        print(f"S9, {r['bits']} bits: one hole costs {[round(x, 4) for x in r['cost_of_one_hole_min_max']]};",
              {d: (round(v["binding_mean"], 4), round(v["splitting_mean"], 4)) for d, v in r["by_distance"].items()}, flush=True)
    for r in out["S9"]["gauge"]:
        print("S9, gauged octahedron:", {k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()}, flush=True)
    json.dump(out, open(os.path.join(HERE, "results_s6_s9.json"), "w"), indent=1, default=float)


if __name__ == "__main__":
    main(sys.argv[1:])
