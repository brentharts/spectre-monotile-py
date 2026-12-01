#!/usr/bin/env python3
"""toymodel_v15, S2: is the gauging map of the model a non-invertible quantum cellular automaton?

Seifnashri and Shao (arXiv:2611.22928) define a non-invertible QCA as a map of local operators that is
(1) completely positive, unital and locality-preserving on connected regions, (2) dualizable: its dual for
the trace is again such a map, which is the same as trace-preserving, (3) pure: not a mixture of other
completely positive maps.  Their model case is the Kramers-Wannier map of a chain.

The map tested here, on a graph with a bit on every vertex and a link variable on every edge:

    D |s> = |d s>,   (d s)_pq = s_p s_q        (a spin configuration goes to its domain walls)
    D X_p = A_p D,   D Z_p Z_q = tau^z_pq D,   A_p = product of tau^x on the links at p

and phi(a) = (1/2) D a D^+ on the flat link states (every closed loop of tau^z equal to +1).  With the roles of
X and Z on the vertices exchanged, phi sends "bit" to "star" and "pair of bits" to "link", which on the
physical space of the Gauss law of the paper are the bit Z_p = -A_p and the pair move Y_pq (checked on K4).

Exact, with matrices, on K4 and the octahedron; locality on disconnected regions on the icosahedron, over F_2.

    python3 t15_gauging.py [--tests-only]
"""
from __future__ import annotations

import itertools
import json
import os
import sys
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def k4():
    return 4, [(a, b) for a in range(4) for b in range(a + 1, 4)]


def octahedron():
    return 6, [(a, b) for a in range(6) for b in range(a + 1, 6) if a + b != 5]


def icosahedron():
    g = (1 + 5 ** 0.5) / 2
    P = [(0, s, t * g) for s in (1, -1) for t in (1, -1)]
    P = P + [(b, c, a) for a, b, c in P] + [(c, a, b) for a, b, c in P]
    P = np.array(P, float)
    E = [(a, b) for a in range(12) for b in range(a + 1, 12) if abs(np.linalg.norm(P[a] - P[b]) - 2) < 1e-9]
    return 12, E


def triangles(nv, E):
    S = set(E)
    return [(a, b, c) for a, b, c in itertools.combinations(range(nv), 3) if (a, b) in S and (b, c) in S and (a, c) in S]


class Gauging:
    """the map D and phi on a graph, in the basis of spin configurations (vertices) and of flat link configurations"""

    def __init__(self, nv, E):
        self.nv, self.E = nv, E
        self.ne = len(E)
        self.dv = 2 ** nv
        spins = lambda s: [1 - 2 * ((s >> p) & 1) for p in range(nv)]
        wall = []
        for s in range(self.dv):
            sp = spins(s)
            wall.append(sum(1 << i for i, (a, b) in enumerate(E) if sp[a] * sp[b] < 0))
        self.wall = wall                                    # link configuration (bit i set: tau^z_i = -1) of each spin configuration
        self.flat = sorted(set(wall))                       # the image of D
        self.index = {w: i for i, w in enumerate(self.flat)}
        self.df = len(self.flat)
        self.M = np.zeros((self.df, self.dv))               # D in the basis of flat configurations
        for s, w in enumerate(wall):
            self.M[self.index[w], s] = 1.0

        self._cache = {}

    # operators on the vertices
    def X(self, p):
        if ("X", p) in self._cache:
            return self._cache[("X", p)]
        m = np.zeros((self.dv, self.dv))
        for s in range(self.dv):
            m[s ^ (1 << p), s] = 1
        self._cache[("X", p)] = m
        return m

    def Z(self, p):
        return np.diag([1.0 - 2 * ((s >> p) & 1) for s in range(self.dv)])

    def eta(self):
        m = np.zeros((self.dv, self.dv))
        for s in range(self.dv):
            m[s ^ (self.dv - 1), s] = 1
        return m

    def pauli(self, a, b):
        """X^a Z^b for bit masks a, b: a permutation of the configurations times a sign"""
        m = np.zeros((self.dv, self.dv))
        for s in range(self.dv):
            m[s ^ a, s] = 1.0 - 2 * (bin(s & b).count("1") % 2)
        return m

    # operators on the links, restricted to the flat configurations
    def star(self, p):
        if ("A", p) in self._cache:
            return self._cache[("A", p)]
        mask = sum(1 << i for i, e in enumerate(self.E) if p in e)
        m = np.zeros((self.df, self.df))
        for i, w in enumerate(self.flat):
            m[self.index[w ^ mask], i] = 1
        self._cache[("A", p)] = m
        return m

    def tz(self, i):
        return np.diag([1.0 - 2 * ((w >> i) & 1) for w in self.flat])

    def phi(self, a):
        return 0.5 * self.M @ a @ self.M.T

    def phi_dual(self, b):
        """the dual for the normalised traces: tr_flat(phi(a) b) = tr_V(a phi*(b))"""
        return self.M.T @ b @ self.M

    def path(self, p, q):
        """edges of a shortest path from p to q"""
        cache = getattr(self, "_cache", None)
        if cache is not None and ("path", p, q) in cache:
            return list(cache[("path", p, q)])
        start = (p, q)
        prev = {p: None}
        dq = deque([p])
        while dq:
            u = dq.popleft()
            for i, (a, b) in enumerate(self.E):
                if u in (a, b):
                    v = b if u == a else a
                    if v not in prev:
                        prev[v] = (u, i)
                        dq.append(v)
        out = []
        while prev[q] is not None:
            q, i = prev[q]
            out.append(i)
        if cache is not None:
            cache[("path",) + start] = tuple(out)
        return out

    def link_image(self, a, b):
        """the link operator that phi(X^a Z^b) should be, for an even number of Z: stars for a, tau^z paths pairing up the vertices of b"""
        m = np.eye(self.df)
        zs = [p for p in range(self.nv) if (b >> p) & 1]
        for p, q in zip(zs[0::2], zs[1::2]):
            for i in self.path(p, q):
                m = m @ self.tz(i)
        for p in range(self.nv):
            if (a >> p) & 1:
                m = self.star(p) @ m
        return m


def gf2_solvable(rows, target):
    """is target in the span of rows over F_2 (rows, target: integer bit masks)"""
    basis = []
    for r in rows:
        for b in basis:
            r = min(r, r ^ b)
        if r:
            basis.append(r)
    for b in basis:
        target = min(target, target ^ b)
    return target == 0


def local_representative(nv, E, p, q):
    """can tau^z on a path from p to q be moved, by closed loops, onto the links that touch p or q?"""
    g = Gauging.__new__(Gauging)
    g.nv, g.E = nv, E
    path = 0
    for i in Gauging.path(g, p, q):
        path |= 1 << i
    outside = [i for i, e in enumerate(E) if p not in e and q not in e]
    proj = lambda m: sum(((m >> i) & 1) << j for j, i in enumerate(outside))
    loops = [sum(1 << E.index(tuple(sorted(x))) for x in ((a, b), (b, c), (a, c))) for a, b, c in triangles(nv, E)]
    return gf2_solvable([proj(l) for l in loops], proj(path))


def distance(nv, E, p, q):
    g = Gauging.__new__(Gauging)
    g.nv, g.E = nv, E
    return len(Gauging.path(g, p, q))


def analyse(name, nv, E):
    g = Gauging(nv, E)
    tri = triangles(nv, E)
    out = {"graph": name, "vertices": nv, "links": len(E), "dim_vertices": g.dv, "dim_flat": g.df}
    # flat = every triangle loop +1
    loopmask = [sum(1 << E.index(tuple(sorted(x))) for x in ((a, b), (b, c), (a, c))) for a, b, c in tri]
    flat2 = [w for w in range(2 ** len(E)) if all(bin(w & m).count("1") % 2 == 0 for m in loopmask)]
    out["image_of_D_is_the_flat_sector"] = flat2 == g.flat
    out["DtD_is_1_plus_eta"] = bool(np.allclose(g.M.T @ g.M, np.eye(g.dv) + g.eta()))
    out["DDt_is_twice_identity_on_flat"] = bool(np.allclose(g.M @ g.M.T, 2 * np.eye(g.df)))
    out["unital"] = bool(np.allclose(g.phi(np.eye(g.dv)), np.eye(g.df)))
    # all Pauli strings
    zero_iff_charged, is_expected, traceful = True, True, []
    for a in range(g.dv):
        for b in range(g.dv):
            im = g.phi(g.pauli(a, b))
            charged = bin(b).count("1") % 2 == 1
            if charged != np.allclose(im, 0):
                zero_iff_charged = False
            if not charged:
                want = g.link_image(a, b)
                if not (np.allclose(im, want) or np.allclose(im, -want)):
                    is_expected = False
                if (a, b) != (0, 0) and abs(np.trace(im)) > 1e-9:
                    traceful.append((a, b))
    out["zero_exactly_on_charged_strings"] = zero_iff_charged
    out["image_is_stars_and_link_strings"] = is_expected
    out["strings_whose_image_has_a_trace"] = [[a, b] for a, b in traceful]          # trace-preserving iff empty
    out["only_the_global_flip_breaks_trace_preservation"] = traceful == [(g.dv - 1, 0)]
    out["dual_of_identity_is_1_plus_eta"] = bool(np.allclose(g.phi_dual(np.eye(g.df)), np.eye(g.dv) + g.eta()))
    rng = np.random.default_rng(0)
    a = rng.normal(size=(g.dv, g.dv))
    P = (np.eye(g.dv) + g.eta()) / 2
    out["fusion_dual_after_phi"] = bool(np.allclose(g.phi_dual(g.phi(a)), 2 * P @ a @ P))          # (1 + eta) a (1 + eta) / 2
    b = rng.normal(size=(g.df, g.df))
    out["fusion_phi_after_dual"] = bool(np.allclose(g.phi(g.phi_dual(b)), 2 * b))
    s1, s2 = P @ a @ P, P @ rng.normal(size=(g.dv, g.dv)) @ P
    out["multiplicative_on_symmetric_operators"] = bool(np.allclose(g.phi(s1 @ s2), g.phi(s1) @ g.phi(s2)))
    out["onto_all_operators_of_the_flat_sector"] = int(np.linalg.matrix_rank(np.array([g.phi(g.pauli(x, y)).ravel() for x in range(g.dv) for y in range(g.dv)]))) == g.df ** 2
    if g.dv <= 16:
        # Choi matrix of phi: sum_ij E_ij (x) phi(E_ij)
        d = g.dv
        choi = np.zeros((d * g.df, d * g.df))
        for i in range(d):
            for j in range(d):
                Eij = np.zeros((d, d))
                Eij[i, j] = 1
                choi += np.kron(Eij, g.phi(Eij))
        out["choi_rank"] = int(np.linalg.matrix_rank(choi))
    return out


def analyse_punctured(name, nv, E, hole):
    """the same map when the vertex `hole` has no bit (a puncture: its links stay).  Its spin is fixed, so D is one-to-one."""
    verts = [v for v in range(nv) if v != hole]
    n = len(verts)
    dv = 2 ** n
    pos = {v: i for i, v in enumerate(verts)}
    spin = lambda s, v: 1 if v == hole else 1 - 2 * ((s >> pos[v]) & 1)
    wall = [sum(1 << i for i, (a, b) in enumerate(E) if spin(s, a) * spin(s, b) < 0) for s in range(dv)]
    full = Gauging(nv, E)
    out = {"graph": name, "hole": hole, "bits": n, "dim_spins": dv, "dim_flat": full.df}
    out["D_is_one_to_one_onto_the_flat_sector"] = sorted(wall) == full.flat
    M = np.zeros((full.df, dv))
    for s, w in enumerate(wall):
        M[full.index[w], s] = 1.0
    out["D_is_unitary"] = bool(np.allclose(M.T @ M, np.eye(dv)) and np.allclose(M @ M.T, np.eye(full.df)))
    phi = lambda a: M @ a @ M.T

    def pauli(a, b):
        m = np.zeros((dv, dv))
        for s in range(dv):
            m[s ^ a, s] = 1.0 - 2 * (bin(s & b).count("1") % 2)
        return m
    ok_x = all(np.allclose(phi(pauli(1 << pos[p], 0)), full.star(p)) for p in verts)
    ok_zz = all(np.allclose(phi(pauli(0, (1 << pos[a]) | (1 << pos[b]))), full.tz(i)) for i, (a, b) in enumerate(E) if hole not in (a, b))
    ok_z = True
    for p in verts:                                                 # a single Z: a string of links from p to the hole
        m = np.eye(full.df)
        for i in full.path(p, hole):
            m = m @ full.tz(i)
        ok_z = ok_z and np.allclose(phi(pauli(0, 1 << pos[p])), m)
    out["X_p_goes_to_the_star_of_p"] = bool(ok_x)
    out["Z_p_Z_q_goes_to_the_link"] = bool(ok_zz)
    out["Z_p_goes_to_a_string_from_p_to_the_hole"] = bool(ok_z)
    out["flip_of_all_spins_goes_to_the_star_of_the_hole"] = bool(np.allclose(phi(pauli(dv - 1, 0)), full.star(hole)))
    out["strings_killed"] = int(sum(np.allclose(phi(pauli(a, b)), 0) for a in range(dv) for b in range(dv)))
    out["strings_with_a_trace_other_than_identity"] = int(sum(abs(np.trace(phi(pauli(a, b)))) > 1e-9 for a in range(dv) for b in range(dv)) - 1)
    return out


def string_reach(nv, E, hole):
    """for each vertex p: the least number of links in an operator equivalent (by closed loops) to the image of Z_p, which is a string from p to the hole.
    A chain with boundary p + hole contains a path from p to the hole, so this is the distance; computed here by exhaustion over the loop space."""
    tri = triangles(nv, E)
    loops = [sum(1 << E.index(tuple(sorted(x))) for x in ((a, b), (b, c), (a, c))) for a, b, c in tri]
    basis = []
    for r in loops:
        for b in basis:
            r = min(r, r ^ b)
        if r:
            basis.append(r)
    g = Gauging.__new__(Gauging)
    g.nv, g.E = nv, E
    out = {}
    for p in range(nv):
        if p == hole:
            continue
        path = sum(1 << i for i in Gauging.path(g, p, hole))
        best = min(bin(path ^ c).count("1") for c in _span(basis))
        out[p] = (distance(nv, E, p, hole), best)
    return out


def _span(basis):
    vals = [0]
    for b in basis:
        vals += [v ^ b for v in vals]
    return vals


def gauss_law_on_k4():
    """the paper's model on K4: 4 bits and 6 links, G_p = -Z_p A_p.  On physical and flat states, are -Z_p and the pair moves Y_pq = X_p X_q tau^z_pq
    the images under phi of X_p and Z_p Z_q?  Compared through the traces of all products of the generators."""
    nv, E = k4()
    n = nv + len(E)
    I2, X, Z = np.eye(2), np.array([[0.0, 1], [1, 0]]), np.diag([1.0, -1])

    def op(factors):
        m = np.array([[1.0]])
        for q in range(n):
            m = np.kron(m, factors.get(q, I2))
        return m
    link = {e: nv + i for i, e in enumerate(E)}
    Zp = [op({p: Z}) for p in range(nv)]
    Ap = [op({link[e]: X for e in E if p in e}) for p in range(nv)]
    Y = [op({a: X, b: X, link[(a, b)]: Z}) for a, b in E]
    G = [-Zp[p] @ Ap[p] for p in range(nv)]
    B = [op({link[tuple(sorted(x))]: Z for x in ((a, b), (b, c), (a, c))}) for a, b, c in triangles(nv, E)]
    P = np.eye(2 ** n)
    for g_ in G + B:
        P = P @ (np.eye(2 ** n) + g_) / 2
    rank = int(round(np.trace(P)))
    commute = all(np.allclose(y @ g_, g_ @ y) for y in Y for g_ in G)
    g = Gauging(nv, E)
    w, vec = np.linalg.eigh(P)
    Q = vec[:, w > 0.5]                                                  # the physical and flat states; the generators commute with P
    gens_model = [Q.T @ m @ Q for m in [-z for z in Zp] + Y]
    gens_phi = [g.phi(g.X(p)) for p in range(nv)] + [g.phi(g.Z(a) @ g.Z(b)) for a, b in E]
    same = all(np.allclose(P @ m, m @ P) for m in Zp + Y)
    for mask in range(2 ** len(gens_model)):
        m1, m2 = np.eye(Q.shape[1]), np.eye(g.df)
        for i in range(len(gens_model)):
            if (mask >> i) & 1:
                m1 = m1 @ gens_model[i]
                m2 = m2 @ gens_phi[i]
        if abs(np.trace(m1) - np.trace(m2)) > 1e-9:
            same = False
            break
    return {"rank_of_physical_flat_projector": rank, "pair_moves_commute_with_the_laws": bool(commute), "same_traces_of_all_1024_products": same}


def measurement_is_not_pure():
    """the channel of one parity measurement with the outcome forgotten, a -> (a + P a P) / 2 on two qubits: rank of its Choi matrix"""
    X = np.array([[0.0, 1], [1, 0]])
    Pm = np.kron(np.diag([1.0, -1]), np.diag([1.0, -1]))
    d = 4
    choi = np.zeros((16, 16))
    for i in range(d):
        for j in range(d):
            Eij = np.zeros((d, d))
            Eij[i, j] = 1
            choi += np.kron(Eij, (Eij + Pm @ Eij @ Pm) / 2)
    return int(np.linalg.matrix_rank(choi))


# ---------------------------------------------------------------------------------------------
def test_k4_gauging():
    r = analyse("K4", *k4())
    assert r["dim_flat"] == 8 and r["image_of_D_is_the_flat_sector"] and r["DtD_is_1_plus_eta"] and r["DDt_is_twice_identity_on_flat"]
    assert r["unital"] and r["choi_rank"] == 1                                    # completely positive (one Kraus operator), unital, pure
    assert r["zero_exactly_on_charged_strings"] and r["image_is_stars_and_link_strings"] and r["multiplicative_on_symmetric_operators"]
    assert r["only_the_global_flip_breaks_trace_preservation"] and r["dual_of_identity_is_1_plus_eta"]
    assert r["fusion_dual_after_phi"] and r["fusion_phi_after_dual"] and r["onto_all_operators_of_the_flat_sector"]


def test_gauss_law_model_is_the_image():
    r = gauss_law_on_k4()
    assert r == {"rank_of_physical_flat_projector": 8, "pair_moves_commute_with_the_laws": True, "same_traces_of_all_1024_products": True}, r


def test_locality_on_the_icosahedron():
    nv, E = icosahedron()
    assert len(E) == 30
    by = {}
    for p in range(nv):
        for q in range(p + 1, nv):
            by.setdefault(distance(nv, E, p, q), set()).add(local_representative(nv, E, p, q))
    assert by == {1: {True}, 2: {True}, 3: {False}}, by                           # only the antipodal pair cannot be brought onto the links at its ends


def test_a_puncture_makes_the_map_invertible_and_not_local():
    r = analyse_punctured("octahedron", *octahedron(), hole=5)
    assert r["D_is_unitary"] and r["D_is_one_to_one_onto_the_flat_sector"] and r["strings_killed"] == 0 and r["strings_with_a_trace_other_than_identity"] == 0
    assert r["X_p_goes_to_the_star_of_p"] and r["Z_p_Z_q_goes_to_the_link"] and r["Z_p_goes_to_a_string_from_p_to_the_hole"] and r["flip_of_all_spins_goes_to_the_star_of_the_hole"]
    reach = string_reach(*octahedron(), hole=5)
    assert all(d == best for d, best in reach.values()) and sorted(d for d, _ in reach.values()) == [1, 1, 1, 1, 2]


def test_measurement_channel_has_choi_rank_2():
    assert measurement_is_not_pure() == 2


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
    out = {"K4": analyse("K4", *k4()), "octahedron": analyse("octahedron", *octahedron()), "gauss_law_on_K4": gauss_law_on_k4(),
           "choi_rank_of_a_forgotten_parity_measurement": measurement_is_not_pure()}
    out["punctured"] = {"K4": analyse_punctured("K4", *k4(), hole=3), "octahedron": analyse_punctured("octahedron", *octahedron(), hole=5)}
    for k, v in out["punctured"].items():
        print("punctured", k, v)
    nv, E = icosahedron()
    reach = string_reach(nv, E, hole=0)
    out["icosahedron_string_from_p_to_hole"] = {"distance_and_least_links": {str(p): list(v) for p, v in reach.items()},
                                                "least_links_equals_distance": all(d == b for d, b in reach.values())}
    print("icosahedron with a puncture: (distance to the hole, least number of links of the image of Z_p):", sorted(reach.values()))
    loc = {}
    for p in range(nv):
        for q in range(p + 1, nv):
            d = distance(nv, E, p, q)
            loc.setdefault(str(d), {"pairs": 0, "local": 0})
            loc[str(d)]["pairs"] += 1
            loc[str(d)]["local"] += int(local_representative(nv, E, p, q))
    out["icosahedron_Z_p_Z_q_onto_links_at_p_and_q"] = loc
    for k in ("K4", "octahedron"):
        print(k, {a: b for a, b in out[k].items() if a != "strings_whose_image_has_a_trace"}, "strings with a trace:", out[k]["strings_whose_image_has_a_trace"])
    print("Gauss law on K4:", out["gauss_law_on_K4"])
    print("icosahedron, image of Z_p Z_q supported on the links at p and q, by distance:", loc)
    print("Choi rank of a forgotten parity measurement:", out["choi_rank_of_a_forgotten_parity_measurement"])
    json.dump(out, open(os.path.join(HERE, "results_gauging.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
