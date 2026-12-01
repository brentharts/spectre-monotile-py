#!/usr/bin/env python3
"""toymodel_v15, S2d: four things left open by the gauging map (NONINVERTIBLE_GAUGING.md, section 6a).

1.  Do ground states with the matter terms stay near the flat sector?  H_gauge of v13 (t13_entropy.hamiltonian,
    flux basis) on K4 and the octahedron; weight of the ground state on B_f = +1 for all f.

2.  Where is the Ising crossover of the registers?  -Gamma sum Z Z - h sum X, h = g / 2, on K4, the octahedron
    and the icosahedron (even sector): the h at which -d^2 E_0 / dh^2 peaks and at which the gap is smallest.

3.  A hole that hops.  In the flux basis the model with the bit of vertex r missing has the same states as the
    closed one; what changes is that the charge at r is not counted (Definition: n_r = 0 in every term).  Make
    the position of the hole a variable:   H = sum_r |r><r| (x) H_r  -  t sum_<r r'> |r'><r| (x) 1.
    The hop changes no flux: it re-tiles the two cone points only.  Measured: the overlap of the ground states
    of H_r and H_r' (which sets the effective hop), the band against a tight-binding model, the motion of the
    hole in time, and the charge the hole holds.

4.  Gauging followed by subdivision.  The midpoint subdivision of a register has the links of the register as
    its new vertices.  Tested on K4: the map that copies each flux onto the two halves of its link and puts no
    flux on the new links.  Does it keep the Gauss law, the charges, the terms of the Hamiltonian?

    python3 t15_open.py [--tests-only]
"""
from __future__ import annotations

import itertools
import json
import os
import sys

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sla

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v13"))
sys.path.insert(0, HERE)
import t13_entropy as V13  # noqa: E402
import t15_gauging as Q  # noqa: E402


# ----------------------------------------------------------------------------------------------- 1
def flat_basis(g):
    """orthonormal basis of the flat sector in the flux basis: sums over the orbits of the triangle loops"""
    dim = 2 ** g.E
    loops = [sum(1 << e for e in f) for f in g.faces_e]
    group = {0}
    for l in loops:
        group |= {v ^ l for v in group}
    group = sorted(group)
    reps = sorted({min(x ^ c for c in group) for x in range(dim)})
    rows = np.array([[r ^ c for c in group] for r in reps])
    Qm = sp.csr_matrix((np.full(rows.size, 1 / np.sqrt(len(group))), (rows.ravel(), np.repeat(np.arange(len(reps)), len(group)))), shape=(dim, len(reps)))
    return Qm


def flat_weight(g, **kw):
    E0, psi = V13.ground(g, **kw)
    Qm = flat_basis(g)
    return float(np.sum((Qm.T @ psi) ** 2)), float(E0)


# ----------------------------------------------------------------------------------------------- 2
def ising(nv, E, Gamma, h):
    dim = 2 ** nv
    idx = np.arange(dim)
    zz = np.zeros(dim)
    for a, b in E:
        zz += (1.0 - 2 * ((idx >> a) & 1)) * (1.0 - 2 * ((idx >> b) & 1))
    H = sp.diags(-Gamma * zz)
    for p in range(nv):
        H = H - h * sp.csr_matrix((np.ones(dim), (idx ^ (1 << p), idx)), shape=(dim, dim))
    return H.tocsr()


def even_projector(nv):
    dim = 2 ** nv
    idx = np.arange(dim)
    keep = idx[idx < (idx ^ (dim - 1))]
    rows = np.concatenate([keep, keep ^ (dim - 1)])
    cols = np.concatenate([np.arange(len(keep))] * 2)
    return sp.csr_matrix((np.full(len(rows), 1 / np.sqrt(2)), (rows, cols)), shape=(dim, len(keep)))


def ising_scan(nv, E, hs):
    P = even_projector(nv)
    E0, gap = [], []
    for h in hs:
        H = (P.T @ ising(nv, E, 1.0, h) @ P).toarray()
        w = np.linalg.eigvalsh(H)
        E0.append(w[0])
        gap.append(w[1] - w[0])
    E0, gap = np.array(E0), np.array(gap)
    d2 = -np.gradient(np.gradient(E0, hs), hs) / nv
    i = int(np.argmax(d2[2:-2])) + 2
    return {"h_of_largest_curvature": float(hs[i]), "curvature_there": float(d2[i]), "h_of_smallest_gap": float(hs[int(np.argmin(gap))]), "smallest_gap": float(gap.min()),
            "curvature": d2.tolist(), "gap": gap.tolist()}


# ----------------------------------------------------------------------------------------------- 3
def hole_hamiltonian(g, r, Gam=1.0, gc=0.5, J=1.0, K=0.4, kappa=0.3):
    """t13_entropy.hamiltonian with the charge of vertex r not counted (r = None: the closed model)"""
    S = np.arange(2 ** g.E)
    n = V13.charges(g).astype(float)
    if r is not None:
        n[:, r] = 0
    ne = np.array([n[:, a] * n[:, b] for (a, b) in g.edges]).T
    x = 1 - 2 * ((S[:, None] >> np.arange(g.E)) & 1)
    diag = gc * n.sum(1) - J * (ne * x).sum(1)
    if kappa:
        Z = ne * x
        diag = diag - kappa * 0.5 * np.einsum("se,ef,sf->s", Z, g.W, Z)
    H = sp.diags(diag.astype(float)).tocsr()
    for e in range(g.E):
        H = H - Gam * sp.csr_matrix((np.ones(len(S)), (S ^ (1 << e), S)), shape=(len(S),) * 2)
    for f in g.faces_e:
        m = sum(1 << e for e in f)
        H = H - K * sp.csr_matrix((np.ones(len(S)), (S ^ m, S)), shape=(len(S),) * 2)
    return H.tocsr()


def lowest(H, k=1):
    if H.shape[0] <= 600:
        w, v = np.linalg.eigh(H.toarray())
        return w[:k], v[:, :k]
    w, v = sla.eigsh(H, k=k, which="SA", tol=1e-12, ncv=max(8 * k + 40, 80))
    o = np.argsort(w)
    return w[o], v[:, o]


def hopping_model(g, t, **kw):
    dim = 2 ** g.E
    blocks = [hole_hamiltonian(g, r, **kw) for r in range(g.V)]
    H = sp.block_diag(blocks, format="csr")
    A = np.zeros((g.V, g.V))
    for a, b in g.edges:
        A[a, b] = A[b, a] = 1
    return (H - t * sp.kron(sp.csr_matrix(A), sp.identity(dim), format="csr")).tocsr(), A


def hole_report(g, t=0.05, **kw):
    dim = 2 ** g.E
    gs = [lowest(hole_hamiltonian(g, r, **kw)) for r in range(g.V)]
    E0 = [float(w[0]) for w, _ in gs]
    psi = [v[:, 0] * np.sign(v[np.argmax(np.abs(v[:, 0])), 0]) for _, v in gs]
    O = np.array([[float(psi[a] @ psi[b]) for b in range(g.V)] for a in range(g.V)])
    n = V13.charges(g).astype(float)
    held = [float(psi[r] ** 2 @ n[:, r]) for r in range(g.V)]             # probability that the star of the hole is odd: a charge sitting in the hole
    Ec, vc = lowest(hole_hamiltonian(g, None, **kw))
    closed_charge = float(vc[:, 0] ** 2 @ n[:, 0])                         # the same vertex in the closed model
    H, A = hopping_model(g, t, **kw)
    k = g.V
    w, _ = lowest(H, k=k + 6)                                              # more than needed: Lanczos can miss one of a degenerate set
    w = w[:k]
    tb = np.sort(E0[0] - t * np.linalg.eigvalsh(A * O))                   # tight binding: hop t times the overlap of the two ground states
    gap_r = float(lowest(hole_hamiltonian(g, 0, **kw), k=2)[0][1] - E0[0])
    return {"graph": g.name, "couplings": kw, "t": t, "ground_energy_with_hole": E0[0], "ground_energy_closed": float(Ec[0]), "gap_above_the_ground_state_with_hole": gap_r,
            "overlap_neighbours": float(O[g.edges[0][0], g.edges[0][1]]), "overlap_min": float(O.min()),
            "charge_held_by_the_hole": held[0], "charge_of_a_vertex_in_the_closed_model": closed_charge, "band_exact": [float(x) for x in w], "band_tight_binding": [float(x) for x in tb],
            "largest_band_error_over_t": float(np.max(np.abs(np.array(w) - tb)) / t)}


def hole_motion(g, t, times, **kw):
    """the hole starts at vertex 0 with the flux in the ground state of H_0.  Probability of each position at later times; and the tight-binding prediction."""
    H, A = hopping_model(g, t, **kw)
    dim = 2 ** g.E
    w0, v0 = lowest(hole_hamiltonian(g, 0, **kw))
    psi = np.zeros(g.V * dim)
    psi[:dim] = v0[:, 0]
    w1, v1 = lowest(hole_hamiltonian(g, g.edges[0][1] if g.edges[0][0] == 0 else 1, **kw))
    O = abs(float(v0[:, 0] @ v1[:, 0]))
    out, cur, last = [], psi.astype(complex), 0.0
    for T in times:
        cur = sla.expm_multiply(-1j * (T - last) * H, cur)
        last = T
        out.append([float(np.sum(np.abs(cur[r * dim:(r + 1) * dim]) ** 2)) for r in range(g.V)])
    wa, va = np.linalg.eigh(A)
    tb = []
    for T in times:
        amp = va @ (np.exp(1j * t * O * wa * T) * va[0])
        tb.append([float(abs(a) ** 2) for a in amp])
    return {"times": list(map(float, times)), "exact": out, "tight_binding": tb, "overlap": O}


# ----------------------------------------------------------------------------------------------- 4
def midpoint_subdivision(nv, E, faces):
    """vertices: the old ones, then one per old link.  Links: two halves per old link, three inner links per face."""
    mid = {e: nv + i for i, e in enumerate(E)}
    E2, half = [], {}
    for e in E:
        a, b = e
        half[e] = (len(E2), len(E2) + 1)
        E2 += [tuple(sorted((a, mid[e]))), tuple(sorted((b, mid[e])))]
    inner = []
    for a, b, c in faces:
        for x, y in (((a, b), (b, c)), ((b, c), (a, c)), ((a, b), (a, c))):
            inner.append(len(E2))
            E2.append(tuple(sorted((mid[tuple(sorted(x))], mid[tuple(sorted(y))]))))
    return nv + len(E), E2, half, inner


def refinement_check():
    nv, E = Q.k4()
    faces = Q.triangles(nv, E)
    nv2, E2, half, inner = midpoint_subdivision(nv, E, faces)
    star = lambda n_, EE, p: [i for i, e in enumerate(EE) if p in e]
    res = {"vertices": [nv, nv2], "links": [len(E), len(E2)], "states": 2 ** len(E)}
    ok_old, ok_new, loops_ok = True, True, True
    tri2 = Q.triangles(nv2, E2)
    for x in range(2 ** len(E)):
        y = 0
        for i, e in enumerate(E):
            if (x >> i) & 1:
                y |= (1 << half[e][0]) | (1 << half[e][1])
        for p in range(nv):
            if sum((x >> i) & 1 for i in star(nv, E, p)) % 2 != sum((y >> i) & 1 for i in star(nv2, E2, p)) % 2:
                ok_old = False
        for m in range(nv, nv2):
            if sum((y >> i) & 1 for i in star(nv2, E2, m)) % 2:
                ok_new = False
    res["charges_of_old_vertices_kept"] = ok_old
    res["new_vertices_uncharged"] = ok_new
    image = set()
    for x in range(2 ** len(E)):
        y = 0
        for i, e in enumerate(E):
            if (x >> i) & 1:
                y |= (1 << half[e][0]) | (1 << half[e][1])
        image.add(y)
    # a pair move of the fine register flips one fine link: does any of them map the image into itself?
    res["fine_pair_moves_that_keep_the_image"] = int(sum(all((y ^ (1 << i)) in image for y in image) for i in range(len(E2))))
    # the two halves of one old link flipped together do (a coarse pair move), passing through a state with a charge on the midpoint
    res["pairs_of_halves_that_keep_the_image"] = int(sum(all((y ^ (1 << half[e][0]) ^ (1 << half[e][1])) in image for y in image) for e in E))
    res["triangles_fine"] = len(tri2)
    res["extra_links"] = len(E2) - len(E)
    return res


# ---------------------------------------------------------------------------------------------
def test_flat_basis_and_weight_without_matter_terms():
    g = V13.k4()
    Qm = flat_basis(g)
    assert Qm.shape == (64, 8) and np.allclose((Qm.T @ Qm).toarray(), np.eye(8))
    w, _ = flat_weight(g, Gam=1.0, gc=0.5, J=0.0, K=0.4, kappa=0.0)
    assert abs(w - 1) < 1e-10                                         # without J and kappa the ground state is flat (K > 0)


def test_ising_even_projector():
    nv, E = Q.k4()
    P = even_projector(nv)
    assert P.shape == (16, 8) and np.allclose((P.T @ P).toarray(), np.eye(8))
    H = ising(nv, E, 1.0, 0.0).toarray()
    assert np.isclose(np.linalg.eigvalsh(H)[0], -6.0)


def test_hole_model_reduces_to_v13_and_band_is_tight_binding_at_small_t():
    g = V13.k4()
    kw = dict(Gam=1.0, gc=0.5, J=1.0, K=0.4, kappa=0.3)
    assert abs(hole_hamiltonian(g, None, **kw) - V13.hamiltonian(g, **kw)).max() < 1e-12
    r = hole_report(g, t=0.01, **kw)
    assert r["largest_band_error_over_t"] < 0.05, r                   # error of second order in t


def test_refinement_keeps_charges():
    r = refinement_check()
    assert r["charges_of_old_vertices_kept"] and r["new_vertices_uncharged"] and r["links"] == [6, 24] and r["vertices"] == [4, 10]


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
    out = {"flat_weight": [], "ising": {}, "hole": [], "refinement": refinement_check()}
    for g in (V13.k4(), V13.octahedron()):
        for K, J, kappa, gc in itertools.product((0.1, 0.4, 1.0, 3.0), (0.0, 0.3, 1.0), (0.0, 0.3), (0.5, 2.0)):
            w, E0 = flat_weight(g, Gam=1.0, gc=gc, J=J, K=K, kappa=kappa)
            out["flat_weight"].append({"graph": g.name, "K": K, "J": J, "kappa": kappa, "g": gc, "weight": w})
        rows = [r for r in out["flat_weight"] if r["graph"] == g.name]
        for J in (0.0, 0.3, 1.0):
            sel = [r["weight"] for r in rows if r["J"] == J]
            print(f"{g.name}: flat weight of the ground state at J = {J}: {min(sel):.3f} to {max(sel):.3f}")
        d = [r for r in rows if (r["J"], r["kappa"], r["g"]) == (1.0, 0.3, 0.5)]
        print(f"   paper's couplings (J = 1, kappa = 0.3, g = 0.5) by K:", {r["K"]: round(r["weight"], 3) for r in d})

    hs = np.linspace(0.02, 8, 400)
    for name, (nv, E) in (("K4", Q.k4()), ("octahedron", Q.octahedron()), ("icosahedron", Q.icosahedron())):
        r = ising_scan(nv, E, hs)
        deg = 2 * len(E) // nv
        out["ising"][name] = {"degree": deg, **r, "h": hs.tolist()}
        print(f"Ising on the {name} (degree {deg}): curvature of E_0 largest at h = {r['h_of_largest_curvature']:.2f} (g = {2 * r['h_of_largest_curvature']:.2f} Gamma);"
              f" smallest gap {r['smallest_gap']:.3f} at h = {r['h_of_smallest_gap']:.2f}")

    for g in (V13.k4(), V13.octahedron()):
        for kw in (dict(Gam=1.0, gc=0.5, J=1.0, K=0.4, kappa=0.3), dict(Gam=1.0, gc=0.5, J=0.0, K=0.4, kappa=0.0), dict(Gam=1.0, gc=4.0, J=0.0, K=0.4, kappa=0.0),
                   dict(Gam=0.2, gc=2.0, J=1.0, K=0.4, kappa=0.3)):
            r = hole_report(g, t=0.05, **kw)
            out["hole"].append(r)
            print(f"{g.name} {kw}: overlap of neighbouring ground states {r['overlap_neighbours']:.4f}; charge held by the hole {r['charge_held_by_the_hole']:.3f} (a vertex of the closed model {r['charge_of_a_vertex_in_the_closed_model']:.3f});"
                  f" energy with hole {r['ground_energy_with_hole']:.4f} (closed {r['ground_energy_closed']:.4f}); band error / t {r['largest_band_error_over_t']:.3f}")
    g = V13.octahedron()
    kw = dict(Gam=1.0, gc=0.5, J=1.0, K=0.4, kappa=0.3)
    out["motion"] = hole_motion(g, 0.05, np.linspace(0, 60, 61), **kw)
    m = out["motion"]
    print("octahedron, hole started at vertex 0, t = 0.05: probability still at 0 after 10, 20, 40 units:", [round(m["exact"][i][0], 3) for i in (10, 20, 40)],
          "tight binding:", [round(m["tight_binding"][i][0], 3) for i in (10, 20, 40)])
    print("refinement of K4:", out["refinement"])
    json.dump(out, open(os.path.join(HERE, "results_open.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
