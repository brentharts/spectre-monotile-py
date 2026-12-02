#!/usr/bin/env python3
"""toymodel_v15, S2e: three more open items of NONINVERTIBLE_GAUGING.md.

I.   The Ising model of the register (S2c) on registers of up to 20 bits: triangulated spheres from the
     tetrahedron, octahedron and icosahedron (t13_square_sphere.Surface).  Where the curvature of the ground
     energy peaks, against the size and the mean degree.

II.  The hole and the unpaired Majorana mode.  The level-2 model of the paper has one Majorana mode per cone
     point, H = -(i/4) sum_pq A_pq g_p g_q with A a Kasteleyn orientation (flux Phi = +-i on every face).  With
     the hole at r the mode at r is cut off (Definition), which leaves an odd number: one unpaired mode.  Let the
     hole hop with amplitude t, changing nothing else, as in S2d.  In a sector of fixed fermion parity the
     ground state for each position is unique; the hop is t times the overlap of two of them, a complex number.
     Its phase round a face is a flux felt by the hole.

III. Is that a direction of time?  The two signs of Phi are compared: spectrum, and the motion of a hole
     started at one vertex, against the mirror image.

    python3 t15_more.py [--tests-only] [--skip-ising]      (the Ising part takes about 7 minutes)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import scipy.sparse.linalg as sla

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v13"))
import t13_square_sphere as SQ  # noqa: E402
import t13_majorana_gap as MG  # noqa: E402


def edges_of(tri):
    return sorted({tuple(sorted((t[i], t[(i + 1) % 3]))) for t in tri for i in range(3)})


# ----------------------------------------------------------------------------------------------- I
def ising_even_energy(nv, E, h, k=1):
    """lowest k levels of -sum Z Z - h sum X on the even sector, written on the configurations of spins 1..nv-1 with spin 0 up"""
    dim = 2 ** (nv - 1)
    idx = np.arange(dim)
    spin = lambda p: np.ones(dim) if p == 0 else 1.0 - 2 * ((idx >> (p - 1)) & 1)
    zz = np.zeros(dim)
    for a, b in E:
        zz += spin(a) * spin(b)
    masks = [dim - 1] + [1 << (p - 1) for p in range(1, nv)]           # flipping spin 0 = flipping all the others

    def mv(v):
        out = -zz * v
        for m in masks:
            out -= h * v[idx ^ m]
        return out
    if dim <= 512:
        H = np.array([mv(e) for e in np.eye(dim)])
        return np.linalg.eigvalsh(H)[:k]
    w = sla.eigsh(sla.LinearOperator((dim, dim), matvec=mv, dtype=float), k=k, which="SA", tol=1e-10)[0]
    return np.sort(w)


def crossover(nv, E, hs):
    E0 = np.array([ising_even_energy(nv, E, h)[0] for h in hs])
    d2 = -np.gradient(np.gradient(E0, hs), hs) / nv
    i = int(np.argmax(d2[2:-2])) + 2
    a, b, c = np.polyfit(hs[i - 1:i + 2], d2[i - 1:i + 2], 2)
    return float(-b / (2 * a)), float(d2[i]), d2.tolist()


# ----------------------------------------------------------------------------------------------- II
def gammas(n):
    """n Majorana operators on n/2 qubits (Jordan-Wigner)"""
    X = np.array([[0, 1], [1, 0]], complex)
    Y = np.array([[0, -1j], [1j, 0]])
    Z = np.diag([1.0, -1.0]).astype(complex)
    I = np.eye(2, dtype=complex)
    out = []
    for j in range(n // 2):
        for op in (X, Y):
            m = np.array([[1.0 + 0j]])
            for q in range(n // 2):
                m = np.kron(m, Z if q < j else (op if q == j else I))
            out.append(m)
    return out


class HoleMajorana:
    def __init__(self, name, target=-1, a=1, b=0):
        S = SQ.Surface(name, a, b)
        self.S, self.nv = S, S.nv
        self.E = edges_of(S.tri)
        self.A = np.array(MG.kasteleyn(S.tri, S.nv, target=target), float)
        self.g = gammas(self.nv)
        d = 2 ** (self.nv // 2)
        P = np.eye(d, dtype=complex)
        for m in self.g:
            P = P @ m
        self.parity = P * (1j) ** (self.nv // 2)                       # squares to 1, commutes with every bilinear
        self.parity = self.parity if np.allclose(self.parity @ self.parity, np.eye(d)) else self.parity * 1j
        self.adj = np.zeros((self.nv, self.nv))
        for a, b in self.E:
            self.adj[a, b] = self.adj[b, a] = 1

    def h(self, r):
        """the level-2 Hamiltonian with the mode at r cut off (r = None: closed)"""
        A = self.A.copy()
        if r is not None:
            A[r, :] = 0
            A[:, r] = 0
        d = len(self.g[0])
        H = np.zeros((d, d), complex)
        for p in range(self.nv):
            for q in range(self.nv):
                if A[p, q]:
                    H += -0.25j * A[p, q] * self.g[p] @ self.g[q]
        return H

    def ground(self, r, sign):
        """ground state of h(r) in the sector parity = sign, and the gap above it in that sector"""
        H = self.h(r)
        w, v = np.linalg.eigh(self.parity)
        B = v[:, np.sign(w) == sign]
        e, u = np.linalg.eigh(B.conj().T @ H @ B)
        return e[0], B @ u[:, 0], e[1] - e[0]

    def overlaps(self, sign):
        gs = [self.ground(r, sign) for r in range(self.nv)]
        O = np.array([[np.vdot(gs[a][1], gs[b][1]) for b in range(self.nv)] for a in range(self.nv)])
        return O, gs[0][0], min(x[2] for x in gs)

    def zero_mode(self, r):
        """the unpaired mode with the hole at r: null vector of A without row and column r; its weight on the neighbours of r"""
        keep = [p for p in range(self.nv) if p != r]
        A = self.A[np.ix_(keep, keep)]
        u, s, vt = np.linalg.svd(A)
        v = vt[-1]
        nb = [i for i, p in enumerate(keep) if self.adj[r, p]]
        return float(s[-1]), float(np.sum(v[nb] ** 2))

    def full(self, t):
        d = len(self.g[0])
        H = np.zeros((self.nv * d, self.nv * d), complex)
        for r in range(self.nv):
            H[r * d:(r + 1) * d, r * d:(r + 1) * d] = self.h(r)
        return H - t * np.kron(self.adj, np.eye(d))

    def faces_ccw(self):
        """the faces, counter-clockwise seen from outside"""
        P = np.array(self.S.pos, float)[:self.nv]
        out = []
        for a, b, c in self.S.tri:
            n = np.cross(P[b] - P[a], P[c] - P[a])
            out.append((a, b, c) if n @ (P[a] + P[b] + P[c]) > 0 else (a, c, b))
        return out


def face_phases(O, faces):
    """phase of the product of the hops round each face, in units of pi"""
    return [float(np.angle(O[b, a] * O[c, b] * O[a, c]) / math.pi) for a, b, c in faces]


def mirror_fixing(hm, v0=0):
    """a reflection of the polyhedron that fixes vertex v0: the permutation of the vertices"""
    P = np.array(hm.S.pos, float)[:hm.nv]
    v1 = int(np.nonzero(hm.adj[v0])[0][0])
    n = np.cross(P[v0], P[v1])
    n = n / np.linalg.norm(n)
    R = np.eye(3) - 2 * np.outer(n, n)
    Q = P @ R.T
    perm = [int(np.argmin(np.linalg.norm(P - q, axis=1))) for q in Q]
    assert sorted(perm) == list(range(hm.nv)) and np.allclose(P[perm], Q, atol=1e-6)
    return perm


def motion(O, t, times, start=0):
    """the hole in the band of one parity sector: probability of each position"""
    Heff = -t * (O * (np.abs(O) > 1e-12)) * 1.0
    Heff = Heff * (1 - np.eye(len(O)))
    w, v = np.linalg.eigh((Heff + Heff.conj().T) / 2)
    out = []
    for T in times:
        psi = v @ (np.exp(-1j * w * T) * v.conj().T[:, start])
        out.append(np.abs(psi) ** 2)
    return np.array(out)


def circulation(O, t, times, hm, start=0):
    """net current round the ring of neighbours of the start vertex, counter-clockwise seen from outside, for the hole started there"""
    P = np.array(hm.S.pos, float)[:hm.nv]
    nb = [int(p) for p in np.nonzero(hm.adj[start])[0]]
    axis = P[start] / np.linalg.norm(P[start])
    e1 = np.cross(axis, [0.3, 0.5, 0.8])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)
    nb.sort(key=lambda p: math.atan2(P[p] @ e2, P[p] @ e1))
    Heff = -t * O * hm.adj
    Heff = (Heff + Heff.conj().T) / 2
    w, v = np.linalg.eigh(Heff)
    out = []
    for T in times:
        psi = v @ (np.exp(-1j * w * T) * v.conj().T[:, start])
        c = 0.0
        for i in range(len(nb)):
            a, b = nb[i], nb[(i + 1) % len(nb)]
            if hm.adj[a, b]:
                c += 2 * float(np.imag(np.conj(psi[b]) * Heff[b, a] * psi[a]))
        out.append(c)
    return np.array(out)


def general_register(name, a, b):
    """the two parity sectors of the hole with the Majoranas on a register whose vertices have two degrees"""
    hm = HoleMajorana(name, a=a, b=b)
    nv = hm.nv
    faces = hm.faces_ccw()
    times = np.linspace(0, 12, 121)
    AA = hm.A @ hm.A
    rows = []
    for sign in (1, -1):
        O, E0, gap = hm.overlaps(sign)
        nb = [abs(O[x, y]) for x, y in hm.E]
        ph = face_phases(O, faces)
        band = np.sort(-np.linalg.eigvalsh(O * hm.adj))
        worst = 0.0
        for start in range(nv):
            P = motion(O * hm.adj, 1.0, times, start=start)
            far = [p for p in range(nv) if p != start and not hm.adj[start, p]]
            worst = max(worst, float(P[:, far].sum(1).max()))
        rows.append({"carries_the_mode": bool(max(nb) < 0.9), "overlap_of_neighbours_min_max": [float(min(nb)), float(max(nb))], "face_phase_over_pi_min_max": [min(ph), max(ph)],
                     "band_width_in_units_of_t": float(band[-1] - band[0]), "distinct_levels": len(set(np.round(band, 6))), "largest_probability_beyond_the_neighbours": worst})
    rows.sort(key=lambda r: r["carries_the_mode"])
    weights = [hm.zero_mode(r)[1] for r in range(nv)]
    return {"register": f"{name} ({a},{b})", "bits": nv, "degrees": sorted(set(int(x) for x in hm.adj.sum(1))), "A_squared_is_diagonal": bool(np.allclose(AA, np.diag(np.diag(AA)))),
            "unpaired_mode_weight_on_the_rim_min_max": [float(min(weights)), float(max(weights))], "free": rows[0], "with_mode": rows[1]}


# ---------------------------------------------------------------------------------------------
def test_majoranas_and_closed_model():
    hm = HoleMajorana("icosahedron")
    g = hm.g
    assert all(np.allclose(g[a] @ g[b] + g[b] @ g[a], 2 * np.eye(64) * (a == b)) for a in range(12) for b in range(12))
    assert np.allclose(hm.A @ hm.A, -5 * np.eye(12))                       # the Kasteleyn matrix of the icosahedron
    w = np.linalg.eigvalsh(hm.h(None))
    assert abs(w[0] + 3 * math.sqrt(5)) < 1e-9                             # six levels of sqrt 5 filled: -(6 sqrt 5)/2
    assert np.allclose(hm.parity @ hm.h(3), hm.h(3) @ hm.parity)


def test_hole_leaves_one_unpaired_mode_on_its_rim():
    hm = HoleMajorana("icosahedron")
    for r in (0, 5):
        s, weight = hm.zero_mode(r)
        assert s < 1e-12 and weight > 0.99, (s, weight)


def test_band_of_the_full_model_is_the_overlap_matrix():
    hm = HoleMajorana("octahedron")
    t = 0.01
    w = np.linalg.eigvalsh(hm.full(t))
    bands = []
    for sign in (1, -1):
        O, E0, gap = hm.overlaps(sign)
        bands += list(E0 - t * np.linalg.eigvalsh(O * hm.adj))
    low = np.sort(w[np.abs(w - E0) < 0.2])
    assert len(low) == 2 * hm.nv                                            # one band for each parity
    assert np.max(np.abs(low - np.sort(bands))) < 0.05 * t, np.max(np.abs(low - np.sort(bands))) / t      # the error is of second order in t


def test_ising_small():
    assert abs(ising_even_energy(4, [(a, b) for a in range(4) for b in range(a + 1, 4)], 0.0)[0] + 6) < 1e-12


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
    out = {"ising": [], "hole_majorana": {}}
    hs = np.arange(0.2, 7.01, 0.1)
    path = os.path.join(HERE, "results_more.json")
    surfaces = (("tetrahedron", 1, 0), ("octahedron", 1, 0), ("tetrahedron", 1, 1), ("tetrahedron", 2, 0), ("icosahedron", 1, 0), ("octahedron", 1, 1),
                ("tetrahedron", 2, 1), ("octahedron", 2, 0), ("tetrahedron", 3, 0))
    if "--skip-ising" in argv and os.path.exists(path):
        out["ising"] = json.load(open(path))["ising"]
        surfaces = ()
    for name, a, b in surfaces:
        S = SQ.Surface(name, a, b)
        E = edges_of(S.tri)
        hstar, peak, d2 = crossover(S.nv, E, hs)
        deg = 2 * len(E) / S.nv
        out["ising"].append({"surface": f"{name} ({a},{b})", "bits": S.nv, "mean_degree": deg, "h_of_largest_curvature": hstar, "g_over_Gamma": 2 * hstar, "peak": peak,
                             "h_over_mean_degree": hstar / deg, "curvature": d2})
        print(f"Ising, {name} ({a},{b}): {S.nv} bits, mean degree {deg:.2f}: curvature peaks at h = {hstar:.2f} (g = {2 * hstar:.2f} Gamma), h / degree = {hstar / deg:.3f}, peak {peak:.3f}", flush=True)
    out["ising_h"] = hs.tolist()

    for name in ("tetrahedron", "octahedron", "icosahedron"):
        res = {}
        hms = {tg: HoleMajorana(name, target=tg) for tg in (-1, 1)}
        hm = hms[-1]
        z = int(hm.adj[0].sum())
        faces = hm.faces_ccw()
        s, weight = hm.zero_mode(0)
        res["degree"] = z
        res["A_squared_is_minus_degree"] = bool(np.allclose(hm.A @ hm.A, -z * np.eye(hm.nv)))
        res["unpaired_mode_weight_on_the_neighbours_of_the_hole"] = weight
        E_closed = float(np.linalg.eigvalsh(hm.h(None))[0])
        sectors = {}
        for tg, h_ in hms.items():
            for sign in (1, -1):
                O, E0, gap = h_.overlaps(sign)
                nbr = [abs(O[a, b]) for a, b in h_.E]
                kind = "same_parity_as_the_closed_ground_state" if min(nbr) > 0.99 else "other_parity"
                ph = face_phases(O, faces)
                band = np.sort(-np.linalg.eigvalsh(O * h_.adj))
                sectors[(tg, kind)] = O
                res[f"flux_{tg:+d}_{kind}"] = {"ground_energy_with_hole": float(E0), "ground_energy_closed": E_closed, "gap_in_the_sector": float(gap),
                                               "overlap_of_neighbours_min_max": [float(min(nbr)), float(max(nbr))], "overlap_times_sqrt_degree": float(max(nbr) * math.sqrt(z)),
                                               "hop_is_minus_or_plus_i_A_over_sqrt_degree": bool(np.allclose(np.abs(O * h_.adj), np.abs(h_.A) / math.sqrt(z), atol=1e-9)) if kind == "other_parity" else None,
                                               "face_phase_over_pi_min_max": [min(ph), max(ph)], "band_in_units_of_t": [float(x) for x in band]}
        t = 0.02
        w = np.linalg.eigvalsh(hm.full(t))
        bands = []
        for sign in (1, -1):
            O, E0, gap = hm.overlaps(sign)
            bands += list(E0 - t * np.linalg.eigvalsh(O * hm.adj))
        low = np.sort(w[np.abs(w - E0) < 0.4])
        res["band_error_over_t"] = float(np.max(np.abs(low - np.sort(bands))) / t) if len(low) == len(bands) else None
        # the two signs of the flux, in the sector where the hole carries the mode
        Op, Om = sectors[(1, "other_parity")], sectors[(-1, "other_parity")]
        times = np.linspace(0, 2 * math.pi, 81)
        perm = mirror_fixing(hm, 0)
        Pp, Pm = motion(Op * hm.adj, 1.0, times), motion(Om * hm.adj, 1.0, times)
        res["probabilities_the_same_for_both_signs_of_the_flux"] = bool(np.allclose(Pp, Pm, atol=1e-9))
        res["probabilities_are_their_own_mirror_image"] = bool(np.allclose(Pp[:, perm], Pp, atol=1e-9))
        nb = np.nonzero(hm.adj[0])[0]
        far = [p for p in range(hm.nv) if p != 0 and not hm.adj[0, p]]
        res["caged"] = {"start_is_cos_squared": bool(np.allclose(Pp[:, 0], np.cos(times) ** 2, atol=1e-9)),
                        "each_neighbour_is_sin_squared_over_degree": bool(np.allclose(Pp[:, nb], (np.sin(times) ** 2 / z)[:, None], atol=1e-9)),
                        "largest_probability_beyond_the_neighbours": float(Pp[:, far].max()) if far else 0.0}
        Cp, Cm = circulation(Op, 1.0, times, hms[1]), circulation(Om, 1.0, times, hms[-1])
        res["circulation"] = {"times": times.tolist(), "flux_plus": Cp.tolist(), "flux_minus": Cm.tolist(), "opposite": bool(np.allclose(Cp, -Cm, atol=1e-9)),
                              "largest": float(np.max(np.abs(Cp))), "one_sign_throughout": bool(np.all(Cp >= -1e-12) or np.all(Cp <= 1e-12))}
        Pfree = motion(sectors[(-1, "same_parity_as_the_closed_ground_state")] * hm.adj, 1.0, times)
        res["free_sector"] = {"largest_probability_beyond_the_neighbours": float(Pfree[:, far].max()) if far else 0.0}
        res["probability"] = {"times": times.tolist(), "start_bound": Pp[:, 0].tolist(), "start_free": Pfree[:, 0].tolist(),
                              "beyond_bound": (Pp[:, far].sum(1).tolist() if far else []), "beyond_free": (Pfree[:, far].sum(1).tolist() if far else [])}
        out["hole_majorana"][name] = res
        f, o = res["flux_-1_same_parity_as_the_closed_ground_state"], res["flux_-1_other_parity"]
        print(f"{name} (degree {z}, A^2 = -degree: {res['A_squared_is_minus_degree']}): unpaired mode on the rim of the hole {weight:.3f}; energy closed {E_closed:.4f}, with hole {f['ground_energy_with_hole']:.4f}")
        print(f"   parity of the closed ground state: overlap of neighbours {f['overlap_of_neighbours_min_max']}, phase per face / pi {[round(x, 6) for x in f['face_phase_over_pi_min_max']]}, band / t {[round(x, 4) for x in f['band_in_units_of_t']]}")
        print(f"   other parity: overlap x sqrt(degree) {o['overlap_times_sqrt_degree']:.6f}, hop = +-i A / sqrt(degree): {o['hop_is_minus_or_plus_i_A_over_sqrt_degree']},"
              f" phase per face / pi {[round(x, 6) for x in o['face_phase_over_pi_min_max']]} (flux reversed: {[round(x, 6) for x in res['flux_+1_other_parity']['face_phase_over_pi_min_max']]}), band / t {[round(x, 4) for x in o['band_in_units_of_t']]}")
        print(f"   band error / t at t = {t}: {res['band_error_over_t']}; caged: {res['caged']}; free sector reaches beyond the neighbours with probability {res['free_sector']['largest_probability_beyond_the_neighbours']:.3f}")
        print(f"   both signs of the flux: probabilities the same {res['probabilities_the_same_for_both_signs_of_the_flux']}; circulation opposite {res['circulation']['opposite']}, of one sign {res['circulation']['one_sign_throughout']}, largest {res['circulation']['largest']:.4f}")
    out["hole_majorana_general"] = []
    for name, a, b in (("tetrahedron", 1, 1), ("tetrahedron", 2, 0), ("octahedron", 1, 1), ("tetrahedron", 2, 1)):
        r = general_register(name, a, b)
        out["hole_majorana_general"].append(r)
        f, m = r["free"], r["with_mode"]
        print(f"{r['register']}: {r['bits']} bits, degrees {r['degrees']}, mode on the rim {[round(x, 2) for x in r['unpaired_mode_weight_on_the_rim_min_max']]};"
              f" free: overlap {[round(x, 3) for x in f['overlap_of_neighbours_min_max']]}, band width {f['band_width_in_units_of_t']:.2f}, beyond the neighbours {f['largest_probability_beyond_the_neighbours']:.2f};"
              f" with the mode: overlap {[round(x, 3) for x in m['overlap_of_neighbours_min_max']]}, phase per face / pi {[round(x, 3) for x in m['face_phase_over_pi_min_max']]},"
              f" band width {m['band_width_in_units_of_t']:.2f} in {m['distinct_levels']} levels, beyond the neighbours {m['largest_probability_beyond_the_neighbours']:.2f}")
    json.dump(out, open(os.path.join(HERE, "results_more.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
