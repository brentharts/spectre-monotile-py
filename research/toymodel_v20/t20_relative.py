#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (fourth test): the relative entropy of a region, and what obeys the field equation.

t20_cut.py: in a gapped chain the free bits of a cut do not respond to energy at a distance; c x E is a ceiling.
t20_critical.py: at the critical point they do, for small mixed perturbations as large as they are far.  There is
a second quantity with a claim to be "the change of area": the relative entropy of the excited state of a region
to its ground state.  In the modular derivations of the Einstein equations (Jacobson's argument in the form given
by Dorau and Much for a Rindler wedge, and its extension to the compact Nariai horizon; see
NARIAI_RELATIVE_ENTROPY.md) it is the relative entropy of a coherent excitation that is identified with a quarter
of the change of area, and the modular weight is the Green kernel of the linearized equation for the area.
Here: the lattice form of those statements, in the gapped chain where the free bits failed.

Definitions.  Ising chain of t20_heat.py, open, h = 2 (c = 2 K'(1/h) / h = 2.1565); R the right half; rho the ground
state on R.  The excitation at distance d is a unitary acting on the sites d and d+1 from the cut (a rotation by
0.6 in the plane of one Majorana operator of each): the lattice form of a coherent excitation.
S_rel = Tr rho' (ln rho' - ln rho).  It is computed from the definition: ln rho is taken from the exact
correlations at 200 or more digits (rho has eigenvalues down to 1e-118 for 28 sites), and the local-energy form of
K is not used.  The first-law value is c sum over R of (distance from the cut) x (change of the local energy).

Exact statements
  E1  For an excitation made by a unitary inside the region, dS = 0 and S_rel = d<K>, at any strength: the first
      law is exact, and what equals c x E is the relative entropy, not the change of the free bits.
  E2  If K = c sum x h_x, then S_rel is linear in the distance of the excitation with slope c E, which is the
      statement that its second difference in the position of the cut is c times the energy at the cut: the
      modular weight is the Green kernel of the second difference (the lattice form of the linearized
      Raychaudhuri, or dilaton, equation with retarded data).  A region that does not hold the excitation has
      S_rel = 0.
  E3  In a finite chain in a pure state, a region of n sites facing m < n sites has n - m modes that are exactly
      pure; an excitation that reaches them has infinite relative entropy.  The statements above are for a region
      no larger than what it faces.

Results
  1. (Exact numerics) S_rel from the definition against the first-law value, in nats; E = 0.7431, c E = 1.6024:
            distance d            2          4          6          8          10         12
            first-law value       4.70979    7.91460    11.11942   14.32423   17.52904   20.73385
            S_rel, N = 56         4.70979    7.91460    11.11940   14.32312   17.51279   20.64791
            S_rel, N = 72         4.70979    7.91460    11.11942   14.32422   17.52872   20.72803
            difference, N = 56    2e-12      5e-9       1.5e-6     7.7e-5     9.3e-4     4.1e-3   (share)
            difference, N = 72    1e-16      1e-12      1.4e-9     3.3e-7     1.8e-5     2.8e-4   (share)
     The difference is a finite-size effect: at every distance it falls by a factor of 15 to 10000 from 56 to 72
     sites.  Slope of S_rel between d = 2 and d = 10 (N = 72): 1.60237 per site; c E = 1.60241.
  2. (Exact numerics) The free bits of R do not change: dS = 0 to 1e-190 at every distance.  The left half, which
     does not hold the excitation, has its state unchanged (largest change of a correlation: 0).
  3. (Exact numerics) E3: chain of 40, region of 24 sites facing 16: 8 modes with 1 - |nu| below 1e-190.

Reading.  The field equation that the free bits of a cut failed in t20_cut.py is obeyed by the relative entropy,
in a gapped chain, with no fitted number, and exactly in the limit of a long chain.  So the lattice separates two
readings of "area".  The count of free bits across a cut does not change when energy is added inside the region,
at any distance and any strength.  The distinguishability of the region's state from its ground state does, and
it is the energy weighted by the distance.  The modular derivations use the second and then posit that the
geometry answers with a change of area.  On a lattice in a gapped state that step has no counterpart: nothing
that can be counted at the cut changes.  At the critical point the two readings meet for small, wide, mixed
perturbations (t20_critical.py).  As in the continuum: the response is one-sided (the region that holds the
energy sees it, the other does not, which is the choice of retarded data), and nothing here fixes the coefficient
that would turn a relative entropy into an area.

Run:  python3 t20_relative.py    (`--tests-only` for the checks only; about four minutes; needs mpmath)
"""
import json
import math
import os
import sys

import mpmath as mp

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_heat as HT  # noqa: E402

H, THETA = 2.0, 0.6
DIST = (2, 4, 6, 8, 10, 12)


def ground(N, h):
    """Covariance of the ground state at the working precision: G = i U sign(e) U^dag."""
    n = 2 * N
    M = mp.matrix(n, n)
    for j in range(N):
        M[2 * j, 2 * j + 1] = 2j * mp.mpf(h)
        M[2 * j + 1, 2 * j] = -2j * mp.mpf(h)
        if j < N - 1:
            M[2 * j + 1, 2 * j + 2] = 2j
            M[2 * j + 2, 2 * j + 1] = -2j
    e, U = mp.eigh(M)
    G = (U * mp.diag([mp.sign(x) for x in e]) * U.H) * 1j
    return G.apply(mp.re)


def rotate(G, a, b, theta):
    O = mp.eye(G.rows)
    c, s = mp.cos(theta), mp.sin(theta)
    O[a, a], O[b, b], O[a, b], O[b, a] = c, c, -s, s
    return O * G * O.T


def block(G, lo, hi):
    n = hi - lo
    B = mp.matrix(n, n)
    for i in range(n):
        for j in range(n):
            B[i, j] = G[lo + i, lo + j]
    return B


def spectrum(GA):
    """Eigenvalues nu (real) and vectors of -i G, which is Hermitian."""
    nu, V = mp.eigh(GA * (-1j))
    return [mp.re(x) for x in nu], V


def entropy(nus):
    s = mp.mpf(0)
    for nu in nus:
        if nu > 0:
            for x in ((1 + nu) / 2, (1 - nu) / 2):
                if x > 0:
                    s -= x * mp.log(x)
    return s


def scan(N, dps, h=H, dist=DIST):
    mp.mp.dps = dps
    m = N // 2
    c = 2 * HT.ellipk(math.sqrt(1 - 1 / h ** 2)) / h
    G0 = ground(N, h)
    G0R = block(G0, 2 * m, 2 * N)
    nu, V = spectrum(G0R)
    W = (V * mp.diag([2 * mp.atanh(x) for x in nu]) * V.H) * (-1j)   # K = (i/4) sum W_ab g_a g_b, rho = exp(-K) / Z
    S0 = entropy(nu)
    rows = []
    for d in dist:
        x0 = m + d
        G1 = rotate(G0, 2 * x0, 2 * x0 + 2, mp.mpf(THETA))
        G1R = block(G1, 2 * m, 2 * N)
        D = G1R - G0R
        dK = sum(mp.re(W[i, j]) * D[i, j] for i in range(D.rows) for j in range(D.cols)) / 4
        dS = entropy(spectrum(G1R)[0]) - S0 if d in (dist[0], dist[-1]) else mp.mpf(0)
        left = max(abs(G1[i, j] - G0[i, j]) for i in range(2 * m) for j in range(2 * m)) if d == dist[0] else mp.mpf(0)
        ds = [float(h * (G1[2 * j, 2 * j + 1] - G0[2 * j, 2 * j + 1])) for j in range(N)]
        db = [float(G1[2 * j + 1, 2 * j + 2] - G0[2 * j + 1, 2 * j + 2]) for j in range(N - 1)]
        law = c * (sum((j - m + 0.5) * ds[j] for j in range(m, N)) + sum((j - m + 1) * db[j] for j in range(m, N - 1)))
        rows.append({"d": d, "S_rel": float(dK - dS), "first_law": law, "share_missing": float(1 - (dK - dS) / law),
                     "dS": float(dS), "left_half_change": float(left), "E": sum(ds) + sum(db)})
        print(N, rows[-1], flush=True)
    return {"N": N, "digits": dps, "c": c, "cE": c * rows[0]["E"], "smallest_1_minus_nu": float(min(1 - abs(x) for x in nu)),
            "rows": rows, "slope": (rows[4]["S_rel"] - rows[0]["S_rel"]) / (dist[4] - dist[0])}


def pure_modes(N=40, n=24, dps=200, h=H):
    mp.mp.dps = dps
    nu, _ = spectrum(block(ground(N, h), 2 * (N - n), 2 * N))
    return {"N": N, "region": n, "faces": N - n, "pure_modes": sum(1 for x in nu if x > 0 and 1 - x < mp.mpf(10) ** (-190))}


def report():
    r = {"N56": scan(56, 200), "N72": scan(72, 220), "finite_rank": pure_modes()}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_the_relative_entropy_is_the_energy_weighted_by_the_distance():
    a, b = rep()["N56"]["rows"], rep()["N72"]["rows"]
    assert all(abs(x["share_missing"]) < 5e-3 for x in a) and all(abs(x["share_missing"]) < 5e-4 for x in b)
    assert all(abs(y["share_missing"]) < abs(x["share_missing"]) / 10 for x, y in zip(a, b))
    assert abs(b[0]["share_missing"]) < 1e-12 and abs(b[2]["share_missing"]) < 1e-8
    assert abs(rep()["N72"]["slope"] - rep()["N72"]["cE"]) < 1e-4 * rep()["N72"]["cE"]
    assert b[-1]["S_rel"] > 4 * b[0]["S_rel"]


def test_the_free_bits_do_not_change_and_the_other_side_sees_nothing():
    for k in ("N56", "N72"):
        rows = rep()[k]["rows"]
        assert all(abs(x["dS"]) < 1e-150 for x in rows) and rows[0]["left_half_change"] == 0.0
        assert rep()[k]["smallest_1_minus_nu"] > 1e-170


def test_a_region_larger_than_what_it_faces_has_pure_modes():
    f = rep()["finite_rank"]
    assert f["pure_modes"] == f["region"] - f["faces"] == 8


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_relative.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
