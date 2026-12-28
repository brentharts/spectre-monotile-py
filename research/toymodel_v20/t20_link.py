#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (fourteenth test): a link variable on the plane.

t20_rows.py to t20_cross.py: on a fixed lattice the matter supplies a source, the first-law value, local and at
the place of the energy, and no answer.  On a line the answer was given by a link variable that scales the whole
local energy, a lapse (t20_backreaction.py): the matter gave it no mass, and with an elastic energy of its own
(a Laplace law, assumed) its value at the cut was the first-law value.  Two questions on the plane.

Kill conditions (set before the run):
  (a) The matter supplies the law of the lapse if its answer chi(q) to a lapse phi0 cos(q x) has a term in q^2
      (an elastic energy) of the stabilizing sign.  It does not if chi(q) / q^2 tends to zero, or has the other sign.
  (b) A lapse with a Laplace law answers row by row if its values along the cut are nearer to the rows of the
      weighted energy than to that energy spread along the cut over a width of the order of its distance.

Definitions.  The lattice of t20_plane.py, 64 by 64.  For (a) it is closed in both directions (with a change of
sign across each seam).  Lapse coupling: every term of H at x is multiplied by 1 + lambda phi(x), bonds along x at
their middle.  Agreement coupling, for contrast: only the bonds along x are multiplied.  To second order the
energy per site of phi(x) = phi0 cos(q x) with an elastic constant K is (phi0^2 / 4) (K q^2 - lambda^2 chi(q)),
chi(q) = (4 / N) sum over filled o and empty e of |<e| V_q |o>|^2 / (E_e - E_o), V_q the coupled terms times cos(q x).
For (b): the open cylinder; the energy of the packet (t20_plane.py) per site; phi solves the lattice Laplace
equation with that source, K = lambda = 1, zero at the two open ends; its values along the cut are the mean of the
two columns beside it.  Row profiles, their distance and width, and the spread profile are those of t20_rows.py.

Exact statements
  E1  chi(0) = 0 for the lapse coupling: a uniform lapse multiplies H and changes no state.  No mass.
  E2  chi(q) >= 0: the answer of a ground state lowers the energy.  Whatever the matter adds to the energy of
      a link at second order has the destabilizing sign.

Results (run of this file)
  1. (Exact numerics; Negative)  chi(q) at q = 2 pi n / 64:
            n                        0         1         2         3         4         6         8
        critical, lapse              1e-29     6.66e-6   1.10e-4   4.04e-4   9.86e-4   3.43e-3   8.29e-3
            chi / |q|^3                        0.0070    0.0146    0.0158    0.0163    0.0168    0.0171
        gapped (m = 0.5), lapse      1e-29     2.14e-6   3.32e-5   1.61e-4   4.81e-4   2.15e-3   5.97e-3
            chi / q^4                          0.0230    0.0224    0.0214    0.0202    0.0178    0.0157
        critical, agreement          0.1639    0.1643    0.1656    0.1679    0.1711    0.1803    0.1934
     No mass (E1), and no elastic term: chi / q^2 falls to zero with q in both states (critical 6.9e-4 at n = 1,
     gapped 2.2e-4).  The answer of the critical state begins as 0.017 |q|^3 (n = 1 is below the lowest level of
     this lattice, 0.139, and lies lower), that of the gapped state as 0.023 q^4.  The agreement coupling has a
     mass, 0.164, of the destabilizing sign, as on a line.  Kill condition (a): the matter does not supply the
     law of the lapse.
  2. (Exact numerics; Negative)  The Laplace lapse of a packet at (D, w) = (8, 4), (16, 8), (16, 4):
        its sum along the cut equals the lapse of the one-dimensional problem with the energy summed over rows
        (5.2561, 1.7920, 3.5074; difference below 1e-12);
        its rows along the cut:  distance to the weighted energy   1.356    1.078    1.412
                                 distance to the spread profile    0.338    0.062    0.099
                                 width (rows)                      16.4     17.1     17.1
                                 width of the weighted energy      3.49     6.99     3.49
     Kill condition (b): a lapse with a Laplace law does not answer row by row.  Along the cut it is the energy
     spread over the distance, the profile that the gain of free bits was found not to have (t20_rows.py).

Reading.  Summed along the cut, everything found on a line carries over: the plane's lapse is the line's.  Row
by row it does not.  The source the matter supplies is local to the rows of the energy; a lapse obeying a
Laplace law is not, and no choice of its constant makes it so.  The quantity that is local in the continuum
argument is not the lapse but the focusing of the rays of the boundary, which involves the space part of the
metric as well: on a plane a lapse is not the whole of the geometry.  And the law itself is again not supplied:
the matter's own answer to a lapse has no mass, no elastic term, and the destabilizing sign.

Run:  python3 t20_link.py    (`--tests-only` for the checks only; about three minutes)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_plane as PL  # noqa: E402
import t20_rows as RW  # noqa: E402

MODES = (0, 1, 2, 3, 4, 6, 8)


def torus(L, m=0.0):
    """The lattice of t20_plane.py closed in both directions, with a change of sign across each seam."""
    N = L * L
    h = np.zeros((N, N))
    idx = lambda x, y: x * L + y
    for x in range(L):
        for y in range(L):
            i = idx(x, y)
            h[i, i] = m * (-1) ** (x + y)
            j = idx((x + 1) % L, y)
            t = -1.0 * (-1.0 if x + 1 == L else 1.0)
            h[i, j] += t
            h[j, i] += t
            j = idx(x, (y + 1) % L)
            t = -float((-1) ** x) * (-1.0 if y + 1 == L else 1.0)
            h[i, j] += t
            h[j, i] += t
    return h


def response(L, m):
    """chi(q) of the energy per site (phi0^2 / 4) (K q^2 - lambda^2 chi(q)) of a link phi0 cos(q x), for two couplings."""
    h = torus(L, m)
    e, U = np.linalg.eigh(h)
    Um, Up = U[:, e < 0], U[:, e > 0]
    gap = 1.0 / (e[e > 0][None, :] - e[e < 0][:, None])
    col = np.repeat(np.arange(L), L).astype(float)
    dx = col[None, :] - col[:, None]
    dx = np.where(dx > 1, dx - L, np.where(dx < -1, dx + L, dx))                 # the seam
    mid = col[:, None] + dx / 2
    xbond = (np.abs(dx) == 1)
    out = {"lowest_level": float(np.abs(e).min()), "lapse": [], "agreement": []}
    for n in MODES:
        q = 2 * math.pi * n / L
        c = np.cos(q * mid)
        for name, V in (("lapse", h * c), ("agreement", np.where(xbond, h, 0.0) * c)):
            M = Um.T @ V @ Up
            out[name].append({"n": n, "q": q, "chi": float(4.0 / (L * L) * np.sum(M * M * gap) * (0.5 if n == 0 else 1.0))})
    return out


def laplace_lapse(st, D, w):
    """The link with a Laplace law, K = lambda = 1, zero at the two open ends, sourced by the packet's energy per site."""
    Lx, Ly = st["Lx"], st["Ly"]
    u = PL.packet(st, D, w)
    P = np.outer(u, u)
    e = (st["h"] * P).sum(axis=1).reshape(Lx, Ly)
    ky = 2 * math.pi * np.fft.fftfreq(Ly)
    ek = np.fft.fft(e, axis=1)
    phik = np.zeros_like(ek)
    main = np.zeros((Lx, Lx))
    for j in range(Ly):
        main[:] = 0.0
        d = 2.0 + (2.0 - 2.0 * math.cos(ky[j]))
        for x in range(Lx):
            main[x, x] = d
            if x + 1 < Lx:
                main[x, x + 1] = main[x + 1, x] = -1.0
        phik[:, j] = np.linalg.solve(main, ek[:, j])
    phi = np.real(np.fft.ifft(phik, axis=1))
    mcut = Lx // 2
    at_cut = (phi[mcut - 1] + phi[mcut]) / 2
    T = PL.weights(st) * st["h"] * P
    A = PL.region(st)
    k_row = (2 * math.pi / PL.V) * T.sum(axis=1)[A].reshape(Lx // 2, Ly).sum(axis=0)
    pk = k_row / k_row.sum()
    pp = RW.circ_convolve(pk, RW.poisson(D, Ly))
    pl = at_cut / at_cut.sum()
    ecol = e.sum(axis=1)
    string = np.zeros((Lx, Lx))
    for x in range(Lx):
        string[x, x] = 2.0
        if x + 1 < Lx:
            string[x, x + 1] = string[x + 1, x] = -1.0
    one = np.linalg.solve(string, ecol)
    return {"D": D, "width": w, "energy": float(e.sum()),
            "sum_along_the_cut": float(at_cut.sum()), "one_dimensional_value": float((one[mcut - 1] + one[mcut]) / 2),
            "distance_to_the_weighted_energy": float(np.abs(pl - pk).sum()), "distance_to_the_spread_profile": float(np.abs(pl - pp).sum()),
            "width_of_the_lapse": RW.width(pl, Ly), "width_of_the_weighted_energy": RW.width(pk, Ly), "width_if_spread": RW.width(pp, Ly),
            "rows": {"lapse": [float(v) for v in pl], "weighted_energy": [float(v) for v in pk], "spread": [float(v) for v in pp]}}


# ---------------------------------------------------------------------------------------------- report
def report(L=64):
    st = PL.setup(L, L)
    r = {"critical": response(L, 0.0), "gapped": response(L, 0.5),
         "laplace": [laplace_lapse(st, 8, 4.0), laplace_lapse(st, 16, 8.0), laplace_lapse(st, 16, 4.0)]}
    brief = dict(r)
    brief["laplace"] = [{a: b for a, b in v.items() if a != "rows"} for v in r["laplace"]]
    print(json.dumps(brief, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_the_matter_gives_a_lapse_no_mass_and_no_elastic_term():
    for key, power, lo, hi in (("critical", 3, 0.014, 0.018), ("gapped", 4, 0.019, 0.024)):
        rows = rep()[key]["lapse"]
        assert rows[0]["chi"] < 1e-20 and all(x["chi"] > 0 for x in rows[1:])
        r2 = [x["chi"] / x["q"] ** 2 for x in rows[1:]]
        assert all(r2[i] < r2[i + 1] for i in range(len(r2) - 1)) and r2[0] < 1e-3
        assert all(lo < x["chi"] / abs(x["q"]) ** power < hi for x in rows[2:5])
    for key in ("critical", "gapped"):
        assert 0.15 < rep()[key]["agreement"][0]["chi"] < 0.2


def test_a_laplace_lapse_is_spread_along_the_cut():
    for x in rep()["laplace"]:
        assert abs(x["sum_along_the_cut"] - x["one_dimensional_value"]) < 1e-10
        assert x["distance_to_the_spread_profile"] < 0.35 < 1.0 < x["distance_to_the_weighted_energy"]
        assert x["width_of_the_lapse"] > 2 * x["width_of_the_weighted_energy"]


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_link.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
