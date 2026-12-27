#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (third test): the critical point.

t20_cut.py: in a gapped formed state the free bits of a cut respond to energy only where the energy is; the
first law's value is a ceiling that is not reached at a distance.  The reason given was the gap.  Here the same
chain at h = 1, where the gap closes: whether the first law is reached at every distance, and what the free bits
of a cut count there.

Kill condition (set before the run): the route stops at the critical point too if, for excitations whose size
grows in proportion to their distance from the cut, the share of the first-law value that the free bits reach
falls with the distance.

Definitions.  Ising chain H = - sum s^x s^x - h sum s^z, open, N = 512; the cut is in the middle, R the right
half; a = S(R).  A wave packet at distance D of width w is the one-particle state whose wave function is a
Gaussian of width w centred D sites from the cut, projected on the excitations of the chain; E is its energy.
The perturbed state is the Gaussian state whose correlations are moved a fraction eps from the ground state's
toward the packet's.  The first-law value is d<K> with K = c sum_x beta(x) h_x:
        h = 1:  c = pi (= 2 pi / v, v = 2), beta(x) = (N / pi) [cos(pi (l - x) / N) - cos(pi l / N)] / sin(pi l / N),
                l the length of R (the form for a region at the end of a finite critical chain; beta(x) -> x for
                x << N);
        h > 1:  c = 2 K'(1/h) / h, beta(x) = x  (t20_heat.py).
No number is fitted.

Results
  1. (Numeric) What the free bits of a cut count.  S of the half chain is 0.8725, 0.9567, 1.0405, 1.1240 bits for
     N = 128, 256, 512, 1024: 0.0842, 0.0838, 0.0836 bits per doubling.  Over 49 cuts of the chain of 512, S against
     log2 of the chord length (2 N / pi) sin(pi l / N): slope 0.0837, largest deviation 6e-5 bits.  The value for
     this critical point is 1/12 = 0.0833.
  2. (Numeric) Packets whose width is half their distance, h = 1: the energy falls as one over the size (E w =
     1.12 to 1.20) and the share of the first-law value reached does not fall with distance:
            distance D             4        8        16       32       64       128
            E                      0.558    0.281    0.141    0.071    0.035    0.019
            d<K>                   7.90     7.53     7.31     7.15     6.88     6.46
            share, eps = 1e-6      0.900    0.907    0.912    0.917    0.928    0.929
            share, eps = 1e-8      0.958    0.961    0.964    0.967    0.973    0.964
     and it rises toward 1 as eps falls (D = 64: 0.817, 0.928, 0.973 for eps = 1e-4, 1e-6, 1e-8; with the width
     equal to the distance, d<K> = 3.6 and the share is 0.941, 0.987, 0.998).
  3. (Numeric) The same packets at h = 1.25: the energy stops falling at the gap (E = 0.850, 0.620, 0.536, 0.510,
     0.502, 0.501) and the share falls: 0.909, 0.839, 0.573, 0.316, 0.162, 0.082 (eps = 1e-6).
  4. (Numeric, Negative) Packets of fixed width 2 at h = 1 (E = 0.558 at every distance): the share falls,
     0.900, 0.700, 0.436, 0.242, 0.129, 0.072 (eps = 1e-6).

Reading.  The kill condition is not met.  At the critical point the free bits of a cut respond to energy at
every distance, with the first-law value and no fitted number, for excitations as large as they are far.  What
the free bits count is no longer links: it is scales, one twelfth of a bit for each doubling of the size.  Two
limits.  An excitation much smaller than its distance is still not felt (result 4): the cut feels what is at a
distance only through wavelengths of the order of that distance.  And this is one space dimension and first
order: a first law, not yet a field equation for a metric.

Run:  python3 t20_critical.py    (`--tests-only` for the checks only; about ten seconds)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_heat as HT  # noqa: E402

DIST = (4, 8, 16, 32, 64, 128)


def setup(N, h):
    e, U = np.linalg.eigh(1j * HT.ising_A(N, h))
    G0 = np.real(1j * (U * np.sign(e)) @ U.conj().T)
    return {"N": N, "h": h, "G0": G0, "Up": U[:, e > 0]}


def packet(st, x0, w):
    """Covariance of the one-particle state whose wave function is a Gaussian at x0, width w, projected on the excitations."""
    pos = np.repeat(np.arange(st["N"]), 2).astype(float)
    g = np.exp(-(pos - x0) ** 2 / (2 * w * w))
    u = st["Up"] @ (st["Up"].conj().T @ g)
    u /= np.linalg.norm(u)
    return st["G0"] + 4 * np.imag(np.outer(u, u.conj()))


def energies(G, h):
    n = G.shape[0] // 2
    return (np.array([h * G[2 * j, 2 * j + 1] for j in range(n)]),
            np.array([G[2 * j + 1, 2 * j + 2] for j in range(n - 1)]))


def first_law_value(ds, db, m, N, h):
    j = np.arange(m, N)
    if h == 1.0:
        ell, c = N - m, math.pi

        def beta(d):
            return (N / math.pi) * (np.cos(math.pi * (ell - d) / N) - math.cos(math.pi * ell / N)) / math.sin(math.pi * ell / N)
    else:
        c = 2 * HT.ellipk(math.sqrt(1 - 1 / h ** 2)) / h

        def beta(d):
            return d
    return c * (np.sum(beta(j - m + 0.5) * ds[m:]) + np.sum(beta(j[:-1] - m + 1.0) * db[m:]))


def shares(st, width, eps_list=(1e-6, 1e-8), dist=DIST):
    N, h = st["N"], st["h"]
    m = N // 2
    s0, b0 = energies(st["G0"], h)
    S0 = HT.entropy_bits(st["G0"][2 * m:, 2 * m:])
    rows = []
    for D in dist:
        G1 = packet(st, m + D, width(D))
        s1, b1 = energies(G1, h)
        k = float(first_law_value(s1 - s0, b1 - b0, m, N, h))
        row = {"D": D, "width": width(D), "E": float((s1 - s0).sum() + (b1 - b0).sum()), "dK": k, "share": {}}
        for eps in eps_list:
            G = st["G0"] + eps * (G1 - st["G0"])
            row["share"][str(eps)] = float((HT.entropy_bits(G[2 * m:, 2 * m:]) - S0) * HT.LN2 / eps / k)
        rows.append(row)
    return rows


def log_law(st):
    N = st["N"]
    ms = np.arange(N // 8, 7 * N // 8 + 1, 8)
    S = np.array([HT.entropy_bits(st["G0"][2 * m:, 2 * m:]) for m in ms])
    x = np.log2((2 * N / math.pi) * np.sin(math.pi * (N - ms) / N))
    p = np.polyfit(x, S, 1)
    return {"cuts": len(ms), "slope": float(p[0]), "largest_deviation": float(np.abs(np.polyval(p, x) - S).max())}


def report(N=512):
    crit, gap = setup(N, 1.0), setup(N, 1.25)
    r = {"half_chain": {str(n): HT.entropy_bits(setup(n, 1.0)["G0"][n:, n:]) for n in (128, 256)},
         "log_law": log_law(crit),
         "critical_wide": shares(crit, lambda D: D / 2),
         "critical_wide_64": shares(crit, lambda D: D / 2, eps_list=(1e-4, 1e-6, 1e-8), dist=(64,)),
         "critical_wider_64": shares(crit, lambda D: float(D), eps_list=(1e-4, 1e-6, 1e-8), dist=(64,)),
         "gapped_wide": shares(gap, lambda D: D / 2, eps_list=(1e-6,)),
         "critical_narrow": shares(crit, lambda D: 2.0, eps_list=(1e-6,))}
    r["half_chain"]["512"] = HT.entropy_bits(crit["G0"][N:, N:])
    r["half_chain"]["1024"] = HT.entropy_bits(setup(1024, 1.0)["G0"][1024:, 1024:])
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_the_free_bits_of_a_cut_count_scales():
    hc = rep()["half_chain"]
    steps = [hc["256"] - hc["128"], hc["512"] - hc["256"], hc["1024"] - hc["512"]]
    assert all(abs(s - 1 / 12) < 1.5e-3 for s in steps)
    assert abs(rep()["log_law"]["slope"] - 1 / 12) < 1e-3 and rep()["log_law"]["largest_deviation"] < 1e-3


def test_at_the_critical_point_the_first_law_is_reached_at_every_distance():
    w = rep()["critical_wide"]
    a, b = [x["share"]["1e-06"] for x in w], [x["share"]["1e-08"] for x in w]
    assert min(a) > 0.88 and a[-1] >= a[0] and min(b) > 0.95 and all(y > x for x, y in zip(a, b))
    assert all(1.0 < x["E"] * x["width"] < 1.3 for x in w)
    s = rep()["critical_wider_64"][0]["share"]
    assert s["0.0001"] < s["1e-06"] < s["1e-08"] and s["1e-08"] > 0.99


def test_not_with_a_gap_and_not_for_small_excitations():
    g = [x["share"]["1e-06"] for x in rep()["gapped_wide"]]
    n = [x["share"]["1e-06"] for x in rep()["critical_narrow"]]
    assert g[-1] < 0.1 and n[-1] < 0.1 and all(g[i] > g[i + 1] for i in range(5)) and all(n[i] > n[i + 1] for i in range(5))
    assert rep()["gapped_wide"][-1]["E"] > 0.5


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_critical.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
