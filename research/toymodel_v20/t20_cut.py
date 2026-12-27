#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (second test): are the free bits of a cut a field sourced by energy?

S7's first test (t20_heat.py): outside stabilizer states, the state of a region is its local energy at a
temperature 1 / (c x), and dS = d<K> at first order.  Left open: a boundary that moves.  In this toymodel space
is the pattern of agreement, and S6 (t20_area.py) found that the free bits of a region are counted on its
boundary.  So the only "area" the model has for a cut is the free bits across it.  If K of every region is
c sum_x x h_x and the first law held at all distances, the change of that area would obey
        da(m+1) - 2 da(m) + da(m-1) = c de(m) ,
a field equation with the energy at the cut as its source, and energy E at distance x would change the area of a
cut by c x E: a field that grows with distance, as that of a point source does in one dimension.

Kill condition (set before the run): this route stops if the equation does not hold for energy at a distance
from the cut, up to a remainder that shrinks with the size of the perturbation.

Definitions.  Ising chain of t20_heat.py, N = 240, field h > 1, c = 2 K'(1/h) / h (no fit).  R_m is the sites
m, m+1, ...; L_m the sites below m; a(m) = S(R_m).  e(m) = <bond (m-1, m)> + (<site m-1> + <site m>) / 2.
K_R(m) = c sum over R_m of (distance from the cut) x (local energy), K_L(m) the same for L_m.  The excited state
is the ground state of the chain with the field raised by 1 on sites 149 to 151: a pure state that differs from
the ground state near those sites, with energy E above it.  The mixed perturbation is the Gaussian state whose
correlations are moved a fraction eps from those of the ground state toward those of the excited state.

Exact statement
  E1  dS(A) <= d<K_A> for any state and any region (the remainder is a relative entropy).  With K = c sum x h_x
      this is Bekenstein's bound: energy E at distance x raises the free bits of the region by at most c x E.
      For a pure state it holds from both sides of the cut at once.

Results
  1. (Numeric) Where the energy is outside the region the equation holds.  Mixed perturbation, cuts 152 to 180
     (R_m holds only the tail of the excitation): the second difference of da and c de(m) differ by 3.7e-4,
     2.1e-4, 1.1e-4 of the peak of the source for eps = 1e-4, 5e-5, 2.5e-5: a remainder that shrinks with eps.
  2. (Numeric, Negative) Where the energy is inside the region it fails, and the remainder does not shrink.  Cuts
     120 to 151: largest difference 0.644, 0.642, 0.635 of the peak for the same three eps.  The share of the
     first-law value that da reaches, by distance of the cut from site 150 (eps = 1e-4):
            distance             1        2        3        5        10       20       30
            h = 1.05             0.87     0.80     0.70     0.53     0.33     0.19     0.13
            h = 1.25             0.86     0.77     0.66     0.47     0.27     0.14     0.09
            h = 2                0.80     0.69     0.56     0.37     0.20     0.10     0.07
     da stops growing with distance: between cuts 120 and 140 its slope is 0.002 of the first-law slope.
  3. (Numeric) The pure excited state (E = 0.134 for h = 1.25; the raised field lowers the free bits of the cuts
     it sits on).  Change of the free bits of the cut, and the two first-law values, in bits:
            cut m                140       146       148       149       150       151       152       154       160
            da                   -0.0002   -0.0096   -0.0487   -0.1629   -0.2161   -0.2161   -0.1629   -0.0203   -0.0004
            d<K_L>               -0.0002   -0.0094   -0.0458   -0.1387   -0.0849   0.1865    0.6756    1.8802    5.1565
            d<K_R>               5.6995    2.4333    1.3113    0.6756    0.1865    -0.0849   -0.1387   -0.0197   -0.0004
     da is below both values at all 61 cuts from 120 to 180.  It follows the value of the side that does not hold
     the excitation and falls with it, by a factor of about 40 every 6 sites; the value of the side that holds
     the excitation grows with distance and is not approached.

Reading.  The kill condition is met.  The free bits of a cut are not a field with energy as its source: energy
changes them only where it sits.  The first law's c x E is a ceiling (Bekenstein's bound).  A pure state obeys
it from both sides of the cut, and the side that does not hold the energy leaves nothing at a distance.  A mixed
perturbation of size eps saturates at its own entropy, of order eps log(1 / eps), once c x E exceeds log(1 / eps).
The reason in both cases is the gap: the lightest excitation has energy 2 (h - 1), so c x E grows without limit
with x.  Reaching far needs excitations whose energy falls as one over their size, which exist only at the
critical point.  So for this route: the area law and the temperature are there, but area that responds to energy
at a distance is not, in a gapped formed state.  What is left to try is the critical point, where the free bits
of a cut are no longer a count of links but grow with the logarithm of the size.

Run:  python3 t20_cut.py    (`--tests-only` for the checks only; about ten seconds)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_heat as HT  # noqa: E402

N, LO, HI = 240, 120, 180
BUMP = (149, 151, 1.0)


def energies(G, h):
    """Site and bond energies of the unperturbed Hamiltonian from the covariance."""
    n = G.shape[0] // 2
    site = np.array([h * G[2 * j, 2 * j + 1] for j in range(n)])
    bond = np.array([G[2 * j + 1, 2 * j + 2] for j in range(n - 1)])     # bond (j, j+1)
    return site, bond


def k_right(ds, db, m, c):
    j = np.arange(m, len(ds))
    return c * (np.sum((j - m + 0.5) * ds[m:]) + np.sum((j[:-1] - m + 1) * db[m:]))


def k_left(ds, db, m, c):
    j = np.arange(0, m)
    return c * (np.sum((m - j - 0.5) * ds[:m]) + np.sum((m - 1 - j[:-1]) * db[:m - 1]))


def states(h):
    c = 2 * HT.ellipk(math.sqrt(1 - 1 / h ** 2)) / h
    G0 = HT.gaussian(HT.ising_A(N, h))
    hs = np.full(N, float(h))
    hs[BUMP[0]:BUMP[1] + 1] += BUMP[2]
    G1 = HT.gaussian(HT.ising_A(N, hs))
    S0 = {m: HT.entropy_bits(G0[2 * m:, 2 * m:]) for m in range(LO - 1, HI + 2)}
    return c, G0, G1, S0


def mixed(h, eps, st=None):
    c, G0, G1, S0 = st or states(h)
    G = G0 + eps * (G1 - G0)
    s0, b0 = energies(G0, h)
    s1, b1 = energies(G, h)
    ds, db = (s1 - s0) / eps, (b1 - b0) / eps
    ms = np.arange(LO - 1, HI + 2)
    da = np.array([HT.entropy_bits(G[2 * m:, 2 * m:]) - S0[m] for m in ms]) * HT.LN2 / eps
    dk = np.array([k_right(ds, db, m, c) for m in ms])
    second = da[2:] - 2 * da[1:-1] + da[:-2]
    source = np.array([c * (db[m - 1] + 0.5 * (ds[m - 1] + ds[m])) for m in ms[1:-1]])
    return {"cuts": ms[1:-1], "second": second, "source": source, "da": da[1:-1], "dk": dk[1:-1]}


def pure(h, st=None):
    c, G0, G1, S0 = st or states(h)
    s0, b0 = energies(G0, h)
    s1, b1 = energies(G1, h)
    ds, db = s1 - s0, b1 - b0
    rows = []
    for m in range(LO, HI + 1):
        rows.append({"cut": m, "da": HT.entropy_bits(G1[2 * m:, 2 * m:]) - S0[m],
                     "dK_L": k_left(ds, db, m, c) / HT.LN2, "dK_R": k_right(ds, db, m, c) / HT.LN2})
    return {"E": float(ds.sum() + db.sum()), "rows": rows}


def report():
    out = {"mixed": {}, "reach": {}}
    st = states(1.25)
    for eps in (1e-4, 5e-5, 2.5e-5):
        r = mixed(1.25, eps, st)
        peak = np.abs(r["source"]).max()
        outside = r["cuts"] >= 152
        out["mixed"][str(eps)] = {"outside_largest_share": float(np.abs(r["second"] - r["source"])[outside].max() / peak),
                                  "inside_largest_share": float(np.abs(r["second"] - r["source"])[~outside].max() / peak)}
        if eps == 1e-4:
            i, j = (int(np.flatnonzero(r["cuts"] == x)[0]) for x in (120, 140))
            out["slope_share"] = float(((r["da"][j] - r["da"][i]) / 20) / ((r["dk"][j] - r["dk"][i]) / 20))
    for h in (1.05, 1.25, 2.0):
        r = mixed(h, 1e-4, st if h == 1.25 else None)
        out["reach"][str(h)] = {str(d): float(r["da"][int(np.flatnonzero(r["cuts"] == 150 - d)[0])]
                                              / r["dk"][int(np.flatnonzero(r["cuts"] == 150 - d)[0])])
                                for d in (1, 2, 3, 5, 10, 20, 30)}
    out["pure"] = pure(1.25, st)
    print(json.dumps({k: v for k, v in out.items() if k != "pure"}, indent=1))
    print("E", out["pure"]["E"])
    for x in out["pure"]["rows"]:
        if x["cut"] in (140, 146, 148, 149, 150, 151, 152, 154, 160):
            print(x)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_the_equation_holds_where_the_energy_is_outside():
    e = [v["outside_largest_share"] for v in rep()["mixed"].values()]
    assert e[0] < 1e-3 and e[1] < 0.65 * e[0] and e[2] < 0.65 * e[1]


def test_it_fails_at_a_distance_and_the_remainder_does_not_shrink():
    e = [v["inside_largest_share"] for v in rep()["mixed"].values()]
    assert min(e) > 0.5 and max(e) - min(e) < 0.05
    assert abs(rep()["slope_share"]) < 0.01
    for h, row in rep()["reach"].items():
        v = list(row.values())
        assert all(v[i] > v[i + 1] for i in range(len(v) - 1)) and v[0] < 0.9 and v[-1] < 0.15


def test_a_pure_excitation_changes_a_cut_only_where_it_sits():
    rows = rep()["pure"]["rows"]
    assert all(x["da"] <= min(x["dK_L"], x["dK_R"]) + 1e-9 for x in rows)
    assert all(abs(x["da"]) < 1e-6 for x in rows if x["cut"] < 126 or x["cut"] > 175)
    assert min(x["da"] for x in rows) < -0.1


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_cut.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
