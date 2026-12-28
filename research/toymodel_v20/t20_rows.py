#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (eleventh test): the local form.  Which rows of the boundary gain the free bits?

t20_plane.py: in a critical state on a plane the free bits of half a cylinder are a count on the boundary, and
they answer to distant energy at the first-law value.  That is one number for the whole cut.  A field equation on
the boundary needs more: the gain of each part of the boundary, given where the energy is along it.

Kill condition (set before the run): the local form fails if the rows that gain the free bits are nearer to the
energy spread along the boundary over a width of the order of its distance (as the value on a wall of a harmonic
function with a source at that distance) than to the rows that hold the energy.

Definitions.  The lattice, the region A (the right half), the packets and K = (2 pi / v) sum x h_x are those of
t20_plane.py, on 64 by 64 sites, eps = 1e-8.
  The gain per site.  S(A) is the trace of the entropy function H(C_A) of the correlations of A; its diagonal
  s(i) = [H(C_A)]_ii is a share of S(A) for each site (it adds up to S(A), and it does not depend on how levels of
  equal filling are split).  The gain of a site is the change of s(i) over eps; of a row, the sum over its sites.
  The weighted energy per site: every term of K is given half to each of its two sites.
  The spread profile: the rows of the weighted energy convolved around the cylinder with D / (pi (D^2 + y^2)).
  Profiles along the rows are divided by their sums; their distance is the sum of the absolute differences (0 to
  2); their width is the root mean square distance from the row of the packet.

Results (run of this file)
  1. Rows.            packet                 D = 8, w = 4    D = 16, w = 8    D = 16, w = 4    gapped, D = 8, w = 4
        share dS / d<K>                      0.927           0.904            0.709            0.830
        distance to the weighted energy      0.209           0.206            0.222            0.068
        distance to the spread profile       0.946           0.844            1.169            1.093
        width of the gain (rows)             5.43            9.43             5.52             3.41
        width of the weighted energy         3.49            6.99             3.49             3.13
        width of the spread profile          13.33           16.58            16.23            13.28
     The gain is in the rows of the energy.  It is wider than the energy by half in the critical state, and that
     does not grow with the distance: 5.43 rows at D = 8 and 5.52 at D = 16 for the same packet across.
     The kill condition is not met.
  2. Depth (Negative).  The gain is not at the cut.  Its mean depth is 9.55, 17.75, 16.63, 9.91 columns where
     the energy's is 8.58, 16.81, 16.50, 9.60; the share of the gain in the columns nearer the cut than half the
     distance is 0.088, 0.101, 0.038, 0.034.  The free bits that A gains are where the energy is.
  3. The other side (Negative).  The free bits of the other half change by 0.0013 and 0.0014 of d<K> (D = 8, 16),
     while those of A change by 0.927 and 0.904 of it: after the perturbation the two sides of the cut no longer
     have the same count.  The free bits of the whole state rise by 1.66 and 1.64 of d<K> (one level filled to
     eps: a term in eps ln(1/eps)), more than A gains, so what the two halves share falls.
     In windows of 8 rows of A, the change of what each window shares with the other half has the profile of the
     weighted energy (distance 0.073 and 0.098) and the opposite sign.

Reading.  The answer of S(A) to distant energy is local in every sense that can be computed: in the rows of the
energy, at the depth of the energy, and not shared with the other side.  It is the entropy of the excitation
itself, counted at the temperature of its distance from the cut; it is not a change of the count on the
boundary, which the other side would see.  So in two dimensions as on a line the lattice separates the two
readings of the area: what a region can still fix, which answers to energy by the first law, and what two sides
share across a cut, which does not answer at first order.  A derivation that sets the first equal to a change of
the second (an area) adds that as a postulate; nothing here supplies it.  What the result does supply is the
locality the postulate needs: the quantity that would be set equal to a change of area is carried by the rows
where the energy is, so a rule that moves the boundary row by row has a source row by row.

Run:  python3 t20_rows.py    (`--tests-only` for the checks only; about three minutes)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_plane as PL  # noqa: E402

LN2 = math.log(2)
EPS = 1e-8


def h2(nu):
    nu = np.clip(nu, 0.0, 1.0)
    out = np.zeros_like(nu)
    for x in (nu, 1 - nu):
        k = x > 1e-300
        out[k] -= x[k] * np.log2(x[k])
    return out


def contour(CA, Lx, Ly):
    """The diagonal of the entropy function of the correlations of A, per site, as an array (columns of A, rows)."""
    nu, U = np.linalg.eigh(CA)
    return ((U * U) @ h2(nu)).reshape(Lx // 2, Ly)


def poisson(D, Ly):
    y = np.arange(Ly) - Ly // 2
    k = sum(D / (math.pi * (D * D + (y + n * Ly) ** 2)) for n in range(-200, 201))
    return k / k.sum()


def circ_convolve(p, k):
    Ly = len(p)
    c = Ly // 2
    return np.array([sum(p[j] * k[(y - j + c) % Ly] for j in range(Ly)) for y in range(Ly)])


def width(p, Ly):
    y = np.arange(Ly) - Ly // 2
    return float(math.sqrt(max(np.sum(p * y * y), 0.0)))


def entropy_sites(C, sites):
    return PL.entropy_bits(C[np.ix_(sites, sites)])


def local_form(st, D, w, windows=False):
    Lx, Ly = st["Lx"], st["Ly"]
    A = PL.region(st)
    u = PL.packet(st, D, w)
    P = np.outer(u, u)
    C1 = st["C0"] + EPS * P
    s0 = contour(st["C0"][A, A], Lx, Ly)
    s1 = contour(C1[A, A], Lx, Ly)
    ds = (s1 - s0) * LN2 / EPS                                              # nats per unit of eps, per site of A
    T = PL.weights(st) * st["h"] * P
    k = (2 * math.pi / PL.V) * T.sum(axis=1)[A].reshape(Lx // 2, Ly)        # each bond shared by its two ends
    e = (st["h"] * P).sum(axis=1)[A].reshape(Lx // 2, Ly)                    # the energy itself, per site
    ds_row, k_row = ds.sum(axis=0), k.sum(axis=0)
    ps, pk = ds_row / ds_row.sum(), k_row / k_row.sum()
    pp = circ_convolve(pk, poisson(D, Ly))
    x = np.arange(Lx // 2) + 0.5
    ds_col, e_col = ds.sum(axis=1), e.sum(axis=1)
    out = {"D": D, "width": w, "share": float(ds.sum() / k.sum()), "dK": float(k.sum()),
           "sum_rule": float(abs(s0.sum() - PL.entropy_bits(st["C0"][A, A]))),
           "width_of_the_gain": width(ps, Ly), "width_of_the_weighted_energy": width(pk, Ly), "width_if_spread": width(pp, Ly),
           "distance_to_the_weighted_energy": float(np.abs(ps - pk).sum()), "distance_to_the_spread_profile": float(np.abs(ps - pp).sum()),
           "negative_part_of_the_gain": float(-ps[ps < 0].sum()),
           "depth_of_the_gain": float(np.sum(ds_col * x) / ds_col.sum()), "depth_of_the_energy": float(np.sum(e_col * x) / e_col.sum()),
           "gain_within_half_the_distance": float(ds_col[x < D / 2].sum() / ds_col.sum()),
           "rows": {"gain": [float(v) for v in ps], "weighted_energy": [float(v) for v in pk], "spread": [float(v) for v in pp]},
           "columns": {"gain": [float(v) for v in ds_col / ds_col.sum()], "energy": [float(v) for v in e_col / e_col.sum()]}}
    Bs = slice(0, Lx // 2 * Ly)
    dSB = (PL.entropy_bits(C1[Bs, Bs]) - PL.entropy_bits(st["C0"][Bs, Bs])) * LN2 / EPS
    dSall = float(h2(np.array([EPS]))[0]) * LN2 / EPS                      # the whole state: one level filled to eps
    out["other_side_over_dK"] = float(dSB / k.sum())
    out["whole_state_over_dK"] = float(dSall / k.sum())
    out["shared_over_dK"] = float((ds.sum() + dSB - dSall) / k.sum())       # the mutual information of the two halves
    if windows:
        nw = 8
        size = Ly // nw
        B = np.arange(0, Lx // 2 * Ly)
        SB0, SB1 = entropy_sites(st["C0"], B), entropy_sites(C1, B)
        col = np.repeat(np.arange(Lx), Ly)
        row = np.tile(np.arange(Ly), Lx)
        dI, kw = [], []
        for j in range(nw):
            Wn = np.where((col >= Lx // 2) & (row >= j * size) & (row < (j + 1) * size))[0]
            both = np.concatenate([B, Wn])
            i0 = entropy_sites(st["C0"], Wn) + SB0 - entropy_sites(st["C0"], both)
            i1 = entropy_sites(C1, Wn) + SB1 - entropy_sites(C1, both)
            dI.append((i1 - i0) * LN2 / EPS)
            kw.append(float(k_row[j * size:(j + 1) * size].sum()))
        dI, kw = np.array(dI), np.array(kw)
        out["windows"] = {"rows_each": size, "mutual_information_gain": [float(v) for v in dI / dI.sum()],
                          "weighted_energy": [float(v) for v in kw / kw.sum()], "total_over_dK": float(dI.sum() / k.sum()),
                          "distance": float(np.abs(dI / dI.sum() - kw / kw.sum()).sum())}
    return out


# ---------------------------------------------------------------------------------------------- report
def report(Lx=64, Ly=64):
    crit, gap = PL.setup(Lx, Ly), PL.setup(Lx, Ly, 0.5)
    r = {"critical_8": local_form(crit, 8, 4.0, windows=True), "critical_16": local_form(crit, 16, 8.0, windows=True),
         "critical_16_narrow_across": local_form(crit, 16, 4.0), "gapped_8": local_form(gap, 8, 4.0)}
    brief = {k: {a: b for a, b in v.items() if a not in ("rows", "columns")} for k, v in r.items()}
    print(json.dumps(brief, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_the_gain_is_in_the_rows_and_at_the_depth_of_the_energy():
    for key in ("critical_8", "critical_16", "critical_16_narrow_across", "gapped_8"):
        x = rep()[key]
        assert x["sum_rule"] < 1e-9 and x["negative_part_of_the_gain"] < 1e-5
        assert x["distance_to_the_weighted_energy"] < 0.25 < 0.8 < x["distance_to_the_spread_profile"]
        assert x["width_of_the_gain"] < 0.75 * x["width_if_spread"]
        assert x["gain_within_half_the_distance"] < 0.12 and abs(x["depth_of_the_gain"] - x["depth_of_the_energy"]) < 1.2
    a, b = rep()["critical_8"], rep()["critical_16_narrow_across"]
    assert abs(a["width_of_the_gain"] - b["width_of_the_gain"]) < 0.2          # same width across, twice the distance


def test_what_is_gained_is_not_shared_with_the_other_side():
    for key in ("critical_8", "critical_16"):
        x = rep()[key]
        assert x["share"] > 0.9 and abs(x["other_side_over_dK"]) < 0.01
        assert x["whole_state_over_dK"] > x["share"] and x["shared_over_dK"] < 0
        assert x["windows"]["distance"] < 0.12


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_rows.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
