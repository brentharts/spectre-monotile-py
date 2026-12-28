#!/usr/bin/env python3
"""
toymodel_v21, stage S4: is energy a source for curvature?

S3: the matter charges a fixed price for each defect.  A fixed price says how much curvature there is, not where.
A law needs the price of curvature at a place to depend on the energy of the matter at that place.

Kill condition (PLAN.md, set before any run): energy is not a source for curvature if the difference that an
excitation makes to the price of a change of the graph has no fixed sign, or is not proportional to the energy,
or does not fall with the distance.

Two ways of asking, because a flip does not make curvature of one sign: it lowers the sides of two faces and
raises those of two others.

Part 1, flips, the state held fixed.  Honeycomb torus of 40 by 40 (1600 sites, a gap of 0.184 at half filling).
The excitation: the parts of a Gaussian of width w at the cones in the empty and in the filled levels, p and h; a
pair changes the correlations by p p^T - h h^T (per angle squared, as in v20), a particle by p p^T.  For every bond
and both ways of turning it, the change the excitation makes to the price of the flip, <H' - H> with and without
it.  Compared with the curvature-weighted energy of the flip: the excitation's energy on the two faces that lose
a side less that on the two that gain one (a bond's energy shared between its two faces).  If curvature were
cheaper where the energy is, the change of the price would be minus a constant times this.
Part 2, an isolated five-sided face, the excitation free to adjust.  Icosahedral graph, n = 15 (4500 sites,
five-sided faces 15 faces apart).  One more particle held by a trap kappa d^2, d the distance in faces from a
centre face: the least level of h + kappa d^2 within the empty levels.  The same for a hole in the filled levels.
Centres: a five-sided face, faces at 1, 2, 4, 6 from it, and the face farthest from all twelve (10 faces).

Results (run of this file)
  1. Flips.  The change of the price is local: its mean size in shells of one width from the centre is 0.077,
     0.029, 0.0055, 0.0012, 0.0004 (pair, w = 3).  Summed over all flips it is -4.00 times the energy of a pair
     (both widths): every bond that carries the excitation's energy is taken away by four flips.  So any
     change of the graph is cheaper where the energy is.
     (Negative) It does not choose the sign of curvature.  Within three widths, for w = 3 and 5:
            pair       share of flips made dearer 0.45, 0.48;  correlation with the curvature-weighted energy
                       0.34, 0.41, with slope +0.19, +0.22
            particle   0.62, 0.64;  correlation 0.21, 0.27
     No fixed sign, a weak proportionality, and the slope has the sign that makes positive curvature dearer
     where the energy is.
  2. An isolated five-sided face.  The share by which the level of a trapped particle (and hole) is lower
     than about the flat face:
            centre, faces from the five-sided face      0        1        2        4        6
            kappa 0.02    (width 3.3)   particle         0.044    0.064    0.070    0.039    0.007
                                        hole             0.059    0.075    0.074    0.041    0.012
            kappa 0.005   (width 5.5)   particle         0.049    0.066    0.075    0.060    0.024
                                        hole             -0.016   0.001    0.011    0.019    0.015
            kappa 0.00125 (width 9.5)   particle         -0.048   -0.028   -0.013   0.001    -0.001
                                        hole             -0.096   -0.079   -0.064   -0.032   -0.010
     In the narrowest trap a particle and a hole are both cheaper near the five-sided face, by 4 to 7 per cent of
     their level, and the effect is gone six faces away: the sign of a source, for energy and not for charge.
     In the middle trap the particle keeps it and the hole does not.  In the widest, whose width is two thirds
     of the distance between five-sided faces, both are dearer at the face.

Reading.  The kill condition is met in the form it was set: there is no fixed sign.  What is found is less than
a source and more than nothing.  Energy makes every change of the graph cheaper where it is, in proportion to
itself (the factor 4 is a count of bonds, not a constant of nature).  It attracts positive curvature only for
excitations a few faces wide, by a few per cent, and that is the range where the lattice and not the cone decides.
For wider excitations, the ones the first law is about, this graph is too small to say: the trap is then as wide
as the spacing of the faces, particle and hole differ, and the level at half filling is 0.13 from the one below
it.  What would decide S4 is the same measurement on closed graphs several times larger,
with traps wide beside a face and narrow beside the spacing of the five-sided faces: t21_trap.py, which finds
that energy of either sign is a source there.

Run:  python3 t21_source.py    (`--tests-only` for the checks only; about five minutes)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t21_graph as G  # noqa: E402

SX, SY = math.sqrt(3) / 2, 1.5


def setup(Lx, Ly):
    g = G.honeycomb(Lx, Ly)
    h = -g.adjacency()
    e, U = np.linalg.eigh(h)
    n = g.n // 2
    assert e[n] - e[n - 1] > 1e-6
    occ = U[:, :n]
    faces = g.faces()
    of = {}
    for k, f in enumerate(faces):
        for a, b in zip(f, f[1:] + f[:1]):
            of[(a, b)] = k
    return {"g": g, "Lx": Lx, "Ly": Ly, "h": h, "C0": occ @ occ.T, "lowest_empty": U[:, n], "highest_filled": U[:, n - 1],
            "gap": float(e[n] - e[n - 1]), "faces": faces, "face_of": of}


def envelope(st, w):
    Lx, Ly = st["Lx"], st["Ly"]
    x = np.repeat(np.arange(Lx), Ly).astype(float)
    y = np.tile(np.arange(Ly), Lx).astype(float)
    dx = np.minimum(np.abs(x - Lx / 2), Lx - np.abs(x - Lx / 2))
    dy = np.minimum(np.abs(y - Ly / 2), Ly - np.abs(y - Ly / 2))
    r = np.sqrt((SX * dx) ** 2 + (SY * dy) ** 2)
    return np.exp(-r ** 2 / (2 * w * w)), r


def excitation(st, w):
    """The parts of a Gaussian at the cones in the empty and in the filled levels, each of length one."""
    env, r = envelope(st, w)
    p = env * st["lowest_empty"]
    p = p - st["C0"] @ p
    hh = st["C0"] @ (env * st["highest_filled"])
    return p / np.linalg.norm(p), hh / np.linalg.norm(hh), r


def flips(st):
    """Every bond turned either way: the four sites re-joined, the two faces that lose a side and the two that gain one."""
    g, of = st["g"], st["face_of"]
    out = []
    for i, j in g.bonds():
        ni, nj = g.nbr[i], g.nbr[j]
        a, b = ni[(ni.index(j) + 1) % 3], ni[(ni.index(j) + 2) % 3]
        c, d = nj[(nj.index(i) + 1) % 3], nj[(nj.index(i) + 2) % 3]
        if len({a, b, c, d, i, j}) < 6:
            continue
        beside = [of[(i, j)], of[(j, i)]]
        ends = [k for k in {of[(i, a)], of[(a, i)], of[(i, b)], of[(b, i)]} if k not in beside] + \
               [k for k in {of[(j, c)], of[(c, j)], of[(j, d)], of[(d, j)]} if k not in beside]
        assert len(ends) == 2
        # forward: i gives b to j and takes d;  back: i gives a to j and takes c.  Either way the faces beside the bond lose a side.
        out.append({"sites": (i, j), "new": ((i, d), (j, b)), "old": ((i, b), (j, d)), "lose": beside, "gain": ends})
        out.append({"sites": (i, j), "new": ((i, c), (j, a)), "old": ((i, a), (j, c)), "lose": beside, "gain": ends})
    return out


def measure(st, w, kind):
    p, hh, r = excitation(st, w)
    D = np.outer(p, p) - (np.outer(hh, hh) if kind == "pair" else 0.0)       # the change of the correlations
    E = float(np.sum(st["h"] * D))
    bond_e = {b: -2.0 * D[b[0], b[1]] for b in st["g"].bonds()}
    face_e = [sum(bond_e[(min(a, b), max(a, b))] for a, b in zip(f, f[1:] + f[:1])) / 2 for f in st["faces"]]
    weight = np.diag(np.outer(p, p)) + (np.diag(np.outer(hh, hh)) if kind == "pair" else 0.0)
    face_w = [sum(weight[s] for s in f) / 3 for f in st["faces"]]
    dP, Q, Wq, rr = [], [], [], []
    for f in flips(st):
        dP.append(-2.0 * (sum(D[u, v] for u, v in f["new"]) - sum(D[u, v] for u, v in f["old"])))
        Q.append(sum(face_e[k] for k in f["lose"]) - sum(face_e[k] for k in f["gain"]))
        Wq.append(sum(face_w[k] for k in f["lose"]) + sum(face_w[k] for k in f["gain"]))
        rr.append((r[f["sites"][0]] + r[f["sites"][1]]) / 2)
    dP, Q, Wq, rr = map(np.array, (dP, Q, Wq, rr))
    near = rr < 3 * w

    def fit(x, y):
        c = float(np.corrcoef(x, y)[0, 1])
        return {"correlation": c, "slope": float(np.sum(x * y) / np.sum(x * x))}
    shells = [float(np.mean(np.abs(dP[(rr >= a * w) & (rr < (a + 1) * w)]))) for a in range(5)]
    return {"width": w, "kind": kind, "energy": E, "flips": int(len(dP)), "flips_near": int(near.sum()),
            "mean_change_of_the_price": float(dP[near].mean()), "sum_over_all_flips_over_energy": float(dP.sum() / E), "share_of_positive_changes": float(np.mean(dP[near] > 0)),
            "largest_change": float(np.abs(dP).max()), "mean_size_by_distance_in_widths": shells,
            "against_the_curvature_weighted_energy": fit(Q[near], dP[near]),
            "against_the_weight_of_the_excitation": fit(Wq[near], dP[near]),
            "sum_of_face_energies_over_energy": float(sum(face_e) / E)}


def held(n=15, traps=(0.02, 0.005, 0.00125), offsets=(0, 1, 2, 4, 6)):
    """The least energy of one more particle held by a trap kappa d^2 (d the distance in faces from a centre face),
    on an icosahedral graph: about a five-sided face, about faces at some distance from it, and about a flat face.
    The particle is in the empty levels: the least level of h + kappa d^2 restricted to them."""
    corners, tris, around = G.icosahedral(n)
    N = len(tris)
    A = np.zeros((N, N))
    for a, b in G.dual_bonds(tris):
        A[a, b] = A[b, a] = 1.0
    e, U = np.linalg.eigh(-A)
    half = N // 2
    Up, ep = U[:, half:], e[half:]
    Um, em = U[:, :half], e[:half]
    five = [i for i, a in enumerate(around) if len(a) == 5]
    dfive = np.min(np.array([G.distances(around, q) for q in five]), axis=0)
    d0 = G.distances(around, five[0])
    flat = int(np.argmax(dfive))

    def least(centre, kappa):
        d = np.array(G.distances(around, centre), float)
        depth = np.array([np.mean([d[u] for u in tri]) for tri in tris])
        M = np.diag(ep) + kappa * (Up.T * depth ** 2) @ Up
        w, V = np.linalg.eigh(M)
        u = Up @ V[:, 0]
        wh = np.linalg.eigvalsh(np.diag(-em) + kappa * (Um.T * depth ** 2) @ Um)        # a hole: a particle taken from the filled levels
        return float(w[0]), float(u @ (-A) @ u), float(math.sqrt(np.sum(u * u * depth ** 2))), float(wh[0])
    rows = []
    for kappa in traps:
        lf, ef, wf, hf = least(flat, kappa)
        row = {"kappa": kappa, "flat": {"level": lf, "energy": ef, "width": wf, "hole_level": hf}, "at_distance": []}
        for x in offsets:
            c = max((i for i in range(len(around)) if d0[i] == x), key=lambda i: dfive[i] if x else 0)
            lv, ev, wv, hv = least(c, kappa)
            row["at_distance"].append({"x": x, "level": lv, "energy": ev, "width": wv, "level_lowered_by_share": (lf - lv) / lf,
                                       "hole_level": hv, "hole_level_lowered_by_share": (hf - hv) / hf})
        rows.append(row)
    return {"n": n, "sites": N, "gap_at_half_filling": float(e[half] - e[half - 1]), "lowest_empty_level": float(e[half]),
            "flat_centre_from_a_five": int(dfive[flat]), "rows": rows}


# ---------------------------------------------------------------------------------------------- report
def report(Lx=40, Ly=40):
    st = setup(Lx, Ly)
    r = {"sites": st["g"].n, "gap_at_half_filling": st["gap"],
         "runs": [measure(st, w, kind) for kind in ("pair", "particle") for w in (3.0, 5.0)], "held": held()}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_any_flip_is_cheaper_where_the_energy_is_but_the_sign_of_curvature_is_not_chosen():
    runs = {(x["kind"], x["width"]): x for x in rep()["runs"]}
    for w in (3.0, 5.0):
        x = runs[("pair", w)]
        assert abs(x["sum_over_all_flips_over_energy"] + 4) < 1e-6
        m = x["mean_size_by_distance_in_widths"]
        assert all(m[i] > 2 * m[i + 1] for i in range(4))
        assert 0.4 < x["share_of_positive_changes"] < 0.5
        f = x["against_the_curvature_weighted_energy"]
        assert 0.3 < f["correlation"] < 0.45 and f["slope"] > 0.15
        assert 0.6 < runs[("particle", w)]["share_of_positive_changes"] < 0.66


def test_a_narrow_excitation_is_cheaper_near_a_five_sided_face_and_a_wide_one_is_not():
    rows = rep()["held"]["rows"]
    narrow = rows[0]["at_distance"]
    assert all(0.03 < a["level_lowered_by_share"] < 0.08 and 0.03 < a["hole_level_lowered_by_share"] < 0.08 for a in narrow[:4])
    assert narrow[-1]["level_lowered_by_share"] < 0.015 and narrow[-1]["hole_level_lowered_by_share"] < 0.015
    mid = rows[1]["at_distance"]
    assert mid[0]["level_lowered_by_share"] > 0.04 and mid[0]["hole_level_lowered_by_share"] < 0
    wide = rows[2]["at_distance"]
    assert wide[0]["level_lowered_by_share"] < -0.03 and wide[0]["hole_level_lowered_by_share"] < -0.05
    assert rows[2]["flat"]["width"] > 9 and rep()["held"]["flat_centre_from_a_five"] == 10


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_source.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
