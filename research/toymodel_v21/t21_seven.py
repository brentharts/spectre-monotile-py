"""toymodel_v21, S4 for negative curvature: faces of seven sides.

t21_trap.py found that energy lowers the price of a five-sided face near it.  A law with a sign needs the other
half: that energy does not lower, or raises, the price of a seven-sided face.  The icosahedral graphs have none.

Condition (set before the run).  Traps as in t21_trap.py, at least 5 faces wide and at most a third of the distance
between seven-sided faces.  Energy is a source of curvature with a sign if a particle and a hole are both dearer
at a seven-sided face than at a flat one, by shares that agree within a factor of 1.5.  It is not (kill) if
both are cheaper there, as they are at a five-sided face.  Undecided if the two differ in sign.

Definitions.  A closed graph with seven-sided faces and no five-sided ones: the regular map of genus 3 with 56
triangles, seven at each of 24 corners (t21_graph.klein_triangles, from the 168 fractional linear maps of the
eight points 0..6, infinity), every triangle divided n times along each edge (t21_graph.subdivide, by names, no
coordinates), and the graph of its triangles taken: 56 n^2 sites, 3 bonds each, 24 faces of seven sides n faces
apart, the rest of six.  Price of a seven-sided face: the energy at half filling above -0.787299 a site, over 24.
Traps, levels and shares exactly as in t21_trap.py (trapped(), with this graph).

Results (run of this file).
  1. Exact.  24 corners, 84 edges, 56 triangles; faces - bonds + sites = -4 for every n (genus 3).  Faces at
     distance r from a seven-sided face: 7 r, against 6 r from a flat one; the nearest other seven-sided face
     is at n.
  2. The price of a seven-sided face is fixed: 0.098, 0.091, 0.069, 0.089, 0.088, 0.076, 0.086, 0.085 for
     n = 1, 2, 3, 4, 5, 6, 8, 10 (lower where n is a multiple of 3, where the levels have a gap at half filling:
     0.41 and 0.21 at n = 3 and 6).  A five-sided face cost 0.054 to 0.069 (t21_price.py).
  3. n = 18, 18144 sites, flat face 12 from a seven-sided one.  The share by which the level is lower than at the
     flat face:
        centre, faces from the seven-sided face    0        1        2        4        6        8        10
     kappa 0.02    (width 3.3)    particle        0.138    0.114    0.087    0.038    0.011    0.004    0.002
                                  hole            0.055    0.039    0.034    0.020    0.006    0.001    0.001
     kappa 0.006   (width 5.1)    particle        0.103    0.089    0.076    0.051    0.027    0.011    0.006
                                  hole            0.076    0.062    0.052    0.035    0.017    0.004    0.001
     kappa 0.004   (width 5.8)    particle        0.085    0.073    0.064    0.047    0.029    0.014    0.008
                                  hole            0.083    0.070    0.059    0.041    0.021    0.006    0.002
     kappa 0.002   (width 7.4)    particle        0.043    0.034    0.029    0.025    0.021    0.014    0.010
                                  hole            0.091    0.079    0.068    0.048    0.027    0.010    0.004
     kappa 0.0006  (width 10.3)   particle        -0.052   -0.052   -0.047   -0.026   -0.009   0.001    0.002
                                  hole            0.070    0.059    0.049    0.032    0.019    0.010    0.005
     In the window (the two traps of width 5.1 and 5.8, the distance between seven-sided faces being 18) a
     particle and a hole are both CHEAPER at the seven-sided face, by 0.08 to 0.10 of their energy, the two
     agreeing within a factor of 1.4 and of 1.03.  The kill condition is met.
  4. As at the five-sided faces, the failure in wide traps moves with the graph: at n = 12 the particle keeps the
     effect at width 5.1 (0.42 of the distance between seven-sided faces) and loses it at 6.9 (0.58); at n = 18
     it keeps it at 7.4 (0.41) and loses it at 10.3 (0.57).  Here it is the particle that fails first, there it
     was the hole.
  5. Five against seven, traps of nearly the same width (5.4 there, 5.1 and 5.8 here; mean of particle and hole):
        faces from the odd face      0        1        2        4        6        8
        five-sided (n = 24)         0.050    0.068    0.076    0.070    0.046    0.023
        seven-sided, width 5.1      0.090    0.076    0.064    0.043    0.022    0.008
        seven-sided, width 5.8      0.084    0.072    0.062    0.044    0.025    0.010
     The larger part is common to both.  The difference is of one sign at the centre (a seven-sided face is
     preferred there, by 0.04) and of the other from two faces out (a five-sided face is preferred, by 0.01 to
     0.03).  The two columns are from different graphs.

Reading.  Energy lowers the price of any odd face near it, of seven sides at least as much as of five.  It is a
source of odd faces, in pairs, and not of curvature of one sign: the statement of t21_trap.py holds as measured
and its reading does not.  What is left that has a sign is result 5, a third of the size, and at the centre of
the energy it is the opposite of the sign the target needs (positive curvature where the energy is).

Run:  python3 t21_seven.py    (`--tests-only` for the checks only; about 27 minutes, 8 GB of memory)
"""
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t21_graph as G  # noqa: E402
import t21_trap as T  # noqa: E402

E_BULK = -0.787299


def construction():
    """Exact: the counts of the graphs, and the count of faces within r of a seven-sided face (7r, against 6r flat)."""
    t0 = G.klein_triangles()
    edges = {}
    for t in t0:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            edges[tuple(sorted((a, b)))] = edges.get(tuple(sorted((a, b))), 0) + 1
    out = {"first": {"corners": len({v for t in t0 for v in t}), "triangles": len(t0), "edges": len(edges),
                     "every_edge_in_two_triangles": all(v == 2 for v in edges.values()),
                     "triangles_at_each_corner": sorted({sum(v in t for t in t0) for v in range(24)})}, "graphs": []}
    for n in (1, 2, 3, 6, 8):
        _, tris, around = G.klein(n)
        bonds = G.dual_bonds(tris)
        sides = [len(a) for a in around]
        seven = [i for i, k in enumerate(sides) if k == 7]
        g = {"n": n, "sites": len(tris), "bonds": len(bonds), "faces": len(around), "faces_of_seven": len(seven),
             "faces_of_six": sides.count(6), "euler": len(around) - len(bonds) + len(tris)}
        if n >= 6:
            d = G.distances(around, seven[0])
            g["nearest_other_seven"] = int(min(d[q] for q in seven[1:]))
            g["faces_at_distance_r_of_a_seven"] = [int(sum(1 for x in d if x == r)) for r in range(1, n // 2)]
            far = int(np.argmax(np.min(np.array([G.distances(around, q) for q in seven]), axis=0)))
            df = G.distances(around, far)
            g["faces_at_distance_r_of_a_flat_face"] = [int(sum(1 for x in df if x == r)) for r in range(1, n // 2)]
        out["graphs"].append(g)
    return out


def prices(ns=(1, 2, 3, 4, 5, 6, 8, 10)):
    """The energy at half filling above the bulk value, for each of the 24 faces of seven sides."""
    rows = []
    for n in ns:
        _, tris, _ = G.klein(n)
        N = len(tris)
        A = np.zeros((N, N))
        for a, b in G.dual_bonds(tris):
            A[a, b] = A[b, a] = -1.0
        e = np.linalg.eigvalsh(A)
        rows.append({"n": n, "sites": N, "energy_per_site": float(e[:N // 2].sum() / N),
                     "price_per_seven_sided_face": float((e[:N // 2].sum() - E_BULK * N) / 24),
                     "gap_at_half_filling": float(e[N // 2] - e[N // 2 - 1])})
        print(json.dumps(rows[-1]), flush=True)
    return rows


def report():
    t0 = time.time()
    out = {"construction": construction(), "prices": prices()}
    out["small"] = T.trapped(12, (0.02, 0.006, 0.002), (0, 1, 2, 4, 6), build=G.klein)
    print("small", round(time.time() - t0), flush=True)
    out["large"] = T.trapped(18, (0.02, 0.006, 0.004, 0.002, 0.0006), (0, 1, 2, 4, 6, 8, 10), build=G.klein)
    for k in ("small", "large"):
        out[k]["flat_centre_from_a_seven"] = out[k].pop("flat_centre_from_a_five")
    out["seconds"] = round(time.time() - t0)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(json.load(open(os.path.join(HERE, "results_seven.json"))))
    return _R


def test_the_graph_has_24_seven_sided_faces_and_genus_3():
    c = rep()["construction"]
    f = c["first"]
    assert (f["corners"], f["edges"], f["triangles"]) == (24, 84, 56) and f["every_edge_in_two_triangles"] and f["triangles_at_each_corner"] == [7]
    for g in c["graphs"]:
        n = g["n"]
        assert g["sites"] == 56 * n * n and 2 * g["bonds"] == 3 * g["sites"] and g["euler"] == -4 and g["faces_of_seven"] == 24
        if n >= 6:
            assert g["nearest_other_seven"] == n
            assert g["faces_at_distance_r_of_a_seven"] == [7 * r for r in range(1, n // 2)]
            assert g["faces_at_distance_r_of_a_flat_face"] == [6 * r for r in range(1, n // 2)]
    assert all(0.06 < p["price_per_seven_sided_face"] < 0.10 for p in rep()["prices"])


def test_energy_lowers_the_price_of_a_seven_sided_face_too():
    big = rep()["large"]
    assert big["sites"] == 18144 and big["flat_centre_from_a_seven"] == 12
    for row in big["rows"][1:3]:
        assert 5 < row["flat"]["width"] < 6
        a = row["at_distance"]
        p, h = [x["particle_lower_by_share"] for x in a], [x["hole_lower_by_share"] for x in a]
        assert p[0] > 0.07 and h[0] > 0.07 and max(p[0], h[0]) / min(p[0], h[0]) < 1.5
        assert all(u > v for u, v in zip(p, p[1:])) and all(u > v for u, v in zip(h, h[1:]))
        assert p[-1] < 0.01 and h[-1] < 0.01


def test_the_failure_in_wide_traps_moves_with_the_graph():
    small, big = rep()["small"], rep()["large"]
    assert small["rows"][2]["at_distance"][0]["particle_lower_by_share"] < 0 < big["rows"][3]["at_distance"][0]["particle_lower_by_share"]
    assert big["rows"][4]["at_distance"][0]["particle_lower_by_share"] < 0
    assert all(r["at_distance"][0]["hole_lower_by_share"] > 0.05 for r in small["rows"] + big["rows"])


def run_tests():
    names = [k for k in sorted(globals()) if k.startswith("test_")]
    for k in names:
        globals()[k]()
        print("ok  ", k)
    print(len(names), "tests passed")


def main(argv):
    if "--tests-only" not in argv:
        out = report()
        json.dump(out, open(os.path.join(HERE, "results_seven.json"), "w"), indent=1)
        _R.update(out)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
