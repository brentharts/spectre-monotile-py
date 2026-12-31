"""toymodel_v21, S4, the part with a sign: five-sided and seven-sided faces on one graph.

t21_trap.py and t21_seven.py found that energy lowers the price of a five-sided and of a seven-sided face alike.  A
smaller difference between the two was left, taken from two different graphs and from the mean of a particle and
a hole.  Here both kinds of face are on one torus, with the same traps and the same flat reference.

Condition: PLAN.md, Section 9, "the part with a sign", written before any level was computed.  In short, D(x) =
s5(x) - s7(x), the share by which a level is lower x faces from a five less the same for a seven.  The centre (x =
0) or the ring (mean over x = 4, 6, 8) is real if D has one sign for a particle and for a hole in every trap of the
window and is at least twice its resolution.  Kill: neither is real; a sign that differs between a particle and
a hole counts as not real.

The graph.  A flat torus of triangles (4k by k, re-joined with a shift k), cut along 2k edges, a 60-degree lozenge of
side k glued into the cut.  The ends of the cut become corners of seven triangles, its midpoints corners of five.
The dual has 10 k^2 sites, two five-sided and two seven-sided faces, the rest six-sided.

Results (run of this file).
  1. Exact.  k = 42: 17640 sites, faces - bonds + sites = 0, odd faces 5, 5, 7, 7, no two nearer than 42, a flat
     face 42 from all of them; 5r, 6r, 7r faces at distance r from a five, a flat face, a seven (r to 20).
  2. The four odd faces cost 0.282, 0.255, 0.275 together at k = 30, 32, 42.
  3. D at k = 42 (width of the trap in faces; resolution at most 0.0006 at the centre, 0.005 on the ring):
        width                        5.3      7.3      8.5      11.0
        centre     particle        -0.065   -0.031   -0.010   +0.030
                   hole            -0.001   -0.043   -0.070   -0.123
        ring       particle        +0.001   +0.010   +0.020   +0.044
                   hole            +0.029   +0.016   -0.001   -0.047
     Neither has one sign.  The kill condition is met, for the centre and for the ring.
  4. The mean of a particle and a hole agrees with t21_seven.py, result 5: centre -0.033 to -0.047, ring +0.015
     to -0.002 (at k = 30 and 32 within 0.014 of this, 0.026 for the widest trap).  That result was not an artefact of
     two graphs.  It was the mean of two unequal answers.
  5. (Not planned; read from the same runs.)  The half-difference of particle and hole at the centre is a straight
     line in width / k.  Continued to width / k = 0 it is -0.158, -0.128, -0.141 at k = 30, 32, 42; the mean of the two goes to
     -0.014, -0.017, -0.020.  So on a graph without end the difference by charge would be about eight times the part
     that they share: a particle would prefer the seven and a hole the five.  On the ring the same line does not
     agree between k = 32 (0.006) and k = 30, 42 (-0.074, -0.046): not settled.
  6. Controls.  The mean of the two lowest levels in place of the least changes no sign in the window at the centre.
     A particle at the bottom of the band (no cones) has D = 0 at the centre and D > 0 around it: the shape of
     the trap on a cone alone does not make result 3.

Reading.  What chooses between a five-sided and a seven-sided face is the charge of the excitation (particle or
hole) and not its energy.  What energy does is what both kinds of face share: on the mean of the two kinds
it lowers the price of an odd face by 0.05 to 0.08 of itself.  (One case of the sixteen in the window goes the
other way: a hole on a five-sided face in the widest trap, -0.008.)  For this matter energy is not a source of curvature of one sign.

Afterwards (t21_cone.py, t21_even.py).  On the ideal cone a particle and a hole have the same levels and D(0) = -0.017, the limit of the shared part
in 5.  The part by charge is the lattice's, made at the face.  With faces of four and eight sides, where charge cannot choose, energy does.

Limits.  One shape of torus.  The sign is judged for traps up to 11 faces wide.  Free fermions at half filling only.

Run:  python3 t21_torus.py    (`--tests-only` for the checks only, seconds; about two and a half hours on one
      core, about 10 GB of memory for k = 42)
"""
import itertools
import json
import os
import sys
import time

import numpy as np
from scipy.linalg import eigh as subset_eigh
from scipy.sparse import coo_matrix, diags
from scipy.sparse.linalg import eigsh

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t21_graph as G  # noqa: E402
import t21_trap as T  # noqa: E402

TRAPS = (0.02, 0.005, 0.002, 0.00125, 0.0006)
OFFSETS = (0, 1, 2, 4, 6, 8, 12, 16)


def slit_torus(k, a=4, b=1, c=1):
    """Triangles of the flat torus Z^2 / <(a k, 0), (b k, c k)> cut from (0, 0) to (2 k, 0), with a lozenge of side k
    glued into the cut.  Returns (None, triangles, neighbours of each corner), as icosahedral() does."""
    name = {}

    def corner(*key):
        return name.setdefault(key, len(name))

    def flat(x, y, above):
        j = y // (c * k)
        x, y = (x - j * b * k) % (a * k), y - j * c * k
        if y == 0 and 0 < x < 2 * k:
            return corner("up" if above else "low", x)
        return corner("t", x, y)

    def lozenge(p, q):
        if (p, q) == (0, 0):
            return corner("t", 0, 0)
        if (p, q) == (k, k):
            return corner("t", 2 * k, 0)
        if q == 0:
            return corner("low", p)
        if p == k:
            return corner("low", k + q)
        if p == 0:
            return corner("up", q)
        if q == k:
            return corner("up", k + p)
        return corner("z", p, q)
    tris = []
    for x in range(a * k):
        for y in range(c * k):
            f = lambda i, j: flat(x + i, y + j, j == 0)
            tris += [(f(0, 0), f(1, 0), f(0, 1)), (f(1, 0), f(1, 1), f(0, 1))]
    for p in range(k):
        for q in range(k):
            tris += [(lozenge(p, q), lozenge(p + 1, q), lozenge(p, q + 1)), (lozenge(p + 1, q), lozenge(p + 1, q + 1), lozenge(p, q + 1))]
    around = [set() for _ in name]
    for t in tris:
        for u, v in itertools.permutations(t, 2):
            around[u].add(v)
    return None, tris, [sorted(s) for s in around]


def construction(k, build=slit_torus):
    _, tris, around = build(k)
    bonds, sides = G.dual_bonds(tris), [len(s) for s in around]
    odd = [i for i, s in enumerate(sides) if s != 6]
    D = np.array([G.distances(around, i) for i in odd])
    near = D.min(axis=0)
    flat = int(np.argmax(near))
    ring = lambda i: [G.distances(around, i).count(r) for r in range(1, k // 2)]
    return {"k": k, "sites": len(tris), "euler": len(around) - len(bonds) + len(tris), "odd_faces": sorted(sides[i] for i in odd),
            "least_distance_of_two_odd_faces": int(min(D[i][odd[j]] for i in range(4) for j in range(4) if i != j)),
            "flat_face_from_the_odd_ones": int(near[flat]),
            "rings": {str(sides[i]): ring(i) for i in odd + [flat]}}


def choose(around, offsets, kinds=(5, 7)):
    """The centres: one face of each kind, three flat faces, and up to three faces at each offset."""
    odd = [i for i, s in enumerate(around) if len(s) != 6]
    dist = {i: np.array(G.distances(around, i)) for i in odd}
    near = np.min([dist[i] for i in odd], axis=0)
    flat = [int(np.argmax(near))]
    while len(flat) < 3:                          # others at least 0.8 as deep, as far from those chosen as possible
        away = np.min([G.distances(around, f) for f in flat], axis=0)
        flat.append(int(np.argmax(np.where(near >= 0.8 * near.max(), away, -1))))
    out = {"flat": flat}
    for s in kinds:
        p = next(i for i in odd if len(around[i]) == s)
        other = np.min([dist[i] for i in odd if i != p], axis=0)
        out[s] = {}
        for x in offsets:
            c = sorted((i for i in range(len(around)) if dist[p][i] == x), key=lambda i: (-other[i], i))
            out[s][x] = [c[0]] if x == 0 else [c[0], c[len(c) // 2], c[-1]]
    return out, [int(near[f]) for f in flat]


def measure(k, traps=TRAPS, offsets=OFFSETS, cutoff=T.CUTOFF, build=slit_torus, kinds=(5, 7), holes_at=None):
    """holes_at: the offsets at which a hole is measured too (None: all)."""
    t0 = time.time()
    _, tris, around = build(k)
    N, tri = len(tris), np.array(tris)
    A = np.zeros((N, N))
    b = np.array(G.dual_bonds(tris))
    A[b[:, 0], b[:, 1]] = A[b[:, 1], b[:, 0]] = -1.0
    h = coo_matrix((-np.ones(2 * len(b)), (np.r_[b[:, 0], b[:, 1]], np.r_[b[:, 1], b[:, 0]])), shape=(N, N)).tocsr()
    e, U = subset_eigh(A, overwrite_a=True, check_finite=False, driver="evd")
    del A
    half = N // 2
    top, bottom = float(e[half]), float(e[half - 1])
    sel = {"particle": np.where((np.arange(N) >= half) & (e < top + cutoff))[0], "hole": np.where((np.arange(N) < half) & (e > bottom - cutoff))[0]}
    band = {q: (np.ascontiguousarray(U[:, s]), (1 if q == "particle" else -1) * e[s]) for q, s in sel.items()}
    edge = {"particle": top, "hole": -bottom, "band_bottom": float(e[0])}
    energy = float(e[:half].sum())
    del U
    print("levels", N, round(time.time() - t0), flush=True)
    centres, depth = choose(around, offsets, kinds)

    def levels(centre, holes=True):
        d = np.array(G.distances(around, centre), float)
        d2 = d[tri].mean(axis=1) ** 2
        r = {q: {"two": [], "width": []} for q in edge if holes or q != "hole"}
        for q, (Ub, eb) in band.items():
            if q not in r:
                continue
            B = (Ub.T * d2) @ Ub
            for kappa in traps:
                w, V = subset_eigh(np.diag(eb) + kappa * B, subset_by_index=[0, 1], check_finite=False)
                r[q]["two"].append([float(x) for x in w])
                r[q]["width"].append(float(np.sqrt(V[:, 0] @ B @ V[:, 0])))
        for kappa in traps:
            w, V = eigsh(h + diags(kappa * d2), k=2, which="SA")
            i = np.argsort(w)
            r["band_bottom"]["two"].append([float(x) for x in w[i]])
            r["band_bottom"]["width"].append(float(np.sqrt(np.sum(V[:, i[0]] ** 2 * d2))))
        return r
    raw = {"flat": [levels(c) for c in centres["flat"]]}
    print("flat", round(time.time() - t0), flush=True)
    for s in kinds:
        raw[str(s)] = {str(x): [levels(c, holes_at is None or x in holes_at) for c in cs] for x, cs in centres[s].items()}
        print(s, round(time.time() - t0), flush=True)
    return {"k": k, "sites": N, "traps": list(traps), "edges": edge, "energy": energy, "price_of_the_four": energy - N * -0.7872986,
            "levels_kept": [len(s) for s in sel.values()], "flat_faces_from_the_odd_ones": depth, "raw": raw, "seconds": round(time.time() - t0)}


def shares(m, q, i, pair=False, kinds=("5", "7")):
    """For trap i and excitation q: width, s5, s7, D and the resolution r at each offset.  pair: the mean of the two lowest."""
    a, b = kinds
    val = lambda r: float(np.mean(r[q]["two"][i])) if pair else r[q]["two"][i][0]
    f = np.array([val(r) for r in m["raw"]["flat"]])
    scale = f[0] - m["edges"][q]
    s = {o: {x: (f[0] - np.array([val(r) for r in rs])) / scale for x, rs in m["raw"][o].items()} for o in kinds}
    rf = float(np.ptp(f) / 2 / scale)
    xs = [int(x) for x in s[a]]
    D = [float(np.mean(s[a][str(x)]) - np.mean(s[b][str(x)])) for x in xs]
    res = [max(rf, float(np.ptp(s[a][str(x)] - s[b][str(x)]) / 2)) for x in xs]
    every = np.arange(1, xs[-1] + 1)
    return {"kappa": m["traps"][i], "width": m["raw"]["flat"][0][q]["width"][i], "x": xs, "s5": [float(np.mean(v)) for v in s[a].values()],
            "s7": [float(np.mean(v)) for v in s[b].values()], "D": D, "r": res, "r_flat": rf,
            "centre": D[0], "centre_r": res[0], "ring": float(np.mean(D[3:6])), "ring_r": float(np.mean(res[3:6])),
            "R": float(D[0] + np.sum(6 * every * np.interp(every, xs, D)))}


def verdict(big, small):
    """The condition of PLAN.md, applied as written."""
    def window(m):
        return [i for i in range(len(m["traps"])) if all(5 <= m["raw"]["flat"][0][q]["width"][i] <= m["k"] / 3 for q in ("particle", "hole"))]
    out = {"window_big": [big["traps"][i] for i in window(big)], "window_small": [small["traps"][i] for i in window(small)]}
    for part in ("centre", "ring"):
        v = [[shares(big, q, i) for q in ("particle", "hole")] for i in window(big)]
        signs = {float(np.sign(a[part])) for row in v for a in row}
        sized = all(abs(a[part]) >= 2 * a[part + "_r"] for row in v for a in row)
        same = all(np.sign(shares(big, q, i)[part]) == np.sign(shares(small, q, i)[part])
                   for i in window(small) if i in window(big) for q in ("particle", "hole"))
        out[part] = {"one_sign": len(signs) == 1, "at_least_two_r": sized, "same_sign_at_the_small_size": same,
                     "largest_r": max(a[part + "_r"] for row in v for a in row), "real": len(signs) == 1 and sized and same}
    return out


def table(m, pair=False):
    for q in ("particle", "hole", "band_bottom"):
        for i in range(len(m["traps"])):
            a = shares(m, q, i, pair)
            print(f"{q:11s} kappa {a['kappa']:<8} width {a['width']:5.1f}  r_flat {a['r_flat']:.4f}  R {a['R']:+.2f}  centre {a['centre']:+.4f}  ring {a['ring']:+.4f} ({a['ring_r']:.4f})")
            for name in ("s5", "s7", "D", "r"):
                print("      ", name.ljust(3), " ".join(f"{v:+.4f}" for v in a[name]))


def split(m, part):
    """For every trap: width, the mean of particle and hole, half their difference."""
    out = []
    for i in range(len(m["traps"])):
        p, h = shares(m, "particle", i), shares(m, "hole", i)
        out.append([p["width"], (p[part] + h[part]) / 2, (p[part] - h[part]) / 2])
    return out


def limit(m, part, which):
    """The mean (which = 1) or half-difference (2) continued by a straight line to width / k = 0, and its worst deviation."""
    s = np.array(split(m, part))
    c = np.polyfit(s[:, 0] / m["k"], s[:, which], 1)
    return float(c[1]), float(np.abs(np.polyval(c, s[:, 0] / m["k"]) - s[:, which]).max())


def report():
    out = {"construction": [construction(k) for k in (12, 30, 32, 42)]}
    for k in (30, 32, 42):
        out[str(k)] = measure(k)
    return finish(out)


def finish(out):
    out["verdict"] = verdict(out["42"], out["30"])
    out["split"] = {k: {part: split(out[k], part) for part in ("centre", "ring")} for k in ("30", "32", "42")}
    return out


_R = {}


def rep():
    if not _R:
        _R.update(json.load(open(os.path.join(HERE, "results_torus.json"))))
    return _R


def test_the_torus_has_two_fives_and_two_sevens_far_apart():
    for c in [construction(12)] + rep()["construction"]:
        k = c["k"]
        assert c["sites"] == 10 * k * k and c["euler"] == 0 and c["odd_faces"] == [5, 5, 7, 7]
        assert c["least_distance_of_two_odd_faces"] == k == c["flat_face_from_the_odd_ones"]
        assert all(v == [int(s) * r for r in range(1, k // 2)] for s, v in c["rings"].items())


def test_the_levels_are_those_of_t21_trap():
    old = T.trapped(12, (0.02,), (0,), build=slit_torus)["rows"][0]
    new = measure(12, traps=(0.02,), offsets=(0, 1))
    first = next(len(a) for a in slit_torus(12)[2] if len(a) != 6)
    for q in ("particle", "hole"):
        assert abs(old["flat"][q] - new["raw"]["flat"][0][q]["two"][0][0]) < 1e-10
        assert abs(old["at_distance"][0][q] - new["raw"][str(first)]["0"][0][q]["two"][0][0]) < 1e-10


def test_the_part_with_a_sign_is_not_real():
    v = verdict(rep()["42"], rep()["30"])
    assert v == rep()["verdict"] and v["window_big"] == [0.005, 0.002, 0.00125, 0.0006]
    assert not v["centre"]["real"] and not v["ring"]["real"]
    assert not v["centre"]["one_sign"] and not v["ring"]["one_sign"]
    p, h = shares(rep()["42"], "particle", 4), shares(rep()["42"], "hole", 4)
    for part in ("centre", "ring"):
        assert p[part] > 2 * p[part + "_r"] and h[part] < -2 * h[part + "_r"]


def test_charge_and_not_energy_chooses_at_the_centre():
    for k in ("30", "32", "42"):
        (even, _), (odd, dev) = limit(rep()[k], "centre", 1), limit(rep()[k], "centre", 2)
        assert -0.17 < odd < -0.12 and -0.03 < even < 0 and dev < 0.006
    for a, b, c in zip(*(split(rep()[k], "centre") for k in ("30", "32", "42"))):
        assert max(a[1], b[1], c[1]) - min(a[1], b[1], c[1]) < 0.025


def run_tests():
    names = [k for k in sorted(globals()) if k.startswith("test_")]
    for k in names:
        globals()[k]()
        print("ok  ", k)
    print(len(names), "tests passed")


def main(argv):
    if "--tests-only" not in argv:
        out = report()
        with open(os.path.join(HERE, "results_torus.json"), "w") as f:
            json.dump(out, f, indent=1)
        _R.update(out)
        table(out["42"])
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
