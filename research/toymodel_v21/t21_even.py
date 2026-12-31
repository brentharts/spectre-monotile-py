"""toymodel_v21, way (f), F1: does energy prefer one sign of curvature when charge cannot choose?  Faces of four and eight sides.

The matter of t21_torus.py, H = - adjacency at half filling, on a torus with two faces of four and two of eight sides and all
others of six.  The sites keep two kinds with every bond between them, so every level e has a partner -e and a particle and a hole are the
same measurement.  The graph is that of t21_torus.py with the lozenge turned: its corners of 120 degrees are at the ends of the cut.

Condition: PLAN_F.md, F1; predictions of the ideal cone: PLAN_F.md, Section 7, F0.  Both were written before the run.  D is the share at a
four-sided face less that at an eight-sided one; positive is the sign that the target needs.

Results (run of this file; k = 30, 32, 42).
  1. Exact.  10 k^2 sites, no two of the four faces nearer than k, a flat face k from all, two kinds of site.  Gate: a particle and a hole have
     the same levels to 3e-14.  The four faces cost 0.766, 0.770, 0.769 together: a fixed price.
  2. The ring (x = 4, 6, 8) is REAL and has the sign of the target: D > 0 in every trap of the window at every size, at least 11 times the resolution.
        width                 5.3      7.3      8.5      11.0
        k = 42              +0.056   +0.066   +0.067   +0.059
        the ideal cone      +0.052   +0.064   +0.068   +0.069
        k = 30              +0.055   +0.062   +0.059     -
        k = 32              +0.083   +0.110   +0.120     -
     Nothing is fitted.  At k = 32, not a multiple of three, the values are up to 1.8 times those of the cone: the size of the graph is felt there.
  3. The centre is not real.  D(0) is negative in every trap (-0.020 to -0.047 at k = 42) but at k = 32 it is no larger than its resolution, and by a
     straight line in width / k it goes to +0.008, +0.004, +0.003 at width / k = 0 (k = 30, 32, 42).  The cone has zero.
  4. The net response R is positive in every trap of the window (17 to 63) and grows with the width of the trap.
  5. The test of F4 fails.  D is not proportional to the energy at the same place: the best fit misses by 20 to 150 times the resolution at the centre,
     where the energy is densest and D is not positive.  D is largest at half the width of the state and beyond.

Reading.  With charge out of the way energy does prefer positive curvature near it, as the ideal cone says it must for these waves.  It does not put
the curvature where the energy is.  On the cone the share depends on x / width only, so a state twice as wide (and with half the energy) prefers positive
curvature by the same share over four times the area.  A source that is the energy density would do the opposite.

Limits.  One shape of torus; steps of curvature of 2 pi / 3; the state is held at a given spread, measured by distance on the graph.

Run:  python3 t21_even.py    (`--tests-only` for the checks; about two hours with one thread, 10 GB for k = 42.  Set OPENBLAS_NUM_THREADS=1: with more threads
      than free cores it is ten times slower.)
"""
import itertools
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t21_graph as G  # noqa: E402
import t21_torus as X  # noqa: E402

KINDS = ("4", "8")
SIZES = (30, 32, 42)
HOLES_AT = (0, 4)


def even_torus(k, a=4, b=1, c=1):
    """slit_torus of t21_torus.py with the lozenge turned: its corners of 120 degrees are at the ends of the cut."""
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
        if (p, q) == (0, k):
            return corner("t", 0, 0)
        if (p, q) == (k, 0):
            return corner("t", 2 * k, 0)
        if p == 0:
            return corner("low", k - q)
        if q == 0:
            return corner("low", k + p)
        if q == k:
            return corner("up", p)
        if p == k:
            return corner("up", 2 * k - q)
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


def two_kinds_of_site(tris):
    """True if the sites divide into two equal halves with every bond between them."""
    near = [[] for _ in tris]
    for u, v in G.dual_bonds(tris):
        near[u].append(v)
        near[v].append(u)
    kind, todo = {0: 0}, [0]
    while todo:
        u = todo.pop()
        for v in near[u]:
            if v not in kind:
                kind[v] = 1 - kind[u]
                todo.append(v)
            elif kind[v] == kind[u]:
                return False
    return len(kind) == len(tris) and 2 * sum(kind.values()) == len(tris)


def measure(k, **more):
    return X.measure(k, build=even_torus, kinds=(4, 8), holes_at=HOLES_AT, **more)


def gate(m):
    """The largest difference between a particle and a hole, over every trap and every centre where both were measured."""
    rows = list(m["raw"]["flat"]) + [r for s in KINDS for rs in m["raw"][s].values() for r in rs]
    return max(abs(a - b) for r in rows if "hole" in r for p, h in zip(r["particle"]["two"], r["hole"]["two"]) for a, b in zip(p, h))


def shares(m, i, pair=False):
    return X.shares(m, "particle", i, pair, KINDS)


def window(m):
    return [i for i in range(len(m["traps"])) if 5 <= m["raw"]["flat"][0]["particle"]["width"][i] <= m["k"] / 3]


def verdict(ms):
    """The condition of PLAN_F.md, F1, as written: one sign in every trap of the window at every size, at least twice the resolution."""
    out = {"gate": {str(m["k"]): gate(m) for m in ms}, "windows": {str(m["k"]): [m["traps"][i] for i in window(m)] for m in ms}}
    rows = [shares(m, i) for m in ms for i in window(m)]
    for part in ("centre", "ring"):
        signs = {float(np.sign(a[part])) for a in rows}
        sized = all(abs(a[part]) >= 2 * a[part + "_r"] for a in rows)
        out[part] = {"one_sign": len(signs) == 1, "sign": signs.pop() if len(signs) == 1 else 0.0, "at_least_two_r": sized,
                     "real": len({np.sign(a[part]) for a in rows}) == 1 and sized, "least_ratio_to_r": min(abs(a[part]) / a[part + "_r"] for a in rows)}
    out["net_response"] = {str(m["k"]): [shares(m, i)["R"] for i in window(m)] for m in ms}
    return out


def limit(m, part):
    """The centre or the ring continued by a straight line to width / k = 0, and the worst deviation of the five traps from it."""
    a = [shares(m, i) for i in range(len(m["traps"]))]
    x, y = np.array([s["width"] for s in a]) / m["k"], np.array([s[part] for s in a])
    c = np.polyfit(x, y, 1)
    return float(c[1]), float(np.abs(np.polyval(c, x) - y).max())


def report():
    return finish({"construction": [dict(X.construction(k, even_torus), two_kinds_of_site=two_kinds_of_site(even_torus(k)[1])) for k in (12,) + SIZES],
                   **{str(k): measure(k) for k in SIZES}})


def finish(out):
    ms = [out[str(k)] for k in SIZES]
    out["verdict"] = verdict(ms)
    out["limit"] = {part: {str(m["k"]): limit(m, part) for m in ms} for part in ("centre", "ring")}
    return out


_R = {}


def rep():
    if not _R:
        _R.update(json.load(open(os.path.join(HERE, "results_even.json"))))
    return _R


def test_the_torus_has_two_fours_and_two_eights_far_apart():
    fresh = dict(X.construction(12, even_torus), two_kinds_of_site=two_kinds_of_site(even_torus(12)[1]))
    for c in [fresh] + rep()["construction"]:
        k = c["k"]
        assert c["sites"] == 10 * k * k and c["euler"] == 0 and c["odd_faces"] == [4, 4, 8, 8] and c["two_kinds_of_site"]
        assert c["least_distance_of_two_odd_faces"] == k == c["flat_face_from_the_odd_ones"]
        assert all(v == [int(s) * r for r in range(1, k // 2)] for s, v in c["rings"].items())
    assert not two_kinds_of_site(X.slit_torus(12)[1])


def test_a_particle_and_a_hole_are_the_same():
    assert all(gate(rep()[str(k)]) < 1e-9 for k in SIZES)
    small = X.measure(12, traps=(0.02,), offsets=(0, 1), build=even_torus, kinds=(4, 8))
    assert gate(small) < 1e-10


def test_the_condition():
    v = verdict([rep()[str(k)] for k in SIZES])
    assert v == rep()["verdict"]
    assert v["ring"]["real"] and v["ring"]["sign"] == 1.0 and v["ring"]["least_ratio_to_r"] > 11
    assert not v["centre"]["real"]
    assert all(R > 0 for Rs in v["net_response"].values() for R in Rs)


def test_the_ideal_cone_is_met():
    import t21_cone as C
    m = rep()["42"]
    for i in (1, 2, 3):
        a = shares(m, i)
        assert abs(a["ring"] / C.ring("D_four_eight", a["width"]) - 1) < 0.08
    assert all(abs(v[0]) < 0.01 for v in rep()["limit"]["centre"].values())


def test_the_preference_is_not_where_the_energy_is():
    import t21_cone as C
    for k in SIZES:
        m = rep()[str(k)]
        for i in window(m):
            a = shares(m, i)
            e = np.interp(np.array(a["x"]) / a["width"], C.rep()["x_over_w"], C.rep()["energy_on_the_plane"])
            D = np.array(a["D"])
            assert abs(D[0] - (D @ e) / (e @ e) * e[0]) > 20 * a["r"][0]


def run_tests():
    names = [k for k in sorted(globals()) if k.startswith("test_")]
    for k in names:
        globals()[k]()
        print("ok  ", k)
    print(len(names), "tests passed")


def main(argv):
    if "--tests-only" not in argv:
        _R.update(report())
        with open(os.path.join(HERE, "results_even.json"), "w") as f:
            json.dump(_R, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
