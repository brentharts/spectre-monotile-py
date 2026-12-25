"""t17_staircase.py - three-spheres that are staircases everywhere, and the moves they allow (README S10).

The pile P_R is the set of unit tesseracts whose centre c satisfies |c1| + |c2| + |c3| + |c4| <= R
(a cross-polytope built from 4-cubes).  Its boundary is a closed complex of 3-cubes: sixteen staircase
faces, one per orthant.  For each pile this script checks that the boundary is a manifold (every square on
two cubes) and regular in the sense of toymodel_v16 S13 (every cube has six different neighbours), and
lists the bubble moves that adding or removing one tesseract of the lattice performs on it: a tesseract
with m of its eight cubes on the boundary is a move of type m.  Exact integer arithmetic.

CLI: python3 t17_staircase.py      (tests and table, about 15 s; writes results_staircase.json)
"""
import collections
import itertools
import json
import os

E = [tuple(1 if i == j else 0 for j in range(4)) for i in range(4)]


def add(a, b, k=1):
    return tuple(x + k * y for x, y in zip(a, b))


def pile(R):
    rng = range(-R - 1, R + 1)
    return {c for c in itertools.product(rng, repeat=4) if sum(abs(2 * x + 1) for x in c) <= 2 * R}


def facets(c):
    """The eight 3-cubes of the tesseract with lower corner c, each as (lower corner, normal axis)."""
    return {(add(c, E[i], s), i) for i in range(4) for s in (0, 1)}


def boundary(P):
    return {(add(c, E[i], s), i) for c in P for i in range(4) for s in (0, 1) if add(c, E[i], 2 * s - 1) not in P}


def squares(cube):
    pos, i = cube
    return [(add(pos, E[j], t), frozenset((i, j))) for j in range(4) if j != i for t in (0, 1)]


def vertices(cube):
    pos, i = cube
    ax = [j for j in range(4) if j != i]
    out = []
    for o in itertools.product((0, 1), repeat=3):
        v = list(pos)
        for a, b in zip(ax, o):
            v[a] += b
        out.append(tuple(v))
    return out


def analyse(cubes):
    """-> (manifold, regular, Counter of vertex degrees)."""
    sq = collections.defaultdict(list)
    for q in cubes:
        for s in squares(q):
            sq[s].append(q)
    manifold = all(len(v) == 2 for v in sq.values())
    regular = manifold and all(len({x for s in squares(q) for x in sq[s] if x != q}) == 6 for q in cubes)
    deg = collections.Counter()
    for q in cubes:
        for v in vertices(q):
            deg[v] += 1
    return manifold, regular, collections.Counter(deg.values())


def moves(P, cubes):
    """Moves by type from adding or removing one lattice tesseract: (available, of which leave a regular manifold)."""
    avail, ok = collections.Counter(), collections.Counter()
    outside = {add(c, E[i], d) for c in P for i in range(4) for d in (-1, 1)} - P
    for cells, grow in ((outside, True), (P, False)):
        for c in cells:
            f = facets(c)
            on = f & cubes
            if len(on) in (0, 8):
                continue
            new = (cubes - on) | (f - on)
            if new != boundary(P | {c} if grow else P - {c}):
                continue                                   # not a clean exchange of m cubes for 8 - m
            avail[len(on)] += 1
            man, reg, _ = analyse(new)
            ok[len(on)] += man and reg
    return dict(sorted(avail.items())), dict(sorted(ok.items()))


def report(Rs=(2, 3, 4, 5), move_R=(2, 3, 4)):
    out = {}
    for R in Rs:
        P = pile(R)
        B = boundary(P)
        man, reg, deg = analyse(B)
        r = dict(tesseracts=len(P), cubes=len(B), manifold=man, regular=reg, vertex_degrees=dict(sorted(deg.items())))
        if R in move_R:
            r["moves"], r["moves_regular"] = moves(P, B)
        out[R] = r
    return out


def run_tests(verbose=True):
    r = report()
    assert [r[R]["cubes"] for R in (2, 3, 4, 5)] == [64, 256, 640, 1280]        # 64 x 1, 4, 10, 20
    assert all(r[R]["manifold"] and r[R]["regular"] for R in r)
    assert r[4]["moves"] == {1: 64, 2: 192, 3: 64, 4: 160} == r[4]["moves_regular"]
    assert all(r[R]["moves"] == r[R]["moves_regular"] for R in (2, 3, 4))
    if verbose:
        print("all tests passed")
    return r


if __name__ == "__main__":
    r = run_tests()
    for R, x in r.items():
        print(f"R = {R}: {x['tesseracts']} tesseracts, {x['cubes']} boundary cubes, manifold {x['manifold']}, "
              f"regular {x['regular']}, vertex degrees {x['vertex_degrees']}")
        if "moves" in x:
            print(f"        moves by type: {x['moves']}; leaving a regular manifold: {x['moves_regular']}")
    json.dump(r, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "results_staircase.json"), "w"), indent=1)
