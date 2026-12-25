"""beyond_chair44.py - exact checks behind BEYOND_CHAIR44.md.

Three small things, all integer arithmetic:

  ladder    the Chair44 substitution is the d = 3 case of one rule that works in every dimension
            (a 2^d block minus a corner cell; 2^d children).  Builds d = 2, 3, 4, compares d = 3
            with chair44_core, and slices the 4D hierarchy into 3D layers of chairs and cubes.
  block     the 4^d block minus its 2^d corner cells (the 'superchair cube' of toymodel_v16 for
            d = 3): how many ways do bare d-chairs tile it?
  spectre   lift every Spectre edge to a unit edge of one of two cube lattices (red, green) and
            ask whether the outline of a tile closes there, and which heights occur.

CLI: python3 beyond_chair44.py            (runs the tests and prints the tables; about 15 s)
Needs chair44_core.py and lift4d.py from the repo root (found by path).
"""
import collections
import itertools
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))   # chair44_core, lift4d

# ---------------------------------------------------------------- ladder

def patch(d, n):
    """Level-n hierarchy of the d-chair as a list of (centre, notch).  The chair is the block
    centre + {-1, 0}^d minus the cell in direction notch (notch in {+-1}^d)."""
    tiles = [((1,) * d, (1,) * d)]
    for lev in range(1, n + 1):
        L = 2 ** lev
        new = []
        for s in itertools.product((-1, 1), repeat=d):
            if all(x == 1 for x in s):
                continue                                  # the missing block
            for c, nv in tiles:                           # a copy in each block, notch to the middle
                new.append((tuple(c[i] if s[i] < 0 else 2 * L - c[i] for i in range(d)),
                            tuple(nv[i] if s[i] < 0 else -nv[i] for i in range(d))))
        new += [(tuple(x + L // 2 for x in c), nv) for c, nv in tiles]   # one copy in the middle
        tiles = new
    return tiles


def cells(c, nv):
    d = len(c)
    return [tuple(c[i] + o[i] for i in range(d)) for o in itertools.product((-1, 0), repeat=d)
            if not all((o[i] == 0) == (nv[i] == 1) for i in range(d))]


def is_tiling(d, n):
    T = patch(d, n)
    L = 2 ** (n + 1)
    got = [x for t in T for x in cells(*t)]
    want = {x for x in itertools.product(range(L), repeat=d) if not all(v >= L // 2 for v in x)}
    return len(got) == len(set(got)) and set(got) == want


def notch_sum(d, n):
    T = patch(d, n)
    return tuple(sum(t[1][i] for t in T) for i in range(d))


def layers(d, n):
    """Slices x_d = const of the level-n patch: {layer: (chairs, cubes)} of dimension d - 1."""
    out = collections.defaultdict(lambda: [0, 0])
    for c, nv in patch(d, n):
        hi, lo = c[-1], c[-1] - 1
        out[hi if nv[-1] == 1 else lo][0] += 1
        out[lo if nv[-1] == 1 else hi][1] += 1
    return {w: tuple(v) for w, v in sorted(out.items())}


def valuation(x):
    v = 0
    while x % 2 == 0:
        x //= 2
        v += 1
    return v

# ---------------------------------------------------------------- block

def count_block_tilings(d):
    """Tilings of {0..3}^d minus its 2^d corner cells by bare d-chairs (any orientation)."""
    region = frozenset(x for x in itertools.product(range(4), repeat=d)
                       if not all(v in (0, 3) for v in x))
    by = {c: [] for c in region}
    for base in itertools.product(range(3), repeat=d):
        cube = [tuple(base[i] + o[i] for i in range(d)) for o in itertools.product((0, 1), repeat=d)]
        for miss in cube:
            pl = frozenset(c for c in cube if c != miss)
            if pl <= region:
                for c in pl:
                    by[c].append(pl)
    order = sorted(region)

    def rec(cov):
        for c in order:
            if c not in cov:
                break
        else:
            return 1
        return sum(rec(cov | pl) for pl in by[c] if not (pl & cov))
    return rec(frozenset())

# ---------------------------------------------------------------- spectre

HEXI = {(1, 0): 0, (0, 1): 1, (-1, 1): 2, (-1, 0): 3, (0, -1): 4, (1, -1): 5}
CUBE = {0: (1, 0, 0), 2: (0, 1, 0), 4: (0, 0, 1), 3: (-1, 0, 0), 5: (0, -1, 0), 1: (0, 0, -1)}
# a unit step at 0, 120, 240 degrees is +e1, +e2, +e3 of a cube lattice seen along (1,1,1);
# 180, 300, 60 degrees are -e1, -e2, -e3.


def cube_step(a, b):
    """-> ('red' | 'green', step in Z^3) for the lifted edge a -> b (4D integer vertices)."""
    d = tuple(y - x for x, y in zip(a, b))
    if d[2] == 0 and d[3] == 0:
        return 'red', CUBE[HEXI[d[:2]]]
    assert d[0] == 0 and d[1] == 0
    return 'green', CUBE[HEXI[d[2:]]]


def spectre_report(levels):
    import lift4d
    tiles, lifted, _ = lift4d.lift_patch(levels)
    winding = collections.Counter()
    H = {tiles[0][0]: (0, 0)}                     # heights x1 + x2 + x3 in the two cube lattices
    adj = collections.defaultdict(list)
    for t in tiles:
        tot = {'red': [0, 0, 0], 'green': [0, 0, 0]}
        for j in range(len(t)):
            a, b = t[j], t[(j + 1) % len(t)]
            col, s = cube_step(a, b)
            for i in range(3):
                tot[col][i] += s[i]
            dh = (sum(s), 0) if col == 'red' else (0, sum(s))
            adj[a].append((b, dh))
            adj[b].append((a, (-dh[0], -dh[1])))
        assert len(set(tot['red'])) == 1 and len(set(tot['green'])) == 1
        winding[(tot['red'][0], tot['green'][0])] += 1
    todo, clash = collections.deque([tiles[0][0]]), 0
    while todo:
        u = todo.popleft()
        for v, dh in adj[u]:
            c = (H[u][0] + dh[0], H[u][1] + dh[1])
            if v in H:
                clash += H[v] != c
            else:
                H[v] = c
                todo.append(v)
    ends = collections.Counter()
    for u in adj:
        for v, dh in adj[u]:
            if dh[0] > 0 or dh[1] > 0:
                ends[('red', H[u][0], H[v][0]) if dh[0] else ('green', H[u][1], H[v][1])] += 1
    sig = collections.Counter(tuple(sorted(collections.Counter(H[v] for v in t).items())) for t in tiles)
    return dict(tiles=len(tiles), vertices=len(H), winding=dict(winding), clashes=clash,
                heights=dict(collections.Counter(H.values())), edge_ends=dict(ends), signatures=sig)

# ---------------------------------------------------------------- tests

def run_tests(verbose=True):
    import chair44_core as C
    for d, ns in ((2, (1, 2, 3)), (3, (1, 2, 3)), (4, (1, 2))):
        for n in ns:
            assert is_tiling(d, n), (d, n)
            assert notch_sum(d, n) == (2 ** n,) * d
    for n in (1, 2, 3):
        mine = {frozenset(cells(*t)) for t in patch(3, n)}
        theirs = {frozenset(C.pose_cells(p)) for p in C.sigma_depth(n)}
        assert mine == theirs, n
    for d, n in ((3, 4), (4, 3)):
        for c, nv in patch(d, n):
            assert len({valuation(x) for x in c}) == 1          # one 2-adic valuation per centre
        lay = layers(d, n)
        assert all(cu > 0 for ch, cu in lay.values())           # no layer is free of cubes
        up = sum(1 for c, nv in patch(d, n) if nv[-1] == 1)
        assert 2 * up - (2 ** d) ** n == 2 ** n
    assert [count_block_tilings(d) for d in (2, 3, 4)] == [3, 1, 1]
    r = spectre_report(4)
    assert r['winding'] == {(0, 0): r['tiles']} and r['clashes'] == 0
    assert set(r['heights']) == {(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)}
    assert all(k[1] == 0 or k[2] == 0 for k in r['edge_ends'])
    if verbose:
        print("all tests passed")
    return True


def main():
    run_tests()
    print("layers of the 4D hierarchy, level 3 (chairs, cubes):", layers(4, 3))
    print("layers of the 3D hierarchy, level 3 (L-trominoes, squares):", layers(3, 3))
    print("tilings of the 4^d block minus corner cells, d = 2, 3, 4:",
          [count_block_tilings(d) for d in (2, 3, 4)])
    for lev in (3, 5):
        r = spectre_report(lev)
        print("spectre, levels", lev, {k: r[k] for k in ('tiles', 'vertices', 'winding', 'clashes', 'heights', 'edge_ends')})
        print("   tile signatures (heights of the 14 vertices -> tiles):")
        for s, k in r['signatures'].most_common():
            print("     ", k, dict(s))


if __name__ == "__main__":
    main()
