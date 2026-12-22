#!/usr/bin/env python3
"""toymodel_v16 S20: which 4D bubble moves fit inside one layer of a causal history?

A 4D bubble move (Funar) replaces a set X of 4-cubes of the boundary of the 5-cube I^5 by the complementary set Y.  The facets of I^5 are
(i, s), i = 0..4, s = 0, 1; its ridges (the 3-cubes) are pairs of facets with different axes.  Inside one layer of a history every 4-cube is a
3D bubble move: its eight 3-faces split into the m it removes (a star of a face of its boundary, or the complement of one) and the 8 - m it
creates.  A layer move keeps every slice when X and Y can both be run as sequences of such moves from the same bottom B to the same top T,
where B and T split the common boundary dX.

For each X up to the symmetry of I^5 (X is a star of a face of the boundary of I^5, or its complement: k = |X| = 1..9) this searches every
split (B, T) of dX and every ordering of X and of Y.  A sequence starts from the 3-cubes of B; each 4-cube y removes its bottom faces (all
present) and creates its top faces (none present), and its bottom must be a star or co-star in y; the sequence must end exactly at T.

  python3 t16_layer_moves.py [kmax]   prints, for each k, the splits for which both X and Y can be run, and an example ordering
"""
import itertools, json, os, sys

FACETS = [(i, s) for i in range(5) for s in (0, 1)]


def ridges_of(f):
    i, s = f
    return [frozenset({f, (j, t)}) for j in range(5) if j != i for t in (0, 1)]


def is_star_or_costar(f, faces):
    """faces: set of ridges of facet f, each named by the other facet (j, t).  A star of a face of f = the facets (j, t) of f with j in J and
    t = the face's value on j, |J| = 1..4; a co-star is the complement of one."""
    i, _ = f
    others = {next(iter(r - {f})) for r in faces}
    def star(o):
        axes = [j for j, t in o]
        return len(set(axes)) == len(axes) and 1 <= len(o) <= 4
    allf = {(j, t) for j in range(5) if j != i for t in (0, 1)}
    return star(others) or star(allf - others)


def runs(cubes, B, T):
    """all orders in which the 4-cubes `cubes` take the complex B (set of ridges) to T; returns the first found (or None) and the count"""
    cubes = list(cubes); found = []
    def go(cur, left, seq):
        if not left:
            if cur == T: found.append(list(seq))
            return
        for f in left:
            rf = set(ridges_of(f)); bottom = rf & cur; top = rf - cur
            if not bottom or not top: continue
            if not is_star_or_costar(f, bottom): continue
            # the top faces must not be needed by cubes already used (each ridge is created and removed at most once): checked by T at the end
            go((cur - bottom) | top, [g for g in left if g != f], seq + [(f, len(bottom))])
            if len(found) > 50: return
    go(set(B), cubes, [])
    return found


def boundary(X):
    out = set()
    for f in X:
        for r in ridges_of(f):
            if len([g for g in r if g in X]) == 1: out.add(r)
    return out


def main():
    results = []
    # X = star of a face of dI^5: the facets (j, t) with j in J, t = value: |J| = k; up to symmetry J = {0..k-1}, values 0; complements too
    kmax = int(sys.argv[1]) if len(sys.argv) > 1 else 2   # k = 3 takes about 6 minutes; k and 10 - k are the same move read backwards
    for k in range(1, kmax + 1):
        if k <= 5: X = [(j, 0) for j in range(k)]
        else: X = [f for f in FACETS if f not in [(j, 0) for j in range(10 - k)]]
        Y = [f for f in FACETS if f not in X]
        dX = sorted(boundary(X), key=lambda r: sorted(r))
        good = []
        for nb in range(1, len(dX)):
            for B in itertools.combinations(dX, nb):
                B = set(B); T = set(dX) - B
                rx = runs(X, B, T)
                if not rx: continue
                ry = runs(Y, B, T)
                if ry: good.append((sorted(sorted(r) for r in B), rx[0], ry[0], len(rx), len(ry)))
        print("k = %d (X %d cubes <-> Y %d): |dX| = %d, splits with both runnable: %d" % (k, len(X), len(Y), len(dX), len(good)), flush=True)
        if good:
            B, rx, ry, nx, ny = good[0]
            print("   example: |B| = %d; X as moves (cube, m): %s; Y: %s" % (len(B), rx, ry))
        results.append(dict(k=k, X=X, splits=len(good), example=[dict(B=[sorted(list(r)) for r in [frozenset(map(tuple, b)) for b in g[0]]], X_order=g[1], Y_order=g[2]) for g in good[:3]]))
    json.dump(results, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "results_layer_moves.json"), "w"), indent=1, default=str)


if __name__ == "__main__":
    main()
