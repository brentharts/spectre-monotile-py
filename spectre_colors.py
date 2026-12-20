#!/usr/bin/env python3
"""spectre_colors.py - colourings of the Spectre tiling: the tile graph, the vertex graph, and the substitution.

Three graphs come with a patch of the Spectre tiling (spectre_patch.SpectrePatch, or the patches of all nine
labels from spectre_patch._build):

  * the TILE graph: tiles are vertices, two tiles adjacent when they share an edge.  Its chromatic number is 4
    (the four-colour theorem gives <= 4; a 71-tile supertile is not 3-colourable, found by SAT), so the Spectre
    tiling needs four colours like the Hat (einstein_tiling/einstein.py four-colours the Hat the same way);
  * the VERTEX graph: corners of the tiles and the edges between them.  Every tile has 14 corners once the flat
    14th vertex is counted, so every face of this planar graph is a 14-gon and the graph is BIPARTITE.  Without
    the 14th vertex the faces would be 13-gons and the tiling's corner graph would not be 2-colourable: the 14th
    vertex is what makes the Spectre's vertices a chessboard;
  * the SUBSTITUTION tree: each tile of a level-n patch of label L is a tile of a level-(n-1) patch of label
    name_k, placed in slot k of L's supertile (SUBSTITUTIONS).

An AUTOMATIC colouring is one the substitution generates: a colour for each level-0 tile and a colour permutation
pi_{L,k} for each slot of each label's supertile, the colour of a tile being pi_{L1,k1} pi_{L2,k2} ... applied to
the base colour along its address in the tree.  Such a colouring c satisfies c(sigma(patch)) = pi(c(patch)): it is
an isomorphism between the colouring and its pull-back under the substitution, with NO exceptional tiles.  Whether
a proper 4-colouring of that kind exists for all nine labels at once, up to a given level, is a finite SAT question
(``automatic_coloring``).  Found: yes through level 2 (0.1 s), yes through level 3 for the Delta supertile of
559 tiles (57 s), undecided for all nine labels at level 3 (25 min).  The Hat's H7/H8 rule has NO automatic
4-colouring through 3 levels (einstein_tiling/hat_colors.py), so there the colouring needs exceptional tiles
("legs", in the vocabulary of PRIME_MONOTILE.md section 5); how few is a MaxSAT question, not solved here.

Needs python-sat (pip install python-sat) for the SAT parts; networkx is optional.

CLI: python3 spectre_colors.py [--levels 2] [--auto-levels 2] [--tests-only] [--no-show] [--save PNG]
"""
import argparse
import itertools
import math
import sys
from collections import Counter, defaultdict

import numpy as np

import spectre_operator as so
import spectre_patch as sp

PERMS = list(itertools.permutations(range(4)))      # S4 as tuples: p[a] is the image of colour a


# ------------------------------------------------------------------ graphs of a patch
def _key(q, decimals=6):
    return (round(float(q[0]), decimals), round(float(q[1]), decimals))


def polygons_from_parts(parts, a=1.0, b=1.0):
    """Straight 14-gons of a list of (shape, 3x3 motion) as spectre_patch._build returns them."""
    t_ab, t_ba = sp._reference_to_tile(a, b), sp._reference_to_tile(b, a)
    v_ab, v_ba = so.vertices(a, b), so.vertices(b, a)
    out = []
    for sh, g in parts:
        place = g @ np.linalg.inv(t_ba if sh else t_ab)
        out.append(sp._apply(place, v_ba if sh else v_ab))
    return out


def tile_graph(polys):
    """Edges (i, j), i < j, between tiles sharing at least two corners (an edge)."""
    owner = defaultdict(list)
    for i, P in enumerate(polys):
        for q in {_key(p) for p in P}:
            owner[q].append(i)
    shared = Counter()
    for ts in owner.values():
        for i, j in itertools.combinations(sorted(ts), 2):
            shared[(i, j)] += 1
    return sorted(e for e, c in shared.items() if c >= 2)


def vertex_graph(polys):
    """Edges between consecutive corners of every tile, as a set of (key, key) pairs."""
    E = set()
    for P in polys:
        ks = [_key(p) for p in P]
        for u, v in zip(ks, ks[1:] + ks[:1]):
            if u != v:
                E.add((min(u, v), max(u, v)))
    return E


def is_bipartite(edges):
    """Two-colour the graph by BFS; (True, colouring) or (False, None)."""
    adj = defaultdict(list)
    for u, v in edges:
        adj[u].append(v)
        adj[v].append(u)
    col = {}
    for s in adj:
        if s in col:
            continue
        col[s] = 0
        stack = [s]
        while stack:
            u = stack.pop()
            for w in adj[u]:
                if w not in col:
                    col[w] = 1 - col[u]
                    stack.append(w)
                elif col[w] == col[u]:
                    return False, None
    return True, col


# ------------------------------------------------------------------ SAT colourings
def _solver(name="Cadical153"):
    try:
        import pysat.solvers as S
    except ImportError as e:  # pragma: no cover
        raise ImportError("pip install python-sat --break-system-packages") from e
    return getattr(S, name)()


def k_coloring(edges, n, k):
    """A proper k-colouring of the graph on n vertices as a list, or None."""
    s = _solver()
    var = lambda v, c: k * v + c + 1
    for v in range(n):
        s.add_clause([var(v, c) for c in range(k)])
    for u, v in edges:
        for c in range(k):
            s.add_clause([-var(u, c), -var(v, c)])
    if not s.solve():
        return None
    m = set(x for x in s.get_model() if x > 0)
    return [next(c for c in range(k) if var(v, c) in m) for v in range(n)]


def chromatic_number(edges, n, k_max=5):
    for k in range(1, k_max + 1):
        if k_coloring(edges, n, k) is not None:
            return k
    return None


def label_patches(levels, a=1.0, b=1.0):
    """{level: {label: (parts, tile-graph edges)}} for every level 0..levels."""
    out = {}
    for lv in range(levels + 1):
        built = sp._build(lv, a, b)
        out[lv] = {lab: (parts, tile_graph(polygons_from_parts(parts, a, b))) for lab, parts in built.items()}
    return out


def slot_offsets(lab, level_sizes):
    """(slot k, name, first tile index) for the used slots of label ``lab``, given the tile counts of the
    previous level's patches; mirrors the concatenation order of spectre_patch._build."""
    off, out = 0, []
    for k, name in enumerate(sp.SUBSTITUTIONS[lab]):
        if name:
            out.append((k, name, off))
            off += level_sizes[name]
    return out


def automatic_coloring(levels=2, a=1.0, b=1.0, k=4, fix_first=True, top_labels=None, solver="Cadical153"):
    """Search for a proper automatic k-colouring (k = 4) of all nine label patches up to ``levels``
    (``top_labels``: only these labels' patches at the top level, a weaker, faster question).
    Returns None, or a dict with the colourings of every (level, label) patch and the slot permutations."""
    assert k == 4, "the permutation alphabet below is S4"
    LP = label_patches(levels, a, b)
    if top_labels is not None:
        LP[levels] = {lab: pe for lab, pe in LP[levels].items() if lab in top_labels}
    s = _solver(solver)
    nxt = [0]
    def new():
        nxt[0] += 1
        return nxt[0]
    col = {}                                                  # (level, label, tile, colour) -> var
    for lv, labs in LP.items():
        for lab, (parts, edges) in labs.items():
            for j in range(len(parts)):
                vs = [new() for _ in range(k)]
                for c, v in enumerate(vs):
                    col[(lv, lab, j, c)] = v
                s.add_clause(vs)
                for c1, c2 in itertools.combinations(vs, 2):
                    s.add_clause([-c1, -c2])
            for u, v in edges:                                # proper, in every patch
                for c in range(k):
                    s.add_clause([-col[(lv, lab, u, c)], -col[(lv, lab, v, c)]])
    perm = {}                                                 # (label, slot, p) -> var, one-hot over S4
    for lab in sp.TILE_NAMES:
        for kk, name in enumerate(sp.SUBSTITUTIONS[lab]):
            if name:
                vs = [new() for _ in PERMS]
                for p, v in enumerate(vs):
                    perm[(lab, kk, p)] = v
                s.add_clause(vs)
                for c1, c2 in itertools.combinations(vs, 2):
                    s.add_clause([-c1, -c2])
    for lv in range(1, levels + 1):                           # equivariance: colour(slot k, tile j) = pi_{L,k}(colour(j))
        sizes = {lab: len(parts) for lab, (parts, _) in LP[lv - 1].items()}
        for lab in LP[lv]:
            for kk, name, off in slot_offsets(lab, sizes):
                for j in range(sizes[name]):
                    for p, pi in enumerate(PERMS):
                        for c in range(k):
                            s.add_clause([-perm[(lab, kk, p)], -col[(lv - 1, name, j, c)], col[(lv, lab, off + j, pi[c])]])
    if fix_first:                                             # the colours are interchangeable: fix the base
        s.add_clause([col[(0, "Delta", 0, 0)]])               # colour of Delta, and order the first appearances
        order = [(0, lab, j) for lab in sp.TILE_NAMES for j in range(len(LP[0][lab][0]))]   # of the other colours
        for c in range(2, k):                                 # colour c appears at a tile only after colour c-1
            for i, (lv, lab, j) in enumerate(order):          # appeared at an earlier tile of this list
                s.add_clause([-col[(lv, lab, j, c)]] + [col[(0, l2, j2, c - 1)] for (_, l2, j2) in order[:i]])
    if not s.solve():
        return None
    m = set(x for x in s.get_model() if x > 0)
    out = {"colors": {}, "perms": {}}
    for (lv, lab, j, c), v in col.items():
        if v in m:
            out["colors"][(lv, lab, j)] = c
    for (lab, kk, p), v in perm.items():
        if v in m:
            out["perms"][(lab, kk)] = PERMS[p]
    out["patches"] = LP
    return out


# ------------------------------------------------------------------ the tests
def _patch_polys(levels):
    p = sp.SpectrePatch(levels, 1.0, 1.0)
    return p, [p.straight_polygon(i) for i in range(p.n_tiles)]


def test_tile_graph_agrees_with_the_edge_pairs_of_the_patch():
    p, polys = _patch_polys(2)
    mine = set(tile_graph(polys))
    theirs = {(min(i, j), max(i, j)) for i, _, j, _ in p.edge_pairs()}
    assert mine == theirs, (len(mine), len(theirs), len(mine ^ theirs))


def test_the_spectre_tile_graph_needs_four_colours():
    p, polys = _patch_polys(2)                      # 71 tiles: already not 3-colourable
    e = tile_graph(polys)
    assert k_coloring(e, p.n_tiles, 3) is None
    c = k_coloring(e, p.n_tiles, 4)
    assert c is not None and all(c[i] != c[j] for i, j in e)
    assert chromatic_number(e, p.n_tiles) == 4


def test_every_tile_has_fourteen_corners_and_the_vertex_graph_is_bipartite():
    p, polys = _patch_polys(3)
    assert all(len({_key(q) for q in P}) == 14 for P in polys)
    ok, col = is_bipartite(vertex_graph(polys))
    assert ok and col
    # drop the flat 14th vertex of every tile (P_8, the corner with the straight angle): odd faces, not bipartite
    def without_flat(P):
        out = []
        for i in range(len(P)):
            u, v, w = P[i - 1], P[i], P[(i + 1) % len(P)]
            cross = (v[0] - u[0]) * (w[1] - v[1]) - (v[1] - u[1]) * (w[0] - v[0])
            if abs(cross) > 1e-9:
                out.append(v)
        return np.array(out)
    polys13 = [without_flat(P) for P in polys]
    assert all(len(P) == 13 for P in polys13)
    ok13, _ = is_bipartite(vertex_graph(polys13))
    assert not ok13


def test_vertex_degrees_are_two_three_or_four():
    p, polys = _patch_polys(3)
    deg = Counter()
    for u, v in vertex_graph(polys):
        deg[u] += 1
        deg[v] += 1
    assert set(deg.values()) <= {2, 3, 4}, set(deg.values())


def test_label_patches_have_the_substitution_counts():
    LP = label_patches(2)
    M = sp.substitution_matrix()
    idx = {lab: i for i, lab in enumerate(sp.TILE_NAMES)}
    sizes0 = {lab: len(parts) for lab, (parts, _) in LP[0].items()}
    for lab in sp.TILE_NAMES:
        n1 = sum(sizes0[name] * M[idx[name], idx[lab]] for name in sp.TILE_NAMES)
        assert len(LP[1][lab][0]) == n1, (lab, len(LP[1][lab][0]), n1)
    assert len(LP[2]["Delta"][0]) == 71


def test_automatic_four_coloring_exists_through_level_two():
    """A substitution-generated proper 4-colouring of all nine labels' patches through level 2 exists
    (found in 0.1 s).  Through level 3 for the Delta supertile alone (559 tiles) one exists too (57 s, run it
    with automatic_coloring(3, top_labels=["Delta"])); all nine labels at level 3 were not decided in 25 min.
    The Hat, by contrast, has none through 3 levels (einstein_tiling/hat_colors.py)."""
    res = automatic_coloring(2)
    assert res is not None
    for lv, labs in res["patches"].items():
        for lab, (parts, edges) in labs.items():
            c = [res["colors"][(lv, lab, j)] for j in range(len(parts))]
            assert all(c[u] != c[v] for u, v in edges), (lv, lab)
    # and it really is automatic: the level-2 colours are the slot permutations of the level-1 colours
    sizes = {lab: len(parts) for lab, (parts, _) in res["patches"][1].items()}
    for lab in sp.TILE_NAMES:
        for kk, name, off in slot_offsets(lab, sizes):
            pi = res["perms"][(lab, kk)]
            for j in range(sizes[name]):
                assert res["colors"][(2, lab, off + j)] == pi[res["colors"][(1, name, j)]]


def run_tests(verbose=True):
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
    failed = 0
    for t in tests:
        try:
            t()
            if verbose:
                print("ok   ", t.__name__)
        except Exception as e:  # noqa: BLE001
            failed += 1
            print("FAIL ", t.__name__, "-", e)
    print(f"{len(tests) - failed}/{len(tests)} tests passed")
    return failed == 0


# ------------------------------------------------------------------ the figure
def show_colors(levels=3, save=None, show=True):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon

    p, polys = _patch_polys(levels)
    e = tile_graph(polys)
    c4 = k_coloring(e, p.n_tiles, 4)
    ok, vcol = is_bipartite(vertex_graph(polys))
    fig, axes = plt.subplots(1, 2, figsize=(16, 8), dpi=130)
    cols = ["#e74c3c", "#f1c40f", "#3498db", "#9b59b6"]
    for i, P in enumerate(polys):
        axes[0].add_patch(Polygon(P, facecolor=cols[c4[i]], edgecolor="white", lw=0.5))
        axes[1].add_patch(Polygon(P, facecolor="#f4f4f4", edgecolor="#bbbbbb", lw=0.5))
    V = np.array(list(vcol.keys()))
    C = np.array([vcol[tuple(v)] for v in V])
    axes[1].scatter(V[C == 0, 0], V[C == 0, 1], s=9, color="#111111", zorder=3)
    axes[1].scatter(V[C == 1, 0], V[C == 1, 1], s=9, color="#e67e22", zorder=3)
    axes[0].set_title(f"tile graph of {p.n_tiles} Spectres: chromatic number 4 (SAT; 71 tiles already need four)", fontsize=10)
    axes[1].set_title("vertex graph: bipartite, every face a 14-gon because of the flat 14th vertex", fontsize=10)
    for ax in axes:
        ax.set_aspect("equal")
        ax.autoscale()
        ax.set_axis_off()
    plt.tight_layout()
    if save:
        plt.savefig(save, bbox_inches="tight")
        print("saved", save)
    if show:
        plt.show()
    plt.close(fig)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--levels", type=int, default=3, help="substitution levels of the figure's patch (default 3)")
    p.add_argument("--auto-levels", type=int, default=2, help="levels for the automatic-colouring search (default 2)")
    p.add_argument("--skip-tests", action="store_true", help="only make the figure")
    p.add_argument("--tests-only", action="store_true", help="run the self tests and exit (no plot)")
    p.add_argument("--no-show", action="store_true", help="do not open a window (use with --save)")
    p.add_argument("--save", metavar="PNG", help="also save the figure to this file")
    a = p.parse_args(argv)
    if not a.skip_tests:
        ok = run_tests()
        if a.tests_only:
            return 0 if ok else 1
        if not ok:
            return 1
    show_colors(a.levels, save=a.save, show=not a.no_show)
    return 0


if __name__ == "__main__":
    sys.exit(main())
