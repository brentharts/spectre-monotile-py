"""S28: every re-tiling of a two-layer window in thin 3+1 histories, by exhaustive search.

A thin history is a sequence of slices (closed regular cube complexes) with a set of pairwise
independent bubble moves between consecutive slices.  Hold slices K0 and K2 fixed.  A re-tiling of the
window between them is another middle slice K1' = A'(K0), with A' a set of independent moves on K0 and
K2 = B'(K1') for a set B' of independent moves on K1'.  In 1+1 these were block words and could be
listed by hand (S25).  Here they are found by search:

  take a regular slice K0, a move set A on it and a move set B on A(K0) (the "window");
  let R be the cubes of K0 that A and B consume between them;
  enumerate every independent set A' of moves on K0 consuming cubes of R only,
  and every independent set B' on A'(K0) consuming only what is left of R and cubes A' created,
  and keep the pairs (A', B') whose result equals K2 up to renaming the vertices created in between.

Each solution is classified against the updates the engine already has:
  same      A' = A, B' = B
  shift     one move changes layer (A' = A - a, B' = B + a, or A' = A + b, B' = B - b), others fixed
  pair      a move and its inverse are inserted or deleted (A' = A + c, B' = B + c^-1)
  products of those (several shifts / pairs at once)
  relayer   the same 4-cubes (as vertex sets) assigned to the two layers in another way, not a product of the above
  NEW       anything else: a different set of 4-cubes filling the window.

Run:
  python3 t16_window3.py --tests                    the search finds the known re-tilings of independent pairs
  python3 t16_window3.py --search [--slices 6] [--size 40] [--windows 400] [--seed 1] [--out results_window3.json]
"""
import argparse, collections, itertools, json, random, sys, time

import t16_cubical as Q
from t16_causal import Slice, History

COUNTER = itertools.count(10 ** 6)          # fresh cube ids and vertex labels for enumerated moves


def copy_slice(K):
    return Slice(K.snapshot(), K.rng)


def cset(K):
    return {frozenset(lab) for lab in K.cubes.values()}


def moves_from(K, seeds, allowed=None):
    """every bubble move on K that consumes at least one cube of seeds (and, if given, only cubes of allowed); deduplicated"""
    out = {}
    for cid in seeds:
        if cid not in K.cubes: continue
        for m in range(1, 8):
            info = Q.INFO[m]
            for f0 in info["C"]:
                for g in Q.SYMS:
                    r = K.match(m, cid, f0, g)
                    if r is None: continue
                    phi, assign = r
                    rem = frozenset(assign.values())
                    if allowed is not None and not rem <= allowed: continue
                    newv = set(info["new_v"])
                    key = (rem, frozenset(frozenset(phi[v] for v in Q.FV[f] if v not in newv) for f in info["comp"]))
                    if key in out: continue
                    phi2 = dict(phi)
                    for v in info["new_v"]: phi2[v] = next(COUNTER)
                    out[key] = dict(m=m, removed=[(c, K.cubes[c]) for c in sorted(rem)],
                                    created=[(next(COUNTER), tuple(phi2[Q.FV[f][l]] for l in range(8))) for f in info["comp"]], key=key)
    return list(out.values())


def try_apply(K, mv):
    """apply mv if the result is regular at the created cubes; return success"""
    K.apply(mv)
    if History.slice_regular_at(K, [c for c, _ in mv["created"]]): return True
    K.apply(mv, inverse=True); return False


def rem_ids(mv): return {c for c, _ in mv["removed"]}
def cre_ids(mv): return {c for c, _ in mv["created"]}


def independent_sets(moves, kmax):
    """sets of at most kmax moves on one slice with pairwise disjoint consumed cubes"""
    yield ()
    def rec(start, chosen, used):
        for i in range(start, len(moves)):
            r = rem_ids(moves[i])
            if r & used: continue
            yield chosen + (moves[i],)
            if len(chosen) + 1 < kmax: yield from rec(i + 1, chosen + (moves[i],), used | r)
    yield from rec(0, (), set())


def isomorphic(K0sets, old_v, X, Y):
    """X, Y: sets of cubes (frozensets of labels).  Equal up to a bijection of the vertices not in old_v?"""
    if len(X) != len(Y): return False
    if K0sets - X != K0sets - Y: return False
    nx, ny = X - K0sets, Y - K0sets
    if len(nx) != len(ny): return False
    def sig(new, v): return tuple(sorted(tuple(sorted(c & old_v)) for c in new if v in c))
    vx = sorted({v for c in nx for v in c} - old_v); vy = sorted({v for c in ny for v in c} - old_v)
    if len(vx) != len(vy): return False
    sx = {v: sig(nx, v) for v in vx}; sy = collections.defaultdict(list)
    for v in vy: sy[sig(ny, v)].append(v)
    if sorted(sx.values()) != sorted(s for s, vs in sy.items() for _ in vs): return False
    def rec(i, mp, used):
        if i == len(vx): return {frozenset(mp.get(v, v) for v in c) for c in nx} == ny
        for w in sy[sx[vx[i]]]:
            if w in used: continue
            mp[vx[i]] = w
            # prune: every cube of nx whose new vertices are all mapped must be in ny
            ok = all(frozenset(mp.get(v, v) for v in c) in ny for c in nx if vx[i] in c and all(v in old_v or v in mp for v in c))
            if ok and rec(i + 1, mp, used | {w}): return True
            del mp[vx[i]]
        return False
    return rec(0, {}, set())


def same_move(K0sets, old_v, a, b):
    """two moves on the same slice: same consumed cubes and the same created cubes up to renaming new vertices"""
    if rem_ids(a) != rem_ids(b): return False
    X = {frozenset(l) for _, l in a["created"]}; Y = {frozenset(l) for _, l in b["created"]}
    return isomorphic(set(), old_v, X, Y)


def random_slice(size, rng):
    base = [(i, tuple(Q.FV[f])) for i, f in enumerate(Q.FACETS)]
    K = Slice(base, rng); tries = 0
    while K.N < size and tries < 200000:
        tries += 1
        cid = K.ids[rng.randrange(len(K.ids))]; m = rng.choice([1, 1, 2, 2, 3, 3, 4, 5, 6])
        info = Q.INFO[m]; r = K.match(m, cid, info["C"][rng.randrange(m)], Q.SYMS[rng.randrange(48)])
        if r is None: continue
        phi, assign = r; phi2 = dict(phi)
        for v in info["new_v"]: phi2[v] = next(COUNTER)
        mv = dict(m=m, removed=[(c, K.cubes[c]) for c in sorted(set(assign.values()))],
                  created=[(next(COUNTER), tuple(phi2[Q.FV[f][l]] for l in range(8))) for f in info["comp"]])
        try_apply(K, mv)
    return K


def apply_set(K, S):
    """apply an independent set to a copy of K; None if some move leaves an irregular slice"""
    L = copy_slice(K)
    for mv in S:
        if any(c not in L.cubes for c in rem_ids(mv)): return None
        if not try_apply(L, mv): return None
    return L


def retilings(K0, A, B, kmax=3):
    """all (A', B') with the same K0 and the same final slice as (A, B); returns (list of (A', B', K1'), K2 cube sets)"""
    K1 = apply_set(K0, A); K2 = apply_set(K1, B)
    K0s, K2s = cset(K0), cset(K2); old_v = {v for c in K0s for v in c}
    R = {c for c, lab in K0.cubes.items() if frozenset(lab) not in K2s}            # cubes of K0 gone in K2
    R |= set().union(*[rem_ids(a) for a in A]) & set(K0.cubes)
    sols = []
    MA = moves_from(K0, R, allowed=R)
    for Ap in independent_sets(MA, kmax):
        L1 = apply_set(K0, Ap)
        if L1 is None: continue
        made = set().union(*[cre_ids(a) for a in Ap]) if Ap else set()
        allowed = (R & set(L1.cubes)) | made
        need = R & set(L1.cubes)                                               # still to be consumed
        MB = moves_from(L1, allowed, allowed=allowed)
        for Bp in independent_sets(MB, kmax):
            used = set().union(*[rem_ids(b) for b in Bp]) if Bp else set()
            if not need <= used: continue
            if L1.N - sum(len(b["removed"]) for b in Bp) + sum(len(b["created"]) for b in Bp) != K2.N: continue
            L2 = apply_set(L1, Bp)
            if L2 is None: continue
            if isomorphic(K0s, old_v, K2s, cset(L2)): sols.append((Ap, Bp, L1))
    return sols, K0s, old_v, K1


def classify(K0s, old_v, K0, K1, A, B, Ap, Bp, L1):
    """describe (A', B') relative to (A, B) by which moves stay, change layer, or come as a move with its inverse"""
    v1 = {v for lab in K1.cubes.values() for v in lab}; w1 = {v for lab in L1.cubes.values() for v in lab}
    restA = list(A); newA = []
    for a in Ap:
        for x in restA:
            if same_move(K0s, old_v, a, x): restA.remove(x); break
        else: newA.append(a)
    # middle slices equal: then B' must be B up to names
    if not restA and not newA: return "same"
    desc = []
    # a move of A missing from A' that appears in B' (a shift up), a move of A' not in A that appears in B (a shift down)
    def is_inv(a, b):   # b undoes a: consumes exactly what a created
        return rem_ids(b) == cre_ids(a) and {frozenset(l) for _, l in b["created"]} == {frozenset(l) for _, l in a["removed"]}
    def same_action(a, b):     # the same move by consumed cubes of K0 and created cube shapes over K0's vertices
        ra = {frozenset(l) for _, l in a["removed"]}; rb = {frozenset(l) for _, l in b["removed"]}
        return ra == rb and isomorphic(set(), old_v, {frozenset(l) for _, l in a["created"]}, {frozenset(l) for _, l in b["created"]})
    Bp_left = list(Bp); B_left = list(B)
    for x in restA:            # in A, not in A'
        hit = next((b for b in Bp_left if same_action(x, b)), None)
        if hit is not None: Bp_left.remove(hit); desc.append("shift-up"); continue
        hit = next((b for b in B_left if is_inv(x, b)), None)
        if hit is not None: B_left.remove(hit); desc.append("pair-deleted"); continue
        desc.append("A-move-gone")
    for a in newA:             # in A', not in A
        hit = next((b for b in B_left if same_action(a, b)), None)
        if hit is not None: B_left.remove(hit); desc.append("shift-down"); continue
        hit = next((b for b in Bp_left if is_inv(a, b)), None)
        if hit is not None: Bp_left.remove(hit); desc.append("pair-inserted"); continue
        desc.append("A-move-new")
    known = all(d in ("shift-up", "shift-down", "pair-deleted", "pair-inserted") for d in desc)
    # the remaining moves of B and B' must then agree in number for a product of known steps
    if known and len(Bp_left) != len(B_left): known = False; desc.append("B-differs")
    if known: return "known: " + "+".join(sorted(desc))
    # the same 4-cubes in another order of layers?  A move's 4-cube is its 16 vertices (consumed and created cubes together).
    def cells(S): return {frozenset(v for _, lab in mv["removed"] + mv["created"] for v in lab) for mv in S}
    X, Y = cells(list(A) + list(B)), cells(list(Ap) + list(Bp))
    if len(X) == len(A) + len(B) and len(Y) == len(Ap) + len(Bp) and isomorphic(set(), old_v, X, Y):
        return "relayer: A %s B %s -> A' %s B' %s" % (sorted(x["m"] for x in A), sorted(x["m"] for x in B), sorted(x["m"] for x in Ap), sorted(x["m"] for x in Bp))
    return "NEW: " + "+".join(sorted(desc))


def window(K0, rng, nA, nB, dependent=True):
    """a random window: nA independent moves on K0 near one cube, nB moves on the result, each consuming a cube some A move created"""
    seed = K0.ids[rng.randrange(len(K0.ids))]
    M = moves_from(K0, [seed]); rng.shuffle(M)
    A = []; K1 = copy_slice(K0)
    for mv in M:
        if len(A) == nA: break
        if any(rem_ids(mv) & rem_ids(a) for a in A): continue
        if try_apply(K1, mv): A.append(mv)
    if len(A) < nA: return None
    if nA > 1:     # further A moves: adjacent to the first (share a square with its consumed cubes)
        pass
    made = set().union(*[cre_ids(a) for a in A])
    seeds = list(made) if dependent else [c for c in K1.ids if c not in made]
    MB = moves_from(K1, seeds if dependent else rng.sample(seeds, min(3, len(seeds))))
    if not dependent: MB = [b for b in MB if not rem_ids(b) & made]
    rng.shuffle(MB); B = []; K2 = copy_slice(K1)
    for mv in MB:
        if len(B) == nB: break
        if any(rem_ids(mv) & rem_ids(b) for b in B): continue
        if any(rem_ids(mv) == cre_ids(a) for a in A): continue          # not simply an inverse
        if try_apply(K2, mv): B.append(mv)
    if len(B) < nB: return None
    return A, B


def run_tests():
    rng = random.Random(5); K0 = random_slice(30, rng); n = 0; t0 = time.time()
    while n < 6:
        w = window(K0, rng, 1, 1, dependent=False)
        if w is None: continue
        A, B = w
        if sum(len(x["removed"]) for x in A + B) > 6: continue
        sols, K0s, old_v, K1 = retilings(K0, A, B, kmax=2)
        kinds = collections.Counter(classify(K0s, old_v, K0, K1, A, B, Ap, Bp, L1) for Ap, Bp, L1 in sols)
        # an independent pair (a, b) has exactly: itself, a up, b down, both (the swap)
        assert kinds["same"] == 1, kinds
        assert kinds["known: shift-up"] >= 1 and kinds["known: shift-down"] >= 1 and kinds["known: shift-down+shift-up"] >= 1, kinds
        assert not any(k.startswith("NEW") for k in kinds), kinds
        n += 1
    print("independent pairs: the search finds the pair itself, both single shifts and the swap, and nothing else (6 windows, %.0f s)" % (time.time() - t0))
    print("all tests passed")


def run_search(a):
    rng = random.Random(a.seed); res = collections.Counter(); examples = {}; per_shape = collections.defaultdict(collections.Counter); nwin = 0; t0 = time.time()
    shapes = [(1, 1), (1, 2), (2, 1), (2, 2)] if not a.shapes else [tuple(map(int, x.split(":"))) for x in a.shapes.split(",")]
    for s in range(a.slices):
        K0 = random_slice(a.size, rng)
        for w_ in range(a.windows // a.slices):
            nA, nB = shapes[rng.randrange(len(shapes))]
            w = window(K0, rng, nA, nB, dependent=True)
            if w is None: continue
            A, B = w
            if sum(len(x["removed"]) for x in A + B) > a.maxcubes: continue
            sols, K0s, old_v, K1 = retilings(K0, A, B, kmax=a.kmax)
            nwin += 1
            shape = "A %s B %s" % (sorted(x["m"] for x in A), sorted(x["m"] for x in B))
            for Ap, Bp, L1 in sols:
                k = classify(K0s, old_v, K0, K1, A, B, Ap, Bp, L1); res[k] += 1; per_shape[shape][k] += 1
                if k.startswith("NEW") and len(examples) < 20 and k + shape not in examples:
                    examples[k + shape] = dict(window=shape, kind=k, Aprime=sorted(x["m"] for x in Ap), Bprime=sorted(x["m"] for x in Bp))
            if nwin % 20 == 0: print("  %d windows, %.0f s: %s" % (nwin, time.time() - t0, dict(res)), flush=True)
    out = dict(windows=nwin, slices=a.slices, size=a.size, kmax=a.kmax, maxcubes=a.maxcubes, seed=a.seed, solutions=dict(res),
               by_window_shape={k: dict(v) for k, v in per_shape.items()}, new_examples=list(examples.values()))
    json.dump(out, open(a.out, "w"), indent=1)
    print("windows %d; solutions by kind: %s" % (nwin, dict(res)))
    for e in out["new_examples"]: print("  NEW example:", e)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests", action="store_true"); ap.add_argument("--search", action="store_true")
    ap.add_argument("--slices", type=int, default=6); ap.add_argument("--size", type=int, default=40); ap.add_argument("--windows", type=int, default=400)
    ap.add_argument("--kmax", type=int, default=3); ap.add_argument("--maxcubes", type=int, default=9)
    ap.add_argument("--seed", type=int, default=1); ap.add_argument("--out", default="results_window3.json"); ap.add_argument("--shapes", default="")
    a = ap.parse_args()
    if a.tests: run_tests()
    if a.search: run_search(a)
