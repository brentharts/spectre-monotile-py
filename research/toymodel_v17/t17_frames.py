"""t17_frames.py - frame assignments of the N-dimensional chair, after D. Kamenetsky, arXiv:2610.00916
("Towards Strongly Aperiodic Monotiles in Higher Dimensions"), re-implemented independently (README S12).

Definitions (his Sections 5 to 7; code at github.com/dimkadimon/Monotile-RN, MIT, read but not used here):
  * the marked tile is the chair C_N with a frame g in the hyperoctahedral group B_N; a pose is (g, t);
    the cubes of the tile are at g(2u + 1) + 2t, u in {0,1}^N minus (1,...,1)
  * a frame assignment is a coordinate permutation pi_v for each outer child v (pi_0 = id); the children of
    the supertile are (pi_0, (1,...,1)) and (D_s(v) pi_v, 4v), D_s(v) the reflection of the axes with v_i = 1
  * homochiral: every child is a rotation, i.e. pi_v has the parity of |v|
  * P0: the relative poses of touching tiles in hierarchical tilings, the least fixed point of P = P1 u X(P)
  * Sigma(P): the poses of a second supertile, touching the first, all of whose child pairs are disjoint and,
    where they touch, in relative pose in P;  'offset' if its translation is odd
  * coarsening closure: P <- P u {(G, T/2)} over the aligned poses of Sigma(P), until nothing is added;
    the assignment is coarsening-closed if this stops with no offset pose and Sigma(P*) = 2 P*.

What this script adds: an independent check of his N = 3 numbers and of the N = 4 canonical case, the action of
the three closed N = 3 assignments on the child frames (the trit of toymodel_v16), and N = 4 families invariant
under subgroups of S_4 that the paper does not list (the normal Klein group, S_3, A_4, S_4).

  python3 t17_frames.py                    tests and tables (under a minute); writes results_frames.json
  python3 t17_frames.py family V4 lo hi    evaluates classes lo..hi-1 of the normal-Klein-group family (9216 assignments,
                                           taken up to relabelling of the axes; about 1 s each with the cap of 300 poses),
                                           appending to work/frames_V4.txt; run in pieces
  python3 t17_frames.py collect            adds what work/frames_V4.txt holds to results_frames.json
"""
import itertools
import json
import os
import sys
import time

# ---------------------------------------------------------------- signed permutations: g(x)_i = s_i x[p_i]

def apply(g, x):
    p, s = g
    return tuple(s[i] * x[p[i]] for i in range(len(p)))


def compose(g, h):                                    # (g h)(x) = g(h(x))
    pg, sg = g
    ph, sh = h
    return (tuple(ph[pg[i]] for i in range(len(pg))), tuple(sg[i] * sh[pg[i]] for i in range(len(pg))))


def inverse(g):
    p, s = g
    ip, is_ = [0] * len(p), [1] * len(p)
    for i in range(len(p)):
        ip[p[i]] = i
        is_[p[i]] = s[i]
    return (tuple(ip), tuple(is_))


def perm_sign(p):
    s = 1
    for i in range(len(p)):
        for j in range(i + 1, len(p)):
            if p[i] > p[j]:
                s = -s
    return s


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


class Chair:
    def __init__(self, N, frames):
        """frames: {v: permutation} for the outer children v in {0,1}^N minus (1,...,1); pi_0 = id."""
        self.N = N
        self.id = (tuple(range(N)), (1,) * N)
        self.zero = (0,) * N
        self.U = [u for u in itertools.product((0, 1), repeat=N) if not all(u)]
        self.local = [tuple(2 * c + 1 for c in u) for u in self.U]
        self.dirs = [tuple(2 * s if j == i else 0 for j in range(N)) for i in range(N) for s in (1, -1)]
        self.children = [(self.id, (1,) * N)]
        for v in self.U:
            self.children.append(((tuple(frames[v]), tuple(-1 if c else 1 for c in v)), tuple(4 * c for c in v)))
        self._cubes, self._halo = {}, {}
        got = [c for ch in self.children for c in self.cubes(ch)]
        want = {tuple(2 * c + 1 for c in u) for u in itertools.product(range(4), repeat=N) if any(c < 2 for c in u)}
        assert len(got) == len(set(got)) and set(got) == want, "the children do not tile the doubled chair"

    def cubes(self, pose):
        r = self._cubes.get(pose)
        if r is None:
            g, t = pose
            r = self._cubes[pose] = frozenset(add(apply(g, c), (2 * t[0],) + tuple(2 * x for x in t[1:])) for c in self.local)
        return r

    def halo(self, pose):
        r = self._halo.get(pose)
        if r is None:
            cb = self.cubes(pose)
            r = self._halo[pose] = frozenset(add(c, d) for c in cb for d in self.dirs) - cb
        return r

    def rel(self, A, B):
        gi = inverse(A[0])
        return (compose(gi, B[0]), apply(gi, sub(B[1], A[1])))

    def absolute(self, A, p):
        return (compose(A[0], p[0]), add(A[1], apply(A[0], p[1])))

    def kids(self, S):
        G, T = S
        return [(compose(G, h), add(T, apply(G, tau))) for h, tau in self.children]

    def contacts(self, tiles):
        owner = {}
        for i, t in enumerate(tiles):
            for c in self.cubes(t):
                owner[c] = i
        out = set()
        for i, t in enumerate(tiles):
            for c in self.cubes(t):
                for d in self.dirs:
                    j = owner.get(add(c, d))
                    if j is not None and j != i:
                        out.add(self.rel(t, tiles[j]))
        return out

    def language(self):
        """P0, the contacts of hierarchical tilings."""
        S0 = self.kids((self.id, self.zero))
        P1 = self.contacts(S0)
        cache = {}

        def X(p):
            if p not in cache:
                cache[p] = self.contacts(S0 + self.kids((p[0], tuple(2 * x for x in p[1]))))
            return cache[p]
        A = set(P1)
        while True:
            Bn = set(P1)
            for p in A:
                Bn |= X(p)
            if Bn == A:
                return frozenset(A)
            A = Bn

    def pair_ok(self, A, B, P):
        cb = self.cubes(B)
        if not self.cubes(A).isdisjoint(cb):
            return False
        if self.halo(A).isdisjoint(cb):
            return True
        return self.rel(A, B) in P

    def sigma(self, P, cap=None):
        """Supertile poses touching the reference supertile with every child pair admissible under P.
        With cap, stops as soon as more than cap poses are found (the result is then incomplete)."""
        S0 = self.kids((self.id, self.zero))
        slots = []
        for h, tau in self.children:
            G0 = inverse(h)
            slots.append((G0, tuple(-x for x in apply(G0, tau))))
        seen, out = set(), set()
        for a in S0:
            for p in P:
                b = self.absolute(a, p)
                for G0, T0 in slots:
                    S = (compose(b[0], G0), add(b[1], apply(b[0], T0)))
                    if S in seen:
                        continue
                    seen.add(S)
                    K = self.kids(S)
                    if all(self.pair_ok(x, y, P) for x in S0 for y in K):
                        out.add(S)
                        if cap is not None and len(out) > cap:
                            return out
        return out

    def closure(self, cap=400, maxit=8):
        """-> (status, sizes of P along the way, |Sigma| along the way, P* or None)."""
        P = set(self.language())
        sizes, sig = [len(P)], []
        for _ in range(maxit):
            S = self.sigma(P)
            sig.append(len(S))
            if any(x % 2 for _, T in S for x in T):
                return "offset", sizes, sig, None
            new = {(G, tuple(x // 2 for x in T)) for G, T in S}
            if new <= P:
                return ("closed" if new == P else "closed, Sigma smaller than 2P"), sizes, sig, frozenset(P)
            P |= new
            sizes.append(len(P))
            if len(P) > cap:
                return "over the cap", sizes, sig, None
        return "not stable", sizes, sig, None

# ---------------------------------------------------------------- assignments

CERTIFIED3 = {(0, 0, 0): (0, 1, 2), (0, 0, 1): (0, 2, 1), (0, 1, 0): (2, 1, 0), (0, 1, 1): (1, 2, 0),
              (1, 0, 0): (1, 0, 2), (1, 0, 1): (0, 1, 2), (1, 1, 0): (2, 0, 1)}      # the paper's Figure 2


def canonical(N):
    tau = (1, 0) + tuple(range(2, N))
    return {v: (tuple(range(N)) if sum(v) % 2 == 0 else tau) for v in itertools.product((0, 1), repeat=N) if not all(v)}


def act_v(g, v):                                       # (g v)_{g(i)} = v_i
    r = [0] * len(v)
    for i in range(len(v)):
        r[g[i]] = v[i]
    return tuple(r)


def conj(g, pi):
    """The frame permutation of the map x -> g pi g^-1 x, in the convention apply(pi, x)_i = x[pi_i]."""
    N = len(g)
    gi = [0] * N
    for i, x in enumerate(g):
        gi[x] = i
    pc = lambda h, x: tuple(x[hi] for hi in [h.index(i) for i in range(N)])
    e = [tuple(1 if j == i else 0 for j in range(N)) for i in range(N)]
    lin = lambda p, x: tuple(x[p[i]] for i in range(N))
    for p2 in itertools.permutations(range(N)):
        if all(lin(p2, x) == act_v(g, lin(pi, act_v(tuple(gi), x))) for x in e):
            return p2
    raise RuntimeError


def conjugate_assignment(g, fr):
    return {act_v(g, v): conj(g, p) for v, p in fr.items()}


def group(gens, N):
    G = {tuple(range(N))}
    todo = list(G)
    while todo:
        g = todo.pop()
        for s in gens:
            h = tuple(s[g[i]] for i in range(N))
            if h not in G:
                G.add(h)
                todo.append(h)
    return sorted(G)


def invariant_family(gens, N=4):
    """All homochiral assignments with pi_{g v} = g pi_v g^-1 for g in the group, pi_(0,...,0) = id."""
    Gam = group(gens, N)
    U = [u for u in itertools.product((0, 1), repeat=N) if not all(u)]
    orbits, seen = [], set()
    for v in U:
        if v not in seen:
            orb = sorted({act_v(g, v) for g in Gam})
            seen |= set(orb)
            orbits.append(orb)
    opts = []
    for orb in orbits:
        v = orb[0]
        stab = [g for g in Gam if act_v(g, v) == v]
        par = 1 if sum(v) % 2 == 0 else -1
        ok = [p for p in itertools.permutations(range(N)) if perm_sign(p) == par and all(conj(g, p) == p for g in stab)]
        if not any(v):
            ok = [tuple(range(N))]
        opts.append(ok)
    out = []
    for choice in itertools.product(*opts):
        fr = {}
        for orb, p in zip(orbits, choice):
            for g in Gam:
                fr[act_v(g, orb[0])] = conj(g, p)
        out.append(fr)
    return Gam, [len(o) for o in orbits], [len(o) for o in opts], out


def proxy(N, fr, cap=None):
    """(|Sigma(P0)|, offset poses, new aligned poses, |P0|): the paper's first-iteration test.
    With cap, the search stops at cap + 1 poses and |Sigma(P0)| is reported as cap + 1."""
    ch = Chair(N, fr)
    P = ch.language()
    S = ch.sigma(P, cap)
    off = sum(1 for _, T in S if any(x % 2 for x in T))
    new = {(G, tuple(x // 2 for x in T)) for G, T in S if not any(x % 2 for x in T)} - P
    return len(S), off, len(new), len(P)


FAMILIES4 = {                                          # generators as permutations of the four axes
    "normal Klein group V4": [(1, 0, 3, 2), (2, 3, 0, 1)],
    "S3 (the axes 0, 1, 2 permuted, axis 3 fixed)": [(1, 0, 2, 3), (1, 2, 0, 3)],
    "Z3 (the three-fold rotation of axes 0, 1, 2)": [(1, 2, 0, 3)],
    "A4": [(1, 2, 0, 3), (1, 0, 3, 2)],
    "S4": [(1, 0, 2, 3), (1, 2, 3, 0)],
}

# ---------------------------------------------------------------- tests and report

def trit_action():
    """How the two cyclic conjugates of the certified N = 3 assignment turn each child: pi'_v pi_v^-1."""
    out = {}
    for name, c in (("(x,y,z)->(z,x,y)", (1, 2, 0)), ("(x,y,z)->(y,z,x)", (2, 0, 1))):
        fr2 = conjugate_assignment(c, CERTIFIED3)
        turns = {}
        for v in sorted(CERTIFIED3):
            a, b = (fr2[v], (1,) * 3), (CERTIFIED3[v], (1,) * 3)
            turns[v] = compose(a, inverse(b))[0]
        out[name] = (fr2, turns)
    return out


def run_tests(verbose=True):
    ch = Chair(3, CERTIFIED3)
    status, sizes, sig, P = ch.closure()
    assert status == "closed" and sizes == [30, 44] and sig[-1] == 44, (status, sizes, sig)
    for name, (fr2, turns) in trit_action().items():
        st2, sz2, _, _ = Chair(3, fr2).closure()
        assert st2 == "closed" and sz2 == [30, 44]
        assert all(perm_sign(t) == 1 for t in turns.values())          # each child is turned about its own axis
    assert proxy(4, canonical(4))[::3] == (158, 46)
    Gam, orb, opts, fam = invariant_family(FAMILIES4["Z3 (the three-fold rotation of axes 0, 1, 2)"])
    assert fam == []                                                    # no homochiral assignment has this symmetry
    if verbose:
        print("all tests passed")


def main():
    t0 = time.time()
    run_tests()
    res = {"N3": {}, "N4": {}}
    ch = Chair(3, CERTIFIED3)
    status, sizes, sig, P = ch.closure()
    res["N3"]["certified"] = dict(status=status, P_sizes=sizes, sigma_sizes=sig)
    print("N = 3, the paper's assignment:", status, "| |P| along the closure", sizes, "| |Sigma|", sig)
    for name, (fr2, turns) in trit_action().items():
        st2, sz2, sg2, _ = Chair(3, fr2).closure()
        print(f"   conjugate by {name}: {st2} {sz2}; turn of each child pi'_v pi_v^-1:", {"".join(map(str, v)): t for v, t in turns.items()})
        res["N3"][name] = dict(status=st2, P_sizes=sz2, turns={"".join(map(str, v)): t for v, t in turns.items()})
    can = Chair(4, canonical(4))
    st, sz, sg, _ = can.closure(cap=5000, maxit=3)
    print("N = 4, canonical assignment:", st, "| |P|", sz, "| |Sigma|", sg, f"({time.time() - t0:.0f} s)")
    res["N4"]["canonical"] = dict(status=st, P_sizes=sz, sigma_sizes=sg)
    for name, gens in FAMILIES4.items():
        Gam, orb, opts, fam = invariant_family(gens)
        rows = []
        if len(fam) > 200:                              # too long for the default run: see 'family'
            print(f"N = 4, {name}: |group| {len(Gam)}, orbits {orb}, options {opts}, assignments {len(fam)}: run with 'family'")
            res["N4"][name] = dict(group_order=len(Gam), orbits=orb, options=opts, assignments=len(fam))
            continue
        for fr in fam:
            rows.append(proxy(4, fr))
        best = min(rows) if rows else None
        closed = [r for r in rows if r[1] == 0 and r[2] == 0]
        print(f"N = 4, {name}: |group| {len(Gam)}, orbits {orb}, options {opts}, assignments {len(fam)}; "
              f"best (|Sigma(P0)|, offset, new, |P0|) = {best}; closed at the first step: {len(closed)} ({time.time() - t0:.0f} s)")
        res["N4"][name] = dict(group_order=len(Gam), orbits=orb, options=opts, assignments=len(fam), best=best,
                               closed_first_step=len(closed), all=sorted(set(rows)))
    json.dump(res, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "results_frames.json"), "w"), indent=1)
    collect()


HERE = os.path.dirname(os.path.abspath(__file__))
V4NAME = "normal Klein group V4"
CAP = 300          # as in the paper's Theorem B: an assignment with more than 300 poses is counted as not closing


def v4_classes():
    """The family up to relabelling the axes.  V4 is normal in S4, so conjugating an invariant assignment by any
    permutation of the axes gives another one, with the same closure behaviour.  -> [(representative, class size)]."""
    _, _, _, fam = invariant_family(FAMILIES4[V4NAME])
    key = lambda fr: tuple(sorted(fr.items()))
    S4 = list(itertools.permutations(range(4)))
    seen, out = set(), []
    for fr in fam:
        if key(fr) in seen:
            continue
        orb = {key(conjugate_assignment(g, fr)) for g in S4}
        seen |= orb
        out.append((fr, len(orb)))
    return out


def family(lo, hi):
    os.makedirs(os.path.join(HERE, "work"), exist_ok=True)
    cls = v4_classes()
    with open(os.path.join(HERE, "work", "frames_V4.txt"), "a") as f:
        for n in range(lo, min(hi, len(cls))):
            r = proxy(4, cls[n][0], cap=CAP)
            f.write(f"{n} {r[0]} {r[1]} {r[2]} {r[3]} {cls[n][1]}\n")
            f.flush()


def collect():
    path = os.path.join(HERE, "work", "frames_V4.txt")
    if not os.path.exists(path):
        return
    rows = {}
    for line in open(path):
        f = line.split()
        if len(f) == 6:
            rows[int(f[0])] = tuple(int(x) for x in f[1:])
    out = os.path.join(HERE, "results_frames.json")
    res = json.load(open(out))
    hist = {}
    for r in rows.values():
        hist[r[0]] = hist.get(r[0], 0) + r[4]          # weighted by class size: counts assignments
    best = min(rows.values())[:4]
    res["N4"].setdefault(V4NAME, {}).update(
        classes_evaluated=len(rows), assignments_covered=sum(r[4] for r in rows.values()), best=best, best_index=min(rows, key=lambda n: rows[n]),
        closed_first_step=sum(1 for r in rows.values() if r[1] == 0 and r[2] == 0),
        with_offset_poses=sum(1 for r in rows.values() if r[1] > 0),
        sigma_histogram={str(k): v for k, v in sorted(hist.items())})
    json.dump(res, open(out, "w"), indent=1)
    print(f"N = 4, {V4NAME}: {len(rows)} classes = {sum(r[4] for r in rows.values())} assignments evaluated; best (|Sigma(P0)|, offset, new, |P0|) = {best}; "
          f"closed at the first step: {res['N4'][V4NAME]['closed_first_step']}; |Sigma(P0)| histogram (smallest five): "
          f"{sorted(hist.items())[:5]}")


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "family":
        family(int(sys.argv[3]), int(sys.argv[4]))
    elif len(sys.argv) > 1 and sys.argv[1] == "collect":
        collect()
    else:
        main()
