#!/usr/bin/env python3
"""
toymodel_v16 S12 (Phase 11, stage 2): causal histories of cubulated 3-spheres.

S11 found the spatial ensemble of S10 low-dimensional at every coupling, as Euclidean dynamical triangulations are; causal dynamical
triangulations cure that with a foliation.  A cubical version:

  * a history has T spatial slices K_0 .. K_{T-1} (closed cube complexes of S^3, periodic in time);
  * between slice t and t+1 lies a layer of prisms K_t x [t, t+1] (one 4-cube per cube of K_t), so every region of space has time extent;
  * on top of the prisms, a sequence of np-bubble moves turns K_t into K_{t+1}.  A move is exactly one 4-cube: the template X and its
    complement X' together are the boundary of a 4-cube, which is glued along X and leaves X' as the new surface.
The result is a cubulation of S^3 x S^1 by unit 4-cubes with a foliation of fixed spatial topology and no baby universes in time.

The 4D Regge action of unit 4-cubes: hinges are squares, deficit 2 pi - n pi/2 for n 4-cubes at a square, so -kappa sum eps = -2 pi kappa F2 +
12 pi kappa N4.  With a cosmological term it reads S = -k2 F2 + k4 N4, and on these histories it splits exactly (counting squares and 4-cubes):

    S = sum_t [ -k2 (V_t + 5 N_t) + k4 N_t ]  +  sum over moves of type m [ k4 - k2 s_m ],      s_m = 18, 13, 9, 6, 3, 1, 0  (m = 1..7)

(a prism layer over K_t adds N_t 4-cubes and E_t + F_t = V_t + 5 N_t squares: its timelike squares and its top copy of K_t; a move adds one
4-cube and the s_m squares of X' that X did not have).  With separate couplings for timelike squares (E_t, edges x I) and spacelike squares
(those in a surface: F_t and the moves' s_m), the counterpart of the asymmetry of causal dynamical triangulations (S14):
    S = sum_t [ -k2t (V_t + 2 N_t) - 3 k2s N_t + k4 N_t ]  +  sum over moves [ k4 - k2s s_m ].  A quadratic term eps (N4 - N4bar)^2 fixes the 4-volume.

Updates (each keeps every step consistent: applying step t's moves to K_t gives K_{t+1} exactly, with the same cube and vertex labels):
  1. insert / delete a move and its inverse at the start of a step (slices unchanged);
  2. shift a move across a slice: the first move of step t+1 to the end of step t (applied to K_{t+1}), or back;
  3. commute two adjacent moves of a step whose vertex sets are disjoint (no change of action).
Insertion picks (m, cube, anchor facet, labelling) as in S10, so a configuration is hit with probability |Aut_m| / (7 48 N_t), |Aut| =
48, 16, 12, 24, 12, 16, 48; deletion is deterministic.  Geometry only here (no directors).

Observables: slice volumes N_t; the dual graph of the 4D complex (4-cubes, adjacent across a common 3-cube: prisms beside each other across
squares x I, and in time through the moves); its spectral dimension from a lazy random walk and its Hausdorff dimension from distances.

Run:  python3 t16_causal.py --tests-only      consistency of every step after random updates; the 4D dual graph 8-regular
      python3 t16_causal.py --run ...           Monte Carlo (see --help)
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t16_cubical as Q  # noqa: E402

S_NEW = {1: 18, 2: 13, 3: 9, 4: 6, 5: 3, 6: 1, 7: 0}
AUT = {1: 48, 2: 16, 3: 12, 4: 24, 5: 12, 6: 16, 7: 48}


class Slice(Q.Complex):
    """a spatial slice whose cubes keep their global ids"""

    def __init__(self, cubes_with_ids, rng):
        self.rng = rng
        self.cubes, self.dir = {}, {}
        self.vstar = collections.defaultdict(set)
        self.sq = collections.defaultdict(set)
        self.edge = collections.Counter()
        self.ndef = 0
        self.ids, self.pos = [], {}
        for cid, lab in cubes_with_ids:
            self.add_id(cid, lab)

    def add_id(self, cid, labels):
        self.cubes[cid] = labels
        self.dir[cid] = 0
        for v in labels:
            self.vstar[v].add(cid)
        for face, k, s in Q.CUBE_FACES:
            self.sq[frozenset(labels[i] for i in face)].add(cid)
        for i, j, k in Q.CUBE_EDGES:
            self.edge[frozenset((labels[i], labels[j]))] += 1
        self.pos[cid] = len(self.ids)
        self.ids.append(cid)

    def apply(self, mv, inverse=False):
        """apply a move record (or its inverse): remove its 'removed' cubes, add its 'created' ones"""
        rem, cre = (mv["created"], mv["removed"]) if inverse else (mv["removed"], mv["created"])
        for cid, lab in rem:
            assert self.cubes.get(cid) == lab, "move does not apply"
            self._remove(cid)
        for cid, lab in cre:
            self.add_id(cid, lab)

    def snapshot(self):
        return sorted(self.cubes.items())


class History:
    def __init__(self, T, seed=0, start=None, regular=False, strict=False):
        self.strict = strict
        self.regular = regular or strict
        self.rng = random.Random(seed)
        self.T = T
        base = start or [(i, tuple(Q.FV[f])) for i, f in enumerate(Q.FACETS)]
        self.next_cube = 1 + max(c for c, _ in base)
        self.next_vertex = 1 + max(v for _, lab in base for v in lab)
        self.K = [Slice(base, self.rng) for _ in range(T)]
        self.steps = [[] for _ in range(T)]            # steps[t]: moves turning K_t into K_{t+1 mod T}
        self.nmoves = 0

    # ---------------------------------------------------------------------------------------------------------------- the action
    def N4(self):
        return sum(k.N for k in self.K) + self.nmoves

    k2t = None          # a separate coupling for timelike squares (None: the same as k2, the spacelike one)

    def slice_action(self, K, k2, k4):
        """the prism layer over K and K's own squares: timelike squares E = V + 2N (coupling k2t), spacelike squares F = 3N (coupling k2)"""
        kt = k2 if self.k2t is None else self.k2t
        return -kt * (K.V + 2 * K.N) - k2 * 3 * K.N + k4 * K.N

    def action(self, k2, k4, eps, N4bar):
        s = sum(self.slice_action(K, k2, k4) for K in self.K)
        s += sum(k4 - k2 * S_NEW[mv["m"]] for st in self.steps for mv in st)
        return s + eps * (self.N4() - N4bar) ** 2

    # ---------------------------------------------------------------------------------------------------------------- updates
    def propose_move_on(self, K):
        """a random np-bubble move on slice K, as a record (not applied); None if no match"""
        m = self.rng.randrange(1, 8)
        cid = K.ids[self.rng.randrange(len(K.ids))]
        info = Q.INFO[m]
        f0 = info["C"][self.rng.randrange(m)]
        g = Q.SYMS[self.rng.randrange(48)]
        r = K.match(m, cid, f0, g)
        if r is None:
            return None
        phi, assign = r
        phi2 = dict(phi)
        for v in info["new_v"]:
            phi2[v] = self.next_vertex
            self.next_vertex += 1
        removed = [(c, K.cubes[c]) for c in sorted(assign.values())]
        created = []
        for f in info["comp"]:
            created.append((self.next_cube, tuple(phi2[Q.FV[f][l]] for l in range(8))))
            self.next_cube += 1
        verts = {v for _, lab in removed + created for v in lab}
        return dict(m=m, removed=removed, created=created, verts=verts)

    @staticmethod
    def slice_regular_at(K, cids):
        """no cube among cids shares two squares with one neighbour (or a square with itself)"""
        for c in cids:
            lab = K.cubes[c]
            seen = set()
            for face, k, s_ in Q.CUBE_FACES:
                cs = K.sq[frozenset(lab[i] for i in face)]
                other = next(iter(cs - {c}), c)
                if other == c or other in seen:
                    return False
                seen.add(other)
        return True

    @staticmethod
    def shares_ok(earlier, later):
        """two 4-cubes of a step: the later consumes at most one cube the earlier created"""
        made = {c for c, _ in earlier["created"]}
        return sum(1 for c, _ in later["removed"] if c in made) <= 1

    def step_ok_append(self, st, mv):
        return all(self.shares_ok(x, mv) for x in st)

    def step_ok_prepend(self, st, mv):
        return all(self.shares_ok(mv, x) for x in st)

    @staticmethod
    def is_inverse(a, b):
        return a["removed"] == b["created"] and a["created"] == b["removed"]

    def degenerate_adjacent(self, st, i):
        """the moves at positions i and i+1 of a step are a move and its inverse: two 4-cubes on the same 16 vertices"""
        return 0 <= i < len(st) - 1 and self.is_inverse(st[i], st[i + 1])

    def straddle_insert(self, k2, k4, eps, N4bar):
        """regular mode: a move at the end of step t and its inverse at the start of step t+1, the slice t+1 between them changed"""
        t = self.rng.randrange(self.T)
        u = (t + 1) % self.T
        K = self.K[u]
        mv = self.propose_move_on(K)
        if mv is None:
            return False
        if self.steps[t] and self.is_inverse(self.steps[t][-1], mv):
            return False
        inv = self.inverse(mv)
        if self.steps[u] and self.is_inverse(inv, self.steps[u][0]):
            return False
        m = mv["m"]
        NK = K.N
        before = self.slice_action(K, k2, k4)
        N4 = self.N4()
        K.apply(mv)
        if self.strict and not (self.slice_regular_at(K, [c for c, _ in mv["created"]]) and self.step_ok_append(self.steps[t], mv)
                                and self.step_ok_prepend(self.steps[u], inv)):
            K.apply(mv, inverse=True)
            return False
        after = self.slice_action(K, k2, k4)
        dN = K.N - NK + 2
        dS = after - before + (k4 - k2 * S_NEW[m]) + (k4 - k2 * S_NEW[8 - m]) + eps * ((N4 + dN - N4bar) ** 2 - (N4 - N4bar) ** 2)
        logA = math.log(7 * 48 * NK / AUT[m]) - dS
        if logA >= 0 or self.rng.random() < math.exp(logA):
            self.steps[t].append(mv)
            self.steps[u].insert(0, inv)
            self.nmoves += 2
            return True
        K.apply(mv, inverse=True)
        return False

    def straddle_delete(self, k2, k4, eps, N4bar):
        t = self.rng.randrange(self.T)
        u = (t + 1) % self.T
        if not self.steps[t] or not self.steps[u]:
            return False
        a, b = self.steps[t][-1], self.steps[u][0]
        if not self.is_inverse(a, b) or (t == u):
            return False
        K = self.K[u]
        m = a["m"]
        before = self.slice_action(K, k2, k4)
        N4 = self.N4()
        NK1 = K.N
        K.apply(a, inverse=True)
        if self.strict and not self.slice_regular_at(K, [c for c, _ in a["removed"]]):
            K.apply(a)
            return False
        NK = K.N
        after = self.slice_action(K, k2, k4)
        dN = NK - NK1 - 2
        # the remaining neighbours across the slice must not become a degenerate pair... they are in different steps, so they cannot
        dS = after - before - (k4 - k2 * S_NEW[m]) - (k4 - k2 * S_NEW[8 - m]) + eps * ((N4 + dN - N4bar) ** 2 - (N4 - N4bar) ** 2)
        logA = -math.log(7 * 48 * NK / AUT[m]) - dS
        if logA >= 0 or self.rng.random() < math.exp(logA):
            self.steps[t].pop()
            self.steps[u].pop(0)
            self.nmoves -= 2
            return True
        K.apply(a)
        return False

    @staticmethod
    def inverse(mv):
        return dict(m=8 - mv["m"], removed=mv["created"], created=mv["removed"], verts=mv["verts"])

    def insert_pair(self, k2, k4, eps, N4bar):
        t = self.rng.randrange(self.T)
        K = self.K[t]
        mv = self.propose_move_on(K)
        if mv is None:
            return False
        m = mv["m"]
        N4 = self.N4()
        dS = (k4 - k2 * S_NEW[m]) + (k4 - k2 * S_NEW[8 - m]) + eps * ((N4 + 2 - N4bar) ** 2 - (N4 - N4bar) ** 2)
        logA = math.log(7 * 48 * K.N / AUT[m]) - dS
        if logA >= 0 or self.rng.random() < math.exp(logA):
            self.steps[t][0:0] = [mv, self.inverse(mv)]
            self.nmoves += 2
            return True
        return False

    def delete_pair(self, k2, k4, eps, N4bar):
        t = self.rng.randrange(self.T)
        st = self.steps[t]
        if len(st) < 2:
            return False
        a, b = st[0], st[1]
        if not (a["removed"] == b["created"] and a["created"] == b["removed"]):
            return False
        m = a["m"]
        K = self.K[t]
        N4 = self.N4()
        dS = -(k4 - k2 * S_NEW[m]) - (k4 - k2 * S_NEW[8 - m]) + eps * ((N4 - 2 - N4bar) ** 2 - (N4 - N4bar) ** 2)
        logA = -math.log(7 * 48 * K.N / AUT[m]) - dS
        if logA >= 0 or self.rng.random() < math.exp(logA):
            del st[0:2]
            self.nmoves -= 2
            return True
        return False

    def shift(self, k2, k4, eps, N4bar, forward):
        """forward: the first move of step t+1 goes to the end of step t, and is applied to K_{t+1}; backward: the reverse"""
        t = self.rng.randrange(self.T)
        u = (t + 1) % self.T
        K = self.K[u]
        if forward:
            if not self.steps[u]:
                return False
            mv = self.steps[u][0]
        else:
            if not self.steps[t]:
                return False
            mv = self.steps[t][-1]
        if self.regular:
            if forward and self.steps[t] and self.is_inverse(self.steps[t][-1], mv):
                return False
            if not forward and self.steps[u] and self.is_inverse(mv, self.steps[u][0]):
                return False
        N0, V0 = K.N, K.V
        before = self.slice_action(K, k2, k4)
        N4 = self.N4()
        K.apply(mv, inverse=not forward)
        if self.strict:
            new = [c for c, _ in (mv["created"] if forward else mv["removed"])]
            ok = self.slice_regular_at(K, new) and (self.step_ok_append(self.steps[t], mv) if forward else
                                                     self.step_ok_prepend(self.steps[u], mv))
            if not ok:
                K.apply(mv, inverse=forward)
                return False
        after = self.slice_action(K, k2, k4)
        dN = K.N - N0
        dS = after - before + eps * ((N4 + dN - N4bar) ** 2 - (N4 - N4bar) ** 2)
        if dS <= 0 or self.rng.random() < math.exp(-dS):
            if forward:
                self.steps[u].pop(0)
                self.steps[t].append(mv)
            else:
                self.steps[t].pop()
                self.steps[u].insert(0, mv)
            return True
        K.apply(mv, inverse=forward)
        return False

    def commute(self):
        t = self.rng.randrange(self.T)
        st = self.steps[t]
        if len(st) < 2:
            return False
        i = self.rng.randrange(len(st) - 1)
        if st[i]["verts"] & st[i + 1]["verts"]:
            return False
        st[i], st[i + 1] = st[i + 1], st[i]
        if self.regular and (self.degenerate_adjacent(st, i - 1) or self.degenerate_adjacent(st, i + 1)):
            st[i], st[i + 1] = st[i + 1], st[i]
            return False
        return True

    def sweep_step(self, k2, k4, eps, N4bar):
        r = self.rng.random()
        if r < 0.25:
            return "ins", (self.straddle_insert if self.regular else self.insert_pair)(k2, k4, eps, N4bar)
        if r < 0.5:
            return "del", (self.straddle_delete if self.regular else self.delete_pair)(k2, k4, eps, N4bar)
        if r < 0.65:
            return "fwd", self.shift(k2, k4, eps, N4bar, True)
        if r < 0.8:
            return "bwd", self.shift(k2, k4, eps, N4bar, False)
        return "com", self.commute()

    # ---------------------------------------------------------------------------------------------------------------- checks
    def check(self):
        """every step applied to K_t gives K_{t+1}; every slice a closed 3-manifold"""
        for t in range(self.T):
            K = self.K[t]
            K.ndef = K.total_ndef()                       # geometry only: directors are not tracked here
            K.check()
            cur = dict(K.cubes)
            for mv in self.steps[t]:
                for c, lab in mv["removed"]:
                    assert cur.get(c) == lab, ("step inconsistent", t)
                    del cur[c]
                for c, lab in mv["created"]:
                    assert c not in cur
                    cur[c] = lab
            assert cur == self.K[(t + 1) % self.T].cubes, ("step does not reach the next slice", t)
        assert self.nmoves == sum(len(s) for s in self.steps)
        if self.regular:
            assert not any(self.degenerate_adjacent(st, i) for st in self.steps for i in range(len(st) - 1)), "degenerate pair"
        if self.strict:
            for K in self.K:
                assert self.slice_regular_at(K, list(K.cubes)), "slice not regular"
            for st in self.steps:
                for i in range(len(st)):
                    for j in range(i + 1, len(st)):
                        assert self.shares_ok(st[i], st[j]), "two 4-cubes of a step share more than one 3-cube"
        return True

    # ---------------------------------------------------------------------------------------------------------------- the 4D dual graph
    def dual4(self):
        """nodes: ('p', t, c) prisms and ('b', t, j) moves; edges across common 3-cubes (spatial: prisms over cubes sharing a square;
        temporal: through each cube's producer and consumer).  Returns adjacency lists (with multiplicity)."""
        adj = collections.defaultdict(list)

        def link(a, b):
            adj[a].append(b)
            adj[b].append(a)
        for t, K in enumerate(self.K):
            for sqk, cs in K.sq.items():
                a, b = tuple(cs)
                link(("p", t, a), ("p", t, b))
        for t in range(self.T):
            owner = {c: ("p", t, c) for c in self.K[t].cubes}       # the cell whose top facet is the cube
            for j, mv in enumerate(self.steps[t]):
                node = ("b", t, j)
                for c, lab in mv["removed"]:
                    link(node, owner.pop(c))
                for c, lab in mv["created"]:
                    owner[c] = node
            u = (t + 1) % self.T
            for c in self.K[u].cubes:
                link(owner[c], ("p", u, c))
        return adj

    def spectral(self, adj, nsrc, smax):
        nodes = list(adj)
        idx = {n: i for i, n in enumerate(nodes)}
        nb = [[idx[x] for x in adj[n]] for n in nodes]
        P = collections.defaultdict(float)
        for _ in range(nsrc):
            src = self.rng.randrange(len(nodes))
            p = {src: 1.0}
            for s in range(1, smax + 1):
                q = collections.defaultdict(float)
                for x, w in p.items():
                    q[x] += 0.5 * w
                    d = len(nb[x])
                    for y in nb[x]:
                        q[y] += 0.5 * w / d
                p = q
                P[s] += p.get(src, 0.0) / nsrc
        return dict(P)

    def distances(self, adj, nsrc):
        nodes = list(adj)
        tot = 0.0
        for _ in range(nsrc):
            src = nodes[self.rng.randrange(len(nodes))]
            dist = {src: 0}
            q = collections.deque([src])
            while q:
                x = q.popleft()
                for y in adj[x]:
                    if y not in dist:
                        dist[y] = dist[x] + 1
                        q.append(y)
            tot += sum(dist.values()) / len(dist)
        return tot / nsrc


def run_tests():
    t0 = time.time()
    H = History(4, seed=1)
    stats = collections.Counter()
    for it in range(20000):
        kind, acc = H.sweep_step(k2=0.0, k4=-1.0, eps=0.0005, N4bar=400)
        stats[(kind, acc)] += 1
        if it % 2000 == 0:
            H.check()
    H.check()
    adj = H.dual4()
    degs = collections.Counter(len(v) for v in adj.values())
    assert set(degs) == {8}, degs
    print("history of T = 4 slices after 20000 updates: slices N_t = %s, %d moves, N4 = %d; accepted %s; every step consistent, every slice a "
          "closed 3-manifold; the 4D dual graph is 8-regular (%d 4-cubes) (%.1f s)" % (
              [k.N for k in H.K], H.nmoves, H.N4(), {k: stats[(k, True)] for k in ("ins", "del", "fwd", "bwd", "com")}, len(adj), time.time() - t0))
    Hr = History(4, seed=3, regular=True)
    stats = collections.Counter()
    for it in range(20000):
        kind, acc = Hr.sweep_step(k2=0.0, k4=-1.0, eps=0.0005, N4bar=400)
        stats[(kind, acc)] += 1
        if it % 2000 == 0:
            Hr.check()
    Hr.check()
    adj = Hr.dual4()
    assert set(collections.Counter(len(v) for v in adj.values())) == {8}
    print("regular mode (no move followed by its inverse in a step): slices %s, %d moves, N4 = %d; accepted %s; consistent, no degenerate "
          "pair, 4D dual graph 8-regular" % ([k.N for k in Hr.K], Hr.nmoves, Hr.N4(), {k: stats[(k, True)] for k in ("ins", "del", "fwd", "bwd", "com")}))
    Hs = History(4, seed=4, strict=True)
    stats = collections.Counter()
    for it in range(20000):
        kind, acc = Hs.sweep_step(k2=0.0, k4=-1.0, eps=0.0005, N4bar=400)
        stats[(kind, acc)] += 1
        if it % 2000 == 0:
            Hs.check()
    Hs.check()
    assert set(collections.Counter(len(v) for v in Hs.dual4().values())) == {8}
    print("strict mode (regular slices; two 4-cubes of a step share at most one 3-cube): slices %s, %d moves, N4 = %d; accepted %s; all "
          "conditions hold" % ([k.N for k in Hs.K], Hs.nmoves, Hs.N4(), {k: stats[(k, True)] for k in ("ins", "del", "fwd", "bwd", "com")}))
    # the action is additive: recompute after random updates against the sum of the dS of accepted updates is implicit in Metropolis; check the
    # formula for one product history by direct counting of squares and 4-cubes
    Ht = History(2, seed=9)
    K = Ht.K[0]
    assert Ht.slice_action(K, 0.7, 1.3) == -0.7 * (K.V + 5 * K.N) + 1.3 * K.N
    Ht.k2t = -2.0
    assert Ht.slice_action(K, 0.7, 1.3) == 2.0 * (K.V + 2 * K.N) - 0.7 * 3 * K.N + 1.3 * K.N
    H2 = History(3, seed=2)
    F2 = sum(k.E + 3 * k.N for k in H2.K)
    assert F2 == sum(k.V + 5 * k.N for k in H2.K)
    print("all tests passed")


def run(a):
    H = History(a.T, seed=a.seed, regular=a.regular, strict=a.strict)
    H.k2t = a.k2t
    out = []
    t0 = time.time()
    k4 = a.k4 if a.k4 is not None else 2.0          # tuned during thermalization
    tune_sum = tune_n = 0
    stats = collections.Counter()
    sweep = a.N4
    for it in range((a.therm + a.meas) * sweep):
        kind, acc = H.sweep_step(a.k2, k4, a.eps, a.N4)
        stats[(kind, acc)] += 1
        if it < a.therm * sweep and not a.fixed_k4:
            tune_sum += H.N4()
            tune_n += 1
            if tune_n == 10 * sweep:
                k4 += 0.5 * 2 * a.eps * (tune_sum / tune_n - a.N4)
                tune_sum = tune_n = 0
        elif (it - a.therm * sweep) % (sweep * a.every) == 0:
            adj = H.dual4()
            P = H.spectral(adj, a.nsrc, a.smax)
            # crumpling diagnostics: the largest vertex star in any slice; the spectral dimension of the largest slice alone
            big = max(H.K, key=lambda k: k.N)
            sadj = {c: [] for c in big.cubes}
            for sqk, cs in big.sq.items():
                x, y = tuple(cs)
                sadj[x].append(y)
                sadj[y].append(x)
            Ps = H.spectral(sadj, a.nsrc, min(a.smax, 30)) if big.N > 50 else {}
            out.append(dict(N4=H.N4(), slices=[k.N for k in H.K], V=[k.V for k in H.K], moves=H.nmoves, dist=H.distances(adj, a.nsrc), P=P,
                            maxvstar=max(len(v) for k in H.K for v in k.vstar.values()), slice_P=Ps, slice_N=big.N))
    H.check()
    return dict(args=vars(a), k4=k4, seconds=round(time.time() - t0, 1), accepted={f"{k}_{acc}": n for (k, acc), n in stats.items()}, samples=out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests-only", action="store_true")
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--T", type=int, default=8)
    ap.add_argument("--N4", type=int, default=2000)
    ap.add_argument("--k2", type=float, default=0.5)
    ap.add_argument("--k4", type=float, default=None)
    ap.add_argument("--eps", type=float, default=0.002)
    ap.add_argument("--therm", type=int, default=200)
    ap.add_argument("--meas", type=int, default=200)
    ap.add_argument("--every", type=int, default=20)
    ap.add_argument("--nsrc", type=int, default=10)
    ap.add_argument("--smax", type=int, default=60)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="")
    ap.add_argument("--regular", action="store_true")
    ap.add_argument("--strict", action="store_true")
    ap.add_argument("--fixed-k4", action="store_true", help="keep --k4 fixed (no tuning)")
    ap.add_argument("--k2t", type=float, default=None, help="coupling of timelike squares (default: k2, the spacelike one)")
    a = ap.parse_args()
    if a.tests_only or not a.run:
        run_tests()
        return
    res = run(a)
    s = res["samples"]
    import statistics as st
    sl = [st.mean(x["slices"][t] for x in s) for t in range(a.T)]
    ds = {}
    for lo, hi in ((5, 15), (10, 30), (20, 60)):
        if hi <= a.smax:
            P_lo = st.mean(x["P"][lo] for x in s)
            P_hi = st.mean(x["P"][hi] for x in s)
            ds[(lo, hi)] = round(-2 * math.log(P_hi / P_lo) / math.log(hi / lo), 2)
    print("k2s %.2f k2t %s k4 %.3f T %d: N4 %.0f, moves %.0f, slice volumes %s, mean dist %.2f, d_s %s, %.0f s" % (
        a.k2, a.k2t, res["k4"], a.T, st.mean(x["N4"] for x in s), st.mean(x["moves"] for x in s), [round(v) for v in sl],
        st.mean(x["dist"] for x in s), ds, res["seconds"]))
    if a.out:
        json.dump(res, open(a.out, "w"))


if __name__ == "__main__":
    main()
