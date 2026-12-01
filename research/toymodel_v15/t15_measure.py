#!/usr/bin/env python3
"""toymodel_v15, S1: a dynamics that is not reversible: measurements along the trace.

v14 S7 put one Majorana mode on every tile of a Spectre patch and rotated pairs of modes in the order of the
trace; the backward circuit was exactly the inverse.  Here the rotation of a pair (a, b) of neighbouring tiles
is replaced by the measurement of its parity i g_a g_b.

If every mode is paired with one other mode (the state is stabilised by one parity per pair), measuring the
parity of (a, b) gives again such a state:

    a paired with c, b paired with d   ->   a paired with b, c paired with d      (nothing if a, b were paired)

whatever the outcome; the outcome only sets signs.  So the dynamics is a deterministic map on pairings, the
entanglement entropy of a region is half a bit per pair it cuts, and patches of thousands of tiles are exact.
(This is the mechanism of the Bell-pair automaton of Holdhusen, McAmis and Rahmani, arXiv:2609.28743, with
Majorana pairs in place of Bell pairs.)  With an odd number of tiles one extra mode outside the patch is added.

A sweep measures every pair of neighbouring tiles once, by the causal rule of v14 S7 along a curve: when the
curve arrives at a tile, its pairs with the tiles already visited are measured, earliest first.  F is the sweep
of the trace, B the sweep of the trace read backward (the same measurements in the opposite order).

    python3 t15_measure.py [--tests-only]
"""
from __future__ import annotations

import itertools
import json
import os
import random
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v14"))
import t14_collar as C  # noqa: E402
import t14_gates as G  # noqa: E402


def measure(p, a, b):
    """measure the parity of modes a, b on the pairing p (array: p[i] = partner of i), in place"""
    if p[a] == b:
        return
    c, d = p[a], p[b]
    p[a], p[b] = b, a
    p[c], p[d] = d, c


def sweep(p, seq):
    q = p.copy()
    for a, b in seq:
        measure(q, a, b)
    return q


def random_pairing(n, rng):
    idx = list(range(n))
    rng.shuffle(idx)
    p = np.empty(n, int)
    for i in range(0, n, 2):
        p[idx[i]], p[idx[i + 1]] = idx[i + 1], idx[i]
    return p


def consecutive_pairing(n):
    return np.arange(n) ^ 1


def setup(k, order=None):
    """(patch, number of modes, forward sequence, backward sequence) for the level-k patch and a curve through its tiles"""
    pt = C.patch(k)
    n = len(pt["cen"])
    nb = G.neighbours(n, pt["edges"])
    order = list(range(n)) if order is None else order
    return pt, n + (n % 2), G.gate_sequence(order, nb), G.gate_sequence(order[::-1], nb)


def orbit(p0, seq, cap=20000):
    """(transient, period, list of the states on the cycle) of the sweep started at p0"""
    seen, states, p = {}, [], p0
    while p.tobytes() not in seen and len(states) < cap:
        seen[p.tobytes()] = len(states)
        states.append(p)
        p = sweep(p, seq)
    t = seen.get(p.tobytes())
    return (t, len(states) - t, states[t:]) if t is not None else (None, None, [])


def forgetting(N, seq, sweeps, samples, rng):
    """share of the modes whose partner is the same for all of `samples` random initial pairings, after 1..sweeps sweeps; and the number of different states"""
    states = [random_pairing(N, rng) for _ in range(samples)]
    share, distinct = [], []
    for _ in range(sweeps):
        states = [sweep(s, seq) for s in states]
        share.append(float(np.all(np.array(states) == states[0], axis=0).mean()))
        distinct.append(len({s.tobytes() for s in states}))
    return share, distinct, states


def disc_entropy(pt, p, radii, centre=None):
    """bits of entanglement between the tiles within r of the centre tile and the rest: half a bit per pair cut; with the number of tile-graph edges cut"""
    n = len(pt["cen"])
    if centre is None:
        centre = int(np.argmin(np.linalg.norm(pt["cen"] - pt["cen"].mean(0), axis=1)))
    dist = np.linalg.norm(pt["cen"] - pt["cen"][centre], axis=1)
    out = []
    E = np.array(pt["edges"])
    for r in radii:
        inside = np.zeros(len(p), bool)
        inside[:n] = dist <= r
        cut = int(np.sum(inside & ~inside[p]))
        out.append({"radius": r, "tiles": int(inside.sum()), "bits": cut / 2, "edges_cut": int(np.sum(inside[E[:, 0]] != inside[E[:, 1]]))})
    return out


def all_pairings(n):
    def rec(left):
        if not left:
            yield []
            return
        a = left[0]
        for i in range(1, len(left)):
            for rest in rec(left[1:i] + left[i + 1:]):
                yield [(a, left[i])] + rest
    for pairs in rec(list(range(n))):
        p = np.empty(n, int)
        for a, b in pairs:
            p[a], p[b] = b, a
        yield p


# ---------------------------------------------------------------------------------------------
def test_measurement_keeps_a_pairing_and_is_idempotent():
    rng = random.Random(0)
    p = random_pairing(20, rng)
    for _ in range(200):
        a, b = rng.sample(range(20), 2)
        measure(p, a, b)
        assert p[a] == b and np.array_equal(p[p], np.arange(20)) and not np.any(p == np.arange(20))
        q = p.copy()
        measure(q, a, b)
        assert np.array_equal(p, q)


def test_sweeps_are_not_injective_and_not_inverse_at_level_1():
    """all 945 pairings of the 9 tiles of level 1 and the outside mode"""
    pt, N, F, B = setup(1)
    assert N == 10
    states = list(all_pairings(N))
    assert len(states) == 945
    imF = {sweep(s, F).tobytes() for s in states}
    imB = {sweep(s, B).tobytes() for s in states}
    assert len(imF) < 945 and len(imB) < 945
    back = sum(np.array_equal(sweep(sweep(s, F), B), s) for s in states)
    assert back < 945
    return len(imF), len(imB), back


def test_entropy_counts_pairs_cut():
    pt, N, F, B = setup(2)
    p = consecutive_pairing(N)
    e = disc_entropy(pt, p, [1e9])[0]
    assert e["tiles"] == 71 and e["bits"] == 0.5 and e["edges_cut"] == 0      # only the pair with the outside mode is cut


def run_tests():
    tests = [v for n, v in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = {}
    # level 1, exhaustively
    pt, N, F, B = setup(1)
    states = list(all_pairings(N))
    lvl1 = {"pairings": len(states), "images_F": [], "images_B": []}
    for name, seq in (("images_F", F), ("images_B", B)):
        cur = {s.tobytes(): s for s in states}
        for _ in range(8):
            cur = {t.tobytes(): t for t in (sweep(s, seq) for s in cur.values())}
            lvl1[name].append(len(cur))
    lvl1["B_after_F_is_identity_on"] = int(sum(np.array_equal(sweep(sweep(s, F), B), s) for s in states))
    out["1"] = lvl1
    print("level 1 (945 pairings): number of states left after 1..8 sweeps: F", lvl1["images_F"], " B", lvl1["images_B"], "; B undoes F on", lvl1["B_after_F_is_identity_on"])

    for k in (2, 3, 4):
        pt, N, F, B = setup(k)
        rng = random.Random(10 + k)
        res = {"modes": N, "measurements_per_sweep": len(F)}
        for name, seq in (("F", F), ("B", B)):
            t1, p1, cyc = orbit(consecutive_pairing(N), seq)
            t2, p2, cyc2 = orbit(random_pairing(N, rng), seq)
            share, distinct, states = forgetting(N, seq, 12, 40, rng)
            local = set(map(tuple, pt["edges"])) | {(b, a) for a, b in pt["edges"]}
            att = cyc2[0]
            radii = [60, 100, 150, 220, 320, 470][: {2: 2, 3: 4, 4: 6}[k]]
            res[name] = {"transient": [t1, t2], "period": [p1, p2], "forgotten_share_by_sweep": share, "distinct_states_of_40": distinct,
                         "attractor_share_of_pairs_between_neighbours": float(np.mean([(i, int(att[i])) in local for i in range(len(pt["cen"]))])),
                         "attractor_disc_entropy": [np.mean([[e["bits"] for e in disc_entropy(pt, s, radii)] for s in cyc2], axis=0).tolist(),
                                                    [e["edges_cut"] for e in disc_entropy(pt, att, radii)], radii],
                         "random_pairing_disc_entropy": [e["bits"] for e in disc_entropy(pt, random_pairing(N, rng), radii)]}
            print(f"level {k} {name}: transient {t1}, {t2}; period {p1}, {p2}; forgotten share after 1, 2, 4, 12 sweeps {share[0]:.3f}, {share[1]:.3f}, {share[3]:.3f}, {share[11]:.3f};"
                  f" neighbours paired in the attractor {res[name]['attractor_share_of_pairs_between_neighbours']:.3f}")
            print(f"      disc entropy in the attractor (bits) {[round(x, 1) for x in res[name]['attractor_disc_entropy'][0]]} for {res[name]['attractor_disc_entropy'][1]} edges cut;"
                  f" random pairing {res[name]['random_pairing_disc_entropy']}")
        p0 = random_pairing(N, rng)
        pf = sweep(p0, F)
        res["B_after_F_restores_share"] = float((sweep(pf, B) == p0).mean())
        res["F_twice_equals_F_share"] = float((sweep(pf, F) == pf).mean())
        print(f"      B after F restores {res['B_after_F_restores_share']:.3f} of the pairs; a second F keeps {res['F_twice_equals_F_share']:.3f}")
        out[str(k)] = res

    # controls at level 3: other orders
    pt = C.patch(3)
    n = len(pt["cen"])
    rng = random.Random(5)
    ctrl = {"sibling": [], "shuffled": []}
    for _ in range(30):
        rank = list(range(8))
        rng.shuffle(rank)
        sh = list(range(n))
        rng.shuffle(sh)
        for name, order in (("sibling", G.sibling_order(pt, rank)), ("shuffled", sh)):
            _, N, F, B = setup(3, order)
            t, per, _ = orbit(random_pairing(N, rng), F)
            share, _, _ = forgetting(N, F, 4, 12, rng)
            ctrl[name].append({"transient": t, "period": per, "forgotten_1": share[0], "forgotten_4": share[3]})
    out["controls_level_3"] = {name: {q: [float(np.percentile([c[q] for c in rows], x)) for x in (5, 50, 95)] for q in ("transient", "period", "forgotten_1", "forgotten_4")}
                               for name, rows in ctrl.items()}
    for name, v in out["controls_level_3"].items():
        print(f"controls, level 3, {name} orders (5/50/95%):", {q: [round(x, 3) for x in w] for q, w in v.items()})
    json.dump(out, open(os.path.join(HERE, "results_measure.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
