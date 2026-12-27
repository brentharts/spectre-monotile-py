#!/usr/bin/env python3
"""
toymodel_v20, stage S9: forming the tiling from disorder.  Two rules of events, and what each costs.

S5 (t20_tiling.py): a perfect Spectre tiling has almost no free bits, so it is the end of the proposal and not its
beginning.  Here the tiling is formed: start from tile types with no rule and let events impose the rule.

Definitions.  The hierarchy as a tree of depth D: every node has 8 slots, and a node of type P asks that the child
in slot s be of type SUB[P][s] (the table of the nine tiles).  Gamma has one empty slot, so there is a tenth type,
"no tile", which Gamma asks for there and which asks for no tile below it.  A link (node, slot) is satisfied if the
child has the type asked for.  A tiling is a state with every link satisfied; it is fixed by the type of the root.
Disorder is every node of any of the 10 types: log2 10 = 3.32 bits a node.  Two rules of events.

  Rule A (agreement as a condition on the initial state).  The types are free (nothing fixed).  An event is a link
      that agrees: it conditions the initial state on that link being satisfied.  The events commute.
  Rule B (agreement by change).  The types are definite and random.  An event takes a node at random and, with
      probability u, the node takes the type that most of its children agree with ("listens"), else one child at
      random takes the type the node asks for ("tells").  An event is "agree" if it changes a type and breaks no
      satisfied link, "replace" if it breaks one, "known" if nothing changes.

Results
  1. (Exact) Rule A.  Each event removes exactly log2 10 = 3.32 bits from the initial state, in any order, and no
     event replaces.  On a tree of depth 3 (585 nodes), links imposed in random order: 1943.33 bits at the start,
     1617.78 after 98 events, 1295.55 after 195, and 3.32 after all 584: the tiling, up to the type of its root.
     The price: an agreeing link is one outcome of 10.  As a measurement with Born's weights the other 9 would
     occur; Rule A is a condition, not a measurement.  The history has weight 10^-584 among histories of
     measurements.  It is the proposal in its plainest form (each interaction lowers the entropy of the initial
     state), and it is classical: the events commute, so there are no Bell correlations (S3).
  2. (Numeric) Rule B, depth 4 (4681 nodes), 5 runs each, stopped at 400 events a node:
            u                               0        0.1      0.3
            runs that reach the tiling      5        5        1
            events per node                 12.6     25.3     365
            share agree                     0.089    0.052    0.009
            share replace                   0.010    0.013    0.007
            share known                     0.901    0.935    0.983
            root keeps its first type       5 of 5   2 of 5   0 of 5
     Telling alone (u = 0) forms the tiling from the top, coarse structure first and the finest tiles last, in 12.6
     events a node, nine tenths of them finding the link already satisfied.  Listening slows it and then stops it:
     children outvote a parent that its own parent then corrects, and at u = 0.3 four runs of five have not
     formed after 400 events a node.
  3. (Exact) Rule B erases.  It maps 10^n states onto at most 10.  The 3.32 (n - 1) bits it removes are not in the
     final state; they are in the record of what was overwritten, or they are heat.  Rule B is not reversible, and
     if its record is counted as part of the state nothing has been lowered.
  4. (Reading) Forming the tiling is possible in two ways and each has a price that the proposal has to own.  As a
     condition (Rule A) it is exact, order-free and lowers the entropy of the initial state by 3.32 bits an event;
     but it selects one outcome in 10 at each event, so "the big bang state is searched for a lower entropy state"
     is a selection among histories, not a dynamics with Born's rule.  As a change (Rule B) it is a dynamics, and
     it throws away 3.32 bits an event.  With Rule B the tiling forms from the top level down, and agreement that
     starts from below does not converge.  Neither rule has the non-commuting events that Bell needs.

Not done: a quantum rule (links that do not commute); weights other than all-or-nothing for Rule A (a soft
condition, which would be a tilted Born rule); the geometry of the patch (the tree stands for it); the hat.

Run:  python3 t20_forming.py    (`--tests-only` for the checks only; about 30 seconds)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
from spectre_patch import SUBSTITUTIONS, TILE_NAMES     # noqa: E402

NT = 10                                                           # the nine tiles and "no tile" (9)
ASK = np.array([[TILE_NAMES.index(c) if c is not None else 9 for c in SUBSTITUTIONS[t]] for t in TILE_NAMES] + [[9] * 8])    # ASK[P, s]


def tree(depth):
    """Nodes in breadth-first order; node v has children 8 v + 1 .. 8 v + 8."""
    n = sum(8 ** d for d in range(depth + 1))
    inner = sum(8 ** d for d in range(depth))
    return n, inner


# ---------------------------------------------------------------- Rule A: counting
def count_states(depth, links):
    """log2 of the number of type assignments that satisfy the given links (a set of child nodes)."""
    n, inner = tree(depth)
    lw = np.zeros((n, NT))                                        # lw[v, t]: log2 of the assignments of v's subtree, v of type t
    for v in range(inner - 1, -1, -1):
        w = np.zeros(NT)
        for s in range(8):
            c = 8 * v + 1 + s
            tot = float(np.logaddexp2.reduce(lw[c]))
            w = w + (lw[c][ASK[:, s]] if c in links else tot)
        lw[v] = w
    return float(np.logaddexp2.reduce(lw[0]))


def rule_a(depth=3, seed=0):
    rng = np.random.default_rng(seed)
    n, _ = tree(depth)
    order = rng.permutation(np.arange(1, n))
    links, bits = set(), [count_states(depth, set())]
    for i, c in enumerate(order):
        links.add(int(c))
        if i % 97 == 0 or i == len(order) - 1:
            bits.append((i + 1, count_states(depth, links)))
    return n, bits


# ---------------------------------------------------------------- Rule B: dynamics
def rule_b(u, depth=4, seed=0, cap=400):
    rng = np.random.default_rng(seed)
    n, inner = tree(depth)
    typ = rng.integers(NT, size=n)
    root0 = int(typ[0])

    def sat(v, s):
        return typ[8 * v + 1 + s] == ASK[typ[v], s]

    bad = sum(not sat(v, s) for v in range(inner) for s in range(8))
    kinds = {"agree": 0, "replace": 0, "known": 0}
    events = 0
    while bad and events < cap * n:
        events += 1
        v = int(rng.integers(inner))
        if rng.random() < u:                                      # listen: the type most children agree with
            kids = typ[8 * v + 1: 8 * v + 9]
            score = (ASK == kids[None, :]).sum(axis=1)
            best = np.flatnonzero(score == score.max())
            new = int(typ[v]) if typ[v] in best else int(rng.choice(best))
            target = v
        else:                                                     # tell: one child takes the type asked for
            s = int(rng.integers(8))
            target = 8 * v + 1 + s
            new = int(ASK[typ[v], s])
        if new == typ[target]:
            kinds["known"] += 1
            continue
        links = [(target, s) for s in range(8)] if target < inner else []
        if target > 0:
            links.append(((target - 1) // 8, (target - 1) % 8))
        before = [sat(a, b) for a, b in links]
        typ[target] = new
        after = [sat(a, b) for a, b in links]
        bad += sum(before) - sum(after)
        kinds["replace" if any(b and not a for b, a in zip(before, after)) else "agree"] += 1
    tot = sum(kinds.values())
    return {"u": u, "events_per_node": events / n, "perfect": bad == 0, "root_kept": int(typ[0]) == root0,
            **{k: v / tot for k, v in kinds.items()}}


def report():
    out = {}
    n, bits = rule_a()
    out["rule_a"] = {"nodes": n, "bits": bits}
    print("rule A: nodes", n, "bits", bits[0], bits[1:4], bits[-1], flush=True)
    out["rule_b"] = []
    for u in (0.0, 0.1, 0.3):
        rows = [rule_b(u, seed=s) for s in range(5)]
        agg = {"u": u, "perfect": float(np.mean([r["perfect"] for r in rows])), "root_kept": float(np.mean([r["root_kept"] for r in rows]))}
        for k in ("events_per_node", "agree", "replace", "known"):
            agg[k] = float(np.mean([r[k] for r in rows]))
        out["rule_b"].append(agg)
        print("rule B", {k: (float("%.3g" % v) if isinstance(v, float) else v) for k, v in agg.items()}, flush=True)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_rule_a_removes_log2_10_bits_an_event():
    a = rep()["rule_a"]
    n = a["nodes"]
    assert abs(a["bits"][0] - n * math.log2(NT)) < 1e-6
    for i, b in a["bits"][1:]:
        assert abs(b - (n - i) * math.log2(NT)) < 1e-6, (i, b)
    assert abs(a["bits"][-1][1] - math.log2(NT)) < 1e-6


def test_rule_b_forms_the_tiling_and_telling_keeps_the_root():
    b = {x["u"]: x for x in rep()["rule_b"]}
    assert b[0.0]["perfect"] == 1.0 and b[0.0]["root_kept"] == 1.0
    assert b[0.0]["events_per_node"] < b[0.1]["events_per_node"] < b[0.3]["events_per_node"]
    assert b[0.0]["replace"] < b[0.0]["agree"]


def run_tests():
    tests = [test_rule_a_removes_log2_10_bits_an_event, test_rule_b_forms_the_tiling_and_telling_keeps_the_root]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_forming.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
