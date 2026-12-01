#!/usr/bin/env python3
"""toymodel_v15, S10: how hard is the trace to compute, forward and backward?

Every tile of the level-k patch has an address: the index of the child chosen at each level of the hierarchy,
from the top, and one last digit that tells the two tiles of the Mystic apart.  The forward word gives, at each
tile, the pose of the next tile of the trace seen from it (v14 S5); the backward word the pose of the previous
tile.  Question: how large is the smallest automaton that reads the address of a tile and writes its step?

Measured as the number of Myhill-Nerode classes per digit of the address: two beginnings of an address are in
one class when every continuation gives the same output for both.  The automaton here is layered (one set of
states per digit); if the number of classes per layer stops growing, one finite automaton serves every level.
Addresses that are no tile get the output "none", and the last tile (first, for the backward word) "end":
Definitions.  Both orders of reading are counted: from the top of the hierarchy, and from the bottom.

Outputs: the full step (rotation and displacement; the displacement of a step out of a supertile of height h
grows with h, so this alphabet is not finite), and the rotation alone (7 values).

    python3 t15_address.py [--tests-only]
"""
from __future__ import annotations

import json
import os
import random
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v14"))
import t14_collar as C  # noqa: E402
import t14_gates as G  # noqa: E402
import t14_trace as T  # noqa: E402


def addresses(k, rank=None):
    """(order of the tiles, their addresses) for the order of the construction, or for the order of the children given by rank"""
    pt = C.patch(k)
    n = len(pt["cen"])
    rank = list(range(8)) if rank is None else rank
    order = G.sibling_order(pt, rank)
    out, prev = [], None
    for i in order:
        t = tuple(rank[int(x)] for x in pt["digits"][i])
        out.append(t + ((1,) if t == prev else (0,)))
        prev = t
    return pt, order, out


def words(pt, order):
    """forward and backward step at each position of the curve: {position: (rotation, dx, dy)}"""
    tr = [(pt["label"][i], pt["M"][i]) for i in order]
    n = len(tr)
    F = [s[2:] for s in T.steps(tr)]
    Bk = [s[2:] for s in T.backward(tr)]
    return {i: F[i] for i in range(n - 1)}, {n - 1 - j: Bk[j] for j in range(n - 1)}


def classes(addr, out, bottom_up=False):
    """number of Myhill-Nerode classes at each digit, for the function address -> output (addresses not listed: "none")"""
    L = len(addr[0])
    table = {(a[::-1] if bottom_up else a): out.get(i, "end") for i, a in enumerate(addr)}
    memo = {}

    def ident(items, depth):
        if depth == L:
            return ("leaf", items[0][1])
        groups = {}
        for suf, o in items:
            groups.setdefault(suf[0], []).append((suf[1:], o))
        sig = (depth, tuple(sorted((d, ident(g, depth + 1)) for d, g in groups.items())))
        if sig not in memo:
            memo[sig] = len(memo)
        return ("node", memo[sig])
    ident(list(table.items()), 0)
    per = [0] * L
    for depth, _ in memo:
        per[depth] += 1
    return per


def report(k, rank=None):
    pt, order, addr = addresses(k, rank)
    fwd, bwd = words(pt, order)
    out = {}
    for name, cut in (("step", lambda s: s), ("rotation", lambda s: s[:1])):
        f = {i: cut(s) for i, s in fwd.items()}
        b = {i: cut(s) for i, s in bwd.items()}
        for bu in (False, True):
            out[f"{name}, {'bottom-up' if bu else 'top-down'}"] = {"forward": classes(addr, f, bu), "backward": classes(addr, b, bu)}
    return out


# ---------------------------------------------------------------------------------------------
def test_classes_on_known_functions():
    addr = [(a, b, c) for a in range(2) for b in range(2) for c in range(2)]
    assert classes(addr, {i: 0 for i in range(8)}) == [1, 1, 1]                                 # a constant
    assert classes(addr, {i: sum(a) % 2 for i, a in enumerate(addr)}) == [1, 2, 2]              # parity: two states
    assert classes(addr, {i: a[0] for i, a in enumerate(addr)}) == [1, 2, 2]                    # the first digit, read first: remembered
    assert classes(addr, {i: a[0] for i, a in enumerate(addr)}, bottom_up=True) == [1, 1, 1]    # read last: nothing to remember


def test_addresses_are_distinct_and_in_order():
    pt, order, addr = addresses(3)
    assert len(set(addr)) == len(addr) == 559 and order == list(range(559)) and addr == sorted(addr)


def test_words_agree_with_the_trace():
    pt, order, addr = addresses(3)
    fwd, bwd = words(pt, order)
    tr = T.trace(3)
    assert [fwd[i] for i in range(558)] == [s[2:] for s in T.steps(tr)]
    assert len(set(fwd.values()) & set(bwd.values())) == 0                                      # v14 S5: no step is the inverse of a step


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
    out = {"levels": {}}
    for k in (2, 3, 4, 5):
        r = report(k)
        out["levels"][str(k)] = r
        for name, v in r.items():
            print(f"level {k}, {name}: forward {sum(v['forward'])} {v['forward']}; backward {sum(v['backward'])} {v['backward']}")
    rng = random.Random(8)
    rows = []
    for _ in range(40):
        rank = list(range(8))
        rng.shuffle(rank)
        r = report(4, rank)
        rows.append({"rank": rank, "top_down": [r["rotation, top-down"]["forward"][3], r["rotation, top-down"]["backward"][3]],
                     "bottom_up": [r["rotation, bottom-up"]["forward"][4], r["rotation, bottom-up"]["backward"][4]],
                     "total_top_down": [sum(r["rotation, top-down"]["forward"]), sum(r["rotation, top-down"]["backward"])]})
    d = np.array([x["total_top_down"] for x in rows])
    out["orders_level_4"] = {"orders": len(rows), "forward_total_5_50_95": [float(np.percentile(d[:, 0], q)) for q in (5, 50, 95)],
                             "backward_total_5_50_95": [float(np.percentile(d[:, 1], q)) for q in (5, 50, 95)],
                             "forward_smaller": int((d[:, 0] < d[:, 1]).sum()), "equal": int((d[:, 0] == d[:, 1]).sum()), "backward_smaller": int((d[:, 0] > d[:, 1]).sum()),
                             "rows": rows}
    o = out["orders_level_4"]
    print(f"40 other orders of the children, level 4, rotation, top-down, total classes: forward {o['forward_total_5_50_95']}, backward {o['backward_total_5_50_95']};"
          f" forward smaller in {o['forward_smaller']}, equal in {o['equal']}, backward smaller in {o['backward_smaller']}")
    json.dump(out, open(os.path.join(HERE, "results_address.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
