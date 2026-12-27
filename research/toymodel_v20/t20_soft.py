#!/usr/bin/env python3
"""
toymodel_v20, stages S10 and S11: a soft condition, and agreement that does not commute with the questions.

S9 (t20_forming.py): the tiling forms exactly if every link is conditioned to agree (Rule A), at the price of
selecting one outcome in ten at each event.  Two things are asked here.
  S10  A soft condition: Born's weights tilted toward agreement by a factor w.  What does forming cost, and how
       fast is it?
  S11  Links that do not commute with what is asked afterwards: can a state be formed and show Bell correlations?

S10.  Definitions.  A link whose parent is formed is tried once a step.  Born's weight for agreement is q = 1/10;
the tilted weight is  p = w q / (w q + 1 - q).  w = 1 is ordinary measurement, w = infinity is Rule A.  A try that
fails leaves a definite wrong tile, which has to be exchanged for a free one before the next try (S4: a supply).
Two costs, per link formed (Exact, from the geometric number of tries 1 / p):
      supply      log2(10) / p              free bits brought in
      selection   KL(p || q) / p            bits by which the history departs from Born's weights
  1. (Exact)
            w            1        3        10       100      infinity
            p            0.100    0.250    0.526    0.917    1
            supply       33.22    13.29    6.31     3.62     3.32
            selection    0        0.53     1.56     2.89     3.32
     Supply and selection trade against each other.  Ordinary measurement forms the tiling too, with no selection
     at all, if it is given ten free tiles for each one it keeps; Rule A needs one and selects.  The supply is never
     below 3.32 bits a link: the disorder that is removed has to be brought in as free bits in every case.
  2. (Numeric) Time.  Tree of depth 4 (4681 nodes), 20 runs: the steps until every tile is formed are 134, 51, 21, 8.3
     for w = 1, 3, 10, 100, and 4 for Rule A (one level a step).  Tries per link 9.99, 4.00, 1.90, 1.09, against 1 / p = 10, 4, 1.9, 1.09.
     The tiling forms from the top down at a speed of about p levels a step, slower by the wait for the last link.

S11.  Definitions.  n qubits on a line (the stabilizer states of t20_events.py).  A link is the question "do two
neighbours agree", Z Z.  The tiling of this toy is every link agreeing.
  3. (Exact numerics) Forming leaves one bit free.  The n - 1 links are n - 1 fixing events and commute; what is
     left free is which way the whole line points.  No sequence of agreements between neighbours fixes it.  This is
     the "global up" of the proposal: agreement is relational and leaves the frame free.
  4. (Exact numerics) That last bit can be fixed by a question that commutes with every link and is not about any
     one site: X on all sites at once.  The state is then the GHZ state of n sites: perfectly formed, pure, and the
     state with the largest violation of Mermin's inequality.  So forming and Bell correlations do go together, in
     the one bit that agreement cannot reach.
  5. (Exact numerics) A Bell test spends the formed order.  Asking one site X or Y does not commute with its links.
     On n = 12: after k sites have been asked, 11, 10, 9, 8, 5, 0, 0 links are still known for k = 0, 1, 2, 3, 6, 11, 12.  Each
     question costs one link, and only the links among the sites not yet asked survive.
  6. (Exact numerics) Forming again after the test: each of the 11 links is then an event with two equally
     likely outcomes, so with Born's weights half of them disagree: walls.  A tilt w makes a wall with probability
     1 / (1 + w); Rule A makes none.
  7. (Reading) The soft condition gives the proposal a dial with ordinary quantum theory at one end.  At that end
     the tiling still forms, by supply alone.  Bell correlations live in the one bit that local agreement leaves
     free, and using them unforms the tiling site by site; forming it again without walls takes selection or supply
     once more.  So a formed world that also shows Bell correlations has to keep re-forming, and what that costs is
     item 1.

Not done: the tilt as a rule that does not signal (a tilt that depends on the outcome can signal; this has to be
checked before the soft condition is taken further); the same on the tree of nine tiles with quantum tile types;
any geometry.

Run:  python3 t20_soft.py    (`--tests-only` for the checks only; seconds)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_events as EV     # noqa: E402

Q = 0.1


def tilted(w):
    return 1.0 if math.isinf(w) else w * Q / (w * Q + 1 - Q)


def costs(w):
    p = tilted(w)
    kl = p * math.log2(p / Q) + ((1 - p) * math.log2((1 - p) / (1 - Q)) if p < 1 else 0.0)
    return {"w": w, "p": p, "supply": math.log2(10) / p, "selection": kl / p}


def forming_time(w, depth=4, runs=20, seed=0):
    rng = np.random.default_rng(seed)
    p = tilted(w)
    times, tries = [], []
    for _ in range(runs):
        t = np.zeros(1)
        total, links = 0, 0
        for d in range(depth):
            g = rng.geometric(p, size=len(t) * 8)
            t = np.repeat(t, 8) + g
            total += int(g.sum())
            links += len(g)
        times.append(float(t.max()))
        tries.append(total / links)
    return float(np.mean(times)), float(np.mean(tries))


def known(st, mx, mz):
    r = st.r
    if ((st.X[:r] @ mz + st.Z[:r] @ mx) % 2).any():
        return False
    rows = EV._ints(st.X[:r], st.Z[:r])
    m = int.from_bytes(np.packbits(np.concatenate([mx, mz]).astype(np.uint8)).tobytes(), "big")
    return EV.gf2_rank(rows + [m]) == r


def line(n=12):
    st = EV.State(n)
    links = [EV.pauli(n, [i, i + 1]) for i in range(n - 1)]
    kinds_links = [st.measure(*m) for m in links]
    free_after_links = st.free()
    allx = (np.ones(n, dtype=np.uint8), np.zeros(n, dtype=np.uint8))
    commutes = not ((st.X[: st.r] @ allx[1] + st.Z[: st.r] @ allx[0]) % 2).any()
    kind_x = st.measure(*allx)
    free_after_x = st.free()
    left = [sum(known(st, *m) for m in links)]
    kinds_sites = []
    for k in range(n):
        kinds_sites.append(st.measure(*EV.pauli(n, [k], "X")))
        left.append(sum(known(st, *m) for m in links))
    again = [st.measure(*m) for m in links]
    return {"n": n, "kinds_links": kinds_links, "free_after_links": free_after_links, "all_x_commutes": commutes, "kind_all_x": kind_x,
            "free_after_all_x": free_after_x, "links_known": left, "kinds_sites": kinds_sites, "kinds_again": again,
            "free_at_end": st.free()}


def report():
    out = {"costs": [costs(w) for w in (1.0, 3.0, 10.0, 100.0, math.inf)]}
    out["time"] = [dict(zip(("w", "steps", "tries"), (w,) + forming_time(w))) for w in (1.0, 3.0, 10.0, 100.0)]
    out["line"] = line()
    for c in out["costs"]:
        print("costs", {k: float("%.4g" % v) for k, v in c.items()})
    for t in out["time"]:
        print("time", {k: float("%.4g" % v) for k, v in t.items()})
    ln = out["line"]
    print("line", {k: v for k, v in ln.items() if k not in ("kinds_links", "kinds_sites", "kinds_again")})
    print("kinds", set(ln["kinds_links"]), ln["kinds_sites"], set(ln["kinds_again"]))
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_supply_and_selection_trade():
    c = rep()["costs"]
    assert c[0]["selection"] == 0 and abs(c[0]["supply"] - 10 * math.log2(10)) < 1e-9
    assert abs(c[-1]["supply"] - math.log2(10)) < 1e-12 and abs(c[-1]["selection"] - math.log2(10)) < 1e-12
    assert all(a["supply"] > b["supply"] and a["selection"] < b["selection"] for a, b in zip(c, c[1:]))
    assert all(max(x["supply"], x["selection"]) >= math.log2(10) - 1e-12 for x in c)


def test_forming_time():
    for t in rep()["time"]:
        assert abs(t["tries"] * tilted(t["w"]) - 1) < 0.03, t
    s = [t["steps"] for t in rep()["time"]]
    assert s[0] > s[1] > s[2] > s[3] >= 4


def test_agreement_leaves_the_frame_free_and_ghz_fixes_it():
    ln = rep()["line"]
    assert set(ln["kinds_links"]) == {"fix"} and ln["free_after_links"] == 1
    assert ln["all_x_commutes"] and ln["kind_all_x"] == "fix" and ln["free_after_all_x"] == 0


def test_a_bell_test_spends_the_links():
    ln = rep()["line"]
    n = ln["n"]
    assert ln["links_known"][0] == n - 1
    for k in range(1, n):
        assert ln["links_known"][k] == n - 1 - k, (k, ln["links_known"])
    assert ln["links_known"][n] == 0
    assert ln["kinds_sites"][:-1] == ["replace"] * (n - 1) and ln["kinds_sites"][-1] == "known"
    assert set(ln["kinds_again"]) == {"replace"} and ln["free_at_end"] == 0


def run_tests():
    tests = [test_supply_and_selection_trade, test_forming_time, test_agreement_leaves_the_frame_free_and_ghz_fixes_it, test_a_bell_test_spends_the_links]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        r["costs"][-1]["w"] = "infinity"
        with open(os.path.join(HERE, "results_soft.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
