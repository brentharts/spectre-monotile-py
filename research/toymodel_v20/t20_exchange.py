#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (ninth test): a dynamics in which nothing happens without a free bit.

t20_rate.py found a universal rate (the rate of whole events) with no law; t20_supply.py found a field with a
Laplace law (the availability of free bits) that slows only the events that fix.  Here the two are made one:
every change of a site is an exchange with a free bit.  Then the rate of everything at a place is the
availability there, and the availability obeys the Laplace equation.  The question is whether that is a lapse:
whether all rates agree, and whether matter moves toward the place where the rate is lower.

Definitions.  A line of L = 64 sites.  A site holds a free bit, or a fixed bit; a fixed bit carries a counter
(its clock), a colour, and possibly a tag (a tracer: a piece of matter that can be followed).  In each step, on
the bonds of one parity, with probability 1/2 each: if exactly one of the two sites holds a free bit, the two
are exchanged, and the clock of the fixed bit advances by one; otherwise nothing happens.  The colour of a fixed
bit flips with probability 0.2 times the share of its two neighbours that are free.  The two end sites are made
free at every step (the supply; a fixed bit that reaches an end is removed).  A site x is asked with probability
p(x); if it holds a free bit, the bit becomes fixed.  Matter: the five middle sites, asked at rate 0.5; no other
site is asked.  a(x) is the chance that site x holds a free bit; it is the availability of t20_supply.py, with
the same exact solution.  Tracers are tagged at site 16, one every 40 steps, in the stationary state.

Kill condition (set before the run): the model stops as a candidate for the lapse if (a) the rates of the two
processes (clock and colour) are not the same multiple of the availability along the ramp, or (b) tracers do
not move toward the lower availability.

Exact statements
  E1  The free bits move as in t20_supply.py, so a(x) obeys the Laplace equation with the asked sites as sinks.
  E2  Every change of a fixed bit needs a free neighbour, so every rate at x is a fixed number times the mean
      availability of the neighbours of x: one rate field for everything, with a Laplace law.
  E3  Sites are conserved.  The free bits that flow toward the matter (current J) are fixed there, and the fixed
      bits must flow out: every fixed bit, tracers included, drifts away from the matter with mean velocity
      J / (1 - a(x)).

Results (see results_exchange.json; 6 histories of 60000 steps)
  1. (Numeric) E1: a(x) differs from the exact solution of t20_supply.py by at most 0.021.
  2. (Numeric) E2: one rate for everything.  Along the ramp:
            site                       4        8        12       16       20       24
            availability a             0.857    0.729    0.601    0.468    0.344    0.213
            clock, ticks a step        0.442    0.376    0.310    0.240    0.178    0.110
            colour, flips a step       0.176    0.152    0.125    0.096    0.071    0.043
            clock / a                  0.516    0.515    0.515    0.513    0.518    0.517
            colour / a                 0.205    0.208    0.207    0.206    0.206    0.204
     Both rates are the same multiple of the availability to 1 per cent, and a clock near the matter runs four
     times slower than one near the supply.
  3. (Numeric, Negative) E3: tracers tagged at site 16 move away from the matter.  Mean displacement after 50,
     100, 200 steps: -1.45 +- 0.04, -3.21 +- 0.06, -6.34 +- 0.07 sites (toward the supply); velocity between 50 and
     100 steps -0.035 a step, against - J / (1 - a) = -0.030 from the current J = 0.0161.

Reading.  Part (a) of the kill condition is not met: when nothing happens without a free bit there is one rate
for everything, it has a Laplace law with the asking of events as its source, and clocks run slower near the
matter.  That is a lapse with a law, from the conservation of free bits alone.  Part (b) is met: matter does
not fall toward the lower rate.  It is carried away from it, at a constant velocity and not an acceleration,
because sites are conserved: free bits flow in, are fixed, and the fixed bits flow out.  This is not a detail of
the rule.  Any model in which the rate is lowered by using up a conserved supply has that counter-current, and
a static field has none.  So the supply cannot be the law of the lapse of t20_backreaction.py, in which energy
attracts and nothing flows.

Run:  python3 t20_exchange.py    (`--tests-only` for the checks only; about a minute)
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_supply as SP  # noqa: E402

L = SP.L
SITES = (4, 8, 12, 16, 20, 24)
AGES = (50, 100, 200)
START = 16


def run(seed, steps=60000, burn=4000, q=0.2):
    rng = np.random.default_rng(seed)
    p = SP.rates(0.5, 0.0)
    free = np.ones(L, dtype=bool)
    tag = np.zeros(L, dtype=np.int64)                               # 0: no tag
    occ = np.zeros(L)
    present = np.zeros(L)
    ticks = np.zeros(L)
    flips = np.zeros(L)
    born, start_pos, disp = {}, {}, {a: [] for a in AGES}
    nxt = 1
    n = 0
    for t in range(steps):
        idx = np.arange(t % 2, L - 1, 2)
        do = (rng.random(len(idx)) < 0.5) & (free[idx] ^ free[idx + 1])
        i, j = idx[do], idx[do] + 1
        if t >= burn:
            src = np.where(free[i], j, i)                           # where the fixed bit of each exchange was
            np.add.at(ticks, src, 1)
        free[i], free[j] = free[j].copy(), free[i].copy()
        tag[i], tag[j] = tag[j].copy(), tag[i].copy()
        free[0] = free[-1] = True
        tag[0] = tag[-1] = 0
        ask = rng.random(L) < p
        free[ask] = False
        if t >= burn:
            nb = np.zeros(L)
            nb[1:] += free[:-1]
            nb[:-1] += free[1:]
            fl = (~free) & (rng.random(L) < q * nb / 2)
            flips += fl
            occ += free
            present += ~free
            n += 1
            if t % 40 == 0 and not free[START] and tag[START] == 0:
                tag[START] = nxt
                born[nxt], start_pos[nxt] = t, START
                nxt += 1
            for a in AGES:
                for x in np.flatnonzero(tag):
                    k = int(tag[x])
                    if t - born[k] == a:
                        disp[a].append(x - start_pos[k])
    return {"a": occ / n, "tick_rate": ticks / np.maximum(present, 1), "flip_rate": flips / np.maximum(present, 1),
            "disp": disp, "tracers": nxt - 1, "fixed_per_step": 0.0}


def report(seeds=6):
    rs = [run(s) for s in range(seeds)]
    a = np.mean([r["a"] for r in rs], axis=0)
    tick = np.mean([r["tick_rate"] for r in rs], axis=0)
    flip = np.mean([r["flip_rate"] for r in rs], axis=0)
    ex = SP.exact_swap(SP.rates(0.5, 0.0))
    nb = np.zeros(L)
    nb[1:-1] = (a[:-2] + a[2:]) / 2
    xs = np.arange(2, 28)
    slope = abs(float(np.polyfit(xs, ex[xs], 1)[0]))
    J = 0.5 * slope                                                 # D = 1/2 (t20_supply.py)
    rows = [{"site": int(x), "a": float(a[x]), "a_neighbours": float(nb[x]), "clock_rate": float(tick[x]),
             "colour_rate": float(flip[x]), "clock_over_a": float(tick[x] / nb[x]), "colour_over_a": float(flip[x] / nb[x])}
            for x in SITES]
    tr = {}
    for age in AGES:
        d = np.concatenate([np.array(r["disp"][age], dtype=float) for r in rs])
        tr[str(age)] = {"n": int(len(d)), "mean_displacement": float(d.mean()), "sem": float(d.std(ddof=1) / np.sqrt(len(d)))}
    r = {"largest_difference_of_a_from_exact": float(np.abs(a - ex)[1:-1].max()), "rows": rows,
         "current": J, "a_at_start": float(a[START]), "predicted_velocity": -J / (1 - float(a[START])),
         "tracers": tr, "velocity_50_to_100": (tr["100"]["mean_displacement"] - tr["50"]["mean_displacement"]) / 50}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_one_rate_for_everything():
    rows = rep()["rows"]
    assert rep()["largest_difference_of_a_from_exact"] < 0.08
    c = [x["clock_over_a"] for x in rows]
    f = [x["colour_over_a"] for x in rows]
    assert max(c) / min(c) < 1.08 and max(f) / min(f) < 1.08
    assert rows[0]["clock_rate"] > 2.5 * rows[-1]["clock_rate"]


def test_matter_moves_away_from_the_lower_rate():
    t = rep()["tracers"]
    assert all(v["mean_displacement"] < -4 * v["sem"] for v in t.values())          # toward the supply, away from the matter
    assert abs(rep()["velocity_50_to_100"] / rep()["predicted_velocity"] - 1) < 0.35


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_exchange.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
