#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (eighth test): the supply hypothesis for the law of the lapse.

t20_rate.py: the local rate of events is a lapse, but nothing makes events rarer where energy is.  Hypothesis H1
(PLAN.md, 5q): events need a supply of free bits (t20_rules.py, t20_area.py), a place where many events are
asked uses the supply up, and the shortage spreads to its surroundings as a Laplacian.  Then the chance that an
event fixes anything, the rate of fixing events, would be a field with the events themselves as its source.

Definitions.  A line of L = 64 sites in a stabilizer state (t20_events.py).  In each step: gates on the bonds of
one parity; the two end sites are replaced by untouched sites (nothing fixed: the supply); every site x is asked
Z with probability p(x).  Gates: "swap" (each bond swaps its two sites with probability 1/2: classical gates,
free bits move and stay whole) or "scramble" (each bond applies eight random Clifford gates, as in t20_events.py).
The availability a(x) is the chance that asking Z at x would fix a bit (the event would be of the kind "fix"),
measured without asking.  Matter is the five middle sites, asked at rate p_m; elsewhere sites are asked at rate
p_0.

Kill condition (set before the run): H1 stops if the shortage around the matter does not reach the boundary as
a solution of the Laplace equation (straight ramps of a(x) from the ends to the matter), when gates are
classical; and it stops as an account of v20's own dynamics if the same fails when gates scramble.

Exact statement
  E1  With swap gates the mean of a(x) obeys a linear equation: a is averaged over a bond when it swaps, set to 1
      at the ends, and multiplied by 1 - p(x) by the events.  Its stationary solution is the discrete Laplace
      equation away from the events, with the events as sinks of strength p(x) a(x); with events everywhere at
      rate p_0 it is screened over the length sqrt(D / p_0), D = 1/2 site^2 a step.

Results (see results_supply.json; 6 histories of 8000 steps for each case)
  1. (Exact) Swap gates, p_m = 0.5, no events elsewhere.  The stationary a(x) falls in a straight line from 1 at
     each end to 0.002 at the matter (second differences below 1e-12, slope 0.0322 a site); the matter fixes
     0.0324 bits a step, so D = 0.503.  With events everywhere at rate 0.005 and 0.02 the screening length is 10.2
     and 4.96 sites, against sqrt(D / p_0) = 10.0 and 5.0.  The simulation agrees with the exact solution to 0.05 (strong sink) and 0.02 (weak sink).
  2. (Numeric) a(x) at sites 0, 4, 8, ..., 32 (the matter is at 30 to 34):
            swap, p_m = 0.5            1.000  0.857  0.728  0.622  0.487  0.338  0.201  0.071  0.003
            scramble, p_m = 0.5        1.000  0.909  0.810  0.709  0.591  0.449  0.308  0.135  0.003
            swap, p_m = 0.005          1.000  0.937  0.880  0.835  0.773  0.708  0.657  0.588  0.562
            scramble, p_m = 0.005      1.000  0.963  0.920  0.864  0.803  0.731  0.659  0.581  0.535
            swap, events at 0.02       0.980  0.402  0.174  0.085  0.040  0.017  0.007  0.002  0.002
            scramble, events at 0.02   0.980  0.477  0.269  0.189  0.149  0.126  0.108  0.108  0.105
  3. (Numeric, Negative) With scrambling gates the shortage reaches the boundary, but not as a straight ramp: at
     site 15 the profile lies above the straight line by 0.099 +- 0.004 (swap: 0.024 +- 0.009) for the strong
     sink and by 0.039 (swap: 0.015) for the weak one.  The matter fixes 0.0385 bits a step.  And with events
     everywhere the availability does not fall to zero in the middle: it levels at 0.105 (swap: 0.002).

Reading.  H1 gives part of what was missing.  Free bits are conserved by gates and used up only by events, so
with a supply at the boundary the chance that an event fixes anything is a field that is lowest where events
are asked most; with classical gates it obeys the Laplace equation exactly, with the events as its sources, and
it is long-ranged as long as the space between asks nothing.  That is the form of the law that t20_rate.py did
not find.  What it is not.  (1) It is the rate of fixing events, not of all events: gates and the other two
kinds of event go on at the same rate, so it is not a lapse and nothing falls.  (2) Its source is how much is
asked, not energy.  (3) It needs a perpetual flow of free bits from a boundary into the matter (0.03 to 0.04 bits
a step here): it is a stationary current, not a static field.  (4) With the scrambling gates of v20's own
dynamics the equation is not the Laplace equation: the profile bends (a diffusion that depends on the state),
and background events do not screen it but leave a floor, because scrambled free bits are not used up by
sparse events (the purification transition of t20_events.py).  So the kill condition is not met for classical
gates and is met, as stated, for scrambling gates.

Run:  python3 t20_supply.py    (`--tests-only` for the checks only; about four minutes)
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_events as EV  # noqa: E402

L = 64
MATTER = tuple(range(L // 2 - 2, L // 2 + 3))


def reset(st, s):
    """Replace site s by an untouched site: keep only the fixed operators that do not act on s."""
    for col in (st.X, st.Z):
        rows = np.flatnonzero(col[:st.r, s])
        if len(rows):
            a = rows[0]
            for b in rows[1:]:
                st.X[b] ^= st.X[a]
                st.Z[b] ^= st.Z[a]
            last = st.r - 1
            st.X[a], st.Z[a] = st.X[last].copy(), st.Z[last].copy()
            st.X[last], st.Z[last] = 0, 0
            st.r -= 1


def availability(st):
    """For every site: would asking Z there fix a bit?  (commutes with every fixed operator and is not one of them)"""
    r, n = st.r, st.n
    out = np.zeros(n, dtype=bool)
    if r == 0:
        out[:] = True
        return out
    rows = EV._ints(st.X[:r], st.Z[:r])
    commute = ~st.X[:r].any(axis=0)
    for x in np.flatnonzero(commute):
        mx, mz = EV.pauli(n, [x])
        m = int.from_bytes(np.packbits(np.concatenate([mx, mz]).astype(np.uint8)).tobytes(), "big")
        out[x] = EV.gf2_rank(rows + [m]) > r
    return out


def run(gates, p, steps=3000, burn=1000, every=5, seed=0):
    rng = np.random.default_rng(seed)
    st = EV.State(L)
    acc, cnt = np.zeros(L), 0
    fixes = np.zeros(L)
    asked = np.zeros(L)
    for t in range(steps):
        ops = []
        for a in range(t % 2, L - 1, 2):
            i, j = a, a + 1
            if gates == "swap":
                if rng.random() < 0.5:
                    ops += [(2, i, j), (2, j, i), (2, i, j)]
            else:
                for _ in range(8):
                    g = int(rng.integers(3))
                    ops.append((g, i, j) if rng.integers(2) else (g, j, i))
        st.gate(ops)
        reset(st, 0)
        reset(st, L - 1)
        for x in np.flatnonzero(rng.random(L) < p):
            kind = st.measure(*EV.pauli(L, [x]))
            if t >= burn:
                asked[x] += 1
                fixes[x] += kind == "fix"
        if t >= burn and t % every == 0:
            acc += availability(st)
            cnt += 1
    return {"a": acc / cnt, "fix_share": np.divide(fixes, asked, out=np.zeros(L), where=asked > 0), "free": float(L - st.r)}


def exact_swap(p, iters=200000, tol=1e-13):
    """Stationary mean of a(x) for swap gates: iterate the linear map of two steps (both parities)."""
    a = np.ones(L)
    for n in range(iters):
        old = a.copy()
        for par in (0, 1):
            b = a.copy()
            for i in range(par, L - 1, 2):
                b[i] = b[i + 1] = 0.5 * (a[i] + a[i + 1])
            a = b
            a[0] = a[-1] = 1.0
            a = a * (1 - p)
        if np.abs(a - old).max() < tol:
            break
    return a


def rates(p_m, p_0):
    p = np.full(L, p_0)
    p[list(MATTER)] = p_m
    return p


def mid_excess(a):
    """How far the profile lies above the straight line between sites 1 and 29, at site 15 (0 for a straight ramp)."""
    return float(a[15] - (a[1] + a[29]) / 2)


def profile(gates, p, seeds=6, steps=8000, burn=2000):
    rs = [run(gates, p, steps=steps, burn=burn, seed=10 + s) for s in range(seeds)]
    sym = [(r["a"] + r["a"][::-1]) / 2 for r in rs]
    a = np.mean(sym, axis=0)
    ex = [mid_excess(x) for x in sym]
    flux = float(np.mean([(r["fix_share"] * p).sum() for r in rs]))
    return {"a": [float(x) for x in a[0:33:2]], "a_all": a, "free": float(np.mean([r["free"] for r in rs])),
            "mid_excess": float(np.mean(ex)), "mid_excess_sem": float(np.std(ex, ddof=1) / np.sqrt(seeds)), "fixes_per_step": flux}


def screening(p0):
    a = exact_swap(rates(p0, p0))
    x = np.arange(4, 15)
    return float(-1 / np.polyfit(x, np.log(a[x]), 1)[0])


def report():
    strong, weak, bg = rates(0.5, 0.0), rates(0.005, 0.0), rates(0.02, 0.02)
    ex = exact_swap(strong)
    x = np.arange(2, 28)
    slope = float(np.polyfit(x, ex[x], 1)[0])
    flux = float((ex * strong / (1 - strong)).sum())               # a just before the events is a / (1 - p)
    xe = np.arange(4, 27, 2)                                       # a bond that has just swapped holds one value twice
    r = {"exact_swap": {"a": [float(v) for v in ex[0:33:2]], "slope": slope,
                        "largest_second_difference": float(np.abs(ex[xe + 2] - 2 * ex[xe] + ex[xe - 2]).max()),
                        "fixes_per_step": flux, "D": flux / 2 / abs(slope),
                        "weak_centre": float(exact_swap(weak)[L // 2]),
                        "screening": {str(p0): screening(p0) for p0 in (0.005, 0.02)},
                        "background_centre": float(exact_swap(bg)[L // 2])}}
    for gates in ("swap", "scramble"):
        r[gates] = {}
        for name, p in (("strong", strong), ("weak", weak), ("background", bg)):
            o = profile(gates, p)
            a = o.pop("a_all")
            if gates == "swap":
                o["largest_difference_from_exact"] = float(np.abs(a - exact_swap(p)).max())
            r[gates][name] = o
            print(gates, name, json.dumps(o), flush=True)
    print(json.dumps(r["exact_swap"], indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_with_classical_gates_the_shortage_obeys_the_laplace_equation():
    e = rep()["exact_swap"]
    assert e["largest_second_difference"] < 1e-9 and abs(e["D"] - 0.5) < 0.01
    assert all(abs(xi / np.sqrt(e["D"] / float(p0)) - 1) < 0.06 for p0, xi in e["screening"].items())
    s = rep()["swap"]
    assert s["strong"]["largest_difference_from_exact"] < 0.05 and s["weak"]["largest_difference_from_exact"] < 0.05
    assert abs(s["strong"]["mid_excess"]) < 0.04


def test_with_scrambling_gates_it_reaches_the_boundary_but_is_not_the_laplace_equation():
    c, s = rep()["scramble"], rep()["swap"]
    a = c["strong"]["a"]
    assert all(a[i] > a[i + 1] for i in range(len(a) - 2)) and a[1] < 0.99 and a[-1] < 0.02
    assert c["strong"]["mid_excess"] > s["strong"]["mid_excess"] + 4 * (c["strong"]["mid_excess_sem"] + s["strong"]["mid_excess_sem"])
    assert c["strong"]["mid_excess"] > 0.06
    assert c["background"]["a"][-1] > 0.05 and s["background"]["a"][-1] < 0.01


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_supply.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
