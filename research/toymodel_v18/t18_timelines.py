#!/usr/bin/env python3
"""
toymodel_v18, stage S7: v1's timelines again, with what S1 to S5 found.

v1 is one timeline of six directions, a shock put in by hand, and a contract that settles past and future.  S1 showed that
v1's sweeps cannot carry a removable clock; S4 gave a rule whose events have a rate.  Here the two are put on the timelines.
Alphabet: the six hexagonal roots of v2 (`toymodel_v2/core.py`).  A timeline of n steps is a walk on the triangular
lattice; node t sits at x_t, the sum of the first t steps (the prefix flux of the paper's action).

PART A.  v1's copy rule with Poisson clocks (Definition: node t copies node t-1 at the rate 1/rho_t).
  A1 (Exact) A shock at node s is a pulse.  Its right edge advances at 1/rho, its left edge is erased at 1/rho.  On a
      flat timeline the chance that it reaches node s + k is C(2k, k) / 4^k (1/2, 3/8, 5/16, ...), about 1 / sqrt(pi k).
      v1 as written erases the shock in one sweep; with the flux constraint its influence does not decay at all (v2
      Stage 1).  The rule with clocks is the one in which a shock is a signal that fades.
  A2 (Exact) Density holds a record.  With v1's own well (weight 3.5) at the shocked node the chance of reaching s + 10
      rises from 0.176 to 0.437 (from 0.246 to 0.489 for s + 5), and the shocked node keeps its value for a mean time rho_s = 4.5 against 1.

PART B.  The field difference of two timelines (Definition, as S2 and S3: E_Delta = G sum over nodes of R(x_t - x'_t), R the
effective resistance of the triangular lattice; each node is a unit mass at its place at its time).
  B1 (Exact numerics) R at the three distances two neighbouring histories can differ by: 0.3333 (= 1/3), 0.4360, 0.4613
      for |d| = 1, sqrt 3, 2; R grows as 0.183 ln |d| (1 / (pi sqrt 3) = 0.1838).
  B2 (Exact, by dynamic programming) Where the shock falls.  Two branches that start together and then step independently:
      the first event comes at a node whose index has median 14, 2, 1 for G = 0.1, 1, 10, and by node 30 the chance of no
      event is 0.18, 4e-7, 1e-23.  The place of v1's shock is decided by when the branches part.

PART C.  The timeline as a state (Definition).  States: the 24 closed four-step timelines with steps {a, -a, b, -b}.
Hamiltonian -Gamma times the exchanges of two consecutive steps (each moves one node across a rhombus).  Reduction: Rule D of
S4, so the coherence of two timelines decays at E_Delta / 2.
  C1 (Numeric) v1 is the strong-reduction limit.  The weights of the timelines follow the classical chain with rates
      4 Gamma^2 / E_Delta(H, H') between neighbouring timelines; largest difference in any weight at any time
      0.0105, 0.00076, 0.00008 for G = 30, 100, 300 (it falls about as 1 / G^2), at times when 94% of the weight
      has left the starting timeline.  One timeline at a time, changed by rare
      events: v1's picture, with the rate of each rewrite fixed by the field it has to move.
  C2 (Exact) The rates.  A rewrite that exchanges two steps 60 degrees apart moves a node by one edge and has the rate
      12.00 Gamma^2 / G; steps 120 degrees apart, 9.17 Gamma^2 / G; opposite steps, 8.67 Gamma^2 / G.  Small rewrites are the fast ones.  The chain is symmetric, so it is reversible: the lean of S5
      vanishes in the limit in which v1 lives.
  C3 (Exact, n = 6, all 2040 closed timelines) An event is a pin, and the contract is the constraint.  An event that
      reads the place x_3 of node 3 carries 0.4347 bits about each of the six steps, those after node 3 as much as those
      before.  On open timelines it carries 0.7296 bits about each of the first three and none about the last three.
      Reading one node cuts the entropy of the closed timeline from 10.99 to 6.94 bits.  v1's "retrocausal and procausal
      contract" is this symmetry of the closed ensemble; it needs no signal in either direction.

Run:  python3 t18_timelines.py    (`--tests-only` for the checks only)
"""
from __future__ import annotations

import itertools
import json
import math
import os
import sys

import numpy as np
import scipy.linalg as sl

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v2"))
import core   # noqa: E402

HEX = core.HEX


# ---------------------------------------------------------------------------------------------
# PART A
# ---------------------------------------------------------------------------------------------
def reach_probability(rho, s, k):
    """Chance that the value forced at node s reaches node s + k (Poisson clocks, copy from the left)."""
    r = 1.0 / np.asarray(rho, float)
    u = {}

    def val(l, f):
        if l > f:
            return 0.0
        if f == s + k:
            return 1.0
        if (l, f) not in u:
            a, b = r[f + 1], r[l]                 # right edge advances, left edge is erased
            u[(l, f)] = (a * val(l, f + 1) + b * val(l + 1, f)) / (a + b)
        return u[(l, f)]
    return val(s, s)


def reach_simulated(rho, s, k, runs=20000, seed=3):
    rng = np.random.default_rng(seed)
    r = 1.0 / np.asarray(rho, float)
    hit = 0
    for _ in range(runs):
        l = f = s
        while l <= f and f < s + k:
            a, b = r[f + 1], r[l]
            if rng.random() < a / (a + b):
                f += 1
            else:
                l += 1
        hit += f == s + k
    return hit / runs


def well(L, c, w=3.5):
    return [1.0 + max(0.0, w / (1.0 + (t - c) ** 2)) for t in range(L)]


def part_a():
    L, s = 60, 20
    flat = [1.0] * L
    rows = [{"k": k, "flat": reach_probability(flat, s, k), "catalan": math.comb(2 * k, k) / 4 ** k,
             "well": reach_probability(well(L, s), s, k)} for k in (1, 2, 3, 5, 10, 20)]
    return {"reach": rows, "simulated_flat_k5": reach_simulated(flat, s, 5), "simulated_well_k5": reach_simulated(well(L, s), s, 5),
            "rho_at_shock": well(L, s)[s]}


# ---------------------------------------------------------------------------------------------
# PART B
# ---------------------------------------------------------------------------------------------
_RT = {}


def resistance_table(N=512):
    """R(p, q) on the triangular lattice (torus of side N), sites p + q w."""
    if N not in _RT:
        k = 2 * np.pi * np.fft.fftfreq(N)
        k1, k2 = np.meshgrid(k, k, indexing="ij")
        lam = 6 - 2 * np.cos(k1) - 2 * np.cos(k2) - 2 * np.cos(k2 - k1)
        lam[0, 0] = 1.0
        inv = 1.0 / lam
        inv[0, 0] = 0.0
        g = np.real(np.fft.ifft2(inv))
        _RT[N] = 2 * (g[0, 0] - g)
    return _RT[N]


def R(d):
    T = resistance_table()
    return float(T[d[0] % T.shape[0], d[1] % T.shape[1]])


def norm(d):
    return math.sqrt(d[0] ** 2 + d[0] * d[1] + d[1] ** 2)


def shock_index(G, n=30):
    """P(no event through node t) for two branches stepping independently from a common start."""
    W = 2 * n + 2
    size = 2 * W + 1
    T = resistance_table()
    idx = np.arange(-W, W + 1)
    Rm = T[np.ix_(idx % T.shape[0], idx % T.shape[1])]
    P = np.zeros((size, size))
    P[W, W] = 1.0
    surv = []
    for _ in range(n):
        Q = np.zeros_like(P)
        for a in HEX:
            for b in HEX:
                Q += np.roll(np.roll(P, a[0] - b[0], axis=0), a[1] - b[1], axis=1) / 36.0
        P = Q * np.exp(-G * Rm)
        surv.append(float(P.sum()))
    surv = np.array(surv)
    med = int(np.argmax(surv < 0.5)) + 1 if (surv < 0.5).any() else None
    return {"G": G, "median_node": med, "no_event_by_30": float(surv[-1]), "survival": surv.tolist()}


def part_b():
    T = resistance_table()
    ds = [(1, 0), (1, 1), (2, 0), (3, 0), (5, 0), (10, 0), (20, 0), (40, 0)]
    table = [{"d": d, "norm": norm(d), "R": R(d)} for d in ds]
    far = [(m, 0) for m in range(4, 41)]
    slope = float(np.polyfit([math.log(norm(d)) for d in far], [R(d) for d in far], 1)[0])
    return {"R": table, "log_slope": slope, "shock": [shock_index(G) for G in (0.1, 1.0, 10.0)]}


# ---------------------------------------------------------------------------------------------
# PART C
# ---------------------------------------------------------------------------------------------
def positions(seq):
    x, out = (0, 0), []
    for k in seq[:-1]:
        x = (x[0] + HEX[k][0], x[1] + HEX[k][1])
        out.append(x)
    return out


def e_delta_over_G(h1, h2):
    return sum(R((a[0] - b[0], a[1] - b[1])) for a, b in zip(positions(h1), positions(h2)))


def class_abab():
    """The 24 closed four-step timelines with steps {a, -a, b, -b}, a = HEX[0], b = HEX[1]."""
    return sorted(set(itertools.permutations((0, 3, 1, 4))))


def timeline_model(G, Gam=1.0):
    S = class_abab()
    n = len(S)
    ix = {s: i for i, s in enumerate(S)}
    A = np.zeros((n, n))
    for s in S:
        for t in range(3):
            u = list(s)
            u[t], u[t + 1] = u[t + 1], u[t]
            A[ix[s], ix[tuple(u)]] = 1.0
    gam = np.array([[0.5 * G * e_delta_over_G(a, b) for b in S] for a in S])
    Wc = np.where(A > 0, 2 * Gam ** 2 / np.where(gam > 0, gam, 1.0), 0.0)
    Wc = Wc - np.diag(Wc.sum(axis=0))
    return S, -Gam * A, gam, Wc


def compare_with_chain(G, times=(0.5, 1.0, 2.0, 4.0)):
    S, H, gam, Wc = timeline_model(G)
    n = len(S)
    I = np.eye(n)
    L = -1j * (np.kron(H, I) - np.kron(I, H.T)) - np.diag(gam.reshape(-1))
    rho0 = np.zeros((n, n), dtype=complex)
    rho0[0, 0] = 1.0
    scale = G / 10.0                      # times in units of the classical rate
    worst, mineig = 0.0, 0.0
    for t in times:
        rho = (sl.expm(L * t * scale) @ rho0.reshape(-1)).reshape(n, n)
        p = sl.expm(Wc * t * scale)[:, 0]
        worst = max(worst, float(np.abs(np.real(np.diag(rho)) - p).max()))
        mineig = min(mineig, float(np.linalg.eigvalsh((rho + rho.conj().T) / 2).min()))
    return {"G": G, "worst": worst, "min_eigenvalue": mineig, "spread": float(1 - p[0])}


def rewrite_rates():
    out = []
    for name, d in (("60 degrees", (1, -1)), ("120 degrees", (1, 1)), ("opposite", (2, 0))):
        out.append({"steps": name, "norm": norm(d), "rate_times_G": 4.0 / R(d)})
    S, H, gam, Wc = timeline_model(1.0)
    return {"rates": out, "chain_symmetric": float(np.abs(Wc - Wc.T).max())}


def entropy_bits(counts):
    p = np.array([c for c in counts if c > 0], float)
    p /= p.sum()
    return float(-(p * np.log2(p)).sum())


def pin_information(n=6, t=3):
    out = {}
    for name, hist in (("closed", [tuple(h) for h in core.closed_timelines("hex", n)]),
                       ("open", list(itertools.product(range(6), repeat=n)))):
        def place(h):
            x = (0, 0)
            for k in h[:t]:
                x = (x[0] + HEX[k][0], x[1] + HEX[k][1])
            return x
        from collections import Counter
        cx = Counter(place(h) for h in hist)
        info = []
        for u in range(n):
            cs = Counter(h[u] for h in hist)
            cxs = Counter((place(h), h[u]) for h in hist)
            info.append(entropy_bits(cx.values()) + entropy_bits(cs.values()) - entropy_bits(cxs.values()))
        out[name] = {"histories": len(hist), "bits_per_step": info, "entropy": math.log2(len(hist)),
                     "entropy_given_place": math.log2(len(hist)) - entropy_bits(cx.values())}
    return out


def part_c():
    return {"chain": [compare_with_chain(G) for G in (30.0, 100.0, 300.0)], "rewrites": rewrite_rates(), "pin": pin_information()}


def report():
    return {"A": part_a(), "B": part_b(), "C": part_c()}


# ---------------------------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------------------------
_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_a_shock_is_a_pulse_that_fades():
    a = rep()["A"]
    for row in a["reach"]:
        assert abs(row["flat"] - row["catalan"]) < 1e-12 and row["well"] > row["flat"]
    assert abs(a["simulated_flat_k5"] - a["reach"][3]["flat"]) < 0.01
    assert abs(a["simulated_well_k5"] - a["reach"][3]["well"]) < 0.01


def test_resistance_of_the_triangular_lattice():
    b = rep()["B"]
    assert abs(b["R"][0]["R"] - 1 / 3) < 1e-4
    assert abs(b["log_slope"] - 1 / (math.pi * math.sqrt(3))) < 3e-3
    assert all(x["R"] < y["R"] for x, y in zip(b["R"], b["R"][1:]))


def test_the_place_of_the_shock_moves_with_g():
    s = rep()["B"]["shock"]
    assert s[0]["median_node"] > s[1]["median_node"] >= s[2]["median_node"] >= 1
    assert all(a >= b for a, b in zip(s[0]["survival"], s[0]["survival"][1:]))


def test_v1_is_the_strong_reduction_limit():
    c = rep()["C"]["chain"]
    assert c[0]["worst"] > c[1]["worst"] > c[2]["worst"] and c[2]["worst"] < 2e-3
    assert abs(c[0]["worst"] / c[1]["worst"] / (100 / 30) ** 2 - 1) < 0.35           # falls as 1 / G^2
    assert all(x["min_eigenvalue"] > -1e-9 and x["spread"] > 0.5 for x in c)
    r = rep()["C"]["rewrites"]
    assert r["chain_symmetric"] < 1e-12 and r["rates"][0]["rate_times_G"] > r["rates"][1]["rate_times_G"] > r["rates"][2]["rate_times_G"]
    assert abs(r["rates"][0]["rate_times_G"] - 12) < 1e-2


def test_an_event_informs_past_and_future_alike_on_closed_timelines():
    p = rep()["C"]["pin"]
    assert p["closed"]["histories"] == 2040 and p["open"]["histories"] == 6 ** 6
    cb, ob = p["closed"]["bits_per_step"], p["open"]["bits_per_step"]
    assert max(cb) - min(cb) < 1e-9 and min(cb) > 0.1
    assert max(ob[3:]) < 1e-9 and min(ob[:3]) > 0.1


def run_tests():
    tests = [test_a_shock_is_a_pulse_that_fades, test_resistance_of_the_triangular_lattice, test_the_place_of_the_shock_moves_with_g,
             test_v1_is_the_strong_reduction_limit, test_an_event_informs_past_and_future_alike_on_closed_timelines]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    print("A", r["A"])
    print("B R", [(x["d"], round(x["norm"], 3), round(x["R"], 4)) for x in r["B"]["R"]], "slope", r["B"]["log_slope"])
    for s in r["B"]["shock"]:
        print("B shock", s["G"], s["median_node"], s["no_event_by_30"])
    print("C chain", r["C"]["chain"])
    print("C rewrites", r["C"]["rewrites"])
    print("C pin", r["C"]["pin"])
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_timelines.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
