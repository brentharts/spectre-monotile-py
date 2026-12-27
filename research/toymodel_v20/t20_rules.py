#!/usr/bin/env python3
"""
toymodel_v20, stages S3 and S4: what an event can do, counted.  Bell, and the budget of free bits.

S0 to S2 (t20_events.py) found that most events replace a fixed bit and few fix a free one.  PLAN.md set S4 the job
of finding a rule of events under which fixing is the common case.  This module shows by counting that no rule can
do that in a closed system, says what replaces the question, and puts Bell's theorem in the same language.

Exact statements (N qubits, the definitions of t20_events.py)
  E1  At most N events can ever fix a bit, whatever the rule and however long the history.
  E2  Once the state is pure (N bits fixed) every event is "known" or "replace".  A replace then changes the initial
      state to another pure one: one fixed bit of the beginning is given up for another, at constant entropy.
      This is the first reading of the proposal ("flip a single bit of the big bang state") and it is forced.
  E3  If the gates are classical for the events (they map Z-type operators to Z-type operators: CNOTs), no event
      ever replaces: every event fixes or is known, records are permanent, and after N fixing events the history
      is a deterministic one with a fully determined beginning.  Replacement is exactly the non-classical part.
  E4  GHZ.  Three events fix Z Z I, I Z Z and X X X from nothing.  Then asking X or Y at site 1 replaces Z Z I; the
      same at site 2 replaces again; the answer at site 3 is then known.  What becomes fixed about sites 2 and 3
      (X X or Y Y) depends on what was asked at site 1.  Nothing can be read off at 2 and 3 without the outcome at
      1: their state, averaged over that outcome, is the same for both questions.  The four products X X X, X Y Y,
      Y X Y, Y Y X have the values +1, -1, -1, -1 on this state, which no assignment of values to the six
      single-site operators allows (Mermin).  So: one history, no signalling, and the price is that which bit of
      the beginning an event fixes depends on a question asked elsewhere.  That is what is given up.
  E5  With new free qubits arriving (untouched parts of the initial state brought into contact), the number of
      fixing events is at most N plus the number that have arrived.  Fixing at a steady rate needs a steady supply.

Results
  1. (Exact numerics) E1, E2 on every run: no fixing event after the state is pure; fixing events never exceed N.
  2. (Numeric) E3 and the way out of it.  Gates classical with probability 1 - q, any Clifford gate with q; ring of
     48, 192 layers, events at 0.25 per site per layer, shares over the second half of the run:
            q            0        0.05     0.2      0.5      1
            replace      0        0.115    0.365    0.630    0.835
            known          1        0.885    0.635    0.370    0.165
     With classical gates every event after the first 48 is already known: a world of facts.  A twentieth of
     non-classical gates already makes 11% of events replacements.
  3. (Exact numerics) E4: the kinds are (replace, replace, known) for all four settings; the four products are
     +1, -1, -1, -1; the state of sites 2 and 3 averaged over the outcome at 1 differs between the two questions by 0 (to rounding).
  4. (Numeric) E5.  32 active sites, fresh qubits swapped in at a rate a per site per layer, 100 layers:
            a                      0        0.02     0.05
            arrived                0        58       157
            fixing events                32       71       127
            share of events that fix   0.040    0.089    0.159
            still free at the end    0        19       62
     (797 events in each run.)  The fixing events are the 32 bits of the start plus those that arrived, less those
     still free: 71 = 90 - 19 and 127 = 189 - 62.  The share of events that fix rises with the supply, from 4% to
     16%.  Not every arrival is fixed: a qubit that is swapped out leaves with what it shared, so a backlog of free
     bits builds up (a fifth and a third of the supply here).
  5. (Reading) "Each event lowers the entropy of the initial state" can hold for N events and no more.  After that
     the proposal splits in two.  Either the world is classical for its events (E3): facts, permanent records, a
     determined beginning, and no Bell correlations.  Or events replace (E2): the beginning keeps changing at
     constant entropy, and Bell correlations come with it (E4).  A steady lowering of entropy needs free bits to
     keep arriving (E5): untouched parts of the initial state, which is one way to say that the future, or the
     vacuum, is the part with nothing fixed.  S4's question, a rule that makes fixing common, has the answer that
     no rule can; the question that replaces it is what supplies the free bits and at what rate.

Not done: signs (outcomes) are not carried by the stabilizer code, so E4's values come from an 8-dimensional
check; unequal weights; a supply that is geometric (new sites at a boundary) and not a swap.

Run:  python3 t20_rules.py    (`--tests-only` for the checks only; about 10 seconds)
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_events as EV     # noqa: E402


def mixed_circuit(n, layers, p, q, rng):
    out = []
    for t in range(layers):
        ops = []
        for a in range(t % 2, n, 2):
            i, j = a, (a + 1) % n
            full = rng.random() < q
            for _ in range(8):
                g = int(rng.integers(3)) if full else 2
                u, v = (i, j) if rng.integers(2) else (j, i)
                ops.append((g, u, v))
        out.append((ops, [EV.pauli(n, [s]) for s in range(n) if rng.random() < p]))
    return out


def run_kinds(n, circ):
    """Kinds of the events in the second half; the largest number of fixes; fixes after purity."""
    st = EV.State(n)
    half = {"fix": 0, "replace": 0, "known": 0}
    fixes, late = 0, 0
    for t, (ops, ms) in enumerate(circ):
        st.gate(ops)
        for mx, mz in ms:
            pure = st.r == n
            k = st.measure(mx, mz)
            fixes += k == "fix"
            late += pure and k == "fix"
            if t >= len(circ) // 2:
                half[k] += 1
    tot = max(sum(half.values()), 1)
    return {k: v / tot for k, v in half.items()}, fixes, late, st.free()


def ghz():
    kinds = {}
    for setting in ("XXX", "XYY", "YXY", "YYX"):
        st = EV.State(3)
        for sites, kind in (((0, 1), "Z"), ((1, 2), "Z"), ((0, 1, 2), "X")):
            assert st.measure(*EV.pauli(3, sites, kind)) == "fix"
        ks = []
        for s, c in enumerate(setting):
            mx, mz = np.zeros(3, dtype=np.uint8), np.zeros(3, dtype=np.uint8)
            mx[s] = 1
            mz[s] = 1 if c == "Y" else 0
            ks.append(st.measure(mx, mz))
        kinds[setting] = ks
    X = np.array([[0, 1], [1, 0]], dtype=complex)
    Y = np.array([[0, -1j], [1j, 0]])
    P = {"X": X, "Y": Y}
    psi = np.zeros(8, dtype=complex)
    psi[0] = psi[7] = 1 / np.sqrt(2)
    vals = {s: float(np.real(psi.conj() @ np.kron(np.kron(P[s[0]], P[s[1]]), P[s[2]]) @ psi)) for s in kinds}
    rho = np.outer(psi, psi.conj())
    red = {}
    for c in "XY":
        acc = np.zeros((4, 4), dtype=complex)
        for sgn in (1, -1):
            Pr = np.kron((np.eye(2) + sgn * P[c]) / 2, np.eye(4))
            r = (Pr @ rho @ Pr).reshape(2, 4, 2, 4)
            acc += np.einsum("aiaj->ij", r)
        red[c] = acc
    return kinds, vals, float(np.abs(red["X"] - red["Y"]).max())


def inflow(a, n=32, reservoir=200, layers=100, p=0.25, seed=5):
    rng = np.random.default_rng(seed)
    tot = n + reservoir
    st = EV.State(tot)
    nxt, arrived, fixes, events = n, 0, 0, 0
    for t in range(layers):
        ops = []
        for b in range(t % 2, n, 2):
            i, j = b, (b + 1) % n
            for _ in range(8):
                u, v = (i, j) if rng.integers(2) else (j, i)
                ops.append((int(rng.integers(3)), u, v))
        st.gate(ops)
        for s in range(n):
            if rng.random() < a and nxt < tot:
                st.gate([(2, s, nxt), (2, nxt, s), (2, s, nxt)])            # swap in an untouched qubit
                nxt += 1
                arrived += 1
        for s in range(n):
            if rng.random() < p:
                fixes += st.measure(*EV.pauli(tot, [s])) == "fix"
                events += 1
    return {"a": a, "arrived": arrived, "fixes": fixes, "events": events, "share": fixes / events,
            "free_in_contact": n + arrived - st.r, "bound": n + arrived}


def report():
    out = {"mix": [], "inflow": []}
    n = 48
    for q in (0.0, 0.05, 0.2, 0.5, 1.0):
        rows = [run_kinds(n, mixed_circuit(n, 192, 0.25, q, np.random.default_rng(31 * s + int(100 * q)))) for s in range(6)]
        out["mix"].append({"q": q, "replace": float(np.mean([r[0]["replace"] for r in rows])), "known": float(np.mean([r[0]["known"] for r in rows])),
                           "fix_half": float(np.mean([r[0]["fix"] for r in rows])), "max_fixes": max(r[1] for r in rows),
                           "fix_after_pure": sum(r[2] for r in rows), "free": float(np.mean([r[3] for r in rows]))})
        print("mix", {k: float("%.3g" % v) for k, v in out["mix"][-1].items()}, flush=True)
    kinds, vals, ns = ghz()
    out["ghz"] = {"kinds": kinds, "values": vals, "no_signalling": ns}
    print("ghz", out["ghz"], flush=True)
    for a in (0.0, 0.02, 0.05):
        out["inflow"].append(inflow(a))
        print("inflow", out["inflow"][-1], flush=True)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_budget_of_free_bits():
    for x in rep()["mix"]:
        assert x["max_fixes"] <= 48 and x["fix_after_pure"] == 0
    for x in rep()["inflow"]:
        assert x["fixes"] <= x["bound"]


def test_classical_gates_never_replace():
    m = {x["q"]: x for x in rep()["mix"]}
    assert m[0.0]["replace"] == 0.0 and m[0.0]["known"] > 0.99
    assert m[0.05]["replace"] > 0.1 and m[1.0]["replace"] > 0.7
    assert m[0.0]["replace"] < m[0.05]["replace"] < m[0.2]["replace"] < m[0.5]["replace"]


def test_ghz():
    g = rep()["ghz"]
    assert all(k == ["replace", "replace", "known"] for k in g["kinds"].values())
    v = g["values"]
    assert abs(v["XXX"] - 1) < 1e-12 and all(abs(v[s] + 1) < 1e-12 for s in ("XYY", "YXY", "YYX"))
    assert g["no_signalling"] < 1e-12


def test_fixing_needs_a_supply():
    f = {x["a"]: x for x in rep()["inflow"]}
    assert f[0.0]["fixes"] == 32 - f[0.0]["free_in_contact"]
    for a in (0.02, 0.05):
        assert f[a]["arrived"] > 20 and f[a]["fixes"] == f[a]["bound"] - f[a]["free_in_contact"] and f[a]["fixes"] >= 0.6 * f[a]["bound"]
    assert f[0.0]["share"] < f[0.02]["share"] < f[0.05]["share"]


def run_tests():
    tests = [test_budget_of_free_bits, test_classical_gates_never_replace, test_ghz, test_fixing_needs_a_supply]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_rules.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
