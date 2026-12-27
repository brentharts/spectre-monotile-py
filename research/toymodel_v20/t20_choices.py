#!/usr/bin/env python3
"""
toymodel_v20, stage S15: a hidden condition against every arrangement of questions, gates and helpers.

S14 (t20_unseen.py): a condition made of parity checks on the record is unseen by anyone who holds fewer than d
records, but d is counted on free outcomes and the questions decide which are free.  Here: the least reach of a
check when the experimenters may choose questions, apply gates, and bring helper qubits; and which conditions
survive that.

Definitions.  A check is a set of events whose outcomes must have even parity.  An arrangement is everything the
experimenters do besides: the questions at the events, gates, helper qubits and further events (whose records are
not in the check).  An observer reaches an event if the observer holds its record or could couple a helper to its
system before it.

Exact statements
  E1  The number of records is not what protects a check.  A helper that is coupled (by gates, no event) to each
      system of the check before its event carries the parity; one event on the helper then has the check's
      parity as its outcome, and the condition forces it.  This holds for events spread over many systems and for
      events in a row on one system that do not commute.  The least reach of any check is one event, for an
      observer who reaches all its events.
  E2  A check with three or more events lets a later, distant choice be read earlier.  Two of its events are made
      on a Bell pair; a helper carries the parity of the others and is asked first.  If the two then ask the same
      question the helper's outcome was forced; if they ask different questions it was free.
  E3  A condition that is a statement about the start is ordinary quantum theory: P_C(h) = Tr(K_h rho K_h^dag) with
      rho the initial state with some operators fixed.  Born's rule holds for rho, no arrangement signals, and
      what an observer can see is the fixed operators supported where the observer reaches: if every fixed
      operator involves at least d sites, every set of fewer than d sites is exactly as if nothing were fixed.
      It is a statement about operators, not about records: the two agree only when the questions asked are the
      factors of a fixed operator.
  E4  Gates move fixed operators.  A state in which every block of sites looks unfixed can be carried by gates
      alone, with no events, to one in which every site is fixed: local order forms from bits that were fixed
      all along but out of every local observer's reach.  Run the other way this is ordinary scrambling.

Results
  1. (Exact numerics) E1, spread: four fair events on four qubits, check: even parity.  Without a helper every
     three records are Born's.  With a helper coupled to the four and asked first, its outcome is 0 with
     probability 1 (Born: 1/2); the departures in the order of events are 1, 0, 0, 0, 0 bits.
  2. (Exact numerics) E1, in a row: one qubit asked Z and then X (both fair, independent), check: the two agree.
     A helper copies the first answer, a second is coupled before the X question, and one event on the helpers,
     made between the two questions, is 0 with probability 1 (Born: 1/2).
  3. (Exact numerics) E2: Bell pair A, B, three other fair bits, a helper carrying the parity of the three and asked
     before anything else.  Its outcome is 0 with probability 1 if A will ask Z, and 1/2 if A will ask X.
  4. (Exact numerics) E3, the same six qubits with the operator Z Z Z Z Z on A, B and the three fixed at the start
     (and the Bell pair): the helper's outcome is 0 with probability 1 whatever A asks; the largest change of
     any statistics of the records of B, the three and the helper with A's question is 0.  The five records have
     even parity with probability 1 if A asks Z and 1/2 if A asks X.  With Z Z Z Z alone fixed on four qubits,
     every three qubits are exactly unfixed (largest difference 0) and a helper coupled to all four reads it.
  5. (Numeric) E4: ring of 48, every site fixed, scrambled by 48 layers of random Clifford gates, then
     run forward through the inverse layers with no events.  Fixed bits: 48 throughout.  Local entropy per site in
     blocks of 1, 4, 8 sites:
            layers run       0       12      24      30      36      42      45      48
            block of 1       1.000   1.000   1.000   1.000   0.958   0.771   0.646   0
            block of 4       1.000   1.000   1.000   0.990   0.859   0.495   0.260   0
            block of 8       1.000   0.997   0.982   0.891   0.612   0.255   0.130   0
     At the start every block of 14 neighbouring sites is exactly unfixed.

Reading.  A condition on records does not stay hidden against arrangements: whoever reaches all the events of a
check sees it in one event, and with an entangled pair a check of three or more events carries a later choice
backwards.  The conditions that survive every arrangement are those that say what is fixed at the start.  They
are ordinary quantum theory with a special initial state, and they can still do the work asked of the
condition: bits fixed out of local reach look like nothing fixed, and the dynamics can bring them into reach as
local order, with no event and no departure from Born's rule.  The price is that the special initial state is put
in, and that run backwards the same history is ordinary scrambling: the tiling end is then the low-entropy end.

(Hypothesis, not tested here: every condition on the whole history that cannot signal under any arrangement is a
condition on the initial state.)

Run:  python3 t20_choices.py    (`--tests-only` for the checks only; about ten seconds)
"""
import itertools
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_events as EV  # noqa: E402
import t20_unseen as UN  # noqa: E402

I2, X, Z, HAD = UN.I2, UN.X, UN.Z, UN.HAD
on, cnot, records, departures = UN.on, UN.cnot, UN.records, UN.departures


def tree(rho, steps):
    """Probabilities of all records for a density matrix.  steps: (U, P0, P1)."""
    out = []

    def go(r, t):
        if t == len(steps):
            out.append(float(np.trace(r).real))
            return
        u, p0, p1 = steps[t]
        r = u @ r @ u.conj().T
        go(p0 @ r @ p0, t + 1)
        go(p1 @ r @ p1, t + 1)

    go(rho, 0)
    return np.array(out)


def ask(op, i, n, u=None):
    return (np.eye(2 ** n) if u is None else u, on((I2 + op) / 2, i, n), on((I2 - op) / 2, i, n))


def ket(n, plus=()):
    v = np.zeros(2 ** n, dtype=complex)
    v[0] = 1
    for i in plus:
        v = on(HAD, i, n) @ v
    return v


def dm(v):
    return np.outer(v, v.conj())


def given(P, ok):
    return P * ok / np.sum(P * ok)


# ---------------------------------------------------------------------------------------------- E1
def spread(w=4):
    n = w + 1
    rho = dm(ket(n, plus=range(w)))
    R = records(w)
    P0 = tree(rho, [ask(Z, i, n) for i in range(w)])
    PC0 = given(P0, R.sum(axis=1) % 2 == 0)
    worst = 0.0
    for S in itertools.combinations(range(w), w - 1):
        pw = 1 << np.arange(w - 1)
        idx = R[:, S].astype(np.int64) @ pw
        worst = max(worst, float(np.abs(np.bincount(idx, weights=P0) - np.bincount(idx, weights=PC0)).max()))
    u = np.eye(2 ** n)
    for i in range(w):
        u = cnot(i, w, n) @ u
    P = tree(rho, [ask(Z, w, n, u)] + [ask(Z, i, n) for i in range(w)])
    R = records(w + 1)
    PC = given(P, R[:, 1:].sum(axis=1) % 2 == 0)
    return {"without_helper_largest_difference": worst, "helper_is_0_born": float(P[R[:, 0] == 0].sum()),
            "helper_is_0": float(PC[R[:, 0] == 0].sum()), "departures": [round(x, 12) for x in departures(P, PC, w + 1)]}


def in_a_row():
    n = 3                                                           # qubit 0, helpers 1 and 2
    rho = dm(ket(n, plus=[0]))
    copy_x = on(HAD, 0, n) @ cnot(0, 2, n) @ on(HAD, 0, n)          # helper 2 will answer as qubit 0 asked X
    steps = [ask(Z, 0, n, cnot(0, 1, n)),                           # x1; helper 1 holds a copy
             ask(Z, 2, n, cnot(1, 2, n) @ copy_x),                  # t = x1 + x2, asked before x2 exists
             ask(X, 0, n)]                                          # x2
    P = tree(rho, steps)
    R = records(3)
    PC = given(P, (R[:, 0] + R[:, 2]) % 2 == 0)
    fair = float(np.abs(np.bincount(R[:, 0] + 2 * R[:, 2], weights=P) - 0.25).max())
    return {"x1_x2_fair_and_independent": fair, "helper_is_0_born": float(P[R[:, 1] == 0].sum()),
            "helper_is_0": float(PC[R[:, 1] == 0].sum()),
            "t_is_x1_plus_x2": float(P[(R[:, 0] + R[:, 2]) % 2 == R[:, 1]].sum())}


# ---------------------------------------------------------------------------------------------- E2, E3
def later_choice(fixed_at_start):
    """Qubits A, B (Bell pair), o1 o2 o3, helper.  Events: helper, A (Z or X), B, o1, o2, o3."""
    n = 6
    v = np.zeros(2 ** n, dtype=complex)
    v[0] = v[0b110000] = 1 / math.sqrt(2)
    if fixed_at_start:                                              # Z Z Z Z Z fixed on A, B, o1, o2, o3; else the o's free
        rho = np.zeros((2 ** n, 2 ** n), dtype=complex)
        for bits in itertools.product((0, 1), repeat=3):
            if sum(bits) % 2 == 0:
                w = v.copy()
                for k, b in enumerate(bits):
                    if b:
                        w = on(X, 2 + k, n) @ w
                rho += dm(w) / 4
    else:
        w = v
        for k in range(3):
            w = on(HAD, 2 + k, n) @ w
        rho = dm(w)
    u = np.eye(2 ** n)
    for k in range(3):
        u = cnot(2 + k, 5, n) @ u
    R = records(6)                                                  # (t, a, b, o1, o2, o3)
    out = {}
    for q, op in (("Z", Z), ("X", X)):
        P = tree(rho, [ask(Z, 5, n, u), ask(op, 0, n)] + [ask(Z, i, n) for i in range(1, 5)])
        if not fixed_at_start:
            P = given(P, R[:, 1:].sum(axis=1) % 2 == 0)
        rest = np.bincount((R[:, [0, 2, 3, 4, 5]].astype(np.int64) @ (1 << np.arange(5))), weights=P, minlength=32)
        out[q] = {"helper_is_0": float(P[R[:, 0] == 0].sum()),
                  "five_records_even": float(P[R[:, 1:].sum(axis=1) % 2 == 0].sum()), "rest": rest}
    diff = float(np.abs(out["Z"].pop("rest") - out["X"].pop("rest")).max())
    out["largest_change_for_the_rest"] = diff
    return out


def code_state(w=4):
    n = w + 1
    g = np.array([[1.0 + 0j]])
    for k in range(n):
        g = np.kron(g, Z if k < w else I2)
    anc = np.kron(np.eye(2 ** w), np.diag([1.0, 0.0]))
    rho = (np.eye(2 ** n) + g) @ anc / 2 ** w
    worst = 0.0
    T = rho.reshape([2] * (2 * n))
    for S in itertools.combinations(range(w), w - 1):
        t = T
        drop = sorted([i for i in range(n) if i not in S], reverse=True)
        for i in drop:
            t = np.trace(t, axis1=i, axis2=i + t.ndim // 2)
        m = t.reshape(2 ** (w - 1), 2 ** (w - 1))
        worst = max(worst, float(np.abs(m - np.eye(2 ** (w - 1)) / 2 ** (w - 1)).max()))
    u = np.eye(2 ** n)
    for i in range(w):
        u = cnot(i, w, n) @ u
    P = tree(rho, [ask(Z, w, n, u)])
    return {"three_sites_largest_difference": worst, "helper_is_0": float(P[0])}


# ---------------------------------------------------------------------------------------------- E4
def unscramble(seed=0, n=48, layers=48):
    rng = np.random.default_rng(seed)
    st = EV.State(n)
    for s in range(n):
        st.measure(*EV.pauli(n, [s]))
    lays = []
    for t in range(layers):
        ops = []
        for a in range(t % 2, n, 2):
            i, j = a, (a + 1) % n
            for _ in range(8):
                g = int(rng.integers(3))
                u, v = (i, j) if rng.integers(2) else (j, i)
                ops.append((g, u, v))
        lays.append(ops)
        st.gate(ops)
    unfixed = 0
    for ell in range(1, n // 2 + 1):
        if all(st.block_entropy([(s + k) % n for k in range(ell)]) == ell for s in range(n)):
            unfixed = ell
        else:
            break
    rows = []

    def row(t):
        rows.append({"layers_run": t, "fixed": int(st.r),
                     "block": {str(ell): float(np.mean([st.block_entropy([(s + k) % n for k in range(ell)]) / ell
                                                        for s in range(n)])) for ell in (1, 4, 8)}})

    row(0)
    for t, ops in enumerate(reversed(lays), 1):
        st.gate([(g, u, v) for g, u, v in reversed(ops)])          # the tableau carries no signs: S and its inverse act alike
        if t % 3 == 0:
            row(t)
    return {"n": n, "layers": layers, "largest_block_exactly_unfixed_at_start": unfixed, "rows": rows}


# ---------------------------------------------------------------------------------------------- report
def report():
    r = {"spread": spread(), "in_a_row": in_a_row(), "record_condition": later_choice(False),
         "fixed_at_start": later_choice(True), "code_state": code_state(), "unscramble": unscramble()}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_one_event_sees_any_check_it_reaches():
    s, w = rep()["spread"], rep()["in_a_row"]
    assert s["without_helper_largest_difference"] < 1e-12
    assert abs(s["helper_is_0_born"] - 0.5) < 1e-12 and abs(s["helper_is_0"] - 1) < 1e-12
    assert abs(s["departures"][0] - 1) < 1e-9 and max(s["departures"][1:]) < 1e-9
    assert w["x1_x2_fair_and_independent"] < 1e-12 and abs(w["t_is_x1_plus_x2"] - 1) < 1e-12
    assert abs(w["helper_is_0_born"] - 0.5) < 1e-12 and abs(w["helper_is_0"] - 1) < 1e-12


def test_a_record_condition_carries_a_later_choice_backwards():
    c = rep()["record_condition"]
    assert abs(c["Z"]["helper_is_0"] - 1) < 1e-12 and abs(c["X"]["helper_is_0"] - 0.5) < 1e-12
    assert c["largest_change_for_the_rest"] > 0.01


def test_a_condition_on_the_start_does_not():
    c, k = rep()["fixed_at_start"], rep()["code_state"]
    assert abs(c["Z"]["helper_is_0"] - 1) < 1e-12 and abs(c["X"]["helper_is_0"] - 1) < 1e-12
    assert c["largest_change_for_the_rest"] < 1e-12
    assert abs(c["Z"]["five_records_even"] - 1) < 1e-12 and abs(c["X"]["five_records_even"] - 0.5) < 1e-12
    assert k["three_sites_largest_difference"] < 1e-12 and abs(k["helper_is_0"] - 1) < 1e-12


def test_gates_bring_hidden_bits_into_reach():
    u = rep()["unscramble"]
    rows = u["rows"]
    assert all(x["fixed"] == u["n"] for x in rows)
    assert rows[0]["block"]["1"] == 1.0 and rows[0]["block"]["8"] == 1.0 and rows[-1]["block"]["8"] == 0.0
    assert u["largest_block_exactly_unfixed_at_start"] == 14
    b = [x["block"]["8"] for x in rows]
    assert all(b[i + 1] < b[i] for i in range(len(b) - 6, len(b) - 1))   # the last 15 layers; earlier it wanders within 0.01


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_choices.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
