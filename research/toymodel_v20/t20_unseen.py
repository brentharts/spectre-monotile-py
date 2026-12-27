#!/usr/bin/env python3
"""
toymodel_v20, stage S14: can a condition on the whole history be unseen by every local observer?

S13 (t20_global.py): a condition C on the whole history reweights histories, and the departure from Born's rule at
an event is a likelihood ratio.  The question left open: is there a condition whose departures vanish for every
local observer.  Then it would be an account of where the initial state came from and nothing more.

Definitions.  A history has n events with outcomes x_1 .. x_n (the record).  P is Born's measure on records, P_C
the measure given the condition (an indicator, or a positive weight).  The departure at event t is the relative
entropy, in bits, of the outcome's distribution given C and the earlier record from Born's, averaged over earlier
records with P_C.  The selection of C is D(P_C || P), which is log2(1 / P(C)) for an indicator.  An observer
holds a set S of events and sees the marginal of P_C on S.  A linear condition is a set of m independent parity
checks on the record (rows of a binary m x n matrix H, the condition being H x = 0); d is the least weight of a
nonzero sum of checks.

Exact statements
  E1  The departures add up to the selection:  sum_t departure_t = D(P_C || P)  (chain rule of relative entropy).
      A condition on the record that removes s bits shows s bits of departure, in whatever order the events
      are taken.
  E2  So a condition on the record with no departure at any event is no condition.
  E3  But the departure need not be where one observer can see it.  If the events are fair and independent (every
      event a fix or a replace: the common case, t20_events.py), a linear condition with least check weight d
      leaves the joint statistics of every set of fewer than d events exactly Born's.  Its selection is m bits.
  E4  The trade (Plotkin's bound for the code spanned by the checks):  d <= n 2^(m-1) / (2^m - 1).  One bit can
      hide from every observer who holds fewer than all n events; many bits from observers who hold fewer than about
      half.  The simplex checks (n = 2^m - 1, d = 2^(m-1)) reach the bound.
  E5  A link that must agree is a check of weight 1 on the link's own record, or 2 on its two tiles.  So the
      forming condition has d <= 2 and is seen by whoever sees one link: the conditions that hide do no forming.
  E6  d counts free outcomes, and a choice of question changes which outcomes are free.  If A and B share a Bell
      pair and both ask Z, their two records are one free bit; if A asks X they are two.  A parity over a, b and r
      other fair bits is a check of weight r on the free outcomes in the first case and r + 2 in the second.

Results
  1. (Exact numerics) E1 on 20 random circuits of 3 qubits (Haar gates, 6 events): the departures add up to the
     selection to 2e-15, for a random indicator and for a random weight.  Mean selection 0.96 bits (indicator)
     and 0.19 bits (weight).
  2. (Exact numerics) E3 on a quantum history: 4 qubits, random Clifford gates, 15 events, each chosen fair (Z, or
     X where Z is known); the 2^15 records all have probability 2^-15.  With the four simplex checks: P(C) = 1/16,
     selection 4 bits; all 6435 sets of 7 events have exactly Born's statistics (largest difference 0); of the 6435
     sets of 8 events, 15 see a departure (1 bit each).  In the order of the events the departures are 0 at the
     first 10 events and at event 12, and 1 bit at events 11, 13, 14, 15.
  3. (Exact numerics) E4.  Simplex checks, m = 2, 3, 4, 5: n = 3, 7, 15, 31 and d = 2, 4, 8, 16, equal to the bound.
     Random checks on n = 24 events, best of 300 draws, m = 1, 2, 4, 6, 8: d = 20, 14, 10, 9, 7 against the bounds
     24, 16, 12, 12, 12.
  4. (Exact numerics) E6, a Bell pair and r = 3 other fair bits, condition: parity of a, b and the three is even.
     B's own outcome is 1/2 for either question of A.  The parity of the three other bits is even with probability
     1 if A asks Z and 1/2 if A asks X: whoever holds those three records reads A's question.  With the condition
     a = 0 alone (weight 1), B's outcome is 0 with probability 1 if A asks Z and 1/2 if A asks X.

Reading.  A condition on the whole history can remove bits from the record and be exactly invisible to every
observer who holds too few records, and it can remove a fixed share of a bit per event that way.  What it cannot
do is make neighbours agree unseen: agreement is a short check.  And the size of the set that sees it is not
fixed by the condition alone: it is counted on the free outcomes, which the questions asked decide.  So a hidden
condition is safe from signalling only if it stays long for every choice of questions.

Run:  python3 t20_unseen.py    (`--tests-only` for the checks only; a few seconds)
"""
import itertools
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
I2 = np.eye(2)
X = np.array([[0, 1], [1, 0]], dtype=complex)
Z = np.diag([1.0, -1.0]).astype(complex)
HAD = np.array([[1, 1], [1, -1]], dtype=complex) / math.sqrt(2)
SG = np.diag([1, 1j])


def on(op, i, n):
    m = np.array([[1.0 + 0j]])
    for k in range(n):
        m = np.kron(m, op if k == i else I2)
    return m


def cnot(i, j, n):
    p0, p1 = (I2 + Z) / 2, (I2 - Z) / 2
    return on(p0, i, n) + on(p1, i, n) @ on(X, j, n)


def haar(d, rng):
    q, r = np.linalg.qr(rng.normal(size=(d, d)) + 1j * rng.normal(size=(d, d)))
    return q * (np.diag(r) / abs(np.diag(r)))


def records(n_ev):
    return np.array(list(itertools.product((0, 1), repeat=n_ev)), dtype=np.int8)


def tree(psi, steps):
    """Probabilities of all records, in the order of itertools.product.  steps: (U, P0, P1)."""
    out = []

    def go(v, t):
        if t == len(steps):
            out.append(float(np.vdot(v, v).real))
            return
        u, p0, p1 = steps[t]
        v = u @ v
        go(p0 @ v, t + 1)
        go(p1 @ v, t + 1)

    go(psi, 0)
    return np.array(out)


def kl_bits(p, q):
    m = p > 0
    return float(np.sum(p[m] * np.log2(p[m] / q[m])))


def departures(P, PC, n_ev):
    """Departure at each event: mean over earlier records (with PC) of D(PC(x_t | earlier) || P(x_t | earlier))."""
    out = []
    for t in range(n_ev):
        a = P.reshape((2 ** t, 2, -1)).sum(axis=2)
        c = PC.reshape((2 ** t, 2, -1)).sum(axis=2)
        tot = 0.0
        for e in range(2 ** t):
            ce = c[e].sum()
            if ce <= 0:
                continue
            tot += ce * kl_bits(c[e] / ce, a[e] / a[e].sum())
        out.append(tot)
    return out


# ---------------------------------------------------------------------------------------------- E1
def chain_rule(seed, n=3, n_ev=6):
    rng = np.random.default_rng(seed)
    d = 2 ** n
    steps = []
    for _ in range(n_ev):
        s = int(rng.integers(n))
        steps.append((haar(d, rng), on((I2 + Z) / 2, s, n), on((I2 - Z) / 2, s, n)))
    psi = np.zeros(d, dtype=complex)
    psi[0] = 1
    P = tree(psi, steps)
    res = {}
    for name, w in (("indicator", (rng.random(len(P)) < 0.5).astype(float)), ("weight", rng.random(len(P)) + 0.1)):
        if w.sum() == 0:
            w[0] = 1
        PC = P * w / np.sum(P * w)
        res[name] = (sum(departures(P, PC, n_ev)), kl_bits(PC, P), -math.log2(np.sum(P * w)))
    return res


# ---------------------------------------------------------------------------------------------- E3
def simplex(m):
    return np.array([[(c >> b) & 1 for c in range(1, 2 ** m)] for b in range(m)], dtype=np.int8)


def min_weight(H):
    m = H.shape[0]
    best = H.shape[1] + 1
    for k in range(1, 2 ** m):
        v = np.zeros(H.shape[1], dtype=np.int64)
        for b in range(m):
            if (k >> b) & 1:
                v += H[b]
        best = min(best, int((v % 2).sum()))
    return best


def plotkin(n, m):
    return (n * 2 ** (m - 1)) // (2 ** m - 1)


def fair_history(seed, n=4, n_ev=15):
    """A quantum history of n_ev fair events: random Clifford gates, then Z on a site, or X where Z is known."""
    rng = np.random.default_rng(seed)
    d = 2 ** n
    psi = np.zeros(d, dtype=complex)
    psi[0] = 1
    steps, v, kinds = [], psi.copy(), []
    for _ in range(n_ev):
        u = np.eye(d, dtype=complex)
        for _ in range(6):
            g = int(rng.integers(3))
            i = int(rng.integers(n))
            if g == 0:
                u = on(HAD, i, n) @ u
            elif g == 1:
                u = on(SG, i, n) @ u
            else:
                j = int((i + 1 + rng.integers(n - 1)) % n)
                u = cnot(i, j, n) @ u
        s = int(rng.integers(n))
        w = u @ v
        for name, op in (("Z", Z), ("X", X)):
            p0 = on((I2 + op) / 2, s, n)
            pr = float(np.vdot(p0 @ w, p0 @ w).real / np.vdot(w, w).real)
            if abs(pr - 0.5) < 1e-9:
                break
        else:
            raise RuntimeError("no fair question")
        kinds.append(name)
        steps.append((u, p0, on((I2 - op) / 2, s, n)))
        v = p0 @ w  # stabilizer state: which questions are fair does not depend on the outcomes
    return psi, steps, kinds


def hidden(seed=0, m=4):
    H = simplex(m)
    n_ev = H.shape[1]
    psi, steps, kinds = fair_history(seed, n_ev=n_ev)
    P = tree(psi, steps)
    R = records(n_ev)
    ok = np.all((R @ H.T) % 2 == 0, axis=1)
    PC = P * ok / np.sum(P * ok)
    d = min_weight(H)
    pw = 1 << np.arange(d)

    def worst(size):
        big, seen = 0.0, 0
        for S in itertools.combinations(range(n_ev), size):
            idx = R[:, S].astype(np.int64) @ pw[:size]
            a = np.bincount(idx, weights=P, minlength=2 ** size)
            c = np.bincount(idx, weights=PC, minlength=2 ** size)
            diff = float(np.abs(a - c).max())
            big = max(big, diff)
            seen += diff > 1e-12
        return big, seen

    below, n_below = worst(d - 1)
    at, n_at = worst(d)
    return {"events": n_ev, "X_questions": kinds.count("X"), "flatness": float(np.abs(P * 2 ** n_ev - 1).max()),
            "P_C": float(np.sum(P * ok)), "selection_bits": kl_bits(PC, P), "d": d,
            "sets_below": math.comb(n_ev, d - 1), "largest_difference_below": below, "sets_seeing_below": int(n_below),
            "sets_at": math.comb(n_ev, d), "sets_seeing_at": int(n_at),
            "departures": [round(x, 12) for x in departures(P, PC, n_ev)]}


# ---------------------------------------------------------------------------------------------- E4
def trade(seed=0, n=24, draws=300):
    rng = np.random.default_rng(seed)
    out = {"simplex": [], "random": []}
    for m in (2, 3, 4, 5):
        H = simplex(m)
        out["simplex"].append({"m": m, "n": H.shape[1], "d": min_weight(H), "bound": plotkin(H.shape[1], m)})
    for m in (1, 2, 4, 6, 8):
        best = 0
        for _ in range(draws):
            best = max(best, min_weight(rng.integers(0, 2, size=(m, n)).astype(np.int8)))
        out["random"].append({"m": m, "n": n, "d": best, "bound": plotkin(n, m)})
    return out


# ---------------------------------------------------------------------------------------------- E6
def choice(r=3):
    """Bell pair A, B and r qubits in |+>, all asked Z except A, who asks Z or X.  Records (a, b, others)."""
    n = 2 + r
    psi = np.zeros(2 ** n, dtype=complex)
    psi[0] = psi[3 << r] = 1 / math.sqrt(2)
    for k in range(r):
        psi = on(HAD, 2 + k, n) @ psi
    out = {}
    for q, op in (("Z", Z), ("X", X)):
        steps = [(np.eye(2 ** n), on((I2 + op) / 2, 0, n), on((I2 - op) / 2, 0, n))]
        steps += [(np.eye(2 ** n), on((I2 + Z) / 2, k, n), on((I2 - Z) / 2, k, n)) for k in range(1, n)]
        P = tree(psi, steps)
        R = records(n)
        res = {}
        for name, ok in (("parity", R.sum(axis=1) % 2 == 0), ("a=0", R[:, 0] == 0)):
            PC = P * ok / np.sum(P * ok)
            res[name] = {"P_C": float(np.sum(P * ok)),
                         "B_is_0": float(PC[R[:, 1] == 0].sum()),
                         "others_even": float(PC[R[:, 2:].sum(axis=1) % 2 == 0].sum())}
        out[q] = res
    return out


# ---------------------------------------------------------------------------------------------- report
def report():
    cr = [chain_rule(s) for s in range(20)]
    err = max(max(abs(c[k][0] - c[k][1]) for k in c) for c in cr)
    err_ind = max(abs(c["indicator"][1] - c["indicator"][2]) for c in cr)
    r = {"chain_rule": {"circuits": 20, "largest_error": err, "indicator_vs_log": err_ind,
                        "mean_selection_indicator": float(np.mean([c["indicator"][1] for c in cr])),
                        "mean_selection_weight": float(np.mean([c["weight"][1] for c in cr]))},
         "hidden": hidden(), "trade": trade(), "choice": choice()}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_departures_add_up_to_the_selection():
    c = rep()["chain_rule"]
    assert c["largest_error"] < 1e-12 and c["indicator_vs_log"] < 1e-12
    assert c["mean_selection_indicator"] > 0.5


def test_a_long_condition_is_unseen_by_small_sets():
    h = rep()["hidden"]
    assert h["flatness"] < 1e-9 and abs(h["P_C"] - 1 / 16) < 1e-12 and abs(h["selection_bits"] - 4) < 1e-9
    assert h["d"] == 8 and h["largest_difference_below"] < 1e-12 and h["sets_seeing_below"] == 0
    assert h["sets_seeing_at"] == 15
    assert abs(sum(h["departures"]) - 4) < 1e-9 and max(h["departures"][:10]) < 1e-12


def test_the_trade_between_bits_and_reach():
    t = rep()["trade"]
    assert all(x["d"] == x["bound"] == 2 ** (x["m"] - 1) for x in t["simplex"])
    assert all(x["d"] <= x["bound"] for x in t["random"])
    assert min_weight(np.eye(3, dtype=np.int8)) == 1  # link events: weight 1


def test_a_choice_of_question_changes_the_reach():
    c = rep()["choice"]
    for q in "ZX":
        assert abs(c[q]["parity"]["B_is_0"] - 0.5) < 1e-12
    assert abs(c["Z"]["parity"]["others_even"] - 1) < 1e-12 and abs(c["X"]["parity"]["others_even"] - 0.5) < 1e-12
    assert abs(c["Z"]["a=0"]["B_is_0"] - 1) < 1e-12 and abs(c["X"]["a=0"]["B_is_0"] - 0.5) < 1e-12


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_unseen.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
