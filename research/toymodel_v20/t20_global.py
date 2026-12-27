#!/usr/bin/env python3
"""
toymodel_v20, stage S13: the condition as one statement about the whole history, and Born's rule.

S12 (t20_signal.py): a tilt toward agreement cannot be a local rule.  What survives is a condition C on the whole
history, with no choice of where it applies.  Here: what such a condition predicts, and what Born's rule is in
this picture.

Definitions.  d-dimensional system, initial state with nothing fixed (rho_0 = 1 / d).  A history h is a sequence
of gates and events; K_h is the product of the gates and of the projectors of the outcomes that occurred.

Exact statements
  E1  Born's rule is counting.  With nothing fixed at the start, the probability of a record is
            P(h) = Tr(K_h^dag K_h) / d ,
      the share of the initial state space that the record leaves.  For classical gates and Z events this is the
      number of initial bit strings compatible with the record, over 2^N.  Every probability of ordinary quantum
      theory is a ratio of two such counts (a prepared state is an earlier part of the record).  So in this picture
      Born's rule is not a separate postulate: it says that every part of the unfixed initial state counts equally.
      What is postulated instead is that nothing is fixed at the start.
  E2  A condition on the whole history reweights histories and nothing else:  P(h | C) = P(h and C) / P(C).  It is
      a probability over ordinary histories, so records are consistent and there are no loops.
  E3  The departure from Born's rule.  For an outcome k of an event with Born weight p_k,
            P(k | C) = p_k L_k / sum_j p_j L_j ,     L_k = P(C | k) ,
      the chance that the rest of the history meets the condition given k.  An outcome is favoured by exactly the
      factor by which it makes the condition likelier.  For a tilt w the same holds with L_k the mean weight.
  E4  The part of the condition that lies before the event changes nothing: it is a different prepared state, and
      Born's rule holds for that state.  Only the part of C that lies after the event departs from Born's rule.
  E5  If the outcome is uncorrelated with the condition (L_k the same for all k), Born's rule holds exactly.

Results
  1. (Exact numerics) E1 on random circuits of 4 qubits with 3 events: Tr(K^dag K) / d equals the product of the
     Born weights along the history to 1e-15; on classical circuits of 6 bits it equals the count of compatible
     initial strings over 64.
  2. (Exact numerics) E3 and E4.  A qubit prepared in |+>, measured in Z (outcome k), turned by an angle theta,
     and then conditioned to agree with a definite tile.  Born's rule gives 1/2.
            theta                    0        pi/6     pi/4     pi/3     pi/2
            P(k = 0 | C), pure       1        0.933    0.854    0.750    0.500
            with a tilt w = 3        0.750    0.717    0.677    0.625    0.500
     and the formula of E3 to 1e-15.  With the condition applied before the event the outcome is that of Born's rule
     for the conditioned state, by construction (here the state |0>, whatever theta).  At theta = pi/2 the record has been turned away from what the condition
     asks, and nothing is left of the departure.
  3. (Exact numerics) E3 against a direct sum over histories on 20 random 3-qubit circuits: agreement to 1e-15; the
     mean departure from Born's weight in those circuits is 0.14.
  4. (Reading: the prediction.)  If the world is conditioned as a whole to form, an outcome is favoured in proportion
     to how much likelier it makes the forming still to come, and only that.  Three consequences.
       (a) Where outcomes do not bear on later agreement, Born's rule is exact.  On the tree of S9 every tile type
           asks the same number of links of its children, so the type of a formed tile is such an outcome.
       (b) Where they do bear on it, the departure is the likelihood ratio, and it is undone by anything that turns
           the record before the condition applies (item 2).  A stable record that later agreements depend on is
           what would show it.
       (c) It is a selection among ordinary histories: the past is never rewritten, and "now" is not needed.  The
           picture of a bit of the first state being flipped at each event is the same statement as "the initial
           state given the record so far", which changes as the record grows (S0 to S4).
  5. (What it does not do.)  It does not make single outcomes definite beyond what conditioning gives, and it does
     not say what the condition is.  With the perfect tiling as the condition, (a) says most of its outcomes are
     neutral; the departures sit only at free bits whose partners are far away (S12).  And it has no relativistic
     form yet: "the part of C after the event" uses an order of events.

Not done: an estimate of L for any real apparatus; the condition stated without an order of events; whether a
condition can be chosen so that departures vanish for all local observers (then it would be unobservable, and
would be a way of saying where the initial state came from and nothing more).

Run:  python3 t20_global.py    (`--tests-only` for the checks only; a second)
"""
from __future__ import annotations

import itertools
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
I2 = np.eye(2)
P0, P1 = np.diag([1.0, 0.0]).astype(complex), np.diag([0.0, 1.0]).astype(complex)


def on(op, i, n):
    out = np.array([[1.0 + 0j]])
    for s in range(n):
        out = np.kron(out, op if s == i else I2)
    return out


def haar(d, rng):
    q, r = np.linalg.qr(rng.normal(size=(d, d)) + 1j * rng.normal(size=(d, d)))
    return q * (np.diag(r) / np.abs(np.diag(r)))


def born_is_counting(seed, n=4):
    rng = np.random.default_rng(seed)
    d = 2 ** n
    rho, K, prod = np.eye(d, dtype=complex) / d, np.eye(d, dtype=complex), 1.0
    for _ in range(3):
        U = haar(d, rng)
        rho, K = U @ rho @ U.conj().T, U @ K
        i = int(rng.integers(n))
        p0 = float(np.real(np.trace(on(P0, i, n) @ rho)))
        k = 0 if rng.random() < p0 else 1
        P = on(P0 if k == 0 else P1, i, n)
        prod *= p0 if k == 0 else 1 - p0
        rho = P @ rho @ P
        rho /= np.trace(rho)
        K = P @ K
    return abs(float(np.real(np.trace(K.conj().T @ K))) / d - prod)


def classical_counting(seed, n=6):
    rng = np.random.default_rng(seed)
    steps = []
    for _ in range(8):
        a, b, c = rng.choice(n, 3, replace=False)
        steps.append(("toffoli" if rng.random() < 0.5 else "cnot", int(a), int(b), int(c), int(rng.integers(n))))

    def run(bits):
        bits, rec = list(bits), []
        for g, a, b, c, m in steps:
            if g == "cnot":
                bits[b] ^= bits[a]
            else:
                bits[c] ^= bits[a] & bits[b]
            rec.append(bits[m])
        return tuple(rec)

    record = run(rng.integers(2, size=n))
    count = sum(run(s) == record for s in itertools.product((0, 1), repeat=n))
    d = 2 ** n
    K = np.eye(d)
    idx = np.array(list(itertools.product((0, 1), repeat=n)))
    for (g, a, b, c, m), r in zip(steps, record):
        new = idx.copy()
        if g == "cnot":
            new[:, b] ^= idx[:, a]
        else:
            new[:, c] ^= idx[:, a] & idx[:, b]
        perm = new @ (2 ** np.arange(n - 1, -1, -1))
        U = np.zeros((d, d))
        U[perm, np.arange(d)] = 1
        P = np.diag((idx[:, m] == r).astype(float))
        K = P @ U @ K
    return count / d, float(np.trace(K.T @ K)) / d


def ry(theta):
    c, s = math.cos(theta / 2), math.sin(theta / 2)
    return np.array([[c, -s], [s, c]], dtype=complex)


def conditioned(theta, w=math.inf, before=False):
    """P(k = 0 | C) for a qubit in |+>, measured in Z, turned by theta, then asked to agree with a definite tile |0>
    (weight w for agreeing, 1 for not; w = inf is the pure condition).  before: the condition comes first."""
    plus = np.array([1, 1], dtype=complex) / math.sqrt(2)
    rho = np.outer(plus, plus.conj())
    wa, wd = (1.0, 0.0) if math.isinf(w) else (w, 1.0)
    R = ry(theta)

    def cond(r):
        return wa * P0 @ r @ P0 + wd * P1 @ r @ P1                 # agreeing with |0> is being 0

    if before:
        r = cond(R @ rho @ R.conj().T)
        r = r / np.trace(r)
        return float(np.real(np.trace(P0 @ r))), float(np.real(np.trace(P0 @ r)))
    out, born = [], []
    for Pk in (P0, P1):
        r = Pk @ rho @ Pk
        born.append(float(np.real(np.trace(r))))
        out.append(float(np.real(np.trace(cond(R @ r @ R.conj().T)))))
    c2, s2 = math.cos(theta / 2) ** 2, math.sin(theta / 2) ** 2
    L = [wa * c2 + wd * s2, wa * s2 + wd * c2]
    formula = born[0] * L[0] / (born[0] * L[0] + born[1] * L[1])
    return out[0] / sum(out), formula


def brute_force(seed, n=3):
    """E3 on a random circuit: event on qubit 0, a gate, then the condition that qubits 1 and 2 are both 0."""
    rng = np.random.default_rng(seed)
    d = 2 ** n
    U1, U2 = haar(d, rng), haar(d, rng)
    rho = U1 @ (np.eye(d) / d) @ U1.conj().T
    rho = on(P0, 1, n) @ rho @ on(P0, 1, n)
    rho /= np.trace(rho)                                           # a prepared state: an earlier event
    C = on(P0, 1, n) @ on(P0, 2, n)
    joint, p, L = [], [], []
    for Pk in (on(P0, 0, n), on(P1, 0, n)):
        r = Pk @ rho @ Pk
        pk = float(np.real(np.trace(r)))
        after = U2 @ r @ U2.conj().T
        joint.append(float(np.real(np.trace(C @ after))))
        p.append(pk)
        L.append(joint[-1] / pk)
    return abs(joint[0] / sum(joint) - p[0] * L[0] / (p[0] * L[0] + p[1] * L[1])), abs(joint[0] / sum(joint) - p[0])


def report():
    out = {"born_counting": max(born_is_counting(s) for s in range(20))}
    cc = [classical_counting(s) for s in range(20)]
    out["classical_counting"] = max(abs(a - b) for a, b in cc)
    out["classical_examples"] = cc[:3]
    thetas = [0.0, math.pi / 6, math.pi / 4, math.pi / 3, math.pi / 2]
    out["pure"] = [conditioned(t) for t in thetas]
    out["tilt3"] = [conditioned(t, 3.0) for t in thetas]
    out["before"] = [conditioned(t, before=True) for t in thetas]
    bf = [brute_force(s) for s in range(20)]
    out["brute_force"] = max(a for a, _ in bf)
    out["brute_departure"] = float(np.mean([b for _, b in bf]))
    for k, v in out.items():
        print(k, v if not isinstance(v, list) else [tuple(round(x, 4) for x in t) for t in v])
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_born_is_counting():
    assert rep()["born_counting"] < 1e-13 and rep()["classical_counting"] < 1e-13


def test_departure_is_the_likelihood_ratio():
    for row in rep()["pure"] + rep()["tilt3"]:
        assert abs(row[0] - row[1]) < 1e-13
    assert rep()["brute_force"] < 1e-13 and rep()["brute_departure"] > 0.01
    pure = [r[0] for r in rep()["pure"]]
    assert abs(pure[0] - 1) < 1e-13 and abs(pure[-1] - 0.5) < 1e-13 and abs(pure[3] - 0.75) < 1e-13
    assert abs(rep()["tilt3"][0][0] - 0.75) < 1e-13


def test_a_condition_before_the_event_is_a_prepared_state():
    for (a, _), (after, _) in zip(rep()["before"][1:], rep()["pure"][1:]):
        assert abs(a - 1) < 1e-13 and after < 1 - 1e-3          # before: Born's rule for the conditioned state |0>; after: a departure that depends on theta


def run_tests():
    tests = [test_born_is_counting, test_departure_is_the_likelihood_ratio, test_a_condition_before_the_event_is_a_prepared_state]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_global.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
