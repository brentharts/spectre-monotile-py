#!/usr/bin/env python3
"""
toymodel_v20, stage S12: does a tilt toward agreement signal?  The test that decides whether the soft condition
of S10 can be a local rule.

Definitions.  Three qubits: A1 and A2 are together (a link), B is far away.  A2 and B share a Bell pair.  A link
event on (A1, A2) asks whether they agree in some basis (Z Z or X X), with Born's weights tilted toward "agree" by
a factor w:  p'(agree) = w p / (w p + 1 - p).  After the event the state is the usual projected one.  B's state
is the average over the outcomes with the tilted weights.  "Signal" is the distance of B's state from what it is
when nothing is done at A (the maximally mixed state), read as B's polarisation.

Results (all Exact numerics, 8-dimensional)
  1. With Born's weights (w = 1) B's state does not depend on anything done at A: polarisation 0 in every case.
  2. With a tilt, if A1 is definite (|0>) and the link asks Z Z, B is polarised along Z by (w - 1) / (w + 1):
            w              1        1.1      3        10       infinity
            polarisation   0        0.048    0.500    0.818    1
     The slope at w = 1 is 1/2: the signal is first order in the tilt.  With A1 = |1> the sign is opposite, so one
     bit is sent by preparing A1.
  3. The same tilt with the link asking X X, or with A1 free (maximally mixed), gives polarisation 0.  So B can
     read off which question was asked at A, or whether A1 was definite.
  4. (Exact) The general statement behind 2 and 3: for a Bell pair, B's state is 1/2 + (p' - 1/2) n.sigma, with n
     the direction asked of its partner, so any departure of the weights from Born's is visible at B, in the
     direction of the question.  A tilt is invisible only when the outcome tilted is independent of the entangled
     partner, as agreement with a free tile is.
  5. (Reading; the kill condition of PLAN.md Section 5e is met) A tilt toward agreement signals at first order
     whenever one side of the link is definite and the other is entangled with something far away.  That is the
     ordinary case in forming: a formed tile and a fresh one whose free bit has a partner elsewhere.  So the soft
     condition is not a local rule that respects no-signalling, and neither is Rule A if it can be switched on
     for some links and not others.  What survives is the condition as a single statement about the whole history,
     applied to every link with no choice: then nobody inside can use it to signal, and its price is a prediction:
     where the world is forming, the statistics of far partners are not Born's (item 2 is the size).
     The forming that needs no tilt at all is the w = 1 column of S10: ordinary quantum theory, with a supply.

Not done: a tilt on both sides at once; whether a global condition can be arranged so that the departures of item 5
cancel on average; a relativistic statement of "the whole history".

Run:  python3 t20_signal.py    (`--tests-only` for the checks only; instant)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
I2 = np.eye(2)
X = np.array([[0, 1], [1, 0]], dtype=complex)
Y = np.array([[0, -1j], [1j, 0]])
Z = np.diag([1.0, -1.0]).astype(complex)


def kron(*ops):
    out = np.array([[1.0 + 0j]])
    for o in ops:
        out = np.kron(out, o)
    return out


def bob(w, a1="zero", link="Z"):
    """B's Bloch vector after a tilted link event on (A1, A2); A2 and B share (|00> + |11>) / sqrt 2."""
    bell = np.zeros(4, dtype=complex)
    bell[0] = bell[3] = 1 / math.sqrt(2)
    rho_a1 = {"zero": np.diag([1.0, 0.0]), "one": np.diag([0.0, 1.0]), "free": I2 / 2}[a1].astype(complex)
    rho = np.kron(rho_a1, np.outer(bell, bell.conj()))
    P = {"Z": Z, "X": X}[link]
    agree = (np.eye(8) + kron(P, P, I2)) / 2
    out = np.zeros((8, 8), dtype=complex)
    for proj, tilt in ((agree, w), (np.eye(8) - agree, 1.0)):
        p = float(np.real(np.trace(proj @ rho)))
        if p > 1e-15:
            out += tilt * proj @ rho @ proj
    out /= np.trace(out)
    rb = out.reshape(4, 2, 4, 2).trace(axis1=0, axis2=2)          # trace out A1 and A2
    return [float(np.real(np.trace(rb @ s))) for s in (X, Y, Z)]


def report():
    out = {"z_link_definite": [], "cases": {}}
    for w in (1.0, 1.1, 3.0, 10.0, 1e12):
        out["z_link_definite"].append({"w": w, "polarisation": bob(w)[2], "formula": (w - 1) / (w + 1)})
    out["slope"] = (bob(1 + 1e-6)[2] - bob(1.0)[2]) / 1e-6
    for name, kw in (("Z link, A1 one", dict(a1="one")), ("X link, A1 zero", dict(link="X")), ("Z link, A1 free", dict(a1="free")), ("X link, A1 free", dict(a1="free", link="X"))):
        out["cases"][name] = bob(3.0, **kw)
    out["born"] = max(abs(v) for kw in (dict(), dict(a1="one"), dict(link="X"), dict(a1="free")) for v in bob(1.0, **kw))
    for k, v in out.items():
        print(k, v)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_born_weights_do_not_signal():
    assert rep()["born"] < 1e-12


def test_a_tilt_signals_at_first_order():
    for x in rep()["z_link_definite"]:
        assert abs(x["polarisation"] - x["formula"]) < 1e-9, x
    assert abs(rep()["slope"] - 0.5) < 1e-5
    c = rep()["cases"]
    assert abs(c["Z link, A1 one"][2] + 0.5) < 1e-12


def test_the_question_can_be_read_at_b():
    c = rep()["cases"]
    for name in ("X link, A1 zero", "Z link, A1 free", "X link, A1 free"):
        assert max(abs(v) for v in c[name]) < 1e-12, name


def run_tests():
    tests = [test_born_weights_do_not_signal, test_a_tilt_signals_at_first_order, test_the_question_can_be_read_at_b]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_signal.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
