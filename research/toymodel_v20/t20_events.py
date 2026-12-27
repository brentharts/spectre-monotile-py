#!/usr/bin/env python3
"""
toymodel_v20, stages S0 to S2: events that fix bits of the initial state.

The idea (PLAN.md): the initial state is not given.  It starts with nothing fixed.  A measurement is an event that
fixes a bit of it, and "now" is how much has been fixed.  Here the idea is put in the smallest setting where it is
exact: stabilizer states.

Definitions.  N qubits on a ring.  A state is a list of r independent, commuting Pauli operators whose values are
fixed ("fixed bits"); the other N - r bits are free, and the entropy is N - r.  r = 0 is the maximally mixed state.
Signs are not carried: which operators are fixed does not depend on the outcomes.
  dynamics    layers of two-qubit gates on a brickwork, each a random product of 8 of H, S, CNOT (reversible);
              events after every layer but the last, so that the two ends of a circuit are alike
  event       a Pauli operator m is measured.  Three kinds, and no others:
                fix        m commutes with every fixed bit and is not a product of them: one more bit is fixed
                replace    m does not commute with some fixed bit: m takes the place of one of them
                known      m is a product of fixed bits: nothing changes, the outcome was determined
  the initial state, given the record    the same circuit run backwards from nothing fixed (the operator K^dag K
              for the record's K); "now" is K K^dag.
  local entropy of a block A              |A| - (number of independent fixed bits supported inside A)

Results (rings of 48, 192 layers, 10 circuits each; single-site Z events with probability p per site per layer)
  1. (Exact) Each event changes the number of fixed bits by +1 (fix) or 0 (replace, known), never by -1; the entropy
     of the initial state given the record equals the entropy now (checked against density matrices on 4 qubits,
     and on every circuit here).  In the three-way split, "fix" is the reading of PLAN.md Section 1, and "replace"
     is the other one: a bit that was fixed is given up for a new one.
  2. (Numeric; a known transition, reproduced) How many bits get fixed.
            p                        0.02     0.05     0.1      0.16     0.25     0.4
            bits still free at the end   27.9     15.6     3.8      0        0        0
            events                      179      457      920      1460     2300     3720
            share that fix              0.113    0.071    0.048    0.033    0.021    0.013
            share that replace          0.876    0.902    0.898    0.863    0.801    0.734
            share already known         0.011    0.027    0.054    0.104    0.178    0.253
     Below a rate near 0.1 to 0.16 the events do not reach the initial state within the run: bits stay free (28 of
     48 at p = 0.02).  Above it everything gets fixed.  At every rate most events replace: 73% to 90%.  An event
     that fixes a new bit is the rare kind, at most 11%, and at high rates a quarter were already known.  (This is the purification transition of
     monitored circuits; the reading in terms of the initial state is the point here.)
  3. (Exact by symmetry, and Numeric) No arrow.  The initial state given the record has the same distribution as the
     state now, because the reversed circuit is a circuit of the same ensemble.  Local entropy per site in blocks
     of 1, 4 and 24, at p = 0.25:   initial 0.640, 0.254, 0.050; now 0.629, 0.215, 0.029 (10 circuits).   So the record orders the beginning exactly as much
     as the present, and no more: a past of low entropy does not come out of conditioning.  (If the circuit ends
     with events and begins with gates, "now" is locally more ordered, 0.385 against 0.640 on single sites: the
     only difference between the ends is where the last event was.)  What tells the two ends
     apart is only which end started with nothing fixed, and that is put in (one bit, by the rule of v15).
  4. (Numeric) A relational event.  If the event asks two neighbours whether they agree (Z Z) and not what each one
     is, the same table at p = 0.25 leaves no bit free at the end, as single-site events do.  Nothing separates the two here.
  5. (Reading) "Each event lowers the entropy of the initial state" is true in the weak sense (never raises it) and
     false as "one bit per event".  Most events overwrite a bit that was fixed, at every rate, because the dynamics
     turns the fixed bits between events; at low rates the dynamics hides the initial state from the events
     altogether.  The second reading of PLAN.md Section 1 (replace) is the common case and the first (fix) the rare
     one.  And conditioning has no arrow.

Not done: outcomes with unequal weights (beyond stabilizer states, where Born's rule is not flat); Bell and GHZ in
this language (S3); a rule that chooses what an event asks; any geometry.

Run:  python3 t20_events.py    (`--tests-only` for the checks only; about 15 seconds)
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def _ints(X, Z, cols=None):
    """Rows of [X | Z] (restricted to the sites cols) as Python integers."""
    if cols is not None:
        X, Z = X[:, cols], Z[:, cols]
    A = np.concatenate([X, Z], axis=1).astype(np.uint8)
    return [int.from_bytes(np.packbits(row).tobytes(), "big") for row in A]


def gf2_rank(vs):
    basis = []
    for v in vs:
        for b in basis:
            v = min(v, v ^ b)
        if v:
            basis.append(v)
    return len(basis)


class State:
    def __init__(self, n):
        self.n, self.r = n, 0
        self.X = np.zeros((n, n), dtype=np.uint8)
        self.Z = np.zeros((n, n), dtype=np.uint8)
        self.kinds = {"fix": 0, "replace": 0, "known": 0}

    def gate(self, ops):
        X, Z = self.X, self.Z
        for g, i, j in ops:
            if g == 0:
                X[:, i], Z[:, i] = Z[:, i].copy(), X[:, i].copy()
            elif g == 1:
                Z[:, i] ^= X[:, i]
            else:
                X[:, j] ^= X[:, i]
                Z[:, i] ^= Z[:, j]

    def measure(self, mx, mz):
        r = self.r
        anti = (self.X[:r] @ mz + self.Z[:r] @ mx) % 2
        idx = np.flatnonzero(anti)
        if len(idx):
            a = idx[0]
            for b in idx[1:]:
                self.X[b] ^= self.X[a]
                self.Z[b] ^= self.Z[a]
            self.X[a], self.Z[a] = mx, mz
            kind = "replace"
        else:
            rows = _ints(self.X[:r], self.Z[:r])
            m = int.from_bytes(np.packbits(np.concatenate([mx, mz]).astype(np.uint8)).tobytes(), "big")
            if gf2_rank(rows + [m]) == r:
                kind = "known"
            else:
                self.X[r], self.Z[r] = mx, mz
                self.r += 1
                kind = "fix"
        self.kinds[kind] += 1
        return kind

    def free(self):
        return self.n - self.r

    def block_entropy(self, sites):
        rest = [s for s in range(self.n) if s not in set(sites)]
        inside = self.r - gf2_rank(_ints(self.X[: self.r], self.Z[: self.r], rest))
        return len(sites) - inside

    def local_entropy(self, ell):
        return float(np.mean([self.block_entropy(list(range(a, a + ell))) for a in range(0, self.n, ell)]) / ell)


def pauli(n, sites, kind="Z"):
    mx, mz = np.zeros(n, dtype=np.uint8), np.zeros(n, dtype=np.uint8)
    for s in sites:
        (mz if kind == "Z" else mx)[s % n] = 1
    return mx, mz


def circuit(n, layers, p, rng, relational=False):
    """A list of layers; each is (gate ops in order, list of measured operators)."""
    out = []
    for t in range(layers + 1):                                    # a last layer of gates and no events: both ends alike
        ops = []
        for a in range(t % 2, n, 2):
            i, j = a, (a + 1) % n
            for _ in range(8):
                g = int(rng.integers(3))
                u, v = (i, j) if rng.integers(2) else (j, i)
                ops.append((g, u, v))
        ms = [pauli(n, [s, s + 1] if relational else [s]) for s in range(n) if rng.random() < p] if t < layers else []
        out.append((ops, ms))
    return out


def forward(n, circ):
    st = State(n)
    trace = []
    for ops, ms in circ:
        st.gate(ops)
        for mx, mz in ms:
            before = st.r
            st.measure(mx, mz)
            assert st.r - before in (0, 1)
        trace.append(st.free())
    return st, trace


def backward(n, circ):
    """The initial state given the record: the layers in reverse, events before gates, gates undone in reverse order
    (H, S and CNOT are their own inverses when signs are dropped)."""
    st = State(n)
    for ops, ms in reversed(circ):
        for mx, mz in reversed(ms):
            st.measure(mx, mz)
        st.gate(list(reversed(ops)))
    return st


# ---------------------------------------------------------------- check against density matrices
def _dm_check(seed, n=4, layers=6, p=0.4):
    rng = np.random.default_rng(seed)
    circ = circuit(n, layers, p, rng)
    st, _ = forward(n, circ)
    I2 = np.eye(2)
    Hm = np.array([[1, 1], [1, -1]]) / np.sqrt(2)
    Sm = np.diag([1, 1j])
    P0, P1 = np.diag([1.0, 0.0]), np.diag([0.0, 1.0])

    def on(op, i):
        m = np.array([[1.0]])
        for s in range(n):
            m = np.kron(m, op if s == i else I2)
        return m

    def cnot(i, j):
        return on(P0, i) + on(P1, i) @ on(np.array([[0, 1], [1, 0]]), j)

    K = np.eye(2 ** n, dtype=complex)
    rho = np.eye(2 ** n, dtype=complex) / 2 ** n
    for ops, ms in circ:
        for g, i, j in ops:
            U = on(Hm, i) if g == 0 else on(Sm, i) if g == 1 else cnot(i, j)
            rho, K = U @ rho @ U.conj().T, U @ K
        for mx, mz in ms:
            i = int(np.flatnonzero(mz)[0])
            pr = float(np.real(np.trace(on(P0, i) @ rho)))
            P = on(P0, i) if rng.random() < pr else on(P1, i)
            rho = P @ rho @ P
            rho /= np.trace(rho)
            K = P @ K
    now = np.linalg.matrix_rank(rho, tol=1e-9)
    ini = np.linalg.matrix_rank(K.conj().T @ K, tol=1e-9)
    return st.free(), int(round(np.log2(now))), int(round(np.log2(ini))), backward(n, circ).free()


def report(n=48, layers=192, nc=10):
    out = {"rates": [], "n": n, "layers": layers}
    for p in (0.02, 0.05, 0.1, 0.16, 0.25, 0.4):
        rows = []
        for s in range(nc):
            rng = np.random.default_rng(1000 * s + int(1000 * p))
            circ = circuit(n, layers, p, rng)
            st, trace = forward(n, circ)
            ev = sum(st.kinds.values())
            row = {"free": st.free(), "events": ev, **{k: v / max(ev, 1) for k, v in st.kinds.items()}}
            if abs(p - 0.25) < 1e-9:
                bk = backward(n, circ)
                row.update(free_initial=bk.free(), now=[st.local_entropy(e) for e in (1, 4, 24)], initial=[bk.local_entropy(e) for e in (1, 4, 24)])
            rows.append(row)
        agg = {"p": p, "free": float(np.mean([r["free"] for r in rows])), "events": float(np.mean([r["events"] for r in rows]))}
        for k in ("fix", "replace", "known"):
            agg[k] = float(np.mean([r[k] for r in rows]))
        if "now" in rows[0]:
            agg["now"] = [float(x) for x in np.mean([r["now"] for r in rows], axis=0)]
            agg["initial"] = [float(x) for x in np.mean([r["initial"] for r in rows], axis=0)]
            agg["free_matches"] = all(r["free"] == r["free_initial"] for r in rows)
        out["rates"].append(agg)
        print({k: (float("%.3g" % v) if isinstance(v, float) else v) for k, v in agg.items()}, flush=True)
    zz = []
    for s in range(nc):
        st, _ = forward(n, circuit(n, layers, 0.25, np.random.default_rng(77 + s), relational=True))
        zz.append(st.free())
    out["relational_free"] = float(np.mean(zz))
    out["dm"] = [_dm_check(s) for s in range(6)]
    print("relational", out["relational_free"], "dm", out["dm"], flush=True)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_against_density_matrices():
    for a, b, c, d in rep()["dm"]:
        assert a == b == c == d, (a, b, c, d)


def test_three_kinds_and_a_transition():
    r = {x["p"]: x for x in rep()["rates"]}
    for x in r.values():
        assert abs(x["fix"] + x["replace"] + x["known"] - 1) < 1e-9
    assert r[0.02]["free"] > 0.3 * rep()["n"] and r[0.02]["replace"] > 0.8
    assert r[0.4]["free"] < 0.5 and r[0.4]["known"] > 0.2 and all(x["replace"] > 0.7 for x in r.values())
    assert r[0.02]["free"] > r[0.05]["free"] > r[0.1]["free"] >= r[0.25]["free"]


def test_no_arrow():
    x = [y for y in rep()["rates"] if "now" in y][0]
    assert x["free_matches"]
    assert np.abs(np.array(x["now"]) - np.array(x["initial"])).max() < 0.06


def run_tests():
    tests = [test_against_density_matrices, test_three_kinds_and_a_transition, test_no_arrow]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_events.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
