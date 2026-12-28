#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (seventh test): the origin of the lapse.  Is a local rate of events a lapse?

t20_backreaction.py and t20_fall.py: a link variable that scales the whole local energy (a lapse) follows the
relative entropy, attracts and makes matter fall; it was put in by hand.  v20 is a model of events.  Here: whether
a lapse is already there as the local rate of events, what in the order of events ties neighbouring rates
together, and what is still missing.

Kill condition (set before the run): the route stops if matter does not fall toward the place where events are
rarer, with the acceleration - a D / m of t20_fall.py.

Definitions.
  Event of a bond.  The gate G_k(t) = exp(-i t e_k), e_k = b_k + (s_k + s_k+1) / 2 the energy at the cut of
  t20_backreaction.py: the agreement of the two sites and half of each site's own term.  A site's own term is thus
  advanced by the events of its two bonds.
  Rate.  In each step every bond has one event, of duration dt N_k (steps), or it has an event of duration dt / q
  with probability q N_k (chance), q = 0.5.  N_k = 1 + a (k + 1/2 - x_c), a = 0.006, chain of 240 sites, h = 2; the
  packet of t20_fall.py (width 20), at rest at x_c; acceleration from a fit of the centre of its probability over
  0 <= t <= 20.  The energy of the packet is its expectation in the Hamiltonian sum N_k e_k.
  Order of events (for gates that are not small, as in the forming history of t20_choices.py).  A brickwork of
  two-site gates has a fixed order: the n-th gate of a bond comes after the gates of its two neighbours that
  precede it in the brickwork.  tau_k is the number of gates done on bond k.  In each step every bond whose next
  gate is allowed is done with probability p_k.

Exact statements
  E1  A local rate of events is a lapse: to first order in dt, events of duration dt N_k are the evolution with
      sum_k N_k e_k.  The rate multiplies whole events, so it couples to everything an event does: the site term
      through the mean of the rates of its two bonds, as in t20_backreaction.py.  A change of the strength of
      agreement is a change of what an event is, not of how often it happens.
  E2  A uniform change of the rate is a change of the unit of time and changes no history.
  E3  The state after a set of events depends on the events and their order of precedence only, not on the
      steps in which they were done: the formed state does not depend on the rates.
  E4  With a fixed order of precedence, neighbouring bonds stay within one gate of each other: an even bond is
      level with each neighbour or one gate ahead of it.  So the rates of events are not free.

Results (see results_rate.json)
  1. (Numeric) Fall of the packet, acceleration over the gradient a.  Evolution with sum N_k e_k: -7.273.  Events
     of duration dt N_k, dt = 0.05: -7.260, the energy of the packet changed by -0.5 per cent.
  2. (Numeric, Negative for coarse events) Events by chance, 32 histories each:
            duration of an event dt / q      0.1        0.025      0.00625    0.0015625
            acceleration over a              +1.65      -2.27      -5.54      -6.84
            (standard error)                 0.22       0.15       0.09       0.02
            energy of the packet lost        90 %       51 %       18 %       5.7 %
     The fall and the lapse are recovered only as the events become small (the difference from -7.273 falls by 4
     when the duration does, in the last two columns).  Events of finite size that happen by chance are noise
     in time, and they destroy the packet before it falls: the heating of toymodel_v18 again.
  3. (Exact numerics) E3: ring of 24, scrambled by 24 layers and run back with the gates of each bond done by
     chance at uniform rate 0.5, at rate 0.5 with four bonds at 0.1, and at random rates between 0.1 and 0.9: in all
     three every site ends fixed (24 of 24).  Steps needed: 84, 291, 231.
  4. (Numeric) E4 and what follows.  Ring of 400 bonds, p = 0.5, 40000 steps: 0.1467 gates a step on every bond.
     With p = p_slow on 4 neighbouring bonds:
            p_slow                         0.4        0.3        0.2        0.1
            gates a step, far away         0.1397     0.1101     0.0735     0.0351
            gates a step, slow place       0.1397     0.1097     0.0733     0.0350
            gates ahead, 50 bonds away     6          12         18         20
            gates ahead, 200 bonds away    18         49         66         82
     Every bond ends at the rate of the slowest place, and the surroundings are ahead of it by an amount that
     grows with the distance and is not proportional to the slowing.

Reading.  A lapse does not have to be added to a model of events: it is the local rate of events, it couples
to everything because it multiplies whole events, and matter falls toward where events are rarer.  Three limits.
(1) This holds for small events at a definite rate.  Events of finite size that occur by chance heat the matter
and the fall is lost; the kill condition is met for them, and not met in the limit of small events.  (2) The order
of precedence of the events ties neighbouring rates together, which is the kind of coupling between neighbouring
lapses that t20_backreaction.py put in by hand; but it is a limit of one gate between neighbours and not an
elastic energy, so a slow place slows everything to its own rate, and the delay around it is not proportional to
its cause.  (3) Nothing here makes events rarer where energy is.  So the kinematics of the lapse is found in the
events; its law is not.

Run:  python3 t20_rate.py    (`--tests-only` for the checks only; about two minutes)
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_events as EV  # noqa: E402
import t20_fall as FL  # noqa: E402

H, NS, AGRAD, WIDTH, DT, T, Q = 2.0, 240, 0.006, 20.0, 0.05, 20.0, 0.5


# ---------------------------------------------------------------------------------------------- E1: fall under events
def bond_blocks(N, h):
    """4 x 4 Majorana matrices of e_k on the operators 2k .. 2k+3."""
    B = np.zeros((N - 1, 4, 4))
    for k in range(N - 1):
        wl = 1.0 if k == 0 else 0.5
        wr = 1.0 if k == N - 2 else 0.5
        B[k, 0, 1], B[k, 1, 2], B[k, 2, 3] = 2 * h * wl, 2.0, 2 * h * wr
    return B - np.transpose(B, (0, 2, 1))


def gates(B, theta):
    """exp(B_k theta_k) for every bond."""
    e, V = np.linalg.eigh(1j * B)
    return np.real(np.einsum("kij,kj,klj->kil", V, np.exp(-1j * e * theta[:, None]), V.conj()))


def packet(N, h, lapse):
    B = bond_blocks(N, h)
    A = np.zeros((2 * N, 2 * N))
    for k in range(N - 1):
        A[2 * k:2 * k + 4, 2 * k:2 * k + 4] += lapse[k] * B[k]
    e, U = np.linalg.eigh(1j * A)
    Up = U[:, e > 0]
    pos = np.repeat(np.arange(N), 2).astype(float)
    env = np.exp(-(pos - N // 2) ** 2 / (2 * WIDTH ** 2))
    amps = [Up.conj().T @ (env * np.where(np.arange(2 * N) % 2 == 0, 1.0, sg * 1j)) for sg in (1, -1)]
    amp = max(amps, key=np.linalg.norm)
    return Up @ (amp / np.linalg.norm(amp)), pos, 1j * A


def apply(u, O, mask=None):
    """One step: the events of the even bonds, then of the odd bonds."""
    N = len(u) // 2
    ev, od = O[0::2], O[1::2]
    if mask is not None:
        I = np.eye(4)
        ev = np.where(mask[0::2, None, None], ev, I)
        od = np.where(mask[1::2, None, None], od, I)
    u = np.einsum("mij,mj->mi", ev, u.reshape(N // 2, 4)).reshape(-1)
    mid = np.einsum("mij,mj->mi", od, u[2:-2].reshape(N // 2 - 1, 4)).reshape(-1)
    return np.concatenate([u[:2], mid, u[-2:]])


def fall_under_events(mode, seed=0, q=Q, dt=DT):
    """Acceleration over the gradient, and the relative gain of the packet's energy over the run."""
    N = NS
    lapse = 1 + AGRAD * (np.arange(N - 1) + 0.5 - N // 2)
    u, pos, Hm = packet(N, H, lapse)
    B = bond_blocks(N, H)
    rng = np.random.default_rng(seed)
    O = gates(B, dt * lapse) if mode == "steps" else gates(B, np.full(N - 1, dt / q))
    steps = int(round(T / dt))
    every = max(1, steps // 40)
    e0 = float(np.real(u.conj() @ Hm @ u))
    ts, X = [0.0], [float(np.sum(pos * np.abs(u) ** 2))]
    for n in range(1, steps + 1):
        u = apply(u, O, None if mode == "steps" else rng.random(N - 1) < q * lapse)
        if n % every == 0:
            p = np.abs(u) ** 2
            ts.append(n * dt)
            X.append(float(np.sum(pos * p) / np.sum(p)))
    gain = float(np.real(u.conj() @ Hm @ u)) / e0 - 1
    return float(2 * np.polyfit(np.array(ts), np.array(X), 2)[0] / AGRAD), gain


def by_chance(dt, runs=32, seed0=0):
    out = np.array([fall_under_events("chance", seed=seed0 + s, dt=dt) for s in range(runs)])
    return {"dt": dt, "runs": runs, "acceleration": float(out[:, 0].mean()), "sem": float(out[:, 0].std(ddof=1) / np.sqrt(runs)),
            "energy_gain": float(out[:, 1].mean())}


# ---------------------------------------------------------------------------------------------- E3: the formed state
def run_back(seed, rates, n=24, layers=24):
    """Scramble a fixed ring, then undo it with each bond's gates done by chance; returns sites fixed and steps."""
    rng = np.random.default_rng(seed)
    st = EV.State(n)
    for s in range(n):
        st.measure(*EV.pauli(n, [s]))
    per_bond = [[] for _ in range(n)]                               # gates of bond k in the order they were done
    for t in range(layers):
        for a in range(t % 2, n, 2):
            i, j = a, (a + 1) % n
            ops = []
            for _ in range(8):
                g = int(rng.integers(3))
                x, y = (i, j) if rng.integers(2) else (j, i)
                ops.append((g, x, y))
            st.gate(ops)
            per_bond[a].append(ops)
    left = np.array([len(x) for x in per_bond])                     # gates still to undo; the last done is undone first
    chance = np.random.default_rng(seed + 1000)
    steps = 0
    while left.sum() > 0:
        steps += 1
        # the gate of bond k in layer t can be undone when its neighbours' gates of layer t + 1 are undone
        layer = 2 * (left - 1) + (np.arange(n) % 2)                 # layer of the next gate to undo on each bond
        nb = [np.roll(left, 1), np.roll(left, -1)]
        nb_layer = [2 * (x - 1) + ((np.arange(n) + 1) % 2) for x in nb]
        ok = (left > 0) & all_true([(x == 0) | (nl < layer) for x, nl in zip(nb, nb_layer)])
        fire = ok & (chance.random(n) < rates)
        for k in np.flatnonzero(fire):
            st.gate(list(reversed(per_bond[k][left[k] - 1])))
            left[k] -= 1
    fixed = sum(int(st.block_entropy([s]) == 0) for s in range(n))
    return fixed, steps


def all_true(arrs):
    out = arrs[0]
    for a in arrs[1:]:
        out = out & a
    return out


# ---------------------------------------------------------------------------------------------- E4: order of precedence
def heights(p, steps=40000, seed=0):
    n = len(p)
    rng = np.random.default_rng(seed)
    tau = np.zeros(n, dtype=np.int64)
    odd = (np.arange(n) % 2).astype(np.int64)
    ok_range = True
    half = None
    for t in range(steps):
        need = tau + odd                                            # even bonds need neighbours >= tau, odd ones >= tau + 1
        fire = (np.roll(tau, 1) >= need) & (np.roll(tau, -1) >= need) & (rng.random(n) < p)
        tau += fire
        if t % 500 == 0:
            d = np.roll(tau, -1) - tau
            ok_range &= bool(np.all(np.where(odd == 0, (d == -1) | (d == 0), (d == 0) | (d == 1))))
        if t == steps // 2:
            half = tau.copy()
    return tau, (tau - half) / (steps - steps // 2), ok_range


def slow_place(p_slow, n=400, width=4):
    p = np.full(n, 0.5)
    p[:width] = p_slow
    tau, rate, ok = heights(p)
    return {"p_slow": p_slow, "rate_far": float(rate[n // 2 - 20:n // 2 + 20].mean()), "rate_slow": float(rate[:width].mean()),
            "ahead": float(tau[n // 2 - 5:n // 2 + 5].mean() - tau[:width].mean()),
            "ahead_at_50": float(tau[48:52].mean() - tau[:width].mean()), "within_one_gate": ok}


# ---------------------------------------------------------------------------------------------- report
def report():
    ham = FL.fall(H, N=NS, a=AGRAD, w=WIDTH)
    st = fall_under_events("steps")
    n = 24
    spot = np.full(n, 0.5)
    spot[:4] = 0.1
    rnd = np.random.default_rng(5).uniform(0.1, 0.9, n)
    r = {"fall": {"hamiltonian": ham["acceleration_over_a"], "from_momenta": ham["from_dispersion"], "minus_4h": -4 * H,
                  "steps": st[0], "steps_energy_gain": st[1],
                  "chance": [by_chance(0.05), by_chance(0.0125, seed0=500), by_chance(0.003125, seed0=900),
                             by_chance(0.00078125, seed0=1300)]},
         "formed": [dict(zip(("fixed", "steps"), run_back(1, x))) for x in (np.full(n, 0.5), spot, rnd)],
         "uniform": {"rate": float(heights(np.full(400, 0.5))[1].mean())},
         "slow_place": [slow_place(x) for x in (0.4, 0.3, 0.2, 0.1)]}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_matter_falls_toward_where_events_are_rarer():
    f = rep()["fall"]
    assert abs(f["steps"] / f["hamiltonian"] - 1) < 0.01 and abs(f["steps_energy_gain"]) < 0.01
    c = f["chance"]
    gap = [abs(x["acceleration"] - f["hamiltonian"]) for x in c]
    assert all(gap[i] > gap[i + 1] for i in range(3)) and gap[3] < 0.1 * abs(f["hamiltonian"]) and c[3]["acceleration"] < 0
    loss = [-x["energy_gain"] for x in c]
    assert all(loss[i] > loss[i + 1] > 0 for i in range(3)) and loss[0] > 0.5 and loss[3] < 0.1


def test_the_formed_state_does_not_depend_on_the_rates():
    assert all(x["fixed"] == 24 for x in rep()["formed"])
    assert rep()["formed"][1]["steps"] > rep()["formed"][0]["steps"]


def test_a_slow_place_holds_back_what_surrounds_it():
    u = rep()["uniform"]["rate"]
    rows = rep()["slow_place"]
    assert all(x["within_one_gate"] for x in rows)
    assert all(abs(x["rate_far"] - x["rate_slow"]) < 0.01 * x["rate_slow"] and x["rate_far"] < u for x in rows)
    assert all(rows[i]["rate_far"] > rows[i + 1]["rate_far"] and rows[i]["ahead"] < rows[i + 1]["ahead"] for i in range(3))


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_rate.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
