# toymodel_v20: events that fix the initial state

Plan: `PLAN.md`. Labels as in v2 to v19.

| module | stage | what it does | tests | results |
|---|---|---|---|---|
| `t20_events.py` | S0 to S2 | stabilizer states as fixed and free bits; three kinds of event; how many bits get fixed; the beginning against the present | 3 | `results_events.json` |
| `t20_rules.py` | S3, S4 | what an event can do: the budget of free bits, classical gates, GHZ, a supply of free bits | 4 | `results_rules.json` |

## S0 to S2 (`t20_events.py`)

N qubits on a ring. A state is a list of r commuting Pauli operators with fixed values; N − r bits are free; the entropy is N − r. Start with nothing fixed. Random reversible gates on a brickwork; after each layer every site is measured in Z with probability p. An event **fixes** a new bit, **replaces** a fixed one, or was already **known**. The initial state given the record is the circuit run backwards from nothing fixed.

- **Exact.** An event changes the number of fixed bits by +1 or 0, never −1. The initial state given the record has the entropy of the state now. Checked against density matrices on 4 qubits.
- **Numeric** (rings of 48, 192 layers, 10 circuits each):

| p | 0.02 | 0.05 | 0.1 | 0.16 | 0.25 | 0.4 |
|---|---|---|---|---|---|---|
| bits still free at the end | 27.9 | 15.6 | 3.8 | 0 | 0 | 0 |
| events | 179 | 457 | 920 | 1460 | 2300 | 3720 |
| share that fix | 0.113 | 0.071 | 0.048 | 0.033 | 0.021 | 0.013 |
| share that replace | 0.876 | 0.902 | 0.898 | 0.863 | 0.801 | 0.734 |
| share already known | 0.011 | 0.027 | 0.054 | 0.104 | 0.178 | 0.253 |

  Most events replace, at every rate. At low rates bits stay free for the whole run: the dynamics hides the initial state from sparse events (the purification transition of monitored circuits, reproduced).
- **Exact by symmetry, and Numeric: no arrow.** With both ends of the circuit alike, the initial state given the record has the same distribution as the state now. Local entropy per site in blocks of 1, 4, 24 at p = 0.25: initial 0.640, 0.254, 0.050; now 0.629, 0.215, 0.029.
- **Numeric.** Events that ask two neighbours whether they agree (ZZ) leave no bit free at p = 0.25, as single-site events do.

**Reading.** "Each event lowers the entropy of the initial state" holds as "never raises it". It fails as "one bit per event": most events overwrite a fixed bit. And conditioning on the record orders the beginning exactly as much as the present. This is ordinary quantum theory rewritten; what v20 has to add is a rule for what an event is (S4).

## S3 and S4 (`t20_rules.py`)

- **Exact.** At most N events can ever fix a bit. Once the state is pure every event is known or replaces, and a replacement changes the initial state to another pure one at constant entropy. No rule of events can make fixing the common case in a closed system.
- **Exact, Numeric.** With classical gates (CNOTs) no event ever replaces: after the first N fixing events everything is already known, records are permanent and the beginning is determined. With a share q of non-classical gates (ring of 48, events at 0.25, second half of 192 layers):

| q | 0 | 0.05 | 0.2 | 0.5 | 1 |
|---|---|---|---|---|---|
| replace | 0 | 0.115 | 0.365 | 0.630 | 0.835 |
| known | 1 | 0.885 | 0.635 | 0.370 | 0.165 |

- **Exact numerics: GHZ.** Three fixing events make the state from nothing. For each of the settings XXX, XYY, YXY, YYX the kinds are replace, replace, known. The products are +1, −1, −1, −1. What becomes fixed about sites 2 and 3 depends on the question at site 1; averaged over the outcome at 1, their state is the same for both questions (difference 0).
- **Numeric: a supply.** 32 active sites, untouched qubits swapped in at a rate a, 100 layers, 797 events:

| a | 0 | 0.02 | 0.05 |
|---|---|---|---|
| arrived | 0 | 58 | 157 |
| fixing events | 32 | 71 | 127 |
| share of events that fix | 0.040 | 0.089 | 0.159 |
| still free at the end | 0 | 19 | 62 |

**Reading.** The entropy of the initial state can fall for N events and no more. After that either the world is classical for its events (facts, a determined beginning, no Bell correlations) or events replace (the beginning keeps changing at constant entropy, with Bell correlations). A steady fall needs free bits to keep arriving: untouched parts of the initial state. The question that replaces "which rule makes fixing common" is what supplies them.

## Reproduce

    python3 t20_events.py                     # 15 seconds; writes results_events.json
    python3 t20_rules.py                      # 10 seconds; writes results_rules.json
