# toymodel_v20: events that fix the initial state

Plan: `PLAN.md`. Labels as in v2 to v19.

Two papers at the repository root are written from this directory:

| paper | stages | modules |
|---|---|---|
| `quantgrav_initial_state.tex` (`make initial`): events that fix the initial state, Born's rule as counting, forming, conditions on the history | S0 to S5, S9 to S15 | `t20_events`, `t20_rules`, `t20_tiling`, `t20_forming`, `t20_soft`, `t20_signal`, `t20_global`, `t20_unseen`, `t20_choices` |
| `quantgrav_lapse.tex` (`make lapse`): area law, modular temperature, relative entropy, a lapse and its back-reaction, and the law of the lapse not found | S6, S7 | `t20_area`, `t20_heat`, `t20_cut`, `t20_critical`, `t20_relative`, `t20_backreaction`, `t20_fall`, `t20_rate`, `t20_supply`, `t20_exchange` |

Each paper is self-contained and cites neither the other nor any work of its authors. `NARIAI_RELATIVE_ENTROPY.md` is a reading note on a related paper.

| module | stage | what it does | tests | results |
|---|---|---|---|---|
| `t20_events.py` | S0 to S2 | stabilizer states as fixed and free bits; three kinds of event; how many bits get fixed; the beginning against the present | 3 | `results_events.json` |
| `t20_rules.py` | S3, S4 | what an event can do: the budget of free bits, classical gates, GHZ, a supply of free bits | 4 | `results_rules.json` |
| `t20_tiling.py` | S5 | the free bits of a Spectre tiling, from the substitution of the nine tiles | 3 | `results_tiling.json` |
| `t20_forming.py` | S9 | forming the tiling from disorder: as a condition on the initial state, and as a change | 2 | `results_forming.json` |
| `t20_soft.py` | S10, S11 | the soft condition: supply against selection; agreement that leaves the frame free, GHZ, and what a Bell test spends | 4 | `results_soft.json` |
| `t20_signal.py` | S12 | does a tilt toward agreement signal? | 3 | `results_signal.json` |
| `t20_global.py` | S13 | a condition on the whole history: Born's rule as counting, and the departure from it as a likelihood ratio | 3 | `results_global.json` |
| `t20_unseen.py` | S14 | can a condition on the whole history be unseen by every local observer | 4 | `results_unseen.json` |
| `t20_choices.py` | S15 | a hidden condition against every arrangement; conditions on the start; gates bring hidden bits into reach | 4 | `results_choices.json` |
| `t20_area.py` | S6 | the area law: toric code, graph state on the Spectre meeting graph, forming as volume to area, the budget of a region | 4 | `results_area.json` |
| `t20_heat.py` | S7 (1) | energy and temperature: stabilizer states are blind; the Ising chain's region is its local energy at 1/(c x); first law; the levels are the corner transfer matrix's | 4 | `results_heat.json` |
| `t20_cut.py` | S7 (2) | the free bits of a cut do not respond to energy at a distance in a gapped chain | 3 | `results_cut.json` |
| `t20_critical.py` | S7 (3) | at the critical point they do, for excitations as large as they are far | 3 | `results_critical.json` |
| `t20_relative.py` | S7 (4) | the relative entropy is the energy weighted by the distance, exactly (200 digits; needs mpmath) | 3 | `results_relative.json` |
| `t20_backreaction.py` | S7 (5) | a link that scales the whole local energy follows the relative entropy; one that scales agreement does not | 2 | `results_backreaction.json` |
| `t20_fall.py` | S7 (6) | the same lapse attracts and makes packets fall, with one constant | 2 | `results_fall.json` |
| `t20_rate.py` | S7 (7) | the lapse as the local rate of events; chance heats; the order of events | 3 | `results_rate.json` |
| `t20_supply.py` | S7 (8) | the supply of free bits as a Laplace field | 2 | `results_supply.json` |
| `t20_exchange.py` | S7 (9) | nothing happens without a free bit: one rate for everything, and matter carried away | 2 | `results_exchange.json` |
| `t20_plane.py` | S7 (10) | two dimensions: a critical state with an area law whose free bits answer to distant energy at the first-law value | 3 | `results_plane.json` |
| `t20_rows.py` | S7 (11) | the local form: the gain is in the rows and at the depth of the energy, and the other side of the cut does not gain | 2 | `results_rows.json` |
| `t20_pure.py` | S7 (12) | pure excitations: what the two sides of a cut share does not answer to energy at a distance | 2 | `results_pure.json` |
| `t20_cross.py` | S7 (13) | energy that crosses the cut in time: the two sides are entangled while it crosses, and nothing remains | 2 | `results_cross.json` |
| `t20_link.py` | S7 (14) | a link on the plane: the matter gives a lapse no mass and no elastic term; a Laplace lapse is spread along the cut | 2 | `results_link.json` |
| `t20_bonds.py` | S7 (15) | a scale on every bond: the bonds along the cut answer row by row, and the matter protects only the lapse | 2 | `results_bonds.json` |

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

  Most events replace, at every rate. At low rates bits stay free for the whole run: the dynamics hides the initial state from sparse events (the purification transition of monitored circuits, Gullans and Huse 2020, reproduced).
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

## S5: the initial state as a Spectre tiling (`t20_tiling.py`)

The nine tiles of the Spectre substitution and its table (`spectre_patch.py`). A tiling seen from one of its tiles is given by that tile's address: its slot in its supertile, that supertile's slot in the next, and so on. The first k steps fix every tile of the level-k supertile.

- **Exact numerics.** The number of tiles grows by 4 + √15 = 7.873 per level.

| level k | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| tiles fixed (mean) | 7.9 | 62.1 | 489 | 3849 | 30304 | 238580 |
| bits | 5.87 | 8.85 | 11.82 | 14.80 | 17.78 | 20.75 |
| bits − log2(tiles) | 2.890 | 2.890 | 2.890 | 2.890 | 2.890 | 2.890 |

- **Exact.** A perfect tiling has log2 n free bits in n tiles (plus 4.6 once, for the 12 orientations and the mirror image). All its information is where you are in it. Nine tile types with no rule would have 3.17 n; an area law would have of order √n.

**Reading.** A perfect tiling as the initial state is a state with almost nothing left to fix: by S3 and S4, a classical world of facts. It fits the end of the proposal, the perfect glass, and not a beginning from which events keep lowering the entropy. The free bits have to be in what is not yet tiling.

## S9: forming the tiling from disorder (`t20_forming.py`)

The hierarchy as a tree of depth D with 8 slots a node. A node of type P asks that the child in slot s be SUB[P][s]; a tenth type, "no tile", fills Gamma's empty slot. Disorder: any of 10 types at every node, 3.32 bits a node. A tiling: every link satisfied; it is fixed by the type of the root.

- **Rule A (Exact).** An event is a link that agrees, as a condition on the initial state. Each removes exactly log2 10 = 3.32 bits, in any order, and none replaces. Depth 3, 585 nodes, random order: 1943.33 bits, 1617.78 after 98 events, 1295.55 after 195, 3.32 after all 584. An agreeing link is one outcome of 10, so this is a condition and not a measurement: weight 10⁻⁵⁸⁴ among histories of measurements. The events commute.
- **Rule B (Numeric).** Types definite and random; a node at random tells one child what to be, or with probability u listens to its children. Depth 4, 4681 nodes, 5 runs, stopped at 400 events a node:

| u | 0 | 0.1 | 0.3 |
|---|---|---|---|
| runs that reach the tiling | 5 | 5 | 1 |
| events per node | 12.6 | 25.3 | 365 |
| share agree | 0.089 | 0.052 | 0.009 |
| share replace | 0.010 | 0.013 | 0.007 |
| share known | 0.901 | 0.935 | 0.983 |
| root keeps its first type | 5 of 5 | 2 of 5 | 0 of 5 |

- **Exact.** Rule B maps 10ⁿ states onto at most 10: it erases 3.32 bits an event.

**Reading.** The tiling can be formed as a condition on the initial state, exactly and in any order, at the price of selecting one outcome in ten at every event; or by a dynamics that erases, which forms it from the top down and fails when agreement starts from below. Neither has events that do not commute.

## S10 and S11 (`t20_soft.py`)

**S10: a soft condition.** Born's weight for a link to agree is q = 1/10. A tilt by a factor w gives p = wq/(wq + 1 − q); w = 1 is ordinary measurement, w = ∞ is Rule A. A failed try leaves a definite wrong tile, which must be exchanged for a free one. Per link formed (**Exact**):

| w | 1 | 3 | 10 | 100 | ∞ |
|---|---|---|---|---|---|
| p | 0.100 | 0.250 | 0.526 | 0.917 | 1 |
| supply: free bits brought in, log2(10)/p | 33.22 | 13.29 | 6.31 | 3.62 | 3.32 |
| selection: departure from Born's weights, KL(p‖q)/p | 0 | 0.53 | 1.56 | 2.89 | 3.32 |

Forming a tree of depth 4 takes 134, 51, 21, 8.3 steps for w = 1, 3, 10, 100 (**Numeric**, 20 runs), and 4 for Rule A.

**S11: agreement that does not commute with the questions.** n = 12 qubits on a line; a link asks whether two neighbours agree (ZZ). All **Exact numerics**:

- The 11 links are 11 fixing events and leave one bit free: which way the whole line points.
- X on all sites at once commutes with every link and fixes that bit. The state is the GHZ state.
- Asking single sites X: the links still known are 11, 10, 9, 8, …, 0 as 0, 1, 2, 3, …, 11 sites are asked. Each question replaces; the last answer is known.
- Forming again: all 11 links are events with two equally likely outcomes.

**Reading.** Supply and selection trade against each other, and the supply is never below 3.32 bits a link. Local agreement leaves the frame free; that one bit is where the Bell correlations are, and a Bell test unforms the tiling site by site.

## S12: the tilt signals (`t20_signal.py`)

Three qubits. A1 and A2 form a link; A2 and a far qubit B share a Bell pair. The link is asked whether it agrees, with Born's weights tilted toward "agree" by w. All **Exact numerics**.

| w | 1 | 1.1 | 3 | 10 | ∞ |
|---|---|---|---|---|---|
| polarisation of B (A1 definite, link asks ZZ) | 0 | 0.048 | 0.500 | 0.818 | 1 |

- The polarisation is (w − 1)/(w + 1); its slope at w = 1 is 1/2. With A1 prepared the other way the sign reverses.
- With the link asking XX, or with A1 free, B is unpolarised: B can read which question was asked.
- With Born's weights (w = 1) B's state never depends on what is done at A.

**Reading (Negative).** A tilt toward agreement signals at first order whenever one side of the link is definite and the other is entangled with something far away. The soft condition is not a local rule. What survives: forming with no tilt (ordinary quantum theory with a supply of free bits), or the condition as a single statement about the whole history with no choice of where it applies, whose price is a departure from Born's rule at far partners of the size in the table.

## S13: a condition on the whole history (`t20_global.py`)

The initial state has nothing fixed (ρ₀ = 1/d). A history h has an operator K_h: its gates and the projectors of the outcomes that occurred.

- **Exact: Born's rule is counting.** P(h) = Tr(K_h†K_h)/d, the share of the initial state space that the record leaves; for classical gates, the number of compatible initial bit strings over 2ᴺ. Checked on 20 random circuits of 4 qubits (1e-16) and 20 classical circuits of 6 bits (exact).
- **Exact: a condition C on the whole history** gives P(h | C) = P(h and C)/P(C): a reweighting of ordinary histories.
- **Exact: the departure from Born's rule.** P(k | C) = p_k L_k / Σ_j p_j L_j with L_k = P(C | k). Checked against a direct sum over histories on 20 random 3-qubit circuits (mean departure there: 0.14).
- **Exact numerics.** A qubit in |+⟩, measured in Z, turned by θ, then conditioned to agree with a definite tile:

| θ | 0 | π/6 | π/4 | π/3 | π/2 |
|---|---|---|---|---|---|
| P(k = 0 given C), pure condition | 1 | 0.933 | 0.854 | 0.750 | 0.500 |
| with a tilt w = 3 | 0.750 | 0.717 | 0.677 | 0.625 | 0.500 |

  Born's rule gives 1/2. A condition that comes before the event is a prepared state and gives no departure.

**Reading.** In this picture Born's rule says that every part of an unfixed initial state counts equally. A condition on the whole history favours an outcome by the factor by which it makes the rest of the condition likelier, and is otherwise ordinary quantum theory: no rewriting of the past, no preferred "now". Outcomes that do not bear on later agreement follow Born's rule exactly.

## S14: a condition that no local observer sees (`t20_unseen.py`)

The question left by S13: is there a condition on the whole history whose departures from Born's rule vanish for every local observer.

**Definitions.** The record is the outcomes x_1 .. x_n. The *departure* at an event is the relative entropy (bits) of its outcome's distribution given the condition and the earlier record from Born's, averaged over earlier records. The *selection* of a condition is D(P_C || P), which is log2(1/P(C)) for an indicator. An observer holds a set of events and sees their joint statistics. A *linear* condition is m independent parity checks on the record; d is the least weight of a nonzero sum of checks.

| | statement | label |
|---|---|---|
| 1 | The departures add up to the selection (chain rule). 20 random circuits of 3 qubits, 6 events: equal to 2e-15, for an indicator (mean selection 0.96 bits) and for a weight (0.19 bits). | Exact |
| 2 | So a condition on the record with no departure at any event is no condition. | Exact |
| 3 | If the events are fair and independent (each a fix or a replace), a linear condition leaves every set of fewer than d events with exactly Born's statistics. Quantum history of 15 fair events on 4 qubits (all 2^15 records have probability 2^-15), four simplex checks: P(C) = 1/16, selection 4 bits, d = 8; all 6435 sets of 7 events unchanged (difference 0); 15 of the 6435 sets of 8 see 1 bit. In time order the departures are 0 at events 1 to 10 and 12, and 1 bit at events 11, 13, 14, 15. | Exact numerics |
| 4 | The trade: d <= n 2^(m-1) / (2^m - 1) (Plotkin). Simplex checks m = 2, 3, 4, 5 reach it (n = 3, 7, 15, 31; d = 2, 4, 8, 16). Random checks on 24 events, best of 300, m = 1, 2, 4, 6, 8: d = 20, 14, 10, 9, 7 against 24, 16, 12, 12, 12. | Exact numerics |
| 5 | A link that must agree is a check of weight 1 (the link's record) or 2 (its two tiles). The forming condition has d <= 2: the conditions that hide do no forming. | Negative |
| 6 | d counts free outcomes, and a choice of question changes which are free. Bell pair A, B and 3 other fair bits, condition: the parity of all five records is even. B's outcome is 1/2 for either question of A. The parity of the other three is even with probability 1 if A asks Z and 1/2 if A asks X: whoever holds those three records reads A's question. With the condition a = 0 alone, B's outcome is 0 with probability 1 (A asks Z) or 1/2 (A asks X). | Exact numerics, Negative |

**Reading.** A condition can remove bits from the record, even a fixed share of a bit per event, and be exactly invisible to every observer who holds too few records. It cannot make neighbours agree unseen. And the reach of a condition is not fixed by the condition: it is counted on the free outcomes, which the questions decide, so a hidden condition is safe from signalling only if it stays long for every choice of questions. Still open: whether any condition does.

## S15: a hidden condition against every arrangement (`t20_choices.py`)

S14 left open whether a condition can stay hidden for every choice of questions. Here the experimenters may also apply gates and bring helper qubits.

**Definitions.** A *check* is a set of events whose outcomes must have even parity. An *arrangement* is everything else the experimenters do: questions, gates, helper qubits, further events. An observer *reaches* an event by holding its record or by coupling a helper to its system before it.

| | statement | label |
|---|---|---|
| 1 | The number of records does not protect a check. Four fair events on four qubits, check: even parity; without a helper every three records are Born's. A helper coupled (gates only) to the four and asked first answers 0 with probability 1 (Born 1/2); departures in order 1, 0, 0, 0, 0 bits. | Exact numerics, Negative |
| 2 | The same for events in a row that do not commute: one qubit asked Z then X (fair, independent), check: they agree. One event on two helpers, made between the two questions, answers 0 with probability 1 (Born 1/2). The least reach of any check is one event, for an observer who reaches all its events. | Exact numerics, Negative |
| 3 | A check of three or more events carries a later choice backwards. Bell pair A, B, three other fair bits, a helper carrying the parity of the three and asked before anything else: it answers 0 with probability 1 if A will ask Z, 1/2 if A will ask X. | Exact numerics, Negative |
| 4 | A condition that says what is fixed at the start is ordinary quantum theory, P_C(h) = Tr(K rho K^dag): Born's rule for rho, and no arrangement signals. Same six qubits with Z Z Z Z Z fixed at the start: the helper answers 0 with probability 1 whatever A asks; the largest change of the others' statistics with A's question is 0. The five records are even with probability 1 (A asks Z) or 1/2 (A asks X): it is a statement about operators, not records. | Exact numerics |
| 5 | With Z Z Z Z fixed on four qubits, every three qubits are exactly unfixed (difference 0); a helper coupled to all four reads it. | Exact numerics |
| 6 | Gates bring hidden bits into reach. Ring of 48 with every site fixed, scrambled by 48 layers; at the start every block of 14 neighbouring sites is exactly unfixed. Run forward through the inverse layers with no events: 48 bits fixed throughout, local entropy per site falls to 0 (table). | Numeric |

    layers run       0       12      24      30      36      42      45      48
    block of 1       1.000   1.000   1.000   1.000   0.958   0.771   0.646   0
    block of 4       1.000   1.000   1.000   0.990   0.859   0.495   0.260   0
    block of 8       1.000   0.997   0.982   0.891   0.612   0.255   0.130   0

**Reading.** A condition on records does not survive arrangements. What survives is a condition on the start: bits that are fixed but out of every local observer's reach. That is ordinary quantum theory with a special initial state, and it can still do what was asked of the condition: the start looks like nothing fixed to everyone, and the dynamics brings the fixed bits into reach as local order, with no event, no signal and no departure from Born's rule. The price: the special initial state is put in, and read backwards the same history is ordinary scrambling, so the tiling end is the low-entropy end. **Hypothesis** (not tested): every condition on the whole history that cannot signal under any arrangement is a condition on the initial state.

## S6: the area law (`t20_area.py`)

The plan's question: is there any constraint under which the bits still free in a region scale with its boundary. S5 gave a logarithm and disorder a volume.

**Definitions.** The free bits of a region A are S(A) = |A| minus the independent fixed operators supported in A. Fixed bits are *local* if the state is fixed by operators each on a bounded set of neighbouring sites; one is *cut* by A if it acts inside and outside. Formed states: (a) two-sided agreement on a square lattice, a qubit on every link, every vertex fixing X on its four links and every square Z on its four links (the toric code); (b) on a tiling, a qubit on every tile and, for every tile, X on it times Z on every tile it shares an edge with (the graph state of the meeting graph); (c) one-sided agreement, Z Z on neighbours with X on all sites (S11).

| | statement | label |
|---|---|---|
| 1 | Local fixed bits, pure state: S(A) <= (generators cut by A) / 2. A world whose fixed bits have all come into local reach has an area law. | Exact |
| 2 | Toric code, 6 x 6 torus, 72 links: 70 fixed, 2 free (the frame). Blocks of k x k squares, k = 1, 2, 3: S = 3, 7, 11 = perimeter - 1. | Exact numerics |
| 3 | Spectre patch of 4401 tiles (11412 meeting pairs), graph state of the meeting graph, 10 discs of 12 to 616 tiles: S / (meeting pairs cut) between 0.447 and 0.497; fit S = 0.503 (pairs cut) - 1.9. | Exact numerics |
| 4 | One-sided agreement (c): S = 1 for every interval. Commuting agreement gives no area law; the tiling as a classical pattern gives log2 n (S5). | Exact numerics |
| 5 | Forming is volume to area. The toric state scrambled by 24 layers and run forward through the inverse layers, no events, 70 bits fixed throughout: S of the blocks goes from 4, 12, 24 (their sizes) to 3, 7, 11. | Numeric |
| 6 | The budget of a region. An event inside A never raises S(A). Block k = 3 (S = 11), 400 events on random links inside: S never rises, reaches 0, and exactly 11 events lower it. One random two-qubit gate across the boundary at each of 12 places then gives S = 8 (bound 24). | Exact, Exact numerics |

    Spectre discs: tiles     12     50     113    201    314    452    616
    meeting pairs cut        22     44     76     97     122    145    169
    free bits S              10     21     35     45     60     71     84

    forming: layers run      0     18    20    22    23    24
    k = 1                    4     4     4     4     4     3
    k = 2                    12    12    12    11    9     7
    k = 3                    24    24    23    18    14    11

**Reading.** The kill condition of S6 (a volume law where bits get fixed) is not met: the formed end has an area law, about half a bit per meeting pair cut on the Spectre graph, provided agreement is two-sided. What a region can still fix is then its boundary, and the supply to it is what crosses the boundary. This is the first thing Jacobson's argument needs and the only one here: there is no energy, no temperature, and the gates have a preferred frame. S7 is open, not started.

## S7, first test: do a region's free bits respond to energy (`t20_heat.py`)

Jacobson's argument needs dS = dQ / T at a boundary, with a temperature tied to acceleration. The weakest lattice form: write the state of a region as rho_A = exp(-K_A) / Z; then dS(A) = d<K_A> at first order for any change of state. The questions are what K_A is and whether it is a local energy with a local temperature.

**Kill condition (set before the run).** S7 stops if, in the formed states of this toymodel, S(A) does not respond at first order to energy put in at the boundary of A.

| | statement | label |
|---|---|---|
| 1 | In a stabilizer state rho_A is flat: K_A is a constant on its support and S(A) is the same in every eigenstate of H = - (sum of fixed operators). Cluster chain of 10 qubits, right half: energies -10, -8, -6, -4, S = 1 bit and eigenvalues 1/2, 1/2 in all four. The kill condition is met in the stabilizer world. | Exact, Negative |
| 2 | Ising chain H = - sum s^x s^x - h sum s^z (agreement against a term that does not commute with it), h > 1, N = 240, A the right half. K_A = c sum_x x h_x, with x the distance from the cut and h_x the energy at x, reproduces every correlation in the 60 sites next to the cut to 6e-7. | Numeric |
| 3 | The fitted c h equals 2 K'(1/h) to 1e-5 (a value found here: Peschel, Kaulke and Legeza give the levels, not this constant), and tends to pi = 2 pi / v at h = 1, v = 2 the speed of the excitations of H / h. Temperature T(x) = 1 / (c x). | Numeric |
| 4 | First law with that K, h = 1.25, field raised by d on the 4 sites next to the cut: d<K> - dS = 7.4e-5, 1.9e-5, 4.6e-6 bits for d = 0.004, 0.002, 0.001, against dS = -1.2e-3, -6.1e-4, -3.0e-4: positive and second order. | Numeric |
| 5 | The levels of K_A for one excitation are (2j+1) pi K'(k)/K(k), k = 1/h, to 1e-5 for j = 0, 1, 2 and 2e-4 for j = 3 (h = 1.25 to 3): the levels of the corner transfer matrix (Peschel, Kaulke and Legeza 1999, read for this). | Numeric |

    h                 1.05      1.25      1.5       2         3
    S(A), bits        0.577     0.330     0.221     0.128     0.062
    fitted c h        3.2187    3.5015    3.8085    4.3130    5.0573
    2 K'(1/h)         3.2187    3.5015    3.8085    4.3130    5.0573

**Reading.** Everything before this stage was computed in the stabilizer world, and there a region's free bits are blind to energy: no temperature, S7 killed. One step outside it the region is a local energy at a temperature that falls as one over the distance from its boundary, the Unruh form with the excitation speed for the speed of light, and the free bits respond to energy at first order. This is known lattice physics, reproduced because it is what the proposal needs next. It is not gravity: the boundary does not move in response to the energy, and the coefficient depends on the lattice.

## S7, second test: are the free bits of a cut a field sourced by energy (`t20_cut.py`)

The only "area" this toymodel has for a cut is the free bits across it (S6). If the first law held at all distances, with K = c sum x h_x for every region, the change da(m) of the free bits of the cut at m would obey da(m+1) - 2 da(m) + da(m-1) = c de(m), with the energy at the cut as source, and energy E at distance x would change a cut by c x E.

**Kill condition (set before the run).** The route stops if the equation does not hold for energy at a distance from the cut, up to a remainder that shrinks with the size of the perturbation.

Ising chain of `t20_heat.py`, N = 240, c = 2 K'(1/h) / h with no fit. Excited state: the ground state with the field raised by 1 on sites 149 to 151 (pure, E = 0.134 at h = 1.25). Mixed perturbation: correlations moved a fraction eps from the ground state's toward the excited state's.

| | statement | label |
|---|---|---|
| 1 | dS(A) <= d<K_A> always. With K = c sum x h_x this is Bekenstein's bound: energy E at distance x raises a region's free bits by at most c x E; a pure state obeys it from both sides of the cut. | Exact |
| 2 | Where the energy is outside the region the equation holds: cuts 152 to 180, difference 3.7e-4, 2.1e-4, 1.1e-4 of the peak for eps = 1e-4, 5e-5, 2.5e-5. | Numeric |
| 3 | Where the energy is inside the region it fails and the remainder does not shrink: cuts 120 to 151, 0.644, 0.642, 0.635 of the peak. da stops growing with distance (slope 0.002 of the first-law slope). | Numeric, Negative |
| 4 | The pure excited state changes the free bits of a cut only where it sits: da is below both first-law values at all 61 cuts, follows the value of the side that does not hold the excitation, and falls by about 40 every 6 sites. | Numeric, Negative |

    share of the first-law value reached, by distance of the cut (eps = 1e-4)
    distance      1        2        3        5        10       20       30
    h = 1.05      0.87     0.80     0.70     0.53     0.33     0.19     0.13
    h = 1.25      0.86     0.77     0.66     0.47     0.27     0.14     0.09
    h = 2         0.80     0.69     0.56     0.37     0.20     0.10     0.07

    pure excited state, h = 1.25, bits
    cut m     140       146       148       149       150       151       152       154       160
    da        -0.0002   -0.0096   -0.0487   -0.1629   -0.2161   -0.2161   -0.1629   -0.0203   -0.0004
    d<K_L>    -0.0002   -0.0094   -0.0458   -0.1387   -0.0849   0.1865    0.6756    1.8802    5.1565
    d<K_R>    5.6995    2.4333    1.3113    0.6756    0.1865    -0.0849   -0.1387   -0.0197   -0.0004

**Reading.** The kill condition is met. In a gapped formed state the free bits of a cut respond to energy only where the energy is; c x E is a ceiling, not a field. The reason is the gap (lightest excitation 2 (h - 1)): c x E outgrows the perturbation's own entropy within a few sites. Reaching far needs excitations whose energy falls as one over their size, and those exist only at the critical point, where the free bits of a cut are no longer a count of links.

## S7, third test: the critical point (`t20_critical.py`)

The same chain at h = 1, where the gap closes. Whether the first law is reached at every distance, and what the free bits of a cut count there.

**Kill condition (set before the run).** The route stops here too if, for excitations whose size grows in proportion to their distance from the cut, the share of the first-law value that the free bits reach falls with the distance.

N = 512, cut in the middle. A wave packet at distance D of width w is a one-particle state with a Gaussian wave function; the perturbed state moves the correlations a fraction eps toward the packet's. First-law value: K = pi sum beta(x) h_x with the form for a region at the end of a finite critical chain (beta -> x for x << N; pi = 2 pi / v). No number is fitted.

| | statement | label |
|---|---|---|
| 1 | The free bits of a cut count scales. Half chain, N = 128, 256, 512, 1024: 0.8725, 0.9567, 1.0405, 1.1240 bits, that is 0.0842, 0.0838, 0.0836 per doubling (1/12 = 0.0833). Over 49 cuts of the chain of 512, against log2 of the chord length: slope 0.0837, deviation 6e-5 bits. | Numeric |
| 2 | Packets of width D / 2 at h = 1: E w = 1.12 to 1.20, and the share of the first-law value reached does not fall with distance: 0.900 to 0.929 at eps = 1e-6, 0.958 to 0.973 at 1e-8. It tends to 1 as eps falls (width D, D = 64: 0.941, 0.987, 0.998 for eps = 1e-4, 1e-6, 1e-8). | Numeric |
| 3 | The same packets at h = 1.25: the energy stops at the gap (0.50) and the share falls from 0.909 to 0.082. | Numeric |
| 4 | Packets of fixed width 2 at h = 1: the share falls from 0.900 to 0.072. A small excitation far away is not felt, critical or not. | Numeric, Negative |

    distance D                  4        8        16       32       64       128
    h = 1, width D/2:  E        0.558    0.281    0.141    0.071    0.035    0.019
                       d<K>     7.90     7.53     7.31     7.15     6.88     6.46
            share, eps 1e-6     0.900    0.907    0.912    0.917    0.928    0.929
            share, eps 1e-8     0.958    0.961    0.964    0.967    0.973    0.964
    h = 1.25, width D/2: E      0.850    0.620    0.536    0.510    0.502    0.501
            share, eps 1e-6     0.909    0.839    0.573    0.316    0.162    0.082
    h = 1, width 2:  share      0.900    0.700    0.436    0.242    0.129    0.072

**Reading.** The kill condition is not met. At the critical point the free bits of a cut respond to energy at every distance, with the first-law value, for excitations as large as they are far. What they count is scales: a twelfth of a bit per doubling. Limits: the cut feels what is far only through wavelengths of the order of the distance; this is one dimension and first order, a first law and not a field equation for a metric.

## S7, fourth test: the relative entropy, and what obeys the field equation (`t20_relative.py`)

The modular derivations of the Einstein equations (Jacobson's argument in the form of Dorau and Much, and its extension to the compact Nariai horizon; see `NARIAI_RELATIVE_ENTROPY.md`) do not use the entropy of a region. They use the relative entropy of a coherent excitation to the vacuum, identify it with a quarter of the change of area, and find the modular weight to be the Green kernel of the linearized equation for the area. This stage is the lattice form of those statements, in the gapped chain where the free bits failed (`t20_cut.py`).

Ising chain, h = 2, c = 2.1565, R the right half. Excitation at distance d: a unitary on the sites d and d+1 from the cut. S_rel = Tr rho' (ln rho' - ln rho) from the definition, with ln rho from the exact correlations at 200 or more digits; the local-energy form of K is not used.

| | statement | label |
|---|---|---|
| 1 | For a unitary inside the region dS = 0 and S_rel = d<K> at any strength. What equals c x E is the relative entropy, not the change of the free bits. | Exact |
| 2 | S_rel against the first-law value c sum x de(x) (table): equal to 1e-16 at d = 2 and 2.8e-4 at d = 12 on 72 sites; the difference is a finite-size effect, falling by 15 to 10000 from 56 to 72 sites. Slope 1.60237 a site against c E = 1.60241: the second difference in the position of the cut is c times the energy at the cut. | Exact numerics |
| 3 | dS = 0 to 1e-190; the half that does not hold the excitation is unchanged (0). | Exact numerics |
| 4 | In a finite pure chain a region of n sites facing m < n has n - m exactly pure modes (40 sites, 24 facing 16: 8), and an excitation that reaches them has infinite relative entropy. | Exact |

    distance d            2          4          6          8          10         12
    first-law value       4.70979    7.91460    11.11942   14.32423   17.52904   20.73385   (nats)
    S_rel, N = 56         4.70979    7.91460    11.11940   14.32312   17.51279   20.64791
    S_rel, N = 72         4.70979    7.91460    11.11942   14.32422   17.52872   20.72803

**Reading.** The lattice separates two readings of "area". The count of free bits across a cut does not change when energy is added inside the region, at any distance. The distinguishability of the region's state from its ground state does, and it is the energy weighted by the distance, exactly. The modular derivations use the second and posit that the geometry answers with a change of area; on a gapped lattice nothing countable at the cut changes. The two meet only at the critical point, for small wide mixed perturbations (`t20_critical.py`). As in the continuum, the response is one-sided (retarded data) and the coefficient to an area is not fixed.

## S7, fifth test: a back-reaction (`t20_backreaction.py`)

For the count at a cut to follow the relative entropy in a gapped state, something at the cut has to answer the energy. The smallest model: a classical, static link variable phi_k on every bond with elastic energy (K/2) sum (phi_k+1 - phi_k)^2, coupled to the Ising chain (N = 120, h = 2) in one of two ways. **Lapse:** phi_k scales the whole energy at the cut (the bond and half of each of its sites). **Agreement:** phi_k scales only the agreement term of the bond. The vacuum value of the source is removed by a counterterm. R is the answer of the matter to the link field. Equation, to first order: (K L + lam^2 R) phi = - lam de, with retarded data. Prediction if the link follows the relative entropy: phi_k = (lam / (K c)) x (first-law value of the region right of k).

**Kill condition (set before the run).** The route stops if the matter gives the link field a mass, so that phi does not follow the prediction at a distance.

| | statement | label |
|---|---|---|
| 1 | With the lapse coupling a uniform phi multiplies the Hamiltonian by a number and changes no state: every row of R sums to zero, for any matter. No mass is induced at any coupling. | Exact |
| 2 | Measured rows of R. Lapse: sum -8e-10, second moment -3e-7 (zero to the accuracy of the differences): the matter's answer starts at the fourth power of the wave number. Agreement: sum -0.2779, a mass term of the destabilizing sign. | Numeric |
| 3 | Lapse, K = 1: phi equals the prediction at distances 5 to 70 to within 4e-8 (lam = 0.1), 4e-7 (0.3), 4e-6 (1). Vacuum energy removed: -2.127 per bond. | Numeric |
| 4 | Agreement, K = 1: phi over the prediction is 0.989, 0.955, 0.826, 0.410, -0.140 at distances 5, 10, 20, 40, 70 for lam = 0.1, and 0.904, 0.639, -0.002, 0.004, -0.090 for lam = 0.3: sin(q d)/(q d), q = lam sqrt(0.2779/K), to 0.007. | Numeric, Negative |

**Reading.** A link variable whose value at a cut is (lam / K c) times the relative entropy of the region exists on one condition: it multiplies the whole local energy, not the agreement term alone. Then nothing the matter does can give it a mass, and the count at the cut follows the distinguishability of the region at every distance in a gapped state. A link that only strengthens or weakens agreement gets a mass from the matter and fails. Put in by hand: the massless elastic energy, the lapse coupling, the counterterm for the vacuum energy, the retarded data. The coefficient lam / (K c) is free: this model's Newton constant. One dimension, a static classical link, first order.

## S7, sixth test: does the lapse attract, with the same constant (`t20_fall.py`)

A constant that appears in one relation is a definition. With N - 1 = lam phi and g = lam^2 / K, the lapse at a cut is (g / c) S_rel (`t20_backreaction.py`). Here: whether the same g appears in the attraction of two excitations and in the fall of a packet.

**Kill condition (set before the run).** The route stops if excitations do not attract, if a packet does not fall toward the lower lapse, or if the constant in either differs from g beyond the accuracy of the computation.

| | statement | label |
|---|---|---|
| 1 | Two excitations attract with a force independent of distance, F = (g / 2) E_1 E_2 (the Newtonian law of one dimension); with the field held at zero at the ends of a stretch of n bonds, F = (g / 2) E_1 E_2 (1 - s / n). Measured at s = 10 to 60 (lam = 0.3, K = 1, the matter's answer included): equal to the formula to 2.3e-5. | Exact, Numeric |
| 2 | A packet in a lapse of gradient a accelerates by - a <e e'' - e'^2> over its momenta; at rest - a D / m = - 4 h a. Measured against the value from the packet's own momenta: agreement to 1 per cent in six cases. | Exact (first order), Numeric |
| 3 | D / m = 4 h is the square of the speed 2 sqrt(h) in the low-momentum form of the dispersion, so the weight of a slow packet is its rest energy and its inertia is D over that speed squared, at every h. | Exact |
| 4 | A packet with a spread of momenta falls less; a narrow packet near the critical point hardly falls (-0.61 a against -4.2 a). The speed 2 sqrt(h) is not exactly the one in the temperature of `t20_heat.py` (2 pi / (2 sqrt h) = 2.221, 2.810, 3.066 against c = 2.157, 2.801, 3.065 for h = 2, 1.25, 1.05). | Numeric |

    attraction: separation s    10          20          30          40          60
    force                       0.022740    0.020635    0.018529    0.016424    0.012213
    (g/2) E^2 (1 - s/118)       0.022740    0.020635    0.018529    0.016423    0.012212

    fall: h (packet width)      2 (40)      1.25 (40)   1.05 (120)  2 (10)      1.25 (10)   1.05 (10)
    measured / a                -7.909      -4.910      -4.064      -7.750      -4.199      -0.609
    from its momenta            -7.989      -4.938      -4.083      -7.826      -4.217      -0.607
    - 4 h                       -8          -5          -4.2        -8          -5          -4.2

**Reading.** The lapse that follows the relative entropy also makes energy attract energy and makes matter fall toward energy, with one constant g in all three. Weight is rest energy and equals inertia for slow packets: the lattice's own equivalence principle, exact at low momentum, broken at momenta of order one by the lattice dispersion. First order, a static classical link, one dimension.

## S7, seventh test: the origin of the lapse (`t20_rate.py`)

v20 is a model of events. Is a lapse already there as the local rate of events, what ties neighbouring rates together, and what is missing.

**Definitions.** The event of a bond is the gate exp(-i t e_k), e_k the energy at the cut (the agreement of the two sites and half of each site's own term). Rate: each step every bond has an event of duration dt N_k, or by chance an event of duration dt / q with probability q N_k. For gates that are not small (the forming history) the order of precedence is that of a brickwork, and tau_k counts the gates done on bond k.

**Kill condition (set before the run).** The route stops if matter does not fall toward the place where events are rarer, with the acceleration of `t20_fall.py`.

| | statement | label |
|---|---|---|
| 1 | Events of duration dt N_k are, to first order in dt, the evolution with sum N_k e_k: a local rate of events is a lapse, and it couples to everything an event does. A uniform change of rate is a change of the unit of time. | Exact |
| 2 | Fall of a packet (N = 240, a = 0.006): evolution with sum N_k e_k gives -7.273 a; events of duration dt N_k give -7.260 a. | Numeric |
| 3 | Events by chance recover the fall only as they become small: +1.65, -2.27, -5.54, -6.84 for durations 0.1, 0.025, 0.00625, 0.0015625, while the packet loses 90, 51, 18, 5.7 per cent of its energy. Finite events at random times are noise in time and heat the matter (the wall of v18). | Numeric, Negative |
| 4 | The formed state does not depend on the rates: a scrambled ring of 24 run back with uniform, locally slowed and random rates ends with all 24 sites fixed (84, 291, 231 steps). | Exact, Exact numerics |
| 5 | With a fixed order of precedence neighbouring bonds stay within one gate. A slow place (4 bonds of 400) brings every bond to its own rate (0.1397, 0.1101, 0.0735, 0.0351 gates a step for p_slow = 0.4, 0.3, 0.2, 0.1, against 0.1467) and the surroundings run ahead of it by 18, 49, 66, 82 gates at 200 bonds. | Exact, Numeric |

**Reading.** The kinematics of the lapse is in the events: the local rate of whole events is a lapse, universal by construction, and matter falls toward rarer events. Its law is not: (1) events must be small and at a definite rate, or they heat; (2) the order of precedence couples neighbouring rates, but as a limit of one gate and not as an elastic energy, so a slow place slows everything and the delay is not proportional to its cause; (3) nothing makes events rarer where energy is.

## S7, eighth test: the supply hypothesis for the law of the lapse (`t20_supply.py`)

Hypothesis H1 of the plan: events need free bits, a place where many events are asked uses the supply up, and the shortage spreads as a Laplacian. Then the chance that an event fixes anything would be a field with the events as its source.

**Definitions.** A line of 64 sites in a stabilizer state. Each step: gates on the bonds of one parity; the two end sites are replaced by untouched sites (the supply); every site is asked Z with probability p(x). Gates: *swap* (classical; free bits move whole) or *scramble* (eight random Clifford gates a bond). The *availability* a(x) is the chance that asking Z at x would fix a bit, measured without asking. Matter: the five middle sites, asked at rate p_m; elsewhere p_0.

**Kill condition (set before the run).** H1 stops if the shortage around the matter does not reach the boundary as a solution of the Laplace equation with classical gates; and it stops as an account of v20's own dynamics if the same fails with scrambling gates.

| | statement | label |
|---|---|---|
| 1 | Swap gates: the mean of a(x) obeys the discrete Laplace equation away from the events, with the events as sinks of strength p a; with events everywhere it is screened over sqrt(D / p_0), D = 1/2. Stationary solution for p_m = 0.5: a straight line from 1 at the ends to 0.002 at the matter (second differences below 1e-12); screening lengths 10.2 and 4.96 for p_0 = 0.005 and 0.02 against 10.0 and 5.0. | Exact |
| 2 | Scrambling gates: the shortage reaches the boundary, but the profile is not straight: at site 15 it lies above the straight line by 0.099 +- 0.004 (swap: 0.024 +- 0.009). | Numeric, Negative |
| 3 | Scrambling gates with events everywhere at 0.02: the availability does not fall to zero in the middle but levels at 0.105 (swap: 0.002). Sparse events do not use up scrambled free bits. | Numeric, Negative |
| 4 | Only fixing events are affected. Gates and the other kinds of event go on at the same rate: the availability is not a lapse. | Exact (by construction) |

    a(x) at sites             0      4      8      12     16     20     24     28     32
    swap, p_m = 0.5           1.000  0.857  0.728  0.622  0.487  0.338  0.201  0.071  0.003
    scramble, p_m = 0.5       1.000  0.909  0.810  0.709  0.591  0.449  0.308  0.135  0.003
    swap, p_m = 0.005         1.000  0.937  0.880  0.835  0.773  0.708  0.657  0.588  0.562
    scramble, p_m = 0.005     1.000  0.963  0.920  0.864  0.803  0.731  0.659  0.581  0.535
    swap, events at 0.02      0.980  0.402  0.174  0.085  0.040  0.017  0.007  0.002  0.002
    scramble, events at 0.02  0.980  0.477  0.269  0.189  0.149  0.126  0.108  0.108  0.105

**Reading.** H1 gives part of what was missing: a long-ranged field, lowest where events are asked most, obeying the Laplace equation exactly for classical gates, from nothing but the conservation of free bits and a supply at the boundary. It is not the law of the lapse: it is the rate of fixing events only, its source is how much is asked and not energy, it needs a perpetual flow of free bits into the matter, and with v20's scrambling gates the equation bends and is not screened in the expected way.

## S7, ninth test: a dynamics in which nothing happens without a free bit (`t20_exchange.py`)

The universal rate of `t20_rate.py` and the Laplace field of `t20_supply.py` made one: every change of a site is an exchange with a free bit.

**Definitions.** A line of 64 sites holding free bits or fixed bits; a fixed bit carries a clock, a colour and possibly a tag (a tracer). Each step, on the bonds of one parity with probability 1/2: if exactly one of the two sites is free they are exchanged and the fixed bit's clock ticks; otherwise nothing happens. A colour flips with probability 0.2 times the share of free neighbours. The ends are made free every step; the five middle sites are asked at rate 0.5 and a free bit asked becomes fixed.

**Kill condition (set before the run).** The model stops as a candidate for the lapse if (a) the rates of the two processes are not the same multiple of the availability, or (b) tracers do not move toward the lower availability.

| | statement | label |
|---|---|---|
| 1 | The availability obeys the Laplace equation of `t20_supply.py` (measured within 0.021 of the exact solution). | Exact, Numeric |
| 2 | One rate for everything: clock ticks and colour flips are the same multiples of the availability along the ramp (0.513 to 0.518 and 0.204 to 0.208). A clock near the matter runs four times slower than one near the supply (0.110 against 0.442 ticks a step). | Exact, Numeric |
| 3 | Sites are conserved, so the fixed bits flow out as the free bits flow in: every fixed bit drifts away from the matter at J / (1 - a). Tracers tagged at site 16: -1.45, -3.21, -6.34 sites after 50, 100, 200 steps; velocity -0.035 a step against -0.030 predicted. | Exact, Numeric, Negative |

**Reading.** (a) is passed: a universal rate with a Laplace law and slower clocks near matter, from the conservation of free bits alone. (b) is failed: matter is carried away from the lower rate at a constant velocity. Any model that lowers the rate by using up a conserved supply has this counter-current; a static field has none. The supply is not the law of the lapse of `t20_backreaction.py`.

## S7, tenth test: two dimensions (`t20_plane.py`)

On a line the two things the thermodynamic route needs excluded each other: a gapped chain has an area law and no response at a distance, the critical chain responds and has a logarithm in place of an area law. Free fermions on a square lattice with half a flux quantum through every square (two cones, speed v = 2; a staggered term m opens a gap), Lx open columns by Ly antiperiodic rows, half filled; the region is the right half.

**Kill condition (set before the run).** The route stops in two dimensions as well if (a) the free bits of half a cylinder of the critical state do not grow in proportion to the length of the cut, or (b) for packets whose width grows with their distance from the cut, the share of the first-law value that the free bits reach falls with the distance.

| | statement | label |
|---|---|---|
| 1 | Area law, Lx = 48: S = 3.191, 6.739, 10.278, 13.814, 17.348, 20.882 bits for Ly = 8 to 48, a straight line of 0.4422 bits a row less 0.339 (to 0.007). No growth with depth (10.258, 10.278, 10.278 for Lx = 24, 48, 72 at Ly = 24). Gapped (m = 1): 0.3107 bits a row. | Numeric |
| 2 | Reach, 64 by 48 sites, first-law value with K = (2 pi / v) sum x h_x and no fit, eps = 1e-6: wide packets (width D/2) at the critical point 0.876, 0.843, 0.845, 0.845 at D = 2, 4, 8, 16 (0.916 to 0.929 at eps = 1e-8); E w = 1.48 to 1.84, d<K> = 11.4 to 12.0 nats. On 80 by 64 sites 0.849 at D = 16. | Numeric |
| 3 | Gapped (m = 0.5), same packets: 0.863, 0.802, 0.679, 0.460. Critical, width 1: 0.876, 0.648, 0.368, 0.193. | Numeric |
| 4 | Small perturbations, D = 8, width 8: 0.871, 0.954, 0.980, 0.984 for eps = 1e-4 to 1e-10: within 2 per cent of one; the remainder is not resolved. | Numeric |

Neither kill condition is met: one state has a count on the boundary and the response to distant energy. The packets must sit at the cones; a Gaussian with no carrier sits at the top of the band, where the energy does not fall with the width (first run: shares 0.67 to 0.10, critical or gapped alike). Next: which rows of the boundary gain the free bits, given where the energy is along it.

## S7, eleventh test: the local form (`t20_rows.py`)

Which rows of the boundary gain the free bits, given where the energy is along it. The free bits of A are tr H(C_A); the diagonal of H(C_A) gives each site a share that adds up to S(A), and the gain of a site is the change of its share. Lattice and packets of `t20_plane.py`, 64 by 64 sites, eps = 1e-8.

**Kill condition (set before the run).** The local form fails if the rows that gain are nearer to the energy spread along the cut over a width of the order of its distance (a harmonic function's value on a wall) than to the rows that hold the energy.

| | statement | label |
|---|---|---|
| 1 | The gain is in the rows of the energy: distance of the row profiles 0.209, 0.206, 0.222 (critical, (D, w) = (8, 4), (16, 8), (16, 4)) and 0.068 (gapped, (8, 4)), against 0.946, 0.844, 1.169, 1.093 to the spread profile. Widths 5.43, 9.43, 5.52, 3.41 rows against 3.49, 6.99, 3.49, 3.13 for the energy; the widening does not grow with the distance. | Numeric |
| 2 | The gain is not at the cut: mean depth 9.55, 17.75, 16.63, 9.91 columns, the energy's 8.58, 16.81, 16.50, 9.60; share of the gain nearer the cut than half the distance 0.088, 0.101, 0.038, 0.034. | Negative |
| 3 | The other side does not gain: A changes by 0.927 and 0.904 of d<K>, the other half by 0.0013 and 0.0014. The whole state's free bits rise by 1.66 and 1.64 of d<K> at this eps, so what the halves share falls. | Negative |

The kill condition is not met, and the answer is more local than asked: the response of S(A) is the entropy of the excitation itself, counted at the temperature of its distance, and not a change of what the two sides share. Not tested: excitations that are pure.

## S7, twelfth test: pure excitations (`t20_pure.py`)

In a pure state the two sides of a cut have the same free bits, and that number is what they share. Two pure excitations of the critical plane (64 by 64): a pair (a filled level turned by theta toward an empty one, both parts of the same Gaussian at the cones), and a rotation between two orbitals that vanish outside A.

**Kill condition (set before the run).** What the two sides share answers to distant energy if dS(A) is a share of the first-law value of the order found for mixed excitations (0.9); it does not if the share is small beside one and zero for an excitation made inside A.

| | statement | label |
|---|---|---|
| 1 | A unitary of A alone changes neither S(A) nor S(B): below 1.2e-11 nats for rotations inside A at (D, w) = (8, 4), (16, 8), while the energy rises by 0.443 and 0.230 theta^2 and <K> by 11.74 and 11.88 theta^2. | Exact numerics |
| 2 | Pairs: dS(A) = dS(B) to 3e-11; no first order; second order dS / d<K> = 1.9e-4, -7.1e-5, -1.9e-5, -2.5e-6 at D = 8 with w = 4, 8/3, 2, 4/3; 5.4e-4 and -1.5e-5 at D = 16 with w = 8, 4; 3.7e-5 gapped. d<K> = 23 to 64 theta^2. | Negative |

What the two sides share does not answer. The first-law value is all relative entropy. With the eleventh test this settles the static question on a plane. Not tested: energy that crosses the cut in time.

## S7, thirteenth test: energy that crosses the cut (`t20_cross.py`)

The setting of the thermodynamic argument: heat through a boundary. A packet of width 5 starts 14 columns inside A on the critical plane (64 by 64), moves toward the cut at the measured speed 1.66 and is followed for 18 units of time, to 15 columns inside B. Pure (the pair of the twelfth test, theta = 0.05, first-law value 90.3 theta^2 at the start) and mixed (eps = 1e-8).

**Kill condition (set before the run).** Heat that crosses leaves the count changed if, after the pure packet has crossed, S(A) = S(B) differs from its value before by an amount of the order of the first-law value at the start; it does not if it returns to its value before.

| | statement | label |
|---|---|---|
| 1 | Pure: S(A) = S(B) throughout (2e-11); no first order. dS / theta^2 = 0.0001, 0.104, 0.759, 1.368, 1.873, 2.178, 1.763, 0.683, 0.137, 0.034, 0.018 at t = 0, 4, 6, 7, 8, 9, 10, 12, 14, 16, 18: a rise to 2.18 when half the packet has crossed (2.4 per cent of the first-law value at the start) and a return (2e-4 of it, with 0.14 per cent of the packet still in A). | Negative |
| 2 | Mixed: the gain of A falls from 19.3 to 0.014 and the gain of B rises from 0.003 to 19.3 (per eps, nats). Where the first-law value of a side is between 0.5 and 10 the gain is 0.86 to 0.99 of it; above ln(1/eps) it stops at 19.3 to 19.4. The two together are least, 8.8, on the cut. | Numeric |

Nothing remains on the cut after energy has crossed it, and the gain of a region is not carried across: it runs down at the cut and is rebuilt beyond it. On a fixed lattice there is no heat that a boundary keeps; the lasting change of the thermodynamic argument is a change of geometry.

## S7, fourteenth test: a link variable on the plane (`t20_link.py`)

The plane's form of the fifth test. Energy per site of a link phi0 cos(q x) with elastic constant K, coupled to the whole local energy: (phi0^2 / 4) (K q^2 - lambda^2 chi(q)), chi the answer of the ground state (64 by 64, closed in both directions).

**Kill conditions (set before the run).** (a) The matter supplies the law of the lapse if chi has a term in q^2 of the stabilizing sign. (b) A lapse with a Laplace law answers row by row if its values along the cut are nearer to the rows of the weighted energy than to the spread profile of the eleventh test.

| | statement | label |
|---|---|---|
| 1 | chi(0) = 0 for the lapse (1e-29); chi(q) >= 0, so the matter's contribution to a link's energy has the destabilizing sign. | Exact |
| 2 | No elastic term: chi / q^2 falls to zero. Critical: chi / |q|^3 = 0.0070, 0.0146, 0.0158, 0.0163, 0.0168, 0.0171 at n = 1, 2, 3, 4, 6, 8 (q = 2 pi n / 64). Gapped (m = 0.5): chi / q^4 = 0.0230, 0.0224, 0.0214, 0.0202, 0.0178, 0.0157. | Negative |
| 3 | A link on the bonds along x only: chi(0) = 0.164, a mass of the destabilizing sign. | Exact numerics |
| 4 | The Laplace lapse of a packet's energy, summed along the cut, is the line's lapse (to 1e-12). | Exact numerics |
| 5 | Row by row it is not the first-law value: distance 1.36, 1.08, 1.41 to the weighted energy and 0.34, 0.06, 0.10 to the spread profile, widths 16.4, 17.1, 17.1 rows against 3.5, 7.0, 3.5, for (D, w) = (8, 4), (16, 8), (16, 4). | Negative |

Both conditions are decided against. The matter does not supply the law, and a lapse alone, with a Laplace law, is not local enough to answer the first-law source row by row; on a plane a lapse is not the whole geometry.

## S7, fifteenth test: a scale on every bond (`t20_bonds.py`)

Bonds along x (across the cut) have a scale a, bonds along y (along the cut) a scale b; a lapse is a = b. The row law: the second difference of b across the cut is the energy per site, row by row, zero beyond the matter.

**Kill conditions (set before the run).** (a) Some variable of the bonds answers row by row if, under a law local along each row, its rows at the cut are nearer to the weighted energy than to the spread profile. (b) It can be the answer only if the matter leaves it without a mass.

| | statement | label |
|---|---|---|
| 1 | The rows of b along the cut are within 0.001 of the rows of the weighted energy (1.03 to 1.35 from the spread profile), and their sum is the first-law value over 2 pi / v to 1e-4. | Exact numerics |
| 2 | Critical state, q = 0: chi = 0.164 for a, 0.164 for b, cross term -0.164. Only a = b is without a mass; a = -b has 0.655; b alone 0.164, destabilizing. The softest direction stays a = b at n = 1, 2, 4. | Negative |
| 3 | Gapped (m = 0.5): a scale on every bond leaves out the site term and has chi(0) = 0.060. | Exact numerics |
| 4 | chi of the bonds along the cut = 0.164 - 0.047 q^2; of the bonds across, 0.164 + 0.044 q^2. | Numeric |

There is a variable that answers row by row, and it is not the one the matter protects. On a lattice whose sites stay put a uniform stretch in one direction changes the state; in the continuum it is a change of coordinates.

## Reproduce

    python3 t20_area.py                       # a second; writes results_area.json (needs spectre_patch.py at the repository root)
    python3 t20_backreaction.py               # ten seconds; writes results_backreaction.json
    python3 t20_choices.py                    # ten seconds; writes results_choices.json
    python3 t20_critical.py                   # ten seconds; writes results_critical.json
    python3 t20_cut.py                        # seconds; writes results_cut.json
    python3 t20_events.py                     # 15 seconds; writes results_events.json
    python3 t20_heat.py                       # seconds; writes results_heat.json
    python3 t20_figures.py                    # seconds; writes figures/*.png for both papers from the results files
    python3 t20_rate.py                       # two minutes; writes results_rate.json
    python3 t20_relative.py                   # four minutes; writes results_relative.json (needs mpmath)
    python3 t20_rules.py                      # 10 seconds; writes results_rules.json
    python3 t20_exchange.py                   # a minute; writes results_exchange.json
    python3 t20_plane.py                      # a minute; writes results_plane.json
    python3 t20_rows.py                       # three minutes; writes results_rows.json
    python3 t20_pure.py                       # three minutes; writes results_pure.json
    python3 t20_cross.py                      # six minutes; writes results_cross.json
    python3 t20_link.py                       # three minutes; writes results_link.json
    python3 t20_bonds.py                      # three minutes; writes results_bonds.json
    python3 t20_fall.py                       # fifteen seconds; writes results_fall.json
    python3 t20_forming.py                    # 30 seconds; writes results_forming.json
    python3 t20_global.py                     # a second; writes results_global.json
    python3 t20_signal.py                     # instant; writes results_signal.json
    python3 t20_soft.py                       # seconds; writes results_soft.json
    python3 t20_unseen.py                     # seconds; writes results_unseen.json
    python3 t20_supply.py                     # four minutes; writes results_supply.json
    python3 t20_tiling.py                     # a second; writes results_tiling.json (needs spectre_patch.py at the repository root)
