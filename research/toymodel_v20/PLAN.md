# toymodel_v20: events that fix the initial state (plan, revision 0)

Status: S0 to S6 and S9 to S15 done (`t20_events.py`, `t20_rules.py`, `t20_tiling.py`, `t20_forming.py`, `t20_soft.py`, `t20_signal.py`, `t20_global.py`, `t20_unseen.py`, `t20_choices.py`, `t20_area.py`, `t20_heat.py`, `t20_cut.py`, `t20_critical.py`, `t20_relative.py`, `t20_backreaction.py`, `t20_fall.py`, `t20_rate.py`, `t20_supply.py`, `t20_exchange.py`, `README.md`, `NARIAI_RELATIVE_ENTROPY.md`). S12 met its kill condition (Section 5f); S13 is the condition on the whole history (Section 5g); S14 is whether it can be unseen (Section 5h); S15 is what survives every arrangement (Section 5i). S6 passed its gate (Section 5j). S7's first test is done (Section 5k): killed for stabilizer states, alive one step outside them. Its second test met its kill condition (Section 5l): no response at a distance in a gapped state. Its third test passed (Section 5m): at the critical point the response is there at every distance. Its fourth test (Section 5n) is the relative entropy: it obeys the field equation exactly, in the gapped chain, where the free bits did not. Its fifth test (Section 5o) is a back-reaction: a link that multiplies the whole local energy follows the relative entropy; one that scales only agreement does not. Its sixth test (Section 5p): the same lapse attracts and makes packets fall, with the same constant. Its seventh test (Section 5q): the local rate of events is a lapse; the law that sets it is not found. Its eighth test (Section 5r): the supply hypothesis gives a Laplace field for classical gates, but not a lapse. Its ninth test (Section 5s): with exchange only, one rate for everything and a Laplace law, but matter is carried away from the lower rate. S7 is closed in one dimension (Section 5t). The papers are `quantgrav_initial_state.tex` and `quantgrav_lapse.tex` at the repository root (`make initial`, `make lapse`; Section 5u). S4's question was answered by counting and is replaced (Section 5). Labels as in v2 to v19: **Exact**, **Numeric**, **Negative**, **Definition**, **Argument**, **Hypothesis**.

## 0. Why v20

v18 and v19 tried to repair quantum theory with gravity by a rule that acts in time: a noise, a record, a field sourced by the record. Every wall they ended at has that in common. A noise injected in time heats (v18 Result 24), a record in the field's own time gives a rest frame and no third law (v19 S3), and a field equation does not supply the delay that cooled (v19 S1).

The author's proposal (27 December) turns the question round again. A measurement does not happen in space at a time. It is an event at which two things agree, and what the event changes is the initial state. The initial state is not given: it starts with nothing fixed, at high entropy, and each event lowers its entropy. The low entropy of the beginning is then made, not assumed. Time is not a parameter but the operation that refines the initial state, and "now" is how far it has been refined. Space is the pattern of agreements. The end state might be a perfect glass, as an aperiodic tiling is.

The aim stays: one ontology (R1), and a path to Einstein's equations, tensor waves, horizons and diffeomorphism invariance.

## 1. Two readings, which the model must tell apart

- **Fix.** An event fixes a bit of the initial state that was free. Nothing already fixed changes.
- **Replace.** An event gives up a bit that was fixed for a new one. Records that depended on the old bit no longer determine the initial state.

The brainstorm preferred the first. S1 measures how often each happens.

## 2. The model (Definitions)

- **State.** N qubits. A list of r commuting Pauli operators whose values are fixed, the other N − r bits free. Entropy N − r. This is a stabilizer state; r = 0 is the maximally mixed state, "nothing fixed". One ontology: the list.
- **Dynamics.** Reversible local gates (random, on a brickwork).
- **Event.** A Pauli operator is measured. It fixes a new bit, replaces a fixed one, or was already known.
- **The initial state given the record.** In the Heisenberg picture a measurement conditions the initial state: ρ₀ → K†K ρ₀-normalised, K the record's operator. This is ordinary quantum theory rewritten, so every prediction agrees with it. What is new can only be in what counts as an event and in what the rewriting makes visible.

Stabilizer states are the smallest setting where "fixed bits and free bits" is literal and exact. Their limit: outcomes are always 50/50 or certain, so Born's rule is flat (Section 6).

## 3. What would count as progress

1. A rule for **what an event is** that is not put in by hand (the measurement problem itself).
2. An **arrow** that comes out, or an honest count of the bits put in.
3. **Bell** correlations with no signalling, and a statement of what is given up.
4. **Geometry**: a dimension and a distance from the pattern of agreements.
5. An **area law** for the bits a region can fix. With it, Jacobson's thermodynamic argument is the candidate bridge to Einstein's equations. Without it there is no bridge.

## 4. Stages

- **S0 (done).** The three kinds of event; the entropy never rises; the initial state given the record has the entropy of the state now. Checked against density matrices.
- **S1 (done).** How many bits get fixed, against the rate of events. Outcome: Section 5.
- **S2 (done).** Is the beginning more ordered than the present, given the record? Outcome: no.
- **S3 (done).** Bell in this language. GHZ and Mermin's inequality with Pauli measurements: which initial bit an event fixes depends on the setting chosen far away or later. State exactly what is given up, and check no signalling.
- **S4 (done, as a Negative).** A rule for events. Candidates: an event is an interaction (every gate asks one question about the pair); an event happens where it fixes rather than replaces; an event is whatever lowers a local entropy most. Measure for each the split fix/replace and whether the record survives. *Kill:* every rule either replaces at a finite rate for ever or freezes the dynamics.
- **S5 (M, next).** The supply as geometry: free bits arrive only at a boundary; who has agreed with whom as a graph. From the fixed bits, a graph of who has agreed with whom; its dimension and distance. Relational events (do we agree?) against absolute ones.
- **S6 (M, gated on S5).** The area law: bits a block can fix against its size and boundary. *Kill:* volume law in the phase where bits get fixed.
- **S7 (L, gated on S6).** Jacobson's argument on the toy: a local horizon, a temperature, heat, and the relation that would be Einstein's equation. Not planned in detail until S6 is positive.
- **S8 (M).** Beyond stabilizers: unequal weights, so that Born's rule is not flat and the arrow of S2 can be asked again where forward and backward weights differ.
- **S9 (gated).** The tiling as the end state: is there a rule of events whose fixed point is a matching-rule state.

## 5. First outcomes (S0 to S2)

- The entropy of the initial state never rises, and it equals the entropy now (**Exact**).
- **Most events replace.** At every rate tried, 73% to 90% of events give up a fixed bit for a new one; at most 11% fix a free bit. The dynamics turns the fixed bits between events. So the preferred reading of Section 1 is the rare case, and S4 has a definite job: find a rule under which it is the common one.
- **At low rates the events do not reach the initial state.** Below a rate near 0.1 to 0.16 per site per layer, bits stay free for as long as was run (28 of 48 at 0.02). This is the purification transition of monitored circuits, known; the reading is that mixing dynamics hides the beginning from sparse events.
- **No arrow from conditioning.** Given the record, the beginning is as ordered as the present and no more (**Exact** by symmetry; local entropies 0.640 against 0.629 per site). A low-entropy past is not produced by events alone. The one thing that tells the ends apart is which end started with nothing fixed.

## 5b. Outcomes of S3 and S4 (`t20_rules.py`)

- **At most N events can ever fix a bit (Exact).** Once the state is pure, every event is already known or replaces. A replacement changes the initial state to another pure one: one fixed bit of the beginning is given up for another, at constant entropy. So the "replace" reading is forced after N events, whatever the rule. S4 as written (a rule that makes fixing the common case) has no solution in a closed system.
- **Classical gates never replace (Exact, Numeric).** If the gates map the events' operators among themselves, every event fixes or is known, records are permanent and the beginning is fully determined: a world of facts. Replacement is exactly the non-classical part: 0, 11%, 37%, 63%, 84% of events as the share of non-classical gates goes 0, 0.05, 0.2, 0.5, 1.
- **Bell (Exact numerics).** On a GHZ state built by three fixing events, a question at site 1 replaces, a question at site 2 replaces, and the answer at site 3 is then known. Which bit becomes fixed about sites 2 and 3 depends on the question asked at site 1; nothing can be read at 2 and 3 without the outcome at 1 (the difference is 0). The four products are +1, −1, −1, −1, which no assignment of values allows. What is given up: which bit of the beginning an event fixes depends on a question asked elsewhere.
- **Fixing at a steady rate needs a supply of free bits (Exact bound, Numeric).** With untouched qubits brought into contact at a rate a per site per layer, the fixing events are the supply less what is still free (32, 71, 127 for a = 0, 0.02, 0.05), and their share of all events rises from 4% to 16%.

**What replaces S4.** The proposal splits in two after N events: a classical world with a determined beginning and no Bell correlations, or a beginning that keeps changing at constant entropy. "The entropy of the initial state keeps falling" needs free bits to keep arriving. So the next question is the supply: what brings untouched parts of the initial state into contact, and at what rate. This is where space and its growth would enter (S5), and it gives S6 a sharper form: the supply to a region should scale with its boundary.

## 5c. Outcome of S5: the initial state as a Spectre tiling (`t20_tiling.py`)

The author's proposal (27 December, second note): the initial state is the forming of a hat or Spectre tiling, the nine tiles of the substitution. The first question, after Section 5b, is how many free bits a tiling has.

- **Exact numerics.** A tiling seen from one of its tiles is given by the tile's address in the hierarchy. The bits that fix the level-k supertile around a tile are log2 of the number of tiles it fixes, plus 2.89: 14.8 bits for 3849 tiles at level 4, 20.75 bits for 238580 at level 6. All the information in a Spectre tiling is where you are in it.
- **So a perfect tiling has log2 n free bits in n tiles.** Not an area law, not a volume law. Looked at tile by tile, at most log2 n of n events can fix anything; the rest are known. By Section 5b this is the classical world of facts.
- **Reading.** A perfect tiling fits the end of the proposal (the glass, everything fixed) and not a beginning from which events keep lowering the entropy. The free bits must sit in what is not yet tiling: 3.17 bits a tile for nine types with no rule, or the local flips a tiling allows (the pair qubits of v6 to v18). Both are a volume of bits. The area law that S6 and S7 need is in neither.

**What this does to the stages.** S9 (the tiling as the end state) is now the natural form of the proposal and moves up: a rule of events that forms the tiling from tiles with no rule, with its rate and what is left free on the way. S6 is restated: is there any constraint under which the bits still free in a region scale with its boundary? The gauged register of v18 (a constraint at every vertex) is the first place to look. Without that, the route of S7 to Einstein's equations has no starting point in this model.

## 5d. Outcome of S9: forming the tiling from disorder (`t20_forming.py`)

The hierarchy as a tree; a link is satisfied if the child has the type its parent asks for (ten types: the nine tiles and "no tile" for Gamma's empty slot). Disorder is 3.32 bits a node.

- **Rule A, agreement as a condition (Exact).** An event is a link that agrees, and it conditions the initial state. Each event removes exactly 3.32 bits, in any order; none replaces; after all links the tiling is left, up to the type of its root (1943.33 bits to 3.32 on 585 nodes). The price: an agreeing link is one outcome of 10. This is a selection among histories, of weight 10⁻⁵⁸⁴ here, not a measurement with Born's weights. The events commute: a classical world, no Bell correlations.
- **Rule B, agreement by change (Numeric).** Types are definite; a node tells a child what to be, or listens to its children. Telling alone forms the tiling from the top down in 12.6 events a node. Listening slows it and then stops it: with 30% listening, four runs of five had not formed after 400 events a node. Rule B erases 3.32 bits an event; with its record counted, nothing is lowered.

**The choice this puts to the author.** The proposal works exactly as a condition on the initial state (Rule A), and then it is a selection principle: among all histories, the ones in which interactions agree. That has a familiar form, a boundary condition, and an unfamiliar cost, the weight. As a dynamics (Rule B) it is dissipative and forms from the top down only. Open, and next: (1) a soft condition, Born's weights tilted toward agreement by a factor per event, which interpolates between ordinary measurement and Rule A and has a rate; (2) links that do not commute, so that Bell correlations and forming can be asked together.

## 5e. Outcomes of S10 and S11 (`t20_soft.py`)

- **S10, the soft condition (Exact).** Born's weight for agreement, q = 1/10, tilted by a factor w: p = wq/(wq + 1 − q). Per link formed, the free bits brought in are log2(10)/p and the departure from Born's weights is KL(p‖q)/p bits. For w = 1, 3, 10, 100, ∞: supply 33.2, 13.3, 6.3, 3.6, 3.3 and selection 0, 0.53, 1.56, 2.89, 3.32. Ordinary measurement forms the tiling with no selection if it is given ten free tiles for each one kept. The supply is never below 3.32 bits a link. Forming a tree of depth 4 takes 134, 51, 21, 8.3 steps (4 for Rule A).
- **S11, agreement that does not commute with the questions (Exact numerics).** On a line, with "do two neighbours agree" as the link: forming leaves exactly one bit free, which way the whole line points; no agreement between neighbours fixes it. A question that commutes with every link and is about no one site fixes it, and the state is then the GHZ state: perfectly formed and maximally Bell-violating. A Bell test spends the formed order: each site asked costs one link (11, 10, 9, 8, …, 0 of 11 known as sites are asked). Forming again makes a wall at each link with probability 1/2 under Born's weights, 1/(1 + w) under a tilt.

**Where this leaves the proposal.** There is a dial from ordinary quantum theory (w = 1, forming by supply) to the pure condition (w = ∞). Agreement is relational and leaves the frame free, which is the "global up" of the proposal, and that free bit is where the Bell correlations are. A formed world that shows Bell correlations must keep re-forming, at the cost of the first item.

**Before the soft condition is taken further, one test decides whether it can be kept:** a tilt that depends on the outcome can signal. S12: two parties share an entangled pair; one side's events are tilted; does the other side's statistics change? *Kill:* signalling at first order in (w − 1) → the tilt cannot be local, and the proposal is the pure condition (a boundary condition on histories) or nothing.

## 5f. Outcome of S12: the tilt signals (`t20_signal.py`)

A link (A1, A2) with A2 half of a Bell pair whose other half B is far away. All **Exact numerics**.

- With Born's weights nothing done at A changes B's state.
- With a tilt w toward agreement, A1 definite and the link asking ZZ, B is polarised by (w − 1)/(w + 1): 0.048 at w = 1.1, 0.5 at w = 3, 1 for the pure condition. The slope at w = 1 is 1/2: first order. Preparing A1 the other way reverses the sign, so a bit is sent.
- The same tilt with the link asking XX, or with A1 free, leaves B unpolarised. B can read which question was asked.
- In general any departure from Born's weights on one half of a Bell pair shows at the other half, in the direction of the question. A tilt is invisible only when the tilted outcome is independent of the entangled partner.

**Kill condition met.** The soft condition is not a local rule that respects no-signalling. Nor is the pure condition (Rule A) if it applies to some links and not others. Two things survive:

1. **Forming with no tilt.** The w = 1 column of S10: ordinary quantum theory forms the tiling given a supply of free bits, about ten free tiles for each tile kept. No selection, no signalling, and nothing new except the reading: events fix the initial state, the tiling is where the supply has been used up.
2. **The condition as one statement about the whole history**, applied to every link with no choice. Nobody inside can use it to signal. Its price is a prediction: where the world is forming, the statistics of far partners depart from Born's rule by the amount above.

**What this means for the aim.** Neither survivor is yet a step toward Einstein's equations. The first is quantum theory with a supply, and the open question it leaves is what the supply is; that is where an expanding space would enter, and where an area law would have to be shown (S6). The second is a boundary condition on histories, and the open question is whether it can be stated without a preferred time ("the whole history" needs a relativistic meaning). The next stage should be S6 on the first survivor: free bits that arrive only at the boundary of a region, and how the bits a region has fixed scale with that boundary.

## 5g. Outcome of S13: the condition on the whole history, and Born's rule (`t20_global.py`)

The author's question (27 December, third note): why is Born's rule needed at all, and is a measurement "now" or a lowering of the entropy of the initial state.

- **Born's rule is counting (Exact).** With nothing fixed at the start, the probability of a record is Tr(K†K)/d: the share of the initial state space that the record leaves. For classical gates it is the number of compatible initial bit strings over 2ᴺ. Every probability of quantum theory is a ratio of two such counts. So in this picture Born's rule is not a separate postulate; the postulate is that nothing is fixed at the start and every part of it counts equally. Checked on random circuits to 1e-15.
- **A condition on the whole history reweights histories and nothing else (Exact).** It is a probability over ordinary histories: records are consistent, the past is never rewritten, and no "now" is needed. "A bit of the first state is flipped at each event" is the same statement as "the initial state given the record so far".
- **The departure from Born's rule is a likelihood ratio (Exact).** P(k | C) = p_k L_k / Σ p_j L_j, with L_k the chance that the rest of the history meets the condition given the outcome k. Only the part of the condition after the event matters; the part before is a different prepared state.
- **Numbers.** A qubit in |+⟩, measured, turned by θ, then conditioned to agree with a definite tile: P(0 | C) = 1, 0.933, 0.854, 0.750, 0.500 for θ = 0, π/6, π/4, π/3, π/2 against Born's 1/2; with a tilt of 3: 0.750, 0.717, 0.677, 0.625, 0.500. Anything that turns the record before the condition applies undoes the departure.

**The prediction, as far as it goes.** An outcome is favoured in proportion to how much likelier it makes the forming still to come. Where outcomes do not bear on later agreement, Born's rule is exact; on the tree of S9 every tile type asks the same number of links, so most outcomes of a tiling world are neutral. Where a stable record bears on later agreement, the departure is the likelihood ratio.

**What is still missing.** The condition itself (which histories). A statement of "after the event" without an order of events. And the test of whether a condition exists whose departures vanish for every local observer: then it would be unobservable, an account of where the initial state came from and nothing more. That test is S14.

## 5h. Outcome of S14: a condition that no local observer sees (`t20_unseen.py`)

**Exact.** The departures from Born's rule, summed over the events of a history, equal the selection of the condition, D(P_C || P) bits (chain rule). A condition on the record that shows no departure at any event is no condition.

**Exact.** The departure can be out of every local observer's reach. If the events are fair and independent, a condition made of parity checks on the record leaves every set of fewer than d events with exactly Born's statistics, d being the least weight of a sum of checks. Four checks on 15 fair events of a quantum history: 4 bits removed, every set of 7 events unchanged. The trade is Plotkin's bound, d <= n 2^(m-1)/(2^m - 1): one bit can hide from all but the whole record, many bits from observers who hold fewer than about half.

**Negative.** Agreement of neighbours is a check of weight 1 or 2. The conditions that hide do no forming, and the forming condition does not hide. This is S12 again from the other side.

**Negative.** The reach d is counted on free outcomes, and the questions asked decide which outcomes are free. A parity over the records of a Bell pair and three other bits has weight 5 if the pair is asked different questions and 3 if it is asked the same: whoever holds the three other records reads the question asked far away. A hidden condition is safe from signalling only if it stays long for every choice of questions.

**What is still missing.** Whether any condition stays long for every choice of questions, or whether that too reduces it to no condition. Unequal weights (S8), where "fair and independent" fails. The condition without an order of events.

## 5i. Outcome of S15: what survives every arrangement (`t20_choices.py`)

**Negative.** A condition on records does not stay hidden once the experimenters may apply gates and bring helper qubits. A helper coupled to each system of a check before its event carries the check's parity, and one event on it is forced: the least reach of any check is one event, for whoever reaches all its events. This holds for events spread in space and for events in a row on one system.

**Negative.** A check of three or more events, two of them made on a Bell pair, lets a helper asked first read which question will be asked later at one end of the pair.

**Exact.** What survives is a condition on the start: some operators fixed in the initial state. This is ordinary quantum theory with that initial state, so Born's rule holds and nothing signals under any arrangement. If every fixed operator involves at least d sites, every set of fewer than d sites is exactly as if nothing were fixed.

**Numeric.** Gates carry such bits into reach. A ring of 48 that looks unfixed in every block of 14 sites becomes fully fixed site by site under 48 layers of gates with no events.

**What this does to the proposal.** "Nothing fixed at the start" and "the condition" can be one statement: the start has fixed bits, all out of local reach. Then the forming of local order is dynamics, not selection; events are ordinary; Born's rule is exact (for the true initial state; S13's count is what every local observer would use). What is given up: the entropy of the initial state is not lowered by events. It is low from the start and only looks high. And the history read backwards is ordinary scrambling from an ordered state, so the end with the tiling is the low-entropy end in the usual sense (S2: no arrow comes out; it is put in).

**Open.** The hypothesis that these are the only conditions that never signal. How many bits can be fixed out of reach of d sites (the bounds for quantum codes), and for how long the dynamics keeps them there. Whether a dynamics with a tiling as its fixed point exists that does this from typical hidden starts, and not from one start made by running it backwards.

## 5j. Outcome of S6: the area law (`t20_area.py`)

**Exact.** A pure state whose fixed bits are local has S(A) <= (generators cut) / 2. So the formed end of S15's history, where all fixed bits have come into local reach, has an area law whatever the generators are. Events inside a region never raise its S, so a region can fix at most its boundary's worth, and its supply is what crosses the boundary.

**Exact numerics.** Toric code: S = perimeter - 1, two free bits for the frame. Graph state on the Spectre meeting graph (4401 tiles): S = 0.503 (meeting pairs cut) - 1.9 over discs of 12 to 616 tiles. One-sided agreement: S = 1. Forming (scrambled toric state run back): from the volume of each block to its perimeter - 1.

**The gate.** S6's kill condition is not met. The area law needs two-sided agreement (operators on neighbours that do not commute); a classical tiling and one-sided agreement do not have it.

**What S7 would need, and does not have.** (1) Energy: there is no Hamiltonian, only gates. (2) A temperature tied to acceleration: there is no boost; the gates have a rest frame (the walls of v19 in another form). (3) A relation between the area a region loses and the energy that crosses its boundary. The natural first test is (3) in its weakest form: with a local Hamiltonian whose ground state is the formed state, whether the free bits of a region change by an amount fixed by the energy put in at its boundary (an entanglement first law). That is a stage of its own and should have a kill condition before it is started.

## 5k. Outcome of the first test of S7 (`t20_heat.py`)

**Kill condition, set before the run:** S7 stops if S(A) does not respond at first order to energy put in at the boundary of A.

**Negative, exact.** For stabilizer states the condition is met. rho_A is flat, so K_A is a constant and S(A) is the same in every eigenstate of the stabilizer Hamiltonian. All of S0 to S15 and S6 live in this world. There is no temperature in it.

**Numeric.** Outside it the condition is not met. For the Ising chain (agreement of neighbours against a single-site term that does not commute with it), K_A = c sum_x x h_x to 6e-7, with c h = 2 K'(1/h) to 1e-5 and c -> 2 pi / v at the critical point; the first law dS = d<K_A> holds with a second-order remainder. So T(x) = 1 / (c x): the Unruh form, with the excitation speed.

**What this changes.** S8 (beyond stabilizers) is no longer optional: unequal weights are where temperature is. The formed state must be the ground state of a Hamiltonian with terms that do not commute, not a stabilizer state.

**What is still missing for Jacobson's argument.** (1) A boundary that moves: here the region is fixed by hand, and energy changes S at fixed boundary. In Jacobson's argument the area changes so that S stays tied to the area. That needs geometry that responds: the tiling itself (which tiles meet) must depend on the state. (2) A coefficient that does not depend on the lattice: S per boundary pair was 0.5 bits for the graph state, and for the Ising chain it runs with h. (3) No rest frame: v is the lattice's speed, and the lattice has a frame; near the critical point the low-energy theory has none, and that is the only place this can be asked. Next stage, if wanted: (1) in the smallest form, a chain or patch where a link is present or absent as a quantum variable and the energy near a cut changes how many links the cut crosses. Kill: if the number of links cut does not respond to energy at first order with the same T(x).

## 5l. Outcome of the second test of S7 (`t20_cut.py`): no field at a distance

**Kill condition, set before the run:** the equation da(m+1) - 2 da(m) + da(m-1) = c de(m) must hold for energy at a distance from the cut, with a remainder that shrinks with the perturbation. (The stage proposed in 5k, a link as a quantum variable, was replaced by this: with "area" already defined as the free bits of a cut, no new variable is needed to ask the question.)

**Met.** The equation holds only where the energy lies outside the region. With the energy inside at a distance, the free bits reach 0.86, 0.47, 0.27, 0.09 of the first-law value at distances 1, 5, 10, 30 (h = 1.25, eps = 1e-4) and the remainder does not shrink. A pure excitation changes a cut only where it sits.

**Exact.** dS <= d<K> is Bekenstein's bound; a pure state obeys it from both sides, which leaves nothing far away.

**Why, and what it rules out.** The gap. In any gapped formed state (every state of S6, and the Ising chain off its critical point) energy cannot change a distant boundary's free bits. So the picture "tiling formed, area law, energy bends the area" does not close for a gapped tiling state.

**What is left.** The critical point. There the excitations of size x have energy of order v / x, so c x E stays of order one at every distance, and the first law can hold at all scales. But there the free bits of a cut grow with the logarithm of the size (in one dimension), not with a count of links, and the area law of S6 is lost in the form found. A two-dimensional critical state has an area law again with a non-universal coefficient. Honest position: Jacobson's route needs a formed state that is critical, not a glass. That is in tension with the proposal's end state (a perfect, rigid tiling), and should be decided before more stages are spent on it.

## 5m. Outcome of the third test of S7 (`t20_critical.py`): the critical point

**Kill condition, set before the run:** for excitations whose size grows with their distance from the cut, the share of the first-law value reached must not fall with the distance.

**Not met.** At h = 1, packets of width D / 2 at distances D = 4 to 128 have E w constant (1.12 to 1.20) and reach 0.90 to 0.93 of the first-law value at eps = 1e-6 and 0.96 to 0.97 at 1e-8, with no trend down in D and convergence to 1 in eps. With the gap (h = 1.25) the same packets fall to 0.08. No fitted number: c = 2 pi / v.

**What the area is there.** The free bits of a cut are 1/12 bit per doubling of the size: a count of scales, not of links.

**Negative.** Small excitations far away are not felt even at the critical point (0.07 at D = 128, width 2).

**Where the route stands.** (a) area law: gapped two-sided states (S6). (b) temperature 1/(c x) and first law near the boundary: any non-stabilizer state (5k). (c) response at a distance: critical only (5l, 5m). So (a) in its form "count of links" and (c) do not hold in the same one-dimensional state. In two dimensions a critical state has both an area law (non-universal coefficient) and gapless modes, and that is where the next test has to be: free fermions on a square lattice or on the Spectre meeting graph, discs of several sizes, whether dS = d<K> with K = (2 pi / v) times the energy weighted by the disc's (R^2 - r^2) / (2 R) holds for wide packets, and whether the changes for all discs come from one perturbed metric. Kill: the first fails at a distance, or the second fails at first order.

**For the proposal.** The end state as a rigid glass and the route to Einstein's equations do not go together: the glass has the area law and no response; the response needs a state that is scale-free. A tiling with a hierarchy (the Spectre substitution has one, inflation 4 + sqrt 15) is scale-free as a pattern; whether a quantum state on it is critical is a question about the Hamiltonian, not about the tiling.

## 5n. Outcome of the fourth test of S7 (`t20_relative.py`): the relative entropy

Prompted by reading the Nariai relative-entropy paper (`NARIAI_RELATIVE_ENTROPY.md`), whose chain is: modular weight; relative entropy of a wedge-local unitary excitation equals the change of the modular Hamiltonian; the modular weight is the Green kernel of the linearized Raychaudhuri equation; hence the change of area has magnitude 4 G S_rel, given the Einstein equations.

**Exact.** On the lattice the first three links hold in a gapped chain. For a unitary inside the region the free bits do not change and S_rel is the change of K at any strength. Computed from the definition at 200 digits and compared with c sum x de(x): equal to 1e-16 at distance 2 and to 2.8e-4 at distance 12 on 72 sites, the remainder shrinking fast with the size of the chain. S_rel is linear in the distance with slope c E.

**So the result of 5l has to be read with care.** "Area does not respond to energy at a distance in a gapped state" is true of the free bits. It is false of the relative entropy. The lattice has two candidates for the area and they are different quantities: a count at the cut, and a distinguishability of the region.

**What this means for the route.** (1) If area is the count of free bits (S6 and the proposal: space is agreement), Jacobson's relation needs a critical state (5m). (2) If area is whatever responds to S_rel (the modular derivations), the relation is the first law plus the form of K, and it holds in any state that is not a stabilizer state; but then the area is not a count of anything in the state, and the response has to be supplied by a dynamics of the links, which v20 does not have. That dynamics is what the continuum papers call the Einstein equations and assume.

**Next, if wanted.** The smallest model in which (1) and (2) could be compared: links as quantum variables with an energy that depends on agreement, where a unitary excitation inside a region changes, through the Hamiltonian's evolution, the number of links cut. Then ask whether the change of that count over time follows S_rel. Kill: it does not, at first order. This is a model with a real back-reaction and is larger than the stages so far.

## 5o. Outcome of the fifth test of S7 (`t20_backreaction.py`): a back-reaction

**The model.** A classical static link variable on every bond, elastic and massless, coupled to the Ising chain either as a lapse (it scales the whole energy at the cut) or to the agreement term alone. This replaces the model sketched at the end of 5n (links present or absent, evolving in time): the question there was whether a count at the cut can follow S_rel, and the smallest model that can answer it is static and linear.

**Kill condition, set before the run:** the matter gives the link a mass, so that it does not follow the prediction at a distance.

**Not met for the lapse.** Exact: a uniform lapse changes no state, so the matter induces no mass. Measured: the matter's answer has zero sum and zero second moment; phi equals (lam / K c) x (first-law value) to 4e-6 or better at distances 5 to 70, for lam up to 1.

**Met for the agreement coupling.** Induced mass term -0.2779 lam^2 phi^2 / 2; phi over the prediction falls as sin(q d) / (q d).

**What this says about the proposal.** In v20 a link is an agreement. A variable that measures or sets the strength of agreement cannot be the thing whose value is the area in the modular derivations. The variable that can is one that sets the local rate of everything (a lapse: the local unit of energy, or of time). In the proposal's own words, that is "time as an operator" made local: how fast the refinement runs at each place. That reading is a hypothesis and is not tested here.

**What is put in by hand, and so not explained.** No mass for the link's own elastic energy; the counterterm for the vacuum energy (-2.127 per bond here, the cosmological-constant problem in small); the retarded data; the coefficient lam / (K c).

**Open, in order of cost.** (1) Two excitations: does the link give an attraction with the same constant (the lattice form of "the same G at the horizon and at infinity")? Cheap. (2) The link as a quantum variable with its own dynamics: does the constraint survive, and what are its fluctuations? (3) Two dimensions, where a lapse is not the whole metric and a tensor is needed. (4) Where the lapse comes from in a model whose only primitives are events and agreement.

## 5p. Outcome of the sixth test of S7 (`t20_fall.py`): attraction and fall

**Kill condition, set before the run:** no attraction, no fall toward the lower lapse, or a different constant.

**Not met.** Two excitations attract with F = (g / 2) E_1 E_2, g = lam^2 / K (to 2.3e-5 against the formula for a clamped stretch). A packet falls toward the lower lapse with the acceleration its dispersion gives (1 per cent). The lapse at a cut is (g / c) S_rel. One constant.

**Equivalence (v18's R2), found and limited.** The weight of a slow packet is its rest energy D and its inertia is D / (2 sqrt h)^2: weight and inertia agree at low momentum at every h. Packets with a spread of momenta fall less, as fast things do in a static frame, and the lattice dispersion departs from the relativistic form at momenta of order one. The speed in the dispersion and the speed in the temperature differ by up to 3 per cent away from the critical point.

**A correction made on the way.** The first packets were built with the wrong relative phase on the two Majorana operators of a site and moved at up to 0.9 sites per unit time; fixed by using the phase of the zero-momentum excitation. The same construction in `t20_critical.py` is not affected in what it reports (energies and first-law values of the packets, not their motion), but its packets are not at rest.

**Where S7 stands after six tests.** In one dimension, at first order, with a classical static link: area law (gapped, two-sided); temperature 1/(c x); relative entropy = energy weighted by distance, exactly; a lapse whose value at a cut is that relative entropy times g / c; the same g in attraction and fall; equivalence at low momentum. Put in by hand: the lapse and its massless elastic energy, the vacuum counterterm, retarded data, g. Not there: two or three dimensions (tensor, waves), a quantum link, anything beyond first order, and a derivation of the lapse from events and agreement.

**Next, in order of what would most change the picture.** (1) The origin of the lapse: in a model of events, a local rate of events is a lapse. Does the forming history of S15 (gates bringing hidden bits into reach) have a local rate that couples to everything equally? (2) Two dimensions with free fermions: is a scalar lapse enough for the first law of discs, or is a tensor forced? (3) The quantum link.

## 5q. Outcome of the seventh test of S7 (`t20_rate.py`): the origin of the lapse

**Found (Exact, Numeric).** The local rate of whole events is a lapse. It multiplies everything an event does, so the coupling is universal with nothing added; a uniform change of rate is a change of the unit of time (this is the lattice reason for no mass in 5o). Matter falls toward where events are rarer (-7.260 a against -7.273 a).

**Negative 1: chance.** If events of finite size happen by chance, the fall is lost and the matter heats: the packet loses 90 per cent of its energy at event duration 0.1, 5.7 per cent at 0.0016, and the fall is recovered only in the limit. This is v18's wall (noise in time heats) met again from a new side. Events must be small, or their times must be definite.

**Negative 2: the coupling between neighbouring rates.** The order of precedence of two-site events ties neighbours to within one gate. That is a real coupling of local times, with a built-in limiting speed, but it is not the elastic energy of 5o: a slow place brings the whole ring to its rate, and the lead of the surroundings is not proportional to the slowing. It is the kinematics of a causal order, not a field equation.

**Negative 3.** Nothing makes events rarer where energy is.

**So the lapse splits in two.** Its kinematics (what it is, why it is universal, why it has no mass, why matter falls) comes from events. Its law (Poisson with energy as source, the constant g, retarded data, the vacuum counterterm) does not. The second is what would be Einstein's equation.

**What could supply the law, as hypotheses with tests.** (H1) Events need a supply of free bits (S4, S6), and energy uses it up: then the rate falls where energy is. Test: in the stabilizer model with supply through the boundary, whether the rate of fixing events in a region falls in proportion to what is already fixed there, and whether the deficit spreads as a Laplacian. (H2) The rate is set by the modular Hamiltonian itself: each region runs at the temperature 1/(c x) of its own cut (5k), so the lapse is the Rindler lapse of the nearest boundary of agreement. Test: whether a consistent assignment of rates from K exists for overlapping regions. (H3) No law: the rate is a gauge (E3), and only the order of precedence is physical; then gravity is in which events precede which, and the test is in two dimensions.

## 5r. Outcome of the eighth test of S7 (`t20_supply.py`): the supply hypothesis (H1)

**Kill condition, set before the run:** the shortage of free bits around a place where events are asked must reach the boundary as a solution of the Laplace equation, for classical gates; and for scrambling gates, if H1 is to describe v20's own dynamics.

**Classical gates: not met.** The chance that an event fixes a bit obeys the Laplace equation exactly, with the events as sinks; straight ramps from the supply at the ends to the matter; screening length sqrt(D / p_0) when events are asked everywhere. The reason is only that gates conserve free bits and events use them.

**Scrambling gates: met as stated.** The shortage still reaches the boundary, but the profile bends (0.099 above the straight line at mid-ramp) and background events leave a floor (0.105) where a screened field would vanish.

**And in neither case is it a lapse.** The field is the rate of fixing events. Gates run at the same rate everywhere, so nothing falls, and the source is the asking of events, not energy. It also needs a current: free bits must keep flowing from a boundary into the matter.

**Where this leaves the law of the lapse.** Three things are now separate. (a) A universal rate (5q): the rate of whole events. (b) A long-ranged field with a Laplacian (5r): the availability of free bits. (c) A source that is energy: nowhere. The lapse of 5o is all three at once. A model in which (a) and (b) are the same thing needs events that cannot happen at all without a free bit, gates included: then the rate of everything would be the availability. That is a definite model (dynamics by exchange with free bits) and can be tested for universality and for the fall of a packet; whether its source is energy is a further question. H2 and H3 of 5q are untested.

## 5s. Outcome of the ninth test of S7 (`t20_exchange.py`): exchange with free bits

**Kill condition, set before the run:** (a) two processes at different multiples of the availability, or (b) tracers do not move toward the lower availability.

**(a) not met.** Clock and colour rates are fixed multiples of the availability to 1 per cent along the ramp; the availability obeys the Laplace equation; a clock near the matter runs four times slower. A universal rate with a law.

**(b) met.** Tracers move away from the matter (-6.3 sites in 200 steps), at the velocity J / (1 - a) that conservation of sites requires. The free bits that make the rate low near the matter arrive as a current, and what they turn into must leave.

**Why this closes the supply route.** The failure is not of this rule. A rate lowered by the using-up of a conserved thing needs a current of that thing, and a current carries matter. The lapse of 5o is static: energy lowers it and nothing flows. So the law of the lapse is not a conservation law of free bits.

## 5t. S7 in one dimension: closed, with this account

Found, each with its test: an area law (5j); a temperature 1/(c x) and the first law (5k); the relative entropy as energy weighted by distance, exactly (5n); a lapse that follows it (5o), attracts and makes slow matter fall with one constant and with weight equal to inertia (5p); the lapse as the local rate of whole events, universal and massless for a reason (5q); a Laplace law from the supply of free bits (5r, 5s).

Not found, each with its test: free bits that respond to energy at a distance in a gapped state (5l; only at a critical point, 5m); a count at the cut that follows the relative entropy without a lapse put in (5n); events by chance that do not heat (5q); an elastic coupling of neighbouring rates from the order of events (5q); a source that is energy (5q, 5r); attraction from a supply (5s).

The one-sentence state of the route: the kinematics of a lapse comes out of a model of events, and the Einstein side (what sets the lapse) has to be assumed, exactly as in the continuum derivations, where it is the identification of relative entropy with area.

**What is left that is not more of the same.** (1) Two dimensions: whether anything changes when a lapse is not the whole metric. (2) H2 and H3 of 5q. (3) Consolidation: the paper now has 24 Results; it needs a figure or two, the references checked, and a decision on whether the gravity part (Results from the area law on) is a second paper.

## 5u. Two papers

The paper was separated at the area law into `quantgrav_initial_state.tex` (14 Results: S0 to S5 and S9 to S15) and `quantgrav_lapse.tex` (10 Results: S6 and S7). Neither cites the other. The second defines in its own Section 2 what it uses of stabilizer states, events, gates and tilings. Still to do for both: figures (done, section 5w), and the comparisons with the literature checked against the primary texts (done for seven, section 5v). The 22 references themselves were checked on 2026-12-28 against Crossref (21 DOIs, now in `quantgrav.bib`; none retracted or corrected there) and arXiv (1); one first name was wrong (Dorau) and one entry was still the preprint (the Spectre paper).

## 5v. The comparisons with the literature, checked

The references were checked against their registry records (5u). Then seven papers were read (arXiv full text, 2026-12-28) for what the two papers say they show. What changed:

- **Peschel, Kaulke and Legeza.** The paper gives the levels of the corner transfer matrix, (2j+1) pi K'/K, and the linear form of its logarithm with a constant it does not state. So "c h = 2 K'(1/h) is the corner transfer matrix value" was an attribution the source does not carry. New test in `t20_heat.py` (4 tests now): the levels of K_A are (2j+1) pi K'(1/h)/K(1/h) to 1e-5 (j = 0, 1, 2) and 2e-4 (j = 3). The constant 2 K'(1/h) is stated as found here.
- **Gullans and Huse** is the source of the purification transition; Li, Chen and Fisher and Skinner, Ruhman and Nahum are the entanglement transition for pure states. Their critical rate for random Clifford gates, 0.16, lies in the interval found in S1 (0.1 to 0.16).
- **Fattal et al.** give the entropy across a cut as half the rank of the non-local part of the group, not an area law; the bound of S6 follows from it.
- **Cardy and Tonni**, Section 3.5: their weight for a region at the end of a finite system is the beta(x) of `t20_critical.py` (same function, written from the other end).
- **Calabrese and Cardy**: (c/6) ln L with boundaries; 1/12 bit per doubling at central charge 1/2. **Casini**: the bound S <= K from positivity of relative entropy. **Dorau and Much**: scalar field, local Rindler horizon, entropy-area relation assumed. These three stand as written, with the conditions added.
- **Gisin 1990** is about non-linear dynamics only. The sentence that cited it for departures from Born's weights now cites it for non-linearity and gives the Born's-weights case as this model's own result. **Mermin 1990**: "state of largest violation" was not checked and is now "the state for which the inequality was written". Neither publisher page loaded; both are still unread.

Not opened: Jacobson, Bisognano and Wichmann, Kitaev, Hein et al., Aaronson and Gottesman, Bell, GHZ, Aharonov et al., Gleason, Li et al., Skinner et al., Smith et al. They are cited for the standard result only.

## 5w. Figures

Twelve figures, three for the first paper and nine for the second, drawn by `t20_figures.py` from the results files into `figures/` (`make initial-figures`); the script computes nothing. Paper I: events against their rate (S1); conditions that do not show (S14, S15). Paper II: the area law and forming (S6); how far the first law reaches (S7: critical against gapped, and the remainder of the relative entropy); attraction and fall (S7 test 6); a supply is not a lapse (S7 tests 8 and 9). `make initial-test` skips the figure script. Added last: the tiling with its meeting graph and its free bits (S10; the drawing is built by `spectre_patch.py`, the one panel not read from a results file), the back-reaction (S7 test 5), and the lapse from events (test 7). Every Result with a table or a series now has a figure or a table; the Results without one are exact statements.

## 5x. Numbers in the papers against the results files

Every decimal number with two or more decimals in the body of the two papers (115 and 307) and every number in scientific notation was compared with the values stored in the `results_*.json` files, allowing a sign, a per cent, a complement and a factor of two. 26 had no direct match; 24 are derived values that check by hand (the constant 2.890, the ratios S / pairs, c h, the differences per doubling, 2 pi / (2 sqrt h)). Two were wrong in the last digit and are corrected in the paper, the README and the docstring of `t20_fall.py`: the fall of the wide packet at h = 1.05 is -4.064 (was -4.065), and the value from its momenta for the packet of width 10 at h = 1.25 is -4.217 (was -4.218). Not covered by this check: whole numbers, numbers with one decimal, and statements in words.

## 5y. S7 in two dimensions (`t20_plane.py`)

Section 5t closed S7 on a line with this left over: a gapped chain has an area law and no response at a distance; the critical chain responds and has no area law. On a plane a critical state can have both. Model: free fermions with half a flux quantum through every square (two cones), half a cylinder as the region. Kill conditions set before: (a) no area law in the critical state; (b) the share of the first-law value falls with distance for packets as wide as they are far.

Outcome: neither is met. S = 0.4422 bits for each row cut less 0.339; the share is 0.84 to 0.88 at D = 2 to 16 (eps = 1e-6) and rises to 0.98 as eps falls, with the coefficient 2 pi / v and no fit; gapped 0.86 to 0.46; narrow 0.88 to 0.19. A first run with packets at k = 0 (the top of the band) gave falling shares for all three; the packets belong at the cones. In the paper as Result `res:plane` (the eleventh of `quantgrav_lapse.tex`), with a table and a figure.

What this changes: the statement "the free bits of a cut respond to distant energy only where they are no count of links" is true on a line and false on a plane. What it does not change: that a change of the count on the boundary is a change of geometry is still assumed, and the law of the lapse is still not found.

Next (not started): the local form. Which rows of the boundary gain the free bits, given where the energy is along the boundary; regions other than a half cylinder (discs), and whether the changes for all regions come from one perturbed metric; then the Spectre meeting graph in place of the square lattice.

## 5z. The local form (`t20_rows.py`)

Question: which rows of the boundary gain the free bits. Measure: the diagonal of H(C_A), a share of S(A) for each site. Kill condition set before: the gain's rows nearer to a profile spread over the distance than to the rows of the energy.

Outcome. Not met: the gain is in the rows of the energy (distance 0.21 against 0.84 to 1.17), a little wider, and the widening does not grow with the distance. Two things not asked for, both Negative: the gain is at the depth of the energy and not at the cut (about a tenth of it nearer the cut than half the distance), and the other half of the lattice gains nothing (0.001 of d<K> against 0.9). So the response found in 5y is the entropy of the excitation itself at the temperature of its distance; what the two sides share does not rise. This is the two-dimensional form of what 5m and 5n found on a line. In the paper as Result `res:rows` (the twelfth), with a figure.

What it means for the route: the first law gives a source that is local, row by row, for whatever is set equal to a change of area. It does not give the change of area. The identification is still the postulate.

Next (not started): excitations that are pure (for which both sides have the same free bits) at second order; discs; the Spectre meeting graph.

## 5za. Pure excitations (`t20_pure.py`)

The case left by 5z. Kill condition set before: the count across the cut answers if dS(A) for a pure excitation is a share of the first-law value of the order of the mixed one.

Outcome (Negative): it does not answer. For a rotation inside A, dS(A) = dS(B) = 0 to 1e-11 (a theorem: a unitary of one side) while d<K> = 11.7 to 11.9 theta^2. For a pair, dS(A) = dS(B) is below a thousandth of d<K>, either sign, no first order. In the paper as Result `res:pure` (the thirteenth), with a table.

Where S7 on a plane stands. (1) A region's free bits answer to energy that is mixed in, at the first-law value with the temperature v / (2 pi x), in the rows and at the depth of the energy. (2) What two sides share across a cut answers to nothing at a distance, mixed or pure. (3) The first-law value of a pure excitation is all relative entropy. This is the conclusion of 5t on a line, now with an area law in the same state.

Next (not started): energy that crosses the cut in time. That is the setting of the thermodynamic argument (heat through a horizon), and it is the one place where what the two sides share must change, at least while the energy is crossing. Then discs and the Spectre meeting graph.

## 5zb. Energy that crosses the cut (`t20_cross.py`)

The setting of the thermodynamic argument. Kill condition set before: a lasting change of S(A) = S(B) of the order of the packet's first-law value, after a pure packet has crossed.

Outcome (Negative): none. The two sides share 2.18 theta^2 more while the packet is on the cut (2.4 per cent of its first-law value at the start, 90.3 theta^2) and 0.018 theta^2 at the end. Mixed in, the gain of A runs down to nothing as the packet reaches the cut and the gain of B is built up beyond it, each following its side's first-law value where that is below about 10 nats. In the paper as Result `res:cross` (the fourteenth), with a figure.

Where the plane stands after 5y to 5zb. The matter supplies a source: the first-law value, with the temperature v / (2 pi x), local in the rows and at the depth of the energy. It supplies no answer: nothing countable across a cut changes at a distance, at rest or after crossing. This is 5t again, in two dimensions and in a state with an area law, and it meets 5o from the other side: the answer must be a variable of the geometry (a lapse, a link), and its law is assumed.

Next (not started), in the order I would take them: (1) a link variable on the plane, as 5o on a line: with the lapse coupling, does it follow the first-law value row by row, and does it stay massless; (2) discs, and whether one perturbed metric accounts for all of them; (3) the Spectre meeting graph in place of the square lattice.

## 5zc. A link variable on the plane (`t20_link.py`)

Kill conditions set before: (a) the matter supplies the law of the lapse if its answer has a q^2 term of the stabilizing sign; (b) a Laplace lapse answers row by row if its rows along the cut are nearer to the weighted energy than to the spread profile.

Outcome, both Negative. (a) chi(0) = 0, chi >= 0 always (destabilizing), and chi / q^2 -> 0: 0.017 |q|^3 critical, 0.023 q^4 gapped. (b) The Laplace lapse summed along the cut is the line's lapse exactly; row by row it is the spread profile (distance 0.06 to 0.34) and not the weighted energy (1.08 to 1.41). In the paper as Result `res:link` (the fifteenth).

Where S7 stands, line and plane. Supplied by the model and the matter: an area law; a temperature v / (2 pi x) and a first law; a source, the first-law value, local to the place of the energy; the kinematics of a lapse (a local rate of whole events, with no mass). Not supplied: any change of what two sides share, at rest or after crossing; the law of the lapse (no elastic term from the matter, and the wrong sign; events by chance heat; a supply of free bits carries matter away); and, on a plane, the variable itself, since a lapse with a Laplace law is spread where the source is local.

Next (not started). The local quantity of the continuum argument is the focusing of the boundary's rays, which needs links along the cut and not only a lapse. A test would give each bond its own scale (a lapse on bonds along x, a second variable on bonds along y), ask which combination has a source that is the first-law value row by row, and whether the matter leaves that combination without a mass. Then discs, and the Spectre meeting graph.

## 5zd. A scale on every bond (`t20_bonds.py`)

Kill conditions set before: (a) some bond variable answers row by row under a law local along each row; (b) it can be the answer only if the matter leaves it without a mass.

Outcome. (a) Yes: the scale b of the bonds along the cut, with a second difference across the cut as its law, has at the cut the rows of the weighted energy to 0.001. (b) Negative: chi(0) = 0.164 for b alone, destabilizing; the only direction without a mass is a = b, the lapse; a = -b has 0.655. In the paper as Result `res:bonds` (the sixteenth).

Reading. The variable that is local is not the one that is protected. The lapse is protected because a uniform lapse is a unit of time. A uniform b is a stretch of one direction, which in the continuum is a change of coordinates and on this lattice is a change of the Hamiltonian. So the wall is no longer the first law, the locality or the kinematics: it is that the lattice has lengths. This points back at the first paper's starting point: space as the pattern of what has agreed with what, with no lengths on the bonds.

Next (not started). A model in which the bonds have no scale to change: matter on a graph whose Hamiltonian depends only on which sites are joined, with the graph itself as the variable (which pairs meet), on the Spectre meeting graph or a random planar one. The test: does a change of the graph near a cut (a pair of tiles re-joined) answer the first-law value row by row, and is a uniform change of the graph free. This is a new stage and needs its own plan.

## 6. What is not in v20 yet

Born's rule with unequal weights (S8). Any dynamics of geometry. Einstein's equations: the plan names one route (S5 to S7) and nothing here is a step on it yet. The earlier walls (v18 Result 24, v19 S1 to S3) are not revisited: v20 has no noise in time, so they do not apply, and that is its reason for existing, not a result.

## 7. Rules

As v18 Section 5 and v19 Section 6. In addition: every stage says how many bits of arrow it puts in; a statement that is ordinary quantum theory rewritten is labelled as such.

## 8. Sources (by name only; none opened for this plan)

Gullans and Huse, and Skinner, Ruhman and Nahum; Li, Chen and Fisher, on monitored circuits and the purification transition (S1 reproduces it). Gisin; Del Santo and Gisin, on initial conditions with finite information. Kent on final boundary conditions. Price; Wharton, on all-at-once models. Jacobson (1995) on Einstein's equations from thermodynamics. Aaronson and Gottesman on simulating stabilizer circuits. To be read and checked before anything is quoted.
