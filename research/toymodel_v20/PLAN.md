# toymodel_v20: events that fix the initial state (plan, revision 0)

Status: S0 to S6 and S9 to S15 done (`t20_events.py`, `t20_rules.py`, `t20_tiling.py`, `t20_forming.py`, `t20_soft.py`, `t20_signal.py`, `t20_global.py`, `t20_unseen.py`, `t20_choices.py`, `t20_area.py`, `t20_heat.py`, `t20_cut.py`, `t20_critical.py`, `t20_relative.py`, `t20_backreaction.py`, `README.md`, `NARIAI_RELATIVE_ENTROPY.md`). S12 met its kill condition (Section 5f); S13 is the condition on the whole history (Section 5g); S14 is whether it can be unseen (Section 5h); S15 is what survives every arrangement (Section 5i). S6 passed its gate (Section 5j). S7's first test is done (Section 5k): killed for stabilizer states, alive one step outside them. Its second test met its kill condition (Section 5l): no response at a distance in a gapped state. Its third test passed (Section 5m): at the critical point the response is there at every distance. Its fourth test (Section 5n) is the relative entropy: it obeys the field equation exactly, in the gapped chain, where the free bits did not. Its fifth test (Section 5o) is a back-reaction: a link that multiplies the whole local energy follows the relative entropy; one that scales only agreement does not. The paper is `quantgrav_initial_state.tex` at the repository root (`make initial`). S4's question was answered by counting and is replaced (Section 5). Labels as in v2 to v19: **Exact**, **Numeric**, **Negative**, **Definition**, **Argument**, **Hypothesis**.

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

## 6. What is not in v20 yet

Born's rule with unequal weights (S8). Any dynamics of geometry. Einstein's equations: the plan names one route (S5 to S7) and nothing here is a step on it yet. The earlier walls (v18 Result 24, v19 S1 to S3) are not revisited: v20 has no noise in time, so they do not apply, and that is its reason for existing, not a result.

## 7. Rules

As v18 Section 5 and v19 Section 6. In addition: every stage says how many bits of arrow it puts in; a statement that is ordinary quantum theory rewritten is labelled as such.

## 8. Sources (by name only; none opened for this plan)

Gullans and Huse, and Skinner, Ruhman and Nahum; Li, Chen and Fisher, on monitored circuits and the purification transition (S1 reproduces it). Gisin; Del Santo and Gisin, on initial conditions with finite information. Kent on final boundary conditions. Price; Wharton, on all-at-once models. Jacobson (1995) on Einstein's equations from thermodynamics. Aaronson and Gottesman on simulating stabilizer circuits. To be read and checked before anything is quoted.
