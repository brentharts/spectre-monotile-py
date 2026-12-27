# toymodel_v20: events that fix the initial state (plan, revision 0)

Status: S0 to S2 done (`t20_events.py`, `README.md`). Labels as in v2 to v19: **Exact**, **Numeric**, **Negative**, **Definition**, **Argument**, **Hypothesis**.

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
- **S3 (S).** Bell in this language. GHZ and Mermin's inequality with Pauli measurements: which initial bit an event fixes depends on the setting chosen far away or later. State exactly what is given up, and check no signalling.
- **S4 (M).** A rule for events. Candidates: an event is an interaction (every gate asks one question about the pair); an event happens where it fixes rather than replaces; an event is whatever lowers a local entropy most. Measure for each the split fix/replace and whether the record survives. *Kill:* every rule either replaces at a finite rate for ever or freezes the dynamics.
- **S5 (M).** Agreement as geometry. From the fixed bits, a graph of who has agreed with whom; its dimension and distance. Relational events (do we agree?) against absolute ones.
- **S6 (M, gated on S5).** The area law: bits a block can fix against its size and boundary. *Kill:* volume law in the phase where bits get fixed.
- **S7 (L, gated on S6).** Jacobson's argument on the toy: a local horizon, a temperature, heat, and the relation that would be Einstein's equation. Not planned in detail until S6 is positive.
- **S8 (M).** Beyond stabilizers: unequal weights, so that Born's rule is not flat and the arrow of S2 can be asked again where forward and backward weights differ.
- **S9 (gated).** The tiling as the end state: is there a rule of events whose fixed point is a matching-rule state.

## 5. First outcomes (S0 to S2)

- The entropy of the initial state never rises, and it equals the entropy now (**Exact**).
- **Most events replace.** At every rate tried, 73% to 90% of events give up a fixed bit for a new one; at most 11% fix a free bit. The dynamics turns the fixed bits between events. So the preferred reading of Section 1 is the rare case, and S4 has a definite job: find a rule under which it is the common one.
- **At low rates the events do not reach the initial state.** Below a rate near 0.1 to 0.16 per site per layer, bits stay free for as long as was run (28 of 48 at 0.02). This is the purification transition of monitored circuits, known; the reading is that mixing dynamics hides the beginning from sparse events.
- **No arrow from conditioning.** Given the record, the beginning is as ordered as the present and no more (**Exact** by symmetry; local entropies 0.640 against 0.629 per site). A low-entropy past is not produced by events alone. The one thing that tells the ends apart is which end started with nothing fixed.

## 6. What is not in v20 yet

Born's rule with unequal weights (S8). Any dynamics of geometry. Einstein's equations: the plan names one route (S5 to S7) and nothing here is a step on it yet. The earlier walls (v18 Result 24, v19 S1 to S3) are not revisited: v20 has no noise in time, so they do not apply, and that is its reason for existing, not a result.

## 7. Rules

As v18 Section 5 and v19 Section 6. In addition: every stage says how many bits of arrow it puts in; a statement that is ordinary quantum theory rewritten is labelled as such.

## 8. Sources (by name only; none opened for this plan)

Gullans and Huse, and Skinner, Ruhman and Nahum; Li, Chen and Fisher, on monitored circuits and the purification transition (S1 reproduces it). Gisin; Del Santo and Gisin, on initial conditions with finite information. Kent on final boundary conditions. Price; Wharton, on all-at-once models. Jacobson (1995) on Einstein's equations from thermodynamics. Aaronson and Gottesman on simulating stabilizer circuits. To be read and checked before anything is quoted.
