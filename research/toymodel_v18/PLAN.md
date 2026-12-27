# toymodel_v18: gravity as the repair of quantum theory (plan, revision 0, draft)

Status: S0 to S29 done (S25, the late field beyond first order, lives in `t18_retard.py` and `t18_stripw.py`; S26, the strip's window from a generator, is `t18_window.py`; S27, the late field as a bath with a temperature for each frequency, is `t18_rates.py`; S28, a field with a spread of delays, is `t18_kernel.py`; S29, a retarded field between bodies, is `t18_retpair.py`) (S17 to S20: Rule F, a reduction rule with friction, as an average, on the state vector and on a falling probe, and the trade-off between reduction, equivalence and bounded energy; S14 to S16: J. Lockwood's planar particle, strip and corner sector, see `LOCKWOOD_MONOTILE_MASS.md`), S6 included (paper: `quantgrav_reduction_final.tex` at the repository root, `make reduction-final`; the draft is `quantgrav_reduction.tex`; see `README.md`, which ends with a table of where v18 stands); C1 to C6 and C8 are answered there (C1 in S7, the v1 form), C7 in part. S6 (gated) not started. Labels as in v2 to v17: **Exact**, **Numeric**, **Definition**, **Hypothesis**, **Negative**. Nothing here is a derivation of gravity or of state reduction. "Collapse", "free fall", "clock" and "equivalence principle" name parts of small models and are used for a result only when a test shows the part behaves that way.

## 0. Why v18: the question turned round

v2 to v17 asked how to get gravity out of a quantum or combinatorial structure (clock, 1/r, horizon, moving curvature, a 3+1 engine). The gravity side is where the negatives are (`TOYMODELS_OLD.md` Section 5; v16 and v17 on the engine).

v18 asks the opposite question, after Penrose (two interview clips, transcribed by the author):

1. Gravity is the one interaction with a principle of equivalence: it can be removed locally by falling freely. Penrose takes that as the key to how quantum mechanics must be completed. The aim is to fix quantum mechanics with gravity, and not to quantize gravity.
2. Decoherence does not solve the measurement problem. The usual argument starts with a wave function, replaces it by a density matrix, diagonalises, and reads the diagonal as a probability mixture of wave functions. The description of what exists changes twice. Penrose calls this a clever cheat, because the ontology at the end is not the one at the start.

So v18 has two requirements that earlier models did not have:

- **R1 (one ontology).** A model states what exists (one history, or one state vector) and no step may replace it by another kind of object.
- **R2 (equivalence).** Whatever is called gravity in the toy must be removable locally by a change of frame, and the reduction of a superposition must come from the part that is not removable.

## 1. Penrose's argument, as far as it is used here

As recalled; the sources in Section 7 have not been opened for this plan, and the formulas must be checked against them before anything is quoted.

- A particle in a uniform field g, described in the fixed frame and in the freely falling frame, has wave functions that differ by a phase: a term linear in position and time (g·x t) and a term in g² t³. For one field this is a change of description. For a superposition of two mass distributions there are two fields g₁, g₂, and no single free fall removes both.
- The part that cannot be removed gives an energy uncertainty E_G, the gravitational self-energy of the difference of the two mass distributions: the integral of |g₁ − g₂|² over space, up to a convention-dependent constant. The superposition is expected to last about ħ / E_G.
- Diósi reached the same rate from a master equation. The simplest parameter-free version has been tested underground and disfavoured (as recalled; Section 7). v18 does not depend on that version being right. It uses the structure: a rate fixed by a field energy of a difference.

## 2. What the repo already has that this needs

| piece | where | what it gives v18 |
|---|---|---|
| A shock, then a contract that settles past and future | v1 `AxisNetwork.py`, `CoupledParticleNetwork.py` | a reduction event as dynamics on one history: the oldest form of R1 in the repo |
| A density that gates updates with probability 1/ρ | v1 `GravitationalTimelineNetwork.py`, `GridWaveSimulator.py` | a clock field; the object R2 is tested on |
| A measurement is a constraint; with the flux constraint its influence does not decay | v2 Stage 1 | what a reduction event does to a history, exactly |
| The two-ended rule violates CHSH only through discarded runs | v2 Stage 4, v3 `t3_passrate.py` | a worked example of an ontology shift (history weight to table of data) |
| The pair is one qubit; its tunnelling along the Spectre to Hat flow | v6 Stage 0 | the superposition to be reduced, and the rate E_G has to beat |
| The bits read as charges; dipole couplings r⁻³ | v6 Stage 1, v10 | two mass distributions for one qubit |
| The overlap c as a clock rate (Franck–Condon) | v6 Stage 4 | a clock derived from a Hamiltonian; seam bits give c, tile bits c² |
| The field rule and Gauss's law | v2 Stage 5, v7 Stage 6 | a field g for a bit configuration |
| A Bell test with nothing discarded (two pairs, 2.45) | v7 Stage 1 | a test a reduction rule must not break, or must break in a stated way |
| The gauged register: matter is a standing record of geometry; the geometry–matter entropy is the Shannon entropy of the tiling distribution | v13 S3 | Penrose's "cheat" in exact form: the reduced state is diagonal in the tiling basis by construction while the whole state is pure |
| Tilings as records; the timelike Wigner's-friend correlator reaches 2√2 with the pair move | v14 S2 | a number that says whether tilings are absolute events |
| No dynamics tried distinguishes the directions of time | v2 Stage 3, v7 Stage 7, v14, v15 | reduction is the first candidate dynamics that is not unitary |

## 3. Connections (each with the test that decides it)

**C1. v1's contract is an objective reduction.** v1 never traces anything out. A shock is forced at one node and the same timeline readjusts in both directions. That is R1. What v1 lacks is a reason for the shock: its time and place are put in by hand. Penrose's criterion supplies one: a shock happens when the two branches' fields differ by enough for long enough. *Test:* S4.

**C2. v1's clock is all equivalence and no tide (Hypothesis).** The update probability 1/ρ on a single timeline can be removed by counting ticks in proper time, for any profile ρ(t), because one dimension has no curvature. If so, v1's "gravity" on one timeline is pure frame, which is exactly what R2 asks for the removable part. On the grid of `GridWaveSimulator.py` two neighbouring timelines with different ρ cannot both be retimed away. The difference is the toy's tidal field. *Test:* S1. *Kill:* a profile on one timeline that retiming does not remove.

**C3. The Hamiltonian clock may fall the wrong way (Hypothesis).** In v6 Stage 4 a particle's hopping is t·c(x). The bottom of its band is −2t·c(x), so a gradient of c is a force towards larger c, where the clock is fast. Gravity pulls towards slow clocks. v2 Stage 5 found the same kind of inversion for waves. The cure in general relativity is that the clock factor multiplies the whole energy, rest energy included. *Test:* S1. *Kill for the hypothesis:* the packet falls towards small c.

**C4. Universality of free fall is a test the toy can fail.** Seam bits give a rate c and tile bits c² (v6). Two particles that couple to different numbers of bits see different clocks. The weak equivalence principle says they fall alike. *Test:* S1, the ratio of the two accelerations. The lattice is also a preferred frame, so the equivalence can only hold at long wavelength, with corrections that should fall as (tile size / wavelength)² as in v7 Stage 5.

**C5. E_G for the bit comes from the tile (Definition, then Exact).** A pair qubit is a bump and a dent that swap. Read as mass (the area ledger), its two states are two mass distributions. With the field rule on a substrate, E_Δ = sum over edges of (g₁ − g₂)² is a number fixed by the geometry of the pair. The area jump closes at the Hat, so E_Δ should fall to zero there and be largest at the Spectre. That would give the old statement "frozen at the Spectre, plastic at the Hat" (v2 C8, C9) a rate and a reason. *Test:* S3. *Kill:* E_Δ is not monotone along the flow, or it does not vanish at the Hat.

**C6. One ratio decides quantum or classical.** The pair tunnels at a rate Γ(τ) (v6 Stage 0) and reduces at E_Δ(τ)/ħ. Their ratio along the flow, and along the inflation ladder (mass grows as λ² per level, size as λ), has one free constant, the toy's G. Gap 2.2 of `research/README.md` (no endogenous scale) becomes: is there one constant or several? *Test:* S3. *Kill:* the ratio needs a second constant chosen by hand.

**C7. The cheat, measured.** In the gauged register the matter is exactly decohered in the tiling basis. Penrose's objection is that this is not a reduction. The toy can say what the difference is worth: the pair move X_p τᶻ_pq X_q has an expectation in the pure state that the mixture does not have, and v14 S2's correlator is 2√2 with it and at most 2 without. With a reduction rule at rate E_Δ, tilings become events and the correlator must fall. *Test:* S0 and S4.

**C8. Reduction and the arrow.** A reduction rule is not unitary, so it can carry an arrow. By the rule of v15 an arrow put in by hand is labelled as such. The question is narrower: with the rate fixed by E_Δ, is the direction still an input? It joins the list of v2 C5 as input (vi). *Test:* S5.

## 4. Stages

Size: S a few hours, M a day, L several days. Every stage has a test that can fail.

### S0 (S): the ontology audit
- A table, like the arrow audit of v2 Stage 3: for each earlier result that uses "measurement", "record" or "entropy", which object exists at each step (history, state vector, density matrix, ensemble) and where it changes.
- The exact instance: the gauged register on K4 (v13). Compute the pure ground state, the reduced state of the links, and the ensemble of tilings with the same diagonal. List every gauge-invariant observable that separates the first from the third.
- **Fails if:** none does. Then in this model a superposition of geometries is unobservable and R1 is empty there. That would be a result.

### S1 (M): the equivalence principle on the clocks
- v1, one timeline: retime by proper time and compare the statistics of the relaxation with the flat timeline (C2). Exact for short timelines by enumeration, as in v2 `core.py`.
- v1, grid: the same with two profiles; define the part that survives retiming.
- v6 clock on a chain with a linear gradient of c: direction of fall (C3), ratio of accelerations for seam and tile bits (C4), and the phase between the fixed-frame and falling-frame solutions, to see whether the t³ term of Section 1 appears and at what wavelength the lattice spoils it.
- **Fails if:** the clock cannot be removed even when uniform, or free fall is not universal at any wavelength. Falling the wrong way is a Negative with a named cure to try (the factor on the rest energy).

### S2 (M): one probe, two fields
- A probe timeline (v1) or a hopping particle (v6) next to a source that is in two places. Each branch has its own clock and its own free fall. Define the identification of the two branches' times and compute what cannot be matched.
- Compare with the field form E_Δ of C5 on the same substrate.
- **Fails if:** the mismatch depends on the choice of identification and not on the field difference. Then the toy has no invariant E_Δ and S3 is only a definition.

### S3 (M): E_Δ from the tile
- E_Δ for one pair along the flow, on the substrates the repo has: the cubic graph of the Chair44 (three dimensions, where v3 found 1/r), the planar Spectre graph (two dimensions; the field is logarithmic, stated as such), and a register surface.
- The ratio E_Δ / Γ along the flow and along the inflation ladder (C6), next to v2 C8's ladder c_j.
- **Fails if:** C5's or C6's kill condition is met.

### S4 (L): a reduction rule with one ontology
- A stochastic state vector (jumps or diffusion) on small exact systems: two pairs, a patch of up to about 12 pairs, the gauged K4 and octahedron. The rate between two tilings is E_Δ of S3. The state vector is the only object; the density matrix appears only as the average used for checks.
- Tests: no signalling; the weights of outcomes (Born) from the rule and not put in; the energy the rule injects per unit time, measured; v7's CHSH 2.45 as a function of the rate; v14 S2's correlator as a function of the rate (C7).
- v1 again: the shock in `AxisNetwork.py` triggered by the accumulated field difference of two branches, with v2 Stage 1's exact solver for what the pin then does (C1).
- **Fails if:** the rule signals, or the weights are not Born's, or the heating is not small where the Bell test survives.

### S5 (M): the arrow
- Is the reduction rule's direction an input (C8)? Run the record test of v2 Stage 3 and the entropy test of v7 Stage 7 with the rule on.
- **Fails if:** the rule's reverse is as good a rule. Then reduction adds no arrow of its own.

### S6 (gated): events in four dimensions
- v17 S2 reads each tile of the 4D chair hierarchy as an event (a cube loses a corner, or a notch is filled), with forward events ahead by 2ⁿ of 16ⁿ. Only if S3 to S5 give a rule: does that fixed history look like a record of reductions?

## 5. Rules (as v2 Section 5, with two additions)

1. Define, then compute. A test that can fail in every stage. A Negative is a deliverable.
2. Do not match what should be derived (v1's "clock = 1/ρ", v2 C7).
3. **One ontology per model (R1).** If a density matrix appears, the text says whether it is the object or an average over the object.
4. **Removable and not removable are kept apart (R2).** A quantity is called gravitational only after S1 shows which part a change of frame removes.
5. Exact where size allows; single-file modules with `--tests-only`; earlier models are imported, not copied.

## 6. Decisions, with defaults

| | question | default |
|---|---|---|
| D1 | start on v1's timelines or on the pair qubit? | S0 and S1 on both; they are cheap and exact |
| D2 | the 3+1 engine of v16 | not used in v18 |
| D3 | read the sources of Section 7 before S2 | yes; S2's definition depends on Penrose's own statement |
| D4 | dimension of the field rule in S3 | all three substrates, the planar one labelled as logarithmic |
| D5 | reduction as jumps or as diffusion in S4 | jumps first (closest to v1's shock) |

## 7. Sources (by name only when the plan was written; the entries marked *checked* were read in their arXiv source or publisher's page on 2026-12-27 for the final paper and are in `quantgrav.bib`)

- R. Penrose, *On gravity's role in quantum state reduction*, Gen. Rel. Grav. 28 (1996).
- R. Penrose, *On the gravitization of quantum mechanics 1: quantum state reduction*, Found. Phys. 44 (2014). Read for S2 on the publisher's page (doi 10.1007/s10701-013-9770-0); the equations in its figures were not read. It does not contain the time-translation argument, which is in the 1996 paper.
- L. Diósi, *Models for universal reduction of macroscopic quantum fluctuations*, Phys. Rev. A 40 (1989).
- S. Donadi et al., *Underground test of gravity-related wave function collapse*, Nature Physics 17 (2021).
- D. Trillo and M. Navascués, *The Diósi-Penrose model of classical gravity predicts gravitationally induced entanglement*, arXiv 2411.02287, Phys. Rev. D 111, L121101 (2025). *Checked*: its equations are compared in its own notation in Result 10(vi) of the final paper; its two critical distances and its worked example are reproduced.
- A. Tilloy, *Does gravity have to be quantized? Lessons from non-relativistic toy models*, arXiv 1903.01823, J. Phys. Conf. Ser. 1275, 012006 (2019). *Checked* (the factor 2 of the least-decoherence kernel; the feedback master equation).
- D. Kafri, J. M. Taylor and G. J. Milburn, *A classical channel model for gravitational decoherence*, New J. Phys. 16 (2014) 065020, arXiv 1401.0946. *Checked* (the local noise and its minimum at Γ = K/2).
- By name only, not opened: Bose et al. and Marletto and Vedral (2017) on gravitationally induced entanglement; Altamirano et al., *Gravity is not a pairwise local classical channel* (arXiv 1612.07735); Angeli and Carlesso, *Entanglement in Markovian hybrid classical-quantum theories of gravity* (arXiv 2501.16253).
- A. Tilloy and L. Diósi, arXiv 1509.08705 (2016) and 1706.01856 (2017). *Checked* (κ/4 + 1/κ, least at κ = 2; the doubling of the Diósi–Penrose decoherence by the feedback).
- The two interview clips: youtube.com/watch?v=240u4yV19CI and youtube.com/watch?v=xjIjlaL0HEg (the author's transcripts).

## 8. Order

S0 and S1 first: both are cheap, exact, and decide whether R1 and R2 mean anything in the toy. Then S3 (the tile's own number), S2, S4, S5. S6 is gated.
