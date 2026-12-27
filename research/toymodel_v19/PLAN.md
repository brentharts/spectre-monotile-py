# toymodel_v19: the field gets a state of its own (plan, revision 0, draft)

Status: plan only. Nothing here is computed. Labels as in v2 to v18: **Exact**, **Numeric**, **Negative**, **Definition**, **Argument**, **Hypothesis**. "Result n" means Result n of `quantgrav_reduction_final.tex`; "Sn" means a stage of `research/toymodel_v18`.

## 0. Why v19

v18 brought gravity into quantum theory as a rule: a kernel C built on the tiling, a reduction rate from it, a sourced field read as a record (S10), and friction read as that record arriving late (S22 to S29). It ended at four walls. Each wall is a statement with assumptions, and each assumption is a way out.

| wall | where | what it assumes |
|---|---|---|
| W1. No rule gives reduction, equivalence and bounded energy together | Result 24, S20 | the rule's operators are functions of the matter's position and velocity only; the field has no state |
| W2. No kernel of delays is cold across a band | Result 22(ix), S28 | the kernel is positive; the rule is slow; the record acts back through the monitored operator |
| W3. A field of finite speed heats, because the least-noise rule is a cancellation between sources | Result 22(x), S29 | the delays are put in pair by pair; the noise lives in the matter's record, not in a field |
| W4. A probe with two bands drains | Result 23(v), S19 | one particle; no filled vacuum |

W1, W2 and W3 share one assumption: the field was integrated out. In v18 the field is a function of the matter's record at one time (or at one time less a delay). It carries no energy, no momentum and no waves. Result 24 says so itself, and Q7 names the test: a field with its own state that carries the momentum.

v19 makes that one move. **The record of S10 becomes the source of a field equation.** The field then has a state, a speed, waves, energy and momentum. The kernel of delays is no longer chosen: it is the retarded Green function of the field equation, which is signed and oscillates (so W2's positivity is dropped without choosing anything), and its delays grow with distance by themselves (so W3 is met head on, not avoided).

This is one step toward a more complete model. It is not a complete theory, and Section 8 lists what it leaves out.

## 1. One point where this plan departs from the notes

The notes (27 December) propose giving the field "its own causal Fock or retarded-advanced operator algebra". A Fock space for the field is a quantized gravitational field, which is the thing v18 set out not to do (v18 PLAN Section 0, after Penrose). So the default here is a **classical field with its own state**, driven by the record and acting back on the matter as a potential. One ontology (R1) is then: one state vector for the matter and one field configuration. The Fock version is kept as a comparison in S2, because the two differ in a way that can be measured (a quantum field in its vacuum is a bath at zero temperature for every frequency; a classical field driven by noise is not).

This choice is decision D1 in Section 7 and can be reversed.

## 2. The notes, sorted

| item in the notes | in v19 | why |
|---|---|---|
| A field with its own degrees of freedom | the core (S1 to S5) | drops the assumption shared by W1 to W3 |
| Signed, oscillatory, dispersive kernels | comes with the core (S1), then in general (S8) | the retarded Green function is such a kernel |
| Multi-body retardation without runaway heating | S1, S2 | W3 with delays that are derived |
| Escaping the trilemma of Result 24 | S3 | the test Q7 names |
| Second-quantized matter, a filled vacuum | S6 | W4 |
| Stochastic increments in proper time | S7, small | cheap, and it can fail cleanly |
| ℓ and G from the substrate | S1 in part (ℓ becomes the field's range), S9 gated | see Section 3 |
| Jump dynamics on the gauge sector | S10, gated | independent of the field; v18's S12 is where it starts |
| Relational clock, modular flow | S11, gated, least defined | only worth defining if S3 leaves the lattice frame as the last obstacle |
| Born's rule and the arrow derived | not a stage; audited in every stage | each stage reports how many bits it puts in (v15's rule) |
| Einstein equations, tensor waves, horizons, diffeomorphism invariance | not in v19 | Section 8 |
| Contact with experiment | S5, as a scaling only | Section 8 |

## 3. The model (Definitions)

- **Matter.** The substrates of v18, unchanged: the pair qubit, two bodies, the strip of 6 diamonds, the falling probe. Mass density n_j (Z_j for a pair).
- **Field.** Real numbers φ_x, π_x on a graph with Laplacian L: a chain or ring first, then the tile graph. Field equation, with speed c and mass m:
      dφ = π dt ,   dπ = −(c² L + m²) φ dt + λ Σ_j (source of site j) ,
  where the source of site j is the record of S10, dY_j = 2⟨n_j⟩ dt + noise. The field is classical: one configuration per history.
- **Back-action.** The matter feels the field as a potential, H_fb = λ Σ_j φ_{x_j} n_j.
- **The static limit (to be shown Exact in S1).** For a field that has settled, φ = λ (c² L + m²)⁻¹ ⟨n⟩, so the matter's potential is −λ² n (c² L + m²)⁻¹ n. This is v18's sourced field with v18's smearing filter S = (1 + ℓ² L)⁻¹ (S13), with ℓ = c/m and G set by λ²/m². So the smearing length is the range of the field and is no longer an external filter. What sets m is still open (S9).
- **v18 as a limit.** c → ∞ with a rigid delay d is S23. Delays put in pair by pair are S29.

## 4. Requirements

R1 (one ontology) and R2 (equivalence) as in v18. Two more, both tests that the model can fail:

- **R3 (causality).** A kick to body A changes nothing at body B before the field can cross. On a lattice the bound is the lattice's own front; the test is that the response is zero to rounding before it, on every trajectory and not only on average.
- **R4 (energy).** In a fixed region the energy of matter plus field reaches a stationary value. Energy radiated out of the region is allowed and is reported as a power (decision D5).

## 5. Stages

Sizes: S small (a day), M medium, L large. Each stage is one module `t19_*.py` with `--tests-only`, as in v18.

### S0 (S): the walls as tests
Import v18's modules and restate W1 to W4 as checks that pass today, each with its assumption written beside it. No new physics. It is the baseline every later stage is compared with, and it fails if a v18 number drifts.

### S1 (M): the kernel, derived
The static limit of Section 3 (**Exact**). The retarded Green function of the field equation on a ring, as a kernel K_jk(s). It goes into v18's rate equations (S27 to S29) in place of the chosen kernels. Report p(w) for one pair, the two-body formula with d_x − d_s now fixed by distance and c, and the strip's steady energy as a function of c and m.
*Decides:* whether a wave field does better than the rigid delay (0.153 per site) or is hot as in S29 (0.9 to 1.2).
*Kill:* hot for every c and m → the least-noise wave field is dead; continue with the local rule of S29 (0.37 to 0.50) as the baseline for S2.

### S2 (M): the field on trajectories
Matter and field integrated together, one field configuration per trajectory. Checks S1's rates where the rule is slow. R3 tested as stated. The energy ledger of R4: matter, field inside the region, field that left it (absorbing ends on a chain). The Fock comparison of Section 1 for one pair only.
*Kill:* a response before the front beyond rounding → the scheme is wrong, stop and fix.

### S3 (M): the trilemma with a field that carries momentum
v18's S20 again (one body, two bodies, a probe of mass 1 and 2), now with the field. Does a moving body lose momentum to the field; is the loss the same per unit mass; is there a boost defect and how does it scale with v/c. The lattice has a rest frame, so a defect of order (v/c)² from the lattice is expected and is not the question; a defect at first order in v is.
*Decides:* Q7. *Kill:* first-order defect or mass-dependent drag, as for Rules F and G → W1 stands with a field too, and that is recorded as a **Negative**.

### S4 (M): reduction, and where the noise goes
A body in a superposition of two places. The rate against the field energy of the difference (v18's S3, S4 with ℓ = c/m). Born's weights on trajectories. Whether the far body is reduced only after the field has crossed.
*Decides:* whether Penrose's rate survives when the field has a speed.

### S5 (M): what a reducing body radiates
The power that leaves the region in S2 and S4, against G, ℓ and the mass. As a scaling only. The simplest gravity-related collapse is disfavoured by a search for exactly this radiation (Donadi et al., in `quantgrav.bib`), so this is the number an experiment would read; no bound is claimed here.

### S6 (M): matter with a filled vacuum
The Dirac chain of v18's S19 and Lockwood's strip as free fermions with the lower band filled. The heating of the vacuum under the rule, to first order in the rule, from v18's rates.
*Decides:* W4. *Kill:* the vacuum heats at a constant rate per site with no stationary state → a **Negative** that the field does not cure.

### S7 (S): noise in proper time
The probe of S19 with the noise increments counted in the probe's own time. Expected to fail to remove Rule F's boost defect; a short test either way.

### S8 (M, after S1): signed kernels in general
S28's two exact statements without positivity. Whether some causal, signed response is cold across a band of ratio 10 or 30, and what it costs. Answers Q6 in general and not only for the wave equation.

### S9 (L, gated on S1): what sets the range
If ℓ = c/m matters in S1 to S4: the effective resistance on the Spectre graph across inflation levels, and whether a range is selected. This is Q1.

### S10 (M, gated): a jump rule on the register
Events on ker(G_p − 1) of the K4 register, with rates from a defect action, in place of the diffusion that mixes it (Result 13). Independent of S1 to S8.

### S11 (gated on S3, least defined): a relational clock
Only if S3 ends with the lattice frame as the one remaining obstacle. Then: "late" defined by the modular flow of the field's state in a region, on a free lattice field where that flow can be computed. No test is written yet, and this stage does not start without one.

## 6. Rules

As v18 Section 5, plus:

1. Every stage states which wall it tests and what result would leave the wall standing.
2. A number from v18 that a stage relies on is imported and re-checked, not copied.
3. Energies are steady-state values, or are labelled with the time at which they were taken (the error corrected in S27).
4. Every stage reports how many bits of arrow it puts in.

## 7. Decisions, with defaults

- **D1. The field is classical, with a Fock field as a comparison for one pair.** The other choice makes v19 a model of quantized gravity, which changes the question.
- **D2. A chain or ring first, the tile graph second.** The ring of 6 is where v18's numbers are.
- **D3. A scalar field only.**
- **D4. A wave equation with a mass**, so that ℓ = c/m. A massless field is the limit.
- **D5. "Bounded energy" means stationary in a fixed region**, with the power that leaves reported. The stricter reading (nothing leaves) is likely to fail in S2 and would end the stage there.
- **D6. No paper until S5.** v18's final paper is not edited by v19.
- **D7. Order as in Section 9.** S6, S7 and S10 do not depend on the field and can be moved forward.

## 8. Not in v19

Einstein's equations, tensor waves, horizons, back-reaction on a geometry, diffeomorphism invariance. A scalar field on a fixed graph has none of them, and no stage here claims a step toward them. Lorentz covariance is tested only as the absence of a first-order boost defect on a lattice that has a rest frame. Contact with experiment is one scaling (S5). The derivation of G, and of the field's mass, from the tiling is at most started (S9).

## 9. Order

S0 → S1 → S2 → S3, then S4 and S5. S6 and S7 in parallel with S2. S8 after S1. S9, S10, S11 only when their gates open.

The first result that can change the plan is S1: it takes v18's rate equations as they are and one new kernel.

## 10. Sources (by name only; none opened for this plan)

To be read and checked before anything is quoted, as in v18 Section 7.

- J. Oppenheim, *A postquantum theory of classical gravity?*, and Oppenheim, Sparaciari, Šoda and Weller-Davies on the trade-off between decoherence and diffusion in hybrid classical-quantum dynamics. The closest published relative of D1; whether v19's field is a case of it must be checked.
- A. Tilloy and L. Diósi (2016, 2017), already in `quantgrav.bib`: the Markovian limit that v18 used.
- Caldeira and Leggett; Leggett et al. on the spin-boson model: a two-state system and a field with its own state.
- Wheeler and Feynman on absorber theory, for the retarded and advanced fields named in the notes.
- Bisognano and Wichmann; I. Peschel on the modular Hamiltonian of free lattice models: for S11 only.
- Donadi et al. (2021), already in `quantgrav.bib`: for S5.
