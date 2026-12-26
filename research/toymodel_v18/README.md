# toymodel_v18: gravity as the repair of quantum theory

Plan: `PLAN.md`. Labels: **Exact**, **Numeric**, **Definition**, **Hypothesis**, **Negative**. Needs `../toymodel_v1` and `../toymodel_v13`. Nothing here is a derivation of gravity or of state reduction.

The plan has two requirements, after Penrose. **R1:** a model says what exists and no step replaces it by another kind of object. **R2:** what the toy calls gravity can be removed locally by a change of frame. S0 asks whether R1 means anything in the models the repo has. S1 asks the same of R2.

| file | stage | content | tests | results |
|---|---|---|---|---|
| `t18_ontology.py` | S0 | the state vector, the dephased matrix and the ensemble on the gauged K4 register | 5 | `results_ontology.json` |
| `t18_equivalence.py` | S1 | v1's clock under three update schedules; a particle in a clock gradient | 6 | `results_equivalence.json` |
| `t18_two_fields.py` | S2 | one probe in two clock fields: what every identification of the branches agrees on | 3 | `results_two_fields.json` |

## S0: the ontology audit (`t18_ontology.py`)

### Where the object changes in the earlier models

Read from the notes of each model, not recomputed.

| model | what exists | where it changes |
|---|---|---|
| v1 | one timeline | nowhere; the shock is put in by hand |
| v2 Stage 1 | an ensemble of histories with weights; a measurement is a constraint | nowhere |
| v2 Stage 4, v3 `t3_passrate.py` | weighted histories conditioned at both ends | read as a table of data for every run: the conditioning discards runs (v3: the detection loophole) |
| v3 `t3_qubit.py` | weights | replaced by amplitudes, with a sign the toy does not supply |
| v6 | a state vector (ground states) | nowhere; reduced matrices are used as measures only |
| v7 Stage 1 | a state vector | the outcome "which tile is the bump" comes from the Born rule, put in |
| v7 Stage 7 | a state vector, unitary | the entropy of a part is read as records: step one of the cheat if the records are taken as events |
| v13 S3 | a state vector of the gauged register | the reduced state is diagonal in the tiling basis: computed below |
| v14 S2 | the same | asked directly whether tilings are events; the answer depends on who can apply a pair move |

Only v1 and v2 Stage 1 keep one object throughout, and both put the event in by hand.

### The gauged register on K4

**Definition.** For the ground state ψ of `H_gauge` (v13 S2; 4 bits, 6 links, 64 physical states): **A** is ψ. **B** is the matrix with every term between different tilings deleted. **C** is the ensemble "tiling s with probability p_s". B and C are the same matrix and differ in what is said to exist.

- **Exact:** tracing out the bits, or the links, gives the same matrix from A and from B. The bits come out diagonal with entries p_s. An observer of bits only, or links only, cannot tell A from C.
- **Exact: the bits are a copy.** On the physical space the six pair moves `Y_pq` and the six `τˣ_e` are six independent qubits. The register is six ordinary qubits, and a tiling is the vertex parity of their x components. The diagonal form comes from tracing one copy of a quantity while the other copy is kept. No dynamics is involved.
- **Exact:** of the 4096 gauge-invariant Pauli operators, 512 keep the tiling and A and B agree on all of them. The other 3584 change it, and B gives 0 for every one.
- **Numeric:** A gives a non-zero value for 1792 of the 3584. The largest is 0.9805, reached by each of the six pair moves. The trace distance between A and B is 0.873.
- **Exact:** the energies differ by the pair-move term and nothing else: ⟨H⟩_A − ⟨H⟩_B = −Γ Σ⟨Y_pq⟩ (−6.774 against −0.890 at the default couplings). A mixture of tilings is not stationary.

The Exact statements hold on all 12 coupling sets tried (Γ = 0.2, 1, 3; κ = 0, 0.3; g = 0, 0.5).

**Reading.** In this model a superposition of geometries is observable and costs energy Γ per pair move. The "geometry–matter entanglement" of v13 is step one of the argument Penrose objects to, and the model has no rule for step two. So R1 is not empty: the register needs a rule that takes A to one member of C, and S3 and S4 have a number to beat, Γ⟨Y⟩.

## S1: the equivalence principle on the clocks (`t18_equivalence.py`)

### v1's density clock

- **Exact:** v1's rule in `GravitationalTimelineNetwork.py` is: in each sweep, node t copies node t − 1 with probability 1/ρ_t. A four-line restatement gives the same timelines as the unmodified class for 300 seeds.
- **Definition.** A uniform clock field is *removable* if every statistic of the signal's delay per node, in units of its own mean, is independent of ρ.
- **Exact:** the delay per node under three schedules:

  | schedule | delay | mean | variance | variance / mean² |
  |---|---|---|---|---|
  | v1's sweep in order | Geom(1/ρ) − 1 | ρ − 1 | ρ(ρ − 1) | ρ / (ρ − 1) |
  | synchronous sweep | Geom(1/ρ) | ρ | ρ(ρ − 1) | (ρ − 1) / ρ |
  | Poisson clocks | Exp(ρ) | ρ | ρ² | 1 |

  Only Poisson clocks pass. A sweep is a universal tick, and ρ can be measured against it.
- **Negative, Exact:** in v1's own schedule the flat timeline (ρ = 1) has no delay: a signal crosses it in one sweep. v1 has no finite signal speed without density.
- **Exact:** with a profile and Poisson clocks the arrival time has mean Σρ and variance Σρ² (v1's well of weight 3.5: 50.7 and 81.1; simulated 50.8 and 82.3). The coordinate u = Σρ removes the profile from every mean, and in the local unit the variance per node is 1 again. What is left between neighbours is the ratio of their ρ, the redshift.
- **Reading (plan C2).** On one timeline nothing moves, so nothing falls. R2 holds there only in the thin sense that a clock field is a choice of coordinate. Free fall needs a particle.

### A particle in a clock gradient

**Definition.** The clock factor N(x) multiplies the whole Hamiltonian, H = N(x) h(k). Hamilton's equations then give (**Exact** algebra)

    x'' = N N' ( h'(k)² − h(k) h''(k) ).

- **Negative, Numeric (plan C3): the v6 particle falls towards fast clocks.** For h = −2t cos k the bracket is 4t² at every k. Packets at k = 0, 0.5, π/2 and 2.5 accelerate at 1.000 of 4t² N N′, towards larger N. This is what light does in a clock-only metric. The hopping particle of v6 Stage 4 is massless.
- **Numeric: with a rest energy it falls towards slow clocks, and the mass drops out.** For h = √(M² + 4t² sin² k) a packet at rest accelerates at −4t² N N′ for M = 0.5, 1, 2 (0.987, 0.996, 0.999 of it). The bracket is 2v² − 1 in units of the limiting speed: a function of the local velocity only.
- **Negative, Numeric (plan C4): seam and tile particles do not fall alike.** Seam bits give N = c and tile bits N = c² (v6 E6.22, E6.23). In one field c(x) the ratio of the accelerations is 2c²: 0.7204 measured at c = 0.6, against 0.72. Free fall is universal within each kind and not between them.
- **Numeric: free fall removes the gradient, with Penrose's cubic phase.** The solution in the field is compared with the flat solution, shifted by γt²/2 and multiplied by exp(−i m γ x t − i m γ² t³/6), with m = M/4t² and γ = 4t²α. After a fall of 20 sites:

  | α | (v/c)² | 1 − fidelity | coefficient of t³ / (m γ²/6) |
  |---|---|---|---|
  | 1e-3 | 0.040 | 1.06e-2 | 0.966 |
  | 3e-4 | 0.012 | 3.1e-3 | 0.982 |
  | 1e-4 | 0.004 | 1.06e-3 | 0.987 |

  The cubic term is there to 1 to 3%. The infidelity is 0.25 to 0.27 (v/c)² at packet width 20 (0.49 at width 10). N = 1 + αx is the Rindler form, which is flat, and the transformation used is its low-velocity limit, so a deviation of this order is expected. The exact transformation was not tested.

**Reading.** R2 can be met on the chain, under three conditions the earlier models did not have: the clock multiplies the rest energy as well as the hopping; all matter reads the same clock (seam or tile, not both); events run on rates, not on sweeps. v6 Stage 4 already preferred the seam placement for another reason (it passes C7 to first order).

## S2: one probe, two fields (`t18_two_fields.py`)

**Source.** Penrose, *On the gravitization of quantum mechanics 1*, Found. Phys. 44 (2014), read through a summary of the publisher's page; its equations are in figures that were not read. What is used: the Newtonian and the free-fall wave functions differ by a phase with a term in t³ whose coefficient goes as g²; for two fields the measure of the mismatch is the squared difference of the free-fall accelerations, integrated over space, and that integral is E_G. In the falling coordinate the cubic coefficient is m g²/3; in the fixed coordinate used in S1 it is m g²/6. They are the same phase.

**Setup.** A source in two places gives the massive probe of S1 two clocks, N_i = 1 + α_i (x − x_c). The probe starts in the same packet in both branches. γ_i = 4t²α_i is its free-fall acceleration in branch i, m = M/4t² its mass, and x_c the point where the two clocks agree.

**Definition.** O(t) = ⟨ψ₁(t)|ψ₂(t)⟩. Its modulus is what the probe does to the source's superposition if the probe is traced out. An *identification* of the branches is a choice of x_c and of a common frame.

**Exact algebra** (continuum, low velocity, from the transformation of S1):

    O(t) = exp(i φ) I,   I real and a function of γ₂ − γ₁ only,
    φ = M (α₂ − α₁)(x_c − x₀) t + m (γ₂² − γ₁²) t³ / 12,
    −ln I = (γ₂ − γ₁)² ( m² σ² t² / 2 + t⁴ / 32σ² )      for a packet of width σ, before it spreads.

On the chain (**Numeric**):

- **The modulus depends on the difference of the fields only.** Four pairs with α₂ − α₁ = 2e-4 and mean fields from 0 to 5e-4 give the same |O| to 1.4e-6 at every time up to t = 150, where |O| = 0.814. Moving x_c by 50 sites changes it by 2.5e-6.
- **Its exponent is quadratic in the difference.** At t = 100, −ln|O| = 0.0213, 0.0853, 0.3412 for α₂ − α₁ = 1, 2, 4 × 1e-4: ratios 1 : 4.000 : 16.00, and 1.003 of the formula.
- **The phase depends on the identification.** It is zero (below 1e-13) for the symmetric pair with x_c at the packet. A mean field adds the cubic term, at 1.0000 of m(γ₂² − γ₁²)/12 for three pairs. Moving x_c adds a term linear in t, at 1.001 of M(α₂ − α₁)x_c.

**Reading.**
- What every identification agrees on is a function of (g₂ − g₁)². That is the integrand of Penrose's E_G. The plan's failing condition for S2 is not met by the modulus.
- What they disagree on is the relative energy of the two branches: M(α₂ − α₁) times the distance from the probe to the point where the clocks are set equal. In Newtonian gravity that point is at infinity. A toy with only a local clock field has no such point, and the relative energy of two branches is then not defined. This is the toy's form of Penrose's statement that two superposed geometries have no common time translation.
- The decoherence argument and Penrose's measure use the same integrand. The probe's exponent is (g₂ − g₁)² with the weight m²σ²t²/2, which depends on the probe and grows with time. E_G is (g₂ − g₁)² summed over space with a constant weight. The first needs a probe to be traced out; the second does not.

**Definition for S3.** For two bit configurations with fields g₁ and g₂ on a substrate, E_Δ = Σ over edges of (g₁ − g₂)².

**Not done.** The v1 form (a probe timeline next to two density profiles): with Poisson clocks the two branches have no common noise, which is the same lack of an identification, but nothing was computed.

## What S0 to S2 change in the plan

- **S3** has its definition (above) and its comparison: the rate E_Δ of two tilings joined by a pair move, against Γ⟨Y⟩ of S0.
- **S4:** jumps with rates (decision D5), because sweeps fail the removability test. The rate must be built from the modulus side (E_Δ), since the phase side is not defined without a choice.
- **v1 as written cannot carry R2** (no finite speed at ρ = 1). The version to carry forward is v1's rule with Poisson clocks.
- **The clock must multiply the rest energy, and all matter must read one clock** (S1).

## Reproduce

    python3 t18_ontology.py --tests-only      # 30 s
    python3 t18_ontology.py                   # 2.5 minutes; writes results_ontology.json
    python3 t18_equivalence.py --tests-only   # 20 s
    python3 t18_equivalence.py                # 1.5 minutes; writes results_equivalence.json
    python3 t18_two_fields.py                 # 50 s; writes results_two_fields.json (`--tests-only`: the same checks, no file)
