# toymodel_v18: gravity as the repair of quantum theory

Plan: `PLAN.md`. Notes on J. Lockwood's mass-shell note and where it connects: `LOCKWOOD_MONOTILE_MASS.md`. Paper: `../../quantgrav_reduction_final.tex` (`make reduction-final`; the draft is `../../quantgrav_reduction.tex`, `make reduction`; `make reduction-test` runs every module's checks). Labels: **Exact**, **Numeric**, **Definition**, **Hypothesis**, **Negative**. Needs `../toymodel_v1`, `../toymodel_v2`, `../toymodel_v6`, `../toymodel_v7`, `../toymodel_v13` and `../toymodel_v17`. Nothing here is a derivation of gravity or of state reduction.

The plan has two requirements, after Penrose. **R1:** a model says what exists and no step replaces it by another kind of object. **R2:** what the toy calls gravity can be removed locally by a change of frame. S0 asks whether R1 means anything in the models the repo has. S1 asks the same of R2.

| file | stage | content | tests | results |
|---|---|---|---|---|
| `t18_ontology.py` | S0 | the state vector, the dephased matrix and the ensemble on the gauged K4 register | 5 | `results_ontology.json` |
| `t18_equivalence.py` | S1 | v1's clock under three update schedules; a particle in a clock gradient | 6 | `results_equivalence.json` |
| `t18_two_fields.py` | S2 | one probe in two clock fields: what every identification of the branches agrees on | 3 | `results_two_fields.json` |
| `t18_pair_energy.py` | S3 | E_Δ of a pair qubit on the Spectre's tile graph; the threshold against tunnelling | 7 | `results_pair_energy.json` |
| `t18_reduction.py` | S4 | two reduction rules on planar pairs: signalling, Born weights, heating, the Bell value, cats | 8 | `results_reduction.json` |
| `t18_arrow.py` | S5 | the arrow of the two rules, in the average and in the film of the state; the noise as a clock | 5 | `results_arrow.json` |
| `t18_timelines.py` | S7 | v1's timelines: clocks, the place of the shock, v1 as the strong-reduction limit, an event as a pin | 5 | `results_timelines.json` |
| `t18_sourced.py` | S8 | a clock sourced by masses: attraction, entanglement against reduction, v1's density and a delay | 5 | `results_sourced.json` |
| `t18_threshold.py` | S9 | the entanglement threshold proved, and checked against the published Diósi–Penrose result | 5 | `results_threshold.json` |
| `t18_eta.py` | S10 | the field as a record: measurement and feedback give Rule D with η ≥ 1 | 4 | `results_eta.json` |
| `t18_probe.py` | S11 | Rule D on the falling probe: free fall, reduction and heating | 4 | `results_probe.json` |
| `t18_register.py` | S12 | a real-valued field for the gauged register; the rate of S0's superposition | 4 | `results_register.json` |
| `t18_chair4d.py` | S6 | the 4D chair hierarchy read as a record of events | 4 | `results_chair4d.json` |
| `t18_smear.py` | S13 | a smearing length: the pair, the cosine, and heating against reduction | 4 | `results_smear.json` |
| `t18_planar.py` | S14 | Lockwood's planar particle: its band, its fall in a clock gradient, the two valleys | 4 | `results_planar.json` |
| `t18_corner.py` | S16 | the clock and the probe on Lockwood's 380-corner sector (needs his `Monotile_Check.py` here) | 5 | `results_corner.json` |
| `t18_corner_split.py` | S16b | S16's exponents under coarser splits of the links: by contact with a cone point, and by degree | 3 | `results_corner_split.json` |
| `t18_friction.py` | S17 | Rule F: the reduction rule with friction, on the strip | 5 | `results_friction.json` |
| `t18_rulef.py` | S18 | Rule F on the state vector: Born's weights, the pointer, the arrow | 4 | `results_rulef.json` |
| `t18_probef.py` | S19 | Rule F on a falling probe: cooling, a rest frame, a drag that depends on the mass, and a two-band probe | 6 | `results_probef.json` |
| `t18_frames.py` | S20 | reduction, equivalence, bounded energy: Rules D, F, G and the late field on a ring where boosts are exact | 6 | `results_frames.json` |
| `t18_bellf.py` | S21 | two pairs under Rule F: no signalling, the Bell value, what the rule cools towards | 4 | `results_bellf.json` |
| `t18_retard.py` | S22 | where the friction comes from: the field of S10 arriving late; beyond first order for a slow rule (S25) | 5 | `results_retard.json` |
| `t18_stripd.py` | S23 | the strip with a field that arrives late, in place of Rule F | 4 | `results_stripd.json` |
| `t18_stripw.py` | S24 | what sets the window of delays in which a late field cools the strip; no second window (S25) | 4 | `results_stripw.json` |
| `t18_window.py` | S26 | the window derived: a generator with nothing fitted for the strip with a late field | 5 | `results_window.json` |
| `t18_rates.py` | S27 | the late field for a slow rule as a bath with a temperature for each frequency; the best delay; the mode in the steady state | 6 | `results_rates.json` |
| `t18_kernel.py` | S28 | a field with a spread of delays: no kernel is cold across a band; the field of a body softens the far edge of the window | 6 | `results_kernel.json` |
| `t18_retpair.py` | S29 | a retarded field between bodies: only a body's own record cools it, and a delay that grows with distance heats the strip | 5 | `results_retpair.json` |
| `t18_strip.py` | S15 | Lockwood's strip with v18's kernel and Rule D: couplings, massless point, the mode's width | 5 | `results_strip.json` |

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

**Source.** Penrose, *On the gravitization of quantum mechanics 1*, Found. Phys. 44 (2014), read on the publisher's page (checked again 2026-12-27); its full equations are in figures that were not read. The paper has neither the time-translation argument (that is Penrose 1996) nor the density-matrix form of the objection to decoherence (the final paper cites *The Road to Reality*, ch. 29, for it, from memory). What is used: the Newtonian and the free-fall wave functions differ by a phase with a term in t³ whose coefficient goes as g²; for two fields the measure of the mismatch is the squared difference of the free-fall accelerations, integrated over space, and that integral is E_G. In the falling coordinate the cubic coefficient is m g²/3; in the fixed coordinate used in S1 it is m g²/6. They are the same phase.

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

## S3: E_Δ from the tile, and the pair that reduces (`t18_pair_energy.py`)

**Definitions.**
- *Substrate:* the tiles of a Spectre patch, one unit conductance per seam. The field of a charge distribution is the gradient of its potential on this graph.
- *Charges,* as v5 and v6: a pair in state τᶻ = ±1 carries ±q on its first tile and ∓q on its second, q = h(τ) = tan(60°(1 − τ)), the jump of the 14th vertex.
- *E_Δ* of two configurations is G times the sum over seams of the squared difference of their fields (S2). For the two states of one pair (i, j) it is 4 G q² R_ij, with R_ij the effective resistance between the two tiles. G is the one free constant; J₀ = 1.
- *Tunnelling:* Γ = c = exp(−h²/2) (v6).

**The number from the tile.**
- **Exact:** the difference of two tilings is neutral, so E_Δ is finite on the planar graph. There is no logarithm.
- **Numeric:** the two tiles of every flat pair share exactly two seams (804 pairs, level 4). For the 318 pairs at least 15 from the rim, R is between 0.1489 and 0.1531, mean 0.1508. Near the rim it rises to 0.185. The level-3 patch gives 0.1516 for its deepest pairs.
- **Exact, given the Definitions:** E_Δ = 4 G R h² falls strictly along the flow, from 1.809 G at the Spectre to 0 at the Hat, while Γ rises from 0.223 to 1. Plan C5 holds, but by the definition of the charge and not as a finding.

**Penrose's condition of stationary states.** His E_G is meant for two states that are each stationary (S2, source).
- **Exact:** the two stationary states of a pair are the tunnelling states (|+−⟩ ± |−+⟩)/√2. Both have zero mean charge on both tiles, so E_Δ between them is 0. The two tilings |+−⟩ and |−+⟩ have E_Δ > 0 but are not stationary.
- **Definition.** A stationary state in the Schrödinger–Newton sense is an eigenstate of H[z] = −Γτˣ − (E_Δ/4) z τᶻ with z its own ⟨τᶻ⟩: the pair in the field of its own mean charge.
- **Exact algebra, checked by iteration: localised stationary states exist if and only if E_Δ > 4Γ.** Then z = ±√(1 − (4Γ/E_Δ)²), and E_Δ between the two is E_Δ − 16Γ²/E_Δ. Below the threshold the only stationary state is the symmetric one, and there is nothing to reduce to.
- **Exact, given the Definitions: the threshold is crossed once along the flow,** at τ* where G R h² exp(h²/2) = 1. A classical stretch exists at the Spectre end iff G > 1/(3 R e^1.5) = 0.4934.

  | G | 0.5 | 1 | 3 | 30 |
  |---|---|---|---|---|
  | τ* | 0.001 | 0.066 | 0.205 | 0.598 |

  One constant, G/J₀, decides (plan C6).

**Two pairs, and the ladder.**
- **Numeric:** flipping pairs A and B together costs 4 G q² (R_A + R_B ± 2 M_AB). On the planar graph the rms of M_AB falls as distance^−2.1 between 10 and 60, with both signs equally often. v6 put in the three-dimensional r⁻³ by hand; the tile graph's own form is close to r⁻².
- **Exact, given v2 C8's assumption** (q grows as λ² per level, the same R, c_j = c^(λ^2j)): the ratio E_Δ/4Γ at τ = 0.9 is 64 times larger at level 1 and 5.4e3 times at level 2. Large tiles are on the classical side.
- **Exact:** adjacent sites of the cubic lattice have R = 1/3.

**Negative: the register has no E_Δ yet.** A pair move changes two bits by the same sign, which is not neutral on a closed surface, and the fluxes there are Z₂-valued. S0's comparison with Γ⟨Y⟩ cannot be made until the register has a real-valued field.

**Reading.** "Frozen at the Spectre, plastic at the Hat" is here a threshold with one constant. On the Spectre side of τ* a pair has two localised stationary states and a rate to reduce to them; on the Hat side it has neither. What is derived is the structure (finite on the plane, nearly the same R for every interior pair, the condition E_Δ > 4Γ, the r⁻² term). What is put in is the reading of the bit as a charge q = h, the unit conductance per seam, and G.

## S4: a reduction rule with one ontology, on planar pairs (`t18_reduction.py`)

The object is one state vector ψ of n pair qubits. Between events it follows v6's H = −Γ Σ τˣ − Σ K τᶻτᶻ. κ = E_Δ/4 = G q² R, ħ = 1. The register is left out (S3).

**Two rules (Definitions).**
- **Rule J**, the rule S3 proposed. Above the threshold E_Δ > 4Γ a pair has events at the rate E_Δ − 16Γ²/E_Δ. At an event it is found in |+−⟩ or |−+⟩ with the weights of ψ and is then set to the Schrödinger–Newton state s₊ or s₋. Below the threshold nothing happens.
- **Rule D.** ψ diffuses in a noise potential on the tile graph whose covariance is G times the graph's Green function, coupled to the charges. Its average obeys dρ/dt = −i[H, ρ] − ½ Σ C_AB [Z_A, [Z_B, ρ]] with C_AA = κ and C_AB = G q² M_AB: the coherence between two configurations decays at E_Δ(s, s′)/2. This is Diósi's form with the tile graph's Green function in place of 1/r.

**What a rule can and cannot be.**
- **Exact: jumps to s₊ and s₋ cannot be repeatable.** The two states are not orthogonal (overlap 0.446 at Γ = 0.223, κ = 0.5), and a two-outcome rule that leaves both fixed and has a linear average needs them orthogonal. Rule J applied to s₊ gives s₋ with probability (1 − z₀)/2 = 0.052.
- **Exact numerics: neither rule signals.** Two uncoupled pairs in an entangled state; B applies a pulse, changes its own Γ, or does nothing. A's reduced state changes by less than 1e-15 under both rules, also with correlated noise.
- **Negative, Exact numerics: the Schrödinger–Newton equation signals.** If A's pair evolves by the nonlinear H[z] of S3, the two ensembles B can prepare at a distance (by reading its bump, or its tunnelling state) drift apart: ⟨τˣ_A⟩ differs by up to 0.89. S3's localised states can be where a rule sends a pair. They cannot be how it gets there.

**Born weights.**
- **Exact, simulated as a check:** under Rule D with Γ = 0 the weight of every configuration is a martingale, so the chance of ending in s is |⟨s|ψ⟩|². 4000 trajectories from weights (0.3, 0.7): 0.2925 end on the first, none undecided.
- Under Rule J the weights are put in at each event.
- **Numeric:** the average of 4000 trajectories of Rule D on two coupled pairs equals the master equation to 0.006 in every element, and every trajectory stays a unit vector.

**The threshold becomes a crossover.**
- **Exact:** for one pair under Rule D, z = ⟨τᶻ⟩ obeys z″ + 2κ z′ + 4Γ² z = 0. It oscillates for E_Δ < 8Γ and is overdamped above. Deep on the overdamped side a reduced pair flips at the rate 4Γ²/E_Δ.
- S3's sharp threshold E_Δ = 4Γ belongs to the nonlinear equation. Rule J keeps it only because it is written into the rule. Along the flow the overdamped stretch ends at τ = 0.001, 0.112, 0.479 for G = 1, 3, 30, against S3's τ* = 0.066, 0.205, 0.598.

**Heating.**
- **Exact:** from its ground state a pair gains energy at E_Δ Γ/2 under Rule D, and at most Γ in all. Its stationary state is fully mixed (⟨H⟩ = 0 against −Γ). Under Rule J the stationary energy is −Γ²/κ. Heating is bounded because a pair has two states.

**v7's Bell value** (two-pair ground state at the Spectre end, 2.454 with the read-out visibility), held for a time T before the read-out:

| G | 0.01 | 0.1 | 0.493 (S3's minimum) | 1 |
|---|---|---|---|---|
| T at which the value reaches 2, Rule D | 29.6 | 2.96 | 0.621 | 0.307 |

- **Numeric:** the Bell test survives for 0.30/G, which is 0.54/E_Δ. Under Rule J nothing happens below G = 0.493; at G = 1 the time is 0.154.

**A patch.**
- **Exact:** on three pairs of the level-2 patch with the graph's own M_AB, every coherence decays at E_Δ(s, s′)/2 (to 1e-15, Γ = 0).
- **Numeric:** the cat state of the frozen end (v6 E6.9) for the central 6, 10 and 14 pairs of level 3 has E_Δ equal to 5.27, 9.13 and 12.45 times that of one interior pair. It dies about 0.9 n times faster than one pair. The cross terms lower the sum by 11 to 13%: the ground state of the dipoles is the arrangement whose fields partly cancel.

**Reading.**
- Rule D meets R1 as far as the state goes: one state vector, Born weights that follow from the rule, no signalling, bounded heating. But it adds a second thing that exists, the noise potential on the tile graph, and says nothing about what it is.
- Rule J has only ψ and events, as v1 has. It pays for that with weights put in by hand and states that do not stay put.
- The sharp quantum-to-classical threshold of S3 does not survive a rule that does not signal. What survives is a crossover at E_Δ of order 4Γ to 8Γ, and one constant.
- v6's negative for patches (the frozen end is a many-body cat) turns into a statement about lifetimes: the cat is the first thing a reduction rule removes.

**Not done.** The v1 form: a shock in `AxisNetwork.py` triggered by the field difference of two branches, with v2 Stage 1's solver. Rule J's events are v1's shocks with a rate and a place, but nothing was computed on the timelines.

## S5: the arrow of the reduction rules, and who owns the noise (`t18_arrow.py`)

Every dynamics the repo tried before was unitary and reversed exactly. The rules of S4 are not unitary. Plan C8 asks: with the rate fixed by E_Δ, is the direction of time still an input?

**Setup.** One pair, H = −Γτˣ, Bloch vector (x, y, z) of the state vector. Time reversal is complex conjugation: it keeps x and z and turns y to −y. A stationary process is reversible if the reversed film, with y turned, has the same statistics.

**In the average.**
- **Exact:** under conjugation the Hamiltonian part of the generator changes sign and the reduction part does not. Run backwards, the average leaves the set of states (lowest eigenvalue −1.88 after a time 1 at κ = Γ = 1).
- **Exact, checked:** Rule D's average never lowers the entropy. Rule J's can: from the fully mixed state of one pair it falls from 0.693 to 0.562.
- These are statements about an average, which changes its entropy away from whichever end it is given. For Rule D this is v7 Stage 7's arrow again and nothing new.

**In the film of the state (Definition).** The *lean* is E[z y] at one time: the state stands off the tiling it is near, on the side it is rotating to. It is zero for a reversible process.

| Rule D, κ/Γ | 0 | 0.5 | 1 | 2 | 4 | 8 |
|---|---|---|---|---|---|---|
| lean E[z y] | 0.0000(1) | 0.1494(4) | 0.2075(4) | 0.2126(3) | 0.1620(2) | 0.0999(1) |

- **Numeric: the film has a direction in the stationary state**, where no initial condition is involved. Rule J gives 0.1716 at κ = 2Γ and 0.0576 at 8Γ.
- **Exact identity (Rule D), met to the time step:** E[z y] = (κ/Γ) E[y⁴]. A two-time statistic gives the same picture (in the module).
- **Numeric: the lean is largest between S3's threshold and S4's critical damping** (κ between Γ and 2Γ, i.e. E_Δ between 4Γ and 8Γ). It is zero without reduction and falls again when reduction is strong, because the state then hardly leaves a tiling.
- **The density matrix shows none of this.** In the same stationary state it is ½ and does not change at all. The arrow is in what R1 says exists, and not in the object the decoherence argument uses.
- **Numeric: Born's rule holds in one direction only.** With Γ = 0 the weight p of a tiling is a martingale forwards (mean step 0.000(2) × (p − ½)); in the reversed film the mean step is −0.260(3) × (p − ½).

**Reading (plan C8).** The direction is still an input, but of a new kind. It is one bit: the noise (Rule D) or the event (Rule J) is independent of the state before it and not of the state after it. It is not one of the five inputs of v2 C5 (a pinned end, a damping, the orientation of the flow, handedness, scale order), because it holds at every time and needs no special state. Call it input (vi). Three things point the same way because of it: the noise is not anticipated, Born's weights hold, and the state leans the way it rotates. The plan's failing condition for S5 (the rule's reverse is as good a rule) is not met: the reverse has no martingale and its average is not a map of states.

**Who owns the noise of Rule D.**
- **Exact, by the definitions:** Rule D's coupling Σ q τᶻ(φ_i − φ_j) is the rest energy of the bits in a clock field N = 1 + φ, which is what S1 asked of a clock. The noise is a fluctuating clock.
- **Numeric: its uniform part is not defined in the plane.** The variance of φ at one tile grows with the patch (0.171, 0.205, 0.258 at levels 2, 3, 4; 0.021 per unit of ln(tiles)), while the variance of a difference across a pair does not (0.151). A uniform fluctuation of N is a fluctuation of the common clock: removable by S1 and without a meaning by S2. Only differences act, and Rule D uses only differences.
- **Numeric, a prediction for the probe of S1:** two positions of a mass m at distance r lose coherence at G m² R(r)/2 with R(r) = 0.021 + 0.099 ln r (level 4, r from 2 to 40). In the plane the rate grows with the logarithm of the separation. Not simulated on the probe.

## S7: v1's timelines again (`t18_timelines.py`)

(S6 of the plan, the 4D chair hierarchy, is gated and not started. This stage is the v1 form that S4 left out.)

v1 is one timeline of six directions, a shock put in by hand, and a contract that settles past and future. Alphabet: the six hexagonal roots of v2. A timeline of n steps is a walk on the triangular lattice; node t sits at x_t, the sum of the first t steps.

### v1's copy rule with Poisson clocks

**Definition.** Node t copies node t − 1 at the rate 1/ρ_t (S1: the schedule under which a clock is removable).

- **Exact: a shock is a pulse that fades.** Its right edge advances and its left edge is erased, both at 1/ρ. On a flat timeline the chance that it reaches node s + k is C(2k, k)/4^k: 1/2, 3/8, 5/16, about 1/√(πk). v1 as written erases a shock in one sweep. With the flux constraint its influence does not decay at all (v2 Stage 1). The rule with clocks sits between the two.
- **Exact: density holds a record.** With v1's own well (weight 3.5) at the shocked node, the chance of reaching s + 10 rises from 0.176 to 0.437, and the node keeps its value for a mean time 4.5 against 1.

### The field difference of two timelines

**Definition,** as S2 and S3: E_Δ of two timelines is G times the sum over nodes of R(x_t − x′_t), with R the effective resistance of the triangular lattice. Each node is a unit mass at its place at its time.

- **Exact numerics:** R = 0.3333, 0.4360, 0.4613 at distances 1, √3, 2, and it grows as 0.183 ln of the distance (1/(π√3) = 0.1838).
- **Exact, by dynamic programming: the place of the shock is decided by when the branches part.** For two branches that start together and step independently, the first event falls at a node with median index 14, 2, 1 for G = 0.1, 1, 10. The chance of no event by node 30 is 0.18, 4e-7, 1e-23.

### The timeline as a state

**Definition.** States: the 24 closed four-step timelines with steps {a, −a, b, −b}. Hamiltonian: −Γ times the exchanges of two consecutive steps (each moves one node across a rhombus). Reduction: Rule D of S4, so the coherence of two timelines decays at E_Δ/2.

- **Numeric: v1 is the strong-reduction limit.** The weights of the timelines follow a classical chain with rates 4Γ²/E_Δ(H, H′) between neighbouring timelines. The largest difference in any weight is 0.0105, 0.00076, 0.00008 for G = 30, 100, 300, at times when 94% of the weight has left the starting timeline. So: one timeline at a time, changed by rare events, with the rate of each rewrite fixed by the field it has to move.
- **Exact: small rewrites are the fast ones.** Exchanging two steps 60° apart has rate 12.00 Γ²/G; 120° apart, 9.17 Γ²/G; opposite steps, 8.67 Γ²/G.
- **Exact: the chain is symmetric, so it is reversible.** The lean of S5 vanishes in the limit in which v1 lives. v1's picture keeps one object and loses the arrow.

### An event is a pin

- **Exact (all 2040 closed six-step timelines):** an event that reads the place x₃ of node 3 carries 0.4347 bits about each of the six steps, those after node 3 as much as those before. On open timelines it carries 0.7296 bits about each of the first three steps and none about the last three. Reading one node cuts the entropy of a closed timeline from 10.99 to 6.94 bits.
- **Reading.** v1's "retrocausal and procausal contract" is this symmetry of the closed ensemble. It needs no signal in either direction: the event conditions a whole history, which is what v2 Stage 1 found for a pin.

**Reading of the stage (plan C1).** v1 was right about the object (one timeline) and about the event (a pin whose effect is not local in the timeline). What it had to be given: clocks in place of sweeps, a rate for the shock (the field difference of the branches), and rates for the rewrites (4Γ²/E_Δ). With those it is the classical limit of a state over timelines. What it cannot have in that limit is an arrow.

**Not done.** v1's own greedy contract was not compared with the chain. The alphabet's cubic control was not run. The grid of timelines (`GridWaveSimulator.py`) was not touched: it is where a field that the timelines source would have to live.

## S8: the field that masses source (`t18_sourced.py`)

Until here the clock field was given (S1, S2) or only its noise was used (S4, S5), and v1 puts its density in by hand.

**Definition.** On a substrate with Laplacian L and kernel K = L⁺, masses ρ source the clock: N = 1 + φ, φ = −G K ρ. The clock is slowest at a mass. The interaction energy of two bodies is then −G ρ_A K ρ_B, and the reduction of S4 uses the same kernel and the same G. For two two-state bodies with dipoles d_A, d_B:

    H = −C_AB Z_A Z_B − Γ Σ X,     reduction −(η/2) Σ C_AB [Z_A, [Z_B, ρ]],
    C_AB = G d_A K d_B,   C_AA = κ,   m = C_AB / √(C_AA C_BB)   (the cosine of the two dipole fields).

η = 1 is S4's convention (coherence decays at E_Δ/2).

### Attraction

- **Numeric: a mass falls to the source and orbits.** A probe (S1's massive particle, M = 4) on a chain with one source, released at rest 200 sites away: it crosses the source at 2035 (Newton: 2000), turns at −191 and is back at 168 after 8080 (Newton: 8000). The sign rests on two things only: the source lowers the clock, and a mass falls to slow clocks (S1). The agreement needs the momentum to stay small against the lattice.
- **Exact, by the definitions:** for pair qubits the same kernel gives v6's Ising coupling, K_AB = C_AB = G q² M_AB. v6 set K₀ = 1 by hand. Here it is G times a number of the tile graph, at most 0.09 of the pair's own κ.

### Can this gravity entangle two bodies before it reduces them?

- **Numeric: only if the cosine exceeds a threshold.** From a product state, entanglement appears at some time if and only if m > m*, with m* = 0.4472, 0.7071, 0.8945 for η = 0.5, 1, 2. These equal η/√(1 + η²) to 1e-4; for η = 1, m* = 1/√2. S9 proves this and finds that it is a published result. The answer does not depend on G, because coupling and reduction are both proportional to it. With tunnelling and from 300 random product states nothing is entangled at m = 0.65.
- **Numeric: the tile does not reach it.** The largest |m| is 0.091 between two flat pairs, 0.283 between any two disjoint pairs of neighbouring tiles (level 3, 364 interior dipoles), and 0.581 for two that share a tile. On the Spectre's tile graph this gravity reduces before it entangles, at every G.
- **Numeric: size helps in the plane and not in space.** Two parallel side-by-side dipoles of length l on the triangular lattice:

  | l | 1 | 5 | 20 | 60 | 80 | 150 | 400 |
  |---|---|---|---|---|---|---|---|
  | m | 0.154 | 0.474 | 0.623 | 0.693 | 0.707 | 0.734 | 0.766 |

  The threshold is reached at about 80 sites. On the cubic lattice m rises to 0.334 and stays there: a point mass of the lattice is too concentrated, at any separation of its two places.

### v1's density, sourced

- **Numeric:** on the cubic grid v1's density is ρ = 1/N = 1 + G m/(4πr) (kernel differences within 7% of those of 1/4πr from r = 3, within 1% from r = 6). v1 put in a Lorentzian. On the plane the field of a source grows as a logarithm and there is no far region where N = 1.
- **Numeric:** v1's grid rule, with clocks, delays a signal that passes a mass at distance b by the sum of (ρ − 1) along its path. On the cubic grid the difference between two paths is (G m/2π) ln(b₂/b₁) to 3%: the logarithm of the Shapiro delay. It is the clock half only (v3).

**Reading.**
- One kernel and one constant now do four things: the clock a mass makes, the fall of another mass in it, the coupling between pairs that v6 put in, and the reduction.
- In this toy the gravity that reduces a superposition cannot also entangle two small bodies. Whether it can is a pure number of the geometry, a cosine, against 1/√2. This is the toy's answer to the question the gravitationally-induced-entanglement experiments ask, and it depends on η, which Penrose's τ ≈ ħ/E_G leaves open by a factor.
- v6's violation of CHSH on two pairs used the ground state at K₀ = 1 and no reduction. With K tied to G and the reduction on, two flat pairs that start in a product state never become entangled (m ≤ 0.091); the entangled ground state would have to be prepared by something else.

**Not done.** The sourced field is static: no retardation, no back-reaction of the probe on the source, no waves (v2 Stage 5's wave equation was not revisited). The noise and the mean field use the same kernel by definition, not by a derivation from one object.

## S9: the entanglement threshold, derived and checked (`t18_threshold.py`)

**Setting.** Two qubits, H = −c Z_A Z_B, and noise −½ Σ C_AB [Z_A, [Z_B, ρ]] with C = [[D, χ], [χ, D]]: D is the local dephasing rate of each body and χ the cross-correlation of the two noises. Start in |+ +⟩.

**Theorem (Exact).** The state is entangled at some time if and only if c² + χ² > D².

*Proof.* Everything is diagonal in z, so the partial transpose splits into two 2 × 2 blocks. One is always positive. The other has a negative eigenvalue at time t exactly when

    cosh(4Dt) − cosh(4χt) < 1 − cos(4ct).

The left side is at least 8(D² − χ²)t² and the right side at most 8c²t². So the inequality never holds if D² − χ² ≥ c², and holds for small t otherwise. For two qubits a negative partial transpose is the same as entanglement. The full steps are in the module.

**Consequences.**
- **Exact:** S8's case is D = ηκ, χ = ηc, c = mκ, which gives m > η/√(1 + η²). The correlation of the noise helps: with χ = 0 the condition would be m > η.
- **Exact:** a classical channel in the sense of Kafri, Taylor and Milburn has local noise only (χ = 0) with D = |c|. It sits exactly on the boundary and never entangles, as their paper states for their model.
- **Exact:** entanglement has a finite life, because the left side grows exponentially and the right side is bounded. For m = 0.9, η = 1 it ends at κt = 0.676.
- **Numeric:** in 387 random cases the integrated master equation is entangled at some time exactly when c² + χ² > D², and the inequality gives the same answer time by time.

**Against the literature.** Trillo and Navascués (arXiv 2411.02287) treat two particles, each in two places, in the Diósi–Penrose model with Gaussian smearing σ.
- **Exact algebra:** their condition for entanglement, in both of their geometries, is m > 1/√2 in the notation here.
- **Numeric:** solving m = 1/√2 with their smeared kernel gives critical distances 0.850872 σ (in line, short arms) and 2.210928 σ (side by side, long arms). They give 0.850872 and 2.21093.
- So η = 1, the convention of S4, is the Diósi–Penrose model as they write it, and **the threshold of S8 is their result, not a new one.** They also report the same course in time: entanglement grows, falls to zero and stays there.

**What the toy adds.** The form of the condition: a cosine between two dipole fields, against a number set by the ratio of noise to coupling, on any substrate. On a lattice the smearing length is one site. That is why point masses on the cubic lattice never reach it (0.334) and the Spectre's pairs do not either (0.091, 0.283): in their terms, the two bodies are further apart than the critical distance.

**Open.**
- **η: settled in S10 within the toy, and against the sources (2026-12-27).** η = 1 is the least-decoherence model of a classical field. Tilloy and Diósi (arXiv 1509.08705) write the monitoring kernel as κ G/|r − s| and find the two decoherence terms adding to (κ/4 + 1/κ) times one form, least at κ = 2; with κ = 2λ that factor is S10's η. They state that the feedback doubles the decoherence of the original Diósi–Penrose model, and Tilloy's review gives the least total kernel as twice the Diósi–Penrose one. So the collapse model alone is η = ½ with no pair potential (threshold 0.447 if it had one), and the equation Trillo and Navascués use is η = 1 with the potential.
- The proof is for |+ +⟩ and no tunnelling. Other product states and Γ > 0 were only searched numerically (S8).
- Checked against the arXiv sources on 2026-12-27. Trillo and Navascués' master equation restricted to two two-place bodies is S8's equation with η = 1 and no factor left over; their E₋ is C_AA − √2 |C_AB| in both geometries; their example (L = σ/8, d = 3σ/8) gives E₋ = −0.00019156 here against their −0.0001915, and the limits L → 0 in line and L → ∞ across give 0.850872 σ and 2.210928 σ. Kafri, Taylor and Milburn's noise is −(Γ/2 + K²/8Γ) Σ [x_k, [x_k, ρ]], least at Γ = K/2: D = |c|, χ = 0.

## S10: what fixes η. The field as a record (`t18_eta.py`)

S9 left the noise factor η open. S5 left the noise of Rule D without an owner. S3 and S4 found that the mean field of a state gives the right stationary states and signals. One construction answers all three (Kafri, Taylor and Milburn; Tilloy and Diósi; here on the toy's kernel).

**Definition.** The mass density is monitored continuously with strength 2λ G K (λ > 0), which gives a classical record: the mean mass plus noise. The clock field is sourced by the record and acts back on the masses through their rest energy. What exists is one state vector and one classical field.

- **Exact numerics:** for two bodies, the master equation built from the measurement and feedback operators equals Rule D with H = −C_AB Z_A Z_B and η = (λ + 1/λ)/2, to 1e-15 for λ = 0.5, 1, 2, 3. The pair potential is not put in. It is the mean of the feedback, with Newton's constant in full.
- **Exact: η ≥ 1, with equality at λ = 1.** This is the principle of least decoherence of Tilloy and Diósi on the toy. If the field is one classical thing sourced by the matter, η = 1 is the least noise there can be, and S4's convention was that minimum. η < 1 with the full pair potential is not a classical field: the coupling would be a quantum one, put in beside the noise.
- **Exact:** the threshold for entanglement is then at least 1/√2 for any such field: 0.7071, 0.7809, 0.8575 for λ = 1, 2 (or ½), 3.
- **Numeric: one ontology.** 4000 trajectories of the state vector with its record and feedback: their average equals the master equation to 0.004 (λ = 1) and 0.008 (λ = 2), and every trajectory stays a unit vector.
- **Exact: the owner of the noise.** In a trajectory the field is the mean field of the state plus white noise in the record. Without the noise it is the Schrödinger–Newton field, which signals (S4). With it the average is linear. The noise of Rule D is the price of sourcing a classical field from a state vector, and its size is not free.

**Sources.** Tilloy's review (arXiv 1903.01823) and Tilloy and Diósi (arXiv 1509.08705), read in their arXiv sources on 2026-12-27: the review derives the feedback equation step by step and has the same two decoherence terms (see S9, Open). Wiseman and Milburn's 1993 paper itself was not opened.

## S11: Rule D on the falling probe (`t18_probe.py`)

The probe is the massive particle of S1 in the field N = 1 + αx. The noise couples to its rest energy: ρ(x, x′) decays at (G M²/2) R(|x − x′|), with R the resistance of the triangular lattice along a line. Its effect on the hopping is left out. Fall of 10 sites in a time 100; G M² = 0, 0.005, 0.02.

- **Exact: the reduction term commutes with the free-fall transformation.** The transformation is a shift and a phase linear in x; the term multiplies ρ(x, x′) by a function of x − x′. Checked to 1e-16.
- **Numeric:** the solution in the field and the transformed flat solution differ by a trace distance 0.053 without noise and 0.063, 0.082 with it. The excess is the weight that has left the positive-energy band.
- **Numeric: the probe is reduced at the predicted rate.** Its purity falls from 1 to 0.68 and 0.22. At short times the coherence between sites r apart decays at 0.998, 0.999, 1.000 of (G M²/2) R(r) for r = 4, 10, 20.
- **Negative, Numeric: it is heated as much as it is reduced.** Its width grows from 20.4 to 27.5 and 39.0. Weight in the negative-energy band: 0, 2.2%, 8.5%. The mean fall drops from 9.78 sites to 8.91 and 6.74. The reason is in the kernel: R is 0.33 at one site and 0.88 at twenty, so the rule cannot act at long range without acting almost as strongly at short range, which is momentum diffusion. A heated lattice probe leaves the regime of S1, and there it falls less.

**Reading.** The equivalence principle of S1 is compatible with the reduction rule, exactly, because the noise depends on differences of position only. What limits the probe is the short-range part of the kernel on a lattice. This is the toy's form of the known heating of the Diósi–Penrose model, whose cure there is a smearing length; here the smearing length is one site.

## S12: a field for the gauged register (`t18_register.py`)

S3 could not give S0's superposition of tilings a rate: a pair move changes two bits by the same sign, which is not neutral on a closed surface.

**Definition.** The mass of the register is at its vertices, μ(1 − σ_p): a cone point present or absent. The field is the real potential of that mass on the register's graph, with kernel K = L⁺. The pseudo-inverse drops the uniform part of any source. That is not an extra choice: a uniform change of the clock is the common clock, which S1 removes and S2 and S5 leave without a meaning. So E_Δ = G μ² d K d is defined for every pair of tilings. Rule D with C = (G μ²/4) K.

- **Exact:** the rule is gauge invariant. Every Z_p commutes with every Gauss law.
- **Exact (K4):** a pair move that opens or closes two cones together has E_Δ = G/4; one that moves a cone to the next vertex has G/2.
- **Numeric: the superposition has a rate.** From the ground state the pair-move expectation (0.9805) decays at 0.187 G at first. Its half-life is 4.8/G while G ≤ Γ (160, 48.2, 15.9, 4.84 at G = 0.03, 0.1, 0.3, 1) and falls towards 3.7/G for large G (1.40, 0.383 at G = 3, 10).
- **Numeric:** the end state is the fully mixed state of the 64 physical states (purity 1/64), with energy +1.000 against −6.774 in the ground state. Heating is bounded only because the register is finite.
- **Reading.** Unlike the pair of S3 there is no stretch where the rule leaves the register alone. The superposition of geometries that S0 found lasts about 5/G for every G.

## S6: the 4D chair hierarchy as a record of events (`t18_chair4d.py`)

The plan gated this stage on having a rule. v17 S2 read each tile of the 4D chair hierarchy as an event along the last axis: a cube that loses a corner (notch forward) or a notch that is filled (notch backward). A record of reductions should show (a) an arrow in the film at every time and place (S5), (b) events at rates, so Poissonian in time (S1, S4), or (c) in the strong-reduction limit a reversible chain with no arrow (S7).

- **Exact:** forward minus backward is 2ⁿ at every level: 8⁻ⁿ of the tiles.
- **By the definition of the rule (not computed):** the rule treats all sixteen orientations alike, so it prefers no direction of time. A patch does, through the one notch of its outermost chair.
- **Exact:** the asymmetry of the three-letter words along time columns, under time reversal, is 0.0156, 0.0031, 0.00043 at levels 2, 3, 4. It falls towards a factor 8 per level, like the excess. In the limit the film is reversible.
- **Exact:** the times of the events are 2-adic. The number of tiles centred at time t takes one of two values for each 2-adic valuation of t and falls by 8 per unit of valuation (4096 or 3584 at odd t, at level 4). The variance of the count over its mean is 1530; a Poisson record has 1.
- **Negative for (a) and (b).** The hierarchy is not a record of rate-driven reductions. It is closer to (c), with the whole arrow carried by a boundary condition at the largest scale: input (i) of v2's list, not the new input (vi) of S5.

## S13: a smearing length (`t18_smear.py`)

Two negatives have one cause. The rule heats a lattice probe as much as it reduces it (S11), and point masses never reach the cosine 1/√2 at which this gravity can entangle (S8, S9). In both, the kernel K = L⁺ acts at a single site. The published models regularise with a smearing length (S9, S10).

**Definition.** A mass distribution ρ is smeared to Sρ with S = (1 + ℓ²L)⁻¹. S keeps the total mass, is positive, and spreads a point over about ℓ links. Every use of the kernel becomes K_ℓ = S K S: the field energy, the noise of Rule D and the pair potential alike, since S10 shows they are one kernel.

**The Spectre's pairs** (level-4 tile graph, 310 interior flat pairs; 3086 pairs of neighbouring tiles):

| ℓ | 0 | 0.5 | 1 | 2 | 3 | 4 |
|---|---|---|---|---|---|---|
| R_ℓ of a flat pair | 0.1508 | 0.0167 | 0.0044 | 0.0012 | 0.0006 | 0.0004 |
| least G for a classical stretch (S3) | 0.49 | 4.5 | 17 | 60 | 115 | 179 |
| largest cosine, two flat pairs | 0.090 | 0.320 | 0.530 | 0.810 | 0.905 | 0.943 |
| largest cosine, two disjoint neighbouring dipoles | 0.275 | 0.726 | 0.885 | 0.967 | 0.986 | 0.992 |

- **Numeric: the pair is reduced much less.** E_Δ = 4 G q² R_ℓ falls by a factor 34 at ℓ of one tile.
- **Numeric: the cosine crosses 1/√2.** With a smearing of half a tile the gravity of S8 can entangle neighbouring dipoles of the tile graph, and with between one and two tiles the Spectre's own pairs. The negative of S8 is a statement about ℓ = 0.
- **Numeric: in space too.** On the cubic lattice two parallel neighbouring dipoles (arms of 40 sites) have cosine 0.334, 0.645, 0.846, 0.952, 0.977 at ℓ = 0, 0.5, 1, 2, 3, above 1/√2 from ℓ = 0.61. This is the critical distance of Trillo and Navascués in lattice form: a separation below about 1.6 ℓ.

**Heating against reduction** for the probe of S11. The rule's short-range strength is R_ℓ(1) and its strength at range twenty is R_ℓ(20).

- **Numeric:** their ratio falls from 0.377 to 0.127, 0.044, 0.015, 0.0088, 0.0065 at the ℓ above. Heating falls faster than reduction, so the kill condition set for this question is not met.
- **Numeric: the probe itself,** at the same reduction at range twenty, after a fall of 10 sites:

  | ℓ | 0 | 2 | 4 | no noise |
  |---|---|---|---|---|
  | width | 39.0 | 31.6 | 28.3 | 20.4 |
  | negative-band weight | 8.5% | 1.6% | 0.9% | 0 |
  | mean fall | 6.74 | 8.98 | 9.28 | 9.78 |
  | purity | 0.22 | 0.34 | 0.37 | 1 |

  The probe keeps more of its fall and of its band as ℓ grows. It is not left alone: its width still grows by 8 sites at ℓ = 4, because a reduction at range twenty is itself a spread in momentum of order 1/20.

**Reading.** One length sets three things together: how much a small body is reduced (falling steeply with ℓ), whether gravity can entangle two bodies (rising towards 1), and how much a probe is heated (falling faster than it is reduced). ℓ = 0 is the extreme case for all three. What ℓ is, the toy does not say. One tile is the natural unit and already changes the answers, and it moves the constant: with ℓ of one tile the pair of S3 needs G above 17, not 0.49, to have a classical stretch at all.

**Not done.** A smearing derived from the tile's own shape (mass spread over the area of a tile, not over the graph). The register and the timelines with a smearing. The crossover of S4 and the lean of S5 redone at ℓ > 0.

## S14: Lockwood's planar particle falls (`t18_planar.py`)

J. Lockwood's note (`LOCKWOOD_MONOTILE_MASS.md`) proposes matter whose rest energy is not put in: one Majorana mode per vertex of the triangular lattice, signed hops t at range a and s at range √3 a, no on-site term. S1 needed a mass term added by hand. This stage builds his model in real space and drops it in a clock gradient.

- **Exact numerics.** The real-space sign rule reproduces the note's band E = 2|t f + s g| on a 12 × 12 torus to 1e-14, with the gap √3|t − 2s|. The note's expansion (isotropic p² term, cubic term with cos 3θ) is confirmed with coefficient ratios 1.0000 and 1.0001.
- **Exact algebra.** For H = N(x)E(k), ẍ_i = N ∂_jN (∂_iE ∂_jE − E ∂_i∂_jE). At a band minimum this is −v² N∇N with v² = 3(t² + 4ts − 6s²): towards the slow clocks, and the gap does not appear.
- **Numeric.** On the lattice, with the clock multiplying every hop, a packet at rest in a valley accelerates at 0.9996, 0.9992, 0.9971 and 1.0020 of that value for s/t = 0.2, 0.3, 0.4 and 0.5131, while the gap changes from 1.04 to 0.045. The packet must be wide against the Compton length; with a width of 20 sites the first three ratios are 0.99, 0.98, 0.94.
- **Numeric (from the band).** At the same velocity the two valleys fall differently. The difference of their fall tensors is 6.0 λ u along a₁ and 5.2 λ u at 30°, with u the speed over the limiting speed and λ = √3(t² + 4ts)·gap/v³ (0.238 at s/t = 0.3; 0.0258 at 0.5131). Each valley is half of that away from the relativistic tensor 2u_iu_j − δ_ij.

**Reading.** A rest energy made of hops falls like one put in by hand, and no separate rule is needed for how the clock acts on mass. The valleys are two kinds of matter that fall alike at rest and differently at first order in the speed: the note's cubic term is a violation of universal free fall, 1.6% at a tenth of the limiting speed for the sphere's ratio, and it vanishes only with the gap.

## S15: Lockwood's strip with v18's kernel and rule (`t18_strip.py`)

The note's strip is H = κQ − gΣX, an Ising chain in a transverse field, massless at g = κ. Its Q is a field energy with the identity for a kernel. Here the kernel is v18's L⁺ and Rule D is switched on.

- **Exact numerics.** Gram numbers of two flips k diamonds apart: 0.5640, −0.2440, −0.0302, −0.0053, −0.0014 (identity kernel: 4, −2, 0). The sourced field of S8 enters with the opposite sign to κ.
- **Numeric, no rule.** The massless point stays sharp and moves to g_c = 1.0009, 0.9610, 0.9210, 0.8409 for G/κ = 0, 0.5, 1, 2 (rings of 8 and 10), that is κ − 0.080 G.
- **Exact algebra, with the rule.** One diamond obeys S4's equation z″ + (G M₀/2) z′ + 4g² z = 0. The polarisation ⟨X⟩ of the vacuum decays from the ground state at exactly G M₀/2 = 0.282 G whatever the gap (measured 0.9992 to 0.9999). The maximally mixed state is stationary for every g and κ, so the steady state has no massless point.
- **Numeric, with the rule.** The strip mode on a ring of 8 has a width 2.5 to 4.5 times the one-diamond value G M₀/4, not proportional to G, and a frequency above the closed gap. At g = κ the width is 0.71 of the frequency for G = κ/2 and 0.17 for G = κ/10, on a ring whose gap is still 0.2.

**Reading (Negative for the hoped-for sharp particle).** Under Rule D the massless point is a crossover, as in S4, and the rule heats the vacuum the particle lives on. Lockwood's mode is a particle only if G M₀ is small against its gap. A smearing length helps (M₀ = 0.0118 at ℓ = 1). This is the heating problem of S11 and S13 seen from the matter side.

## S16: the clock and the probe on Lockwood's corner sector (`t18_corner.py`)

Lockwood's `Monotile_Check.py` carries the 380-corner sector and certifies K = tA + sB + bC with s/t = 0.5131270806. It passes as written here (20 s). This stage recomputes t, s, b in floating point (agreement 1e-12) and asks what a clock and a change of probe do to them.

- **Exact.** A uniform clock scales t, s and b alike. The ratio does not move, so the planar gap √3|t − 2s| is proportional to the clock. No assumption about the two ranges is needed: both are projections of one operator.
- **Numeric.** A clock that differs between kinds of edge moves the ratio little (exponents between −0.034 and +0.032 for the five classes; no single class weight between 0.2 and 5 reaches the massless ratio). The gap is not stiff: its exponents are −0.16, +0.16, −1.94, +1.13, +1.82 against +0.62, −0.61, −0.62, +1.03, +0.58 for t.
- **Numeric.** Reweighting the corners inside a hole does not change t, s, b at all. Mixing a hole with its neighbours rotates s into the antipodal term b at fixed t; the massless ratio is reached at 6.49°, where b/s = −0.516. The note's probes have b/s = −1.4e-4.

- **Numeric (S16b, `t18_corner_split.py`, added 2026-12-27).** The exponents add when classes are merged. For the 180 edges that touch a hole (ring and spoke) against the 270 that do not: +0.007 and +0.993 for t, ∓0.0004 for s/t, −0.008 and +1.008 for the gap; a weight 0.5 or 2 on the edges at the holes changes the gap by +1.2% or −0.3%. By degree, (2,3) against the rest: −1.95 and +2.95 for the gap, −0.61 and +1.61 for t.

**Reading.** If every edge reads one clock, Lockwood's mass reads it too, and S14 then gives the fall. If seams and tile edges read the clock differently, as in S1, the mass and the limiting speed can read different combinations. Whether they do belongs to the split (S16b): by contact with a hole the gap and t read the same edges to 1%; by degree they differ at order one. No violation of universal fall should be quoted from the five-class exponents until the seams are identified. The ratio s/t is less arbitrary than the notes said: "no antipodal term" fixes the probe.

## S17: a reduction rule with friction (`t18_friction.py`)

Rule D heats (S11, S13, S15). Dissipative collapse models cure this by giving each operator of the rule a part proportional to its own velocity. **Definition (Rule F):** the operators Z_j of Rule D are replaced by L_j = Z_j + iτ dZ_j/dt, with the same kernel C = (G/4)M. τ = 0 is Rule D. The rule stays linear in ρ, so it does not signal. It has one new constant, a time.

- **Exact (one diamond, a = 2gτ).** The steady state is thermal, with ⟨X⟩ = 2a/(1 + a²) and β = ln((1 + a)/(1 − a))/g, which is 4τ for small a: kT = ħ/(4τ). A coherence between flipped and not flipped decays at (G M₀/2)(1 + a²/2).
- **Numeric (ring of 6).** For τ ≤ 0.1/g the steady state of the strip is thermal to 0.006 in trace distance, with β = 4τ to 5%. For larger τ it is not thermal (0.03 to 0.16).
- **Numeric.** At the massless point g = κ the mode is now a particle. Frequency over width is 15.9 for G = κ/2 and 70.7 for G = κ/10 at τ = 0.2/g, against 1.4 and 5.9 under Rule D. The frequency is the closed gap to 0.5%. At τ = 0.35/g the width grows again.

**Reading.** The heating is a property of Rule D, not of reduction by the field. With Rule F the vacuum is heated to a fixed temperature set by τ, not without bound. Two prices. The rule now contains the Hamiltonian, through dZ/dt. And it cools a small system towards the ground state of its tunnelling term, which is a superposition: a body with gτ ≪ 1 is reduced as before, one with gτ of order 1 is cooled and stays quantum. So τ is also a line between what is reduced and what is not.

## S18: Rule F on the state vector (`t18_rulef.py`)

S17 gave Rule F as an equation for the average. R1 asks for a rule on ψ. **Definition:** for one pair, with L = Z − iaY, a = 2Γτ and z = ⟨ψ|Z|ψ⟩,

    dψ = [ −iH − (κ/2)(L†L − 2zL + z²) ] ψ dt + √κ (L − z) ψ dW.

The noise is still the record of Z. The anti-Hermitian part of L is that record applied back to the pair through F = −τ dZ/dt.

- **Exact.** The average obeys ẋ = 4κa − 2κ(1 + a²)x, ẏ = −2κy + 2Γz, ż = −2Γy − 2a²κz (checked to 1e-15; 40000 films agree to 0.004).
- **Exact.** Born's weights hold up to a decay 2a²κ of the mean weight, second order in Γτ. With Γ = 0 the rule is Rule D and the weights are a martingale.
- **Exact.** A reduced pair forgets its tiling at the rate 2Γ²(1/κ + 4τ²κ). Under Rule D a stronger rule holds the pointer longer without limit. Under Rule F there is a floor 8Γ²τ at κ = 1/(2τ) (measured 0.1603, 0.4040, 0.8333 against 0.16, 0.4, 0.8).
- **Numeric.** The lean of S5 survives: 0.2137, 0.2046, 0.1799, 0.1083, 0.0236, 0 for a = 0, 0.1, 0.2, 0.4, 0.7, 1 (κ = 2Γ). At a = 1 the film is pinned on the ground state of the tunnelling term and nothing is reduced. The films at a = 0.2 and a = −0.2 have the same lean and opposite ⟨X⟩ (±0.384).

**Reading.** Two arrows and two input bits. The lean does not see the sign of τ. The average does: τ > 0 cools, τ < 0 inverts the populations. So "the arrow is in the film and absent from the density matrix" (S5) is a statement about Rule D; with friction the average has the ordinary arrow of a body in a cold bath, and its direction is a second input (input vii). **Argument:** Rule F is measurement of Z with the record fed back through the velocity; S10's record acting on the body it came from. The friction is a self-force.

## S19: Rule F on a falling probe (`t18_probef.py`)

Rule D on a falling probe is the same in every frame and heats (S11). Here Rule F, with L_x = n_x + iτ dn_x/dt and the kernel of S11, is put on a one-band probe with a rest energy (same fall and inertial mass as the probe of S11), and on the two-band probe itself.

- **Numeric.** Friction lets the probe fall more. At GM² = 0.02 the fall is 0.714 of free fall under Rule D and 0.774, 0.815, 0.835 at τ = 0.05, 0.1, 0.2; the kinetic energy in a flat clock falls from 1.136 to 0.250, and the purity rises from 0.225 to 0.372 (it is reduced somewhat less). At GM² = 0.005: 0.917 to 0.949.
- **Exact numerics.** Friction has a rest frame. The reduction part of Rule D commutes with a boost to 1e-13; that of Rule F has a defect 0.011, 0.033, 0.111 at τ = 0.1 for boosts 0.031, 0.094, 0.314, linear in the boost.
- **Numeric.** The drag itself is small here: a coasting packet keeps 0.9499 of its speed after a time 40 under Rule D and 0.9517, 0.9501, 0.9368 at τ = 0.05, 0.1, 0.2.
- **Exact algebra, numeric.** The drag depends on the mass. With a quadratic kernel the velocity of a slow probe decays at 2Λτ/m more under Rule F than under Rule D (measured 0.987 to 0.990 of that for two Λ, two τ and two inertial masses). Λ is G times the square of the rest mass, so the drag per unit of velocity grows as Gmτ: a heavier body is dragged more.
- **Negative.** The two-band probe is drained: after a time 30 its weight in the negative-energy band is 2.7% under Rule D and 4.4% under Rule F, and its energy falls from 0.999 to 0.938 of the rest energy.

**Reading.** R2 and friction do not agree exactly. Rule F's velocity is a velocity against the lattice, the frame in which the kernel is at rest, so the rule is not the same in a falling frame; the violation is first order in τ, and the drag is not the same for all masses. At the strengths tried, cooling outweighs drag and the probe falls better than under Rule D. Rule F also needs matter whose lowest state is a vacuum: the strip is, one particle of a two-band chain is not.

## S20: reduction, equivalence, bounded energy (`t18_frames.py`)

S19 asked for a friction against the source of the field in place of the lattice. The question is put where boosts are exact: bodies on a ring in the basis of plane waves, where a boost is a shift of the wave numbers. Rules of the kernel type act through the mass density n_q. **Definitions:** Rule D, L_q = n_q; Rule F, L_q = n_q + iτ dn_q/dt (friction against the ring); Rule G, the same with the internal Hamiltonian H − P²/2M (friction against the centre of mass).

- **Exact numerics, one body.** Rule D is the same in every frame and heats at Σ c_q m² q²/2m whatever the state. Rule F is not the same in every frame (defect 0.07), has a drag whose rate doubles when the mass doubles, and a steady state with kT = 1/(4τ) to 1%. Rule G is Rule D exactly: an isolated body has no friction that is the same in every frame.
- **Exact numerics, two bodies** (masses 4 and 1, or 4 and 2). Rules D and G are the same in every frame (2e-15). Under Rule D the variance of the total momentum grows at Σ c_q q² ⟨n_q†n_q⟩, which no velocity enters. Under Rule G it grows at the same rate to 3%, while the relative motion is damped and the internal heating falls from 0.0020 to 0.00004.
- **Negative.** Under Rule G the drag between probe and source depends on the probe's mass (0.0016 for mass 1, 0.0027 for mass 2), and the mean total momentum is not kept: the pair is pushed.
- **Negative for S22's hope.** The late field does not escape the trade-off. Taken to first order with the delay in the ring's frame (Rule L) it behaves as Rule F: a frame (defect 0.07 to 0.09) and a drag rate that doubles with the mass. Taken in the frame of the centre of mass (Rule LG) it behaves as Rule G: Rule D for one body, the centre of mass heated, the drag dependent on the probe's mass. The friction of S22 and S23 acts on flips, which are internal and have no frame.

**Reading.** Three things were wanted: reduce a superposition of positions, be the same in every frame (R2), keep the energy bounded. Rule D has the first two, Rule F the first and third. Rule G has the first two and bounds only the relative motion. Within this family no rule has all three: the heating of the centre of mass of an isolated body is the price of equivalence.

## S21: two pairs under Rule F (`t18_bellf.py`)

The two pairs of S4, in their joint ground state (Bell value 2.454), now under Rule F on each pair.

- **Exact numerics.** No signalling: the reduced state of one pair changes by less than 1e-15 whatever is done at the other, including a change of the other's tunnelling, which changes its friction.
- **Numeric.** The Bell value is still lost in a time of order 1/E_Δ. T₂·E_Δ is 0.54 to 0.56 under Rule D. A weak rule with a little friction holds the violation up to 24% longer (0.663 at κ = 0.2Γ, a = 0.2); a strong rule or more friction loses it sooner (0.205 at κ = 20Γ, a = 1). No steady state violates the inequality (largest steady value 1.81).
- **Numeric.** Under Rule D the steady state is fully mixed, 1.095 above the ground energy. Under Rule F (κ = 0.2Γ, a = 0.2) it is 0.046 above the ground energy with ⟨Z₁Z₂⟩ = 0.95, yet its overlap with the ground state is only 0.54: the rule cools the energy and still removes the phase between "both one way" and "both the other".
- **Numeric.** The steady state of Rule F can be entangled (negativity up to 0.126, against 0.457 for the ground state and 0 under Rule D).

**Reading.** Friction changes nothing about locality and little about how fast a Bell violation goes. It changes where the pairs end: cold, correlated, and reduced.

## S22: where the friction comes from (`t18_retard.py`)

In S10 the field is a record of the masses, fed back through their rest energy. The record of a body is fed back to that body too, and with no delay that term is a constant. Here the field arrives late by a time d: the pair's own record acts on it through H_fb = g I(t − d) Z, with g < 0 for an attractive field.

- **Argument (first order in d).** A potential applied a time d after the record was made is the operator Z + d dZ/dt applied then. With the rule for feedback this gives Rule F, with friction time τ = d/(2η) for an attractive field and −d/(2η) for a repulsive one.
- **Numeric.** Trajectories with the delay written in: no delay gives ⟨X⟩ = 0.001 (Rule D); an attractive field late by 0.05, 0.1, 0.2 gives 0.092, 0.161, 0.247; a repulsive one late by 0.1 gives −0.161.
- **Numeric.** The first-order formula is approached as d → 0 (ratio 0.92 at d = 0.05) and overshoots beyond. Up to d = 0.2 the shortfall is the factor exp(−(κ + g²)d) to 7%, for three strengths and two tunnelling rates.
- **Numeric.** The friction is bounded: ⟨X⟩ peaks at 0.277 near d = 0.35 and falls to 0.118 at d = 1.5.

**Reading (Hypothesis).** Rule F need not be a second rule: it is S10's field arriving late. The sign of τ is the sign of gravity together with the field being late and not early, so input (vii) of S18 is not a new input. The friction grows with the delay and is lost when the delay exceeds the rule's own time 1/(κ + g²) or about a quarter of the body's own period (S24, S25), whichever is shorter. If the delay is the time the field takes to cross a body, τ = ℓ/(2ηc), and G, ℓ, τ are two constants (S29: this holds for a body's own field; between bodies a delay that grows with distance heats).

## S23: the strip with a late field (`t18_stripd.py`)

The test S22 named. Ring of 6 diamonds at the massless point g = κ, G = κ/2. Each mode of the kernel is monitored; its record acts back a time d later through the rest energy (S10 at least decoherence). The sourced field of S8 is the mean of that feedback and is not put into H. Measured on trajectories of the state vector: the steady state, and the response χ(t) of the mode to a small rotation of one diamond, from twin trajectories with the same noise.

| delay d | 0 | 0.2 | 0.4 | 0.8 | 1.6 |
|---|---|---|---|---|---|
| polarisation ⟨X⟩ | 0.080 | 0.427 | 0.575 | 0.333 | 0.067 |
| energy above ground, per site | 1.109 | 0.455 | 0.144 | 0.658 | 1.144 |
| largest response | 0.012 | 0.128 | 0.560 | 0.090 | 0.020 |
| frequency / width | – | 8.9 | 22.1 | 2.1 | – |

- **Numeric.** With no delay the strip is hot and does not ring (Rule D). With the field late by 0.4/g it is 0.144 above its ground energy and rings at 0.279 (closed gap 0.297) with width 0.0127: frequency over width 22, against 1.4 under Rule D and 15.9 under Rule F.
- **Numeric.** There is a window: at d = 1.6 the strip is hot again, though the rule's own time is 7.1 (S24 finds what sets the edge).
- **Numeric.** Near the best delay the steady state is that of Rule F at τ = d/2 (⟨X⟩ 0.575 against 0.537, energy 0.144 against 0.155). At d = 0.8 it is not (0.333 against 0.556).

**Reading.** The kill condition of S22 is not met. A late field restores the mode with no second rule (S27: its sharpness, and a sixth of its weight in the steady state); Rule F was a stand-in for a delay. A delay has a frame. S20 with a late field (to first order) is done: for the motion of a body through space the late field behaves as Rule F or Rule G, and the choice of two stands. What the late field cools without a frame is internal motion, the flips.

## S24: what sets the window (`t18_stripw.py`)

S23 found cooling near d = 0.4/g and none at 0 or 1.6/g, at one strength. Is the window set by the strip or by the rule? The delays are filled in, and the rule is made five times weaker.

| G = κ/2, delay d | 0 | 0.2 | 0.3 | 0.4 | 0.5 | 0.6 | 0.8 | 1.6 |
|---|---|---|---|---|---|---|---|---|
| energy above ground, per site | 1.109 | 0.455 | 0.233 | 0.144 | 0.202 | 0.348 | 0.658 | 1.144 |
| frequency / width | – | 8.9 | 16.0 | 22.1 | 10.9 | 5.7 | 2.1 | – |

| G = κ/10, delay d | 0 | 0.4 | 1.6 | 3.2 | 6.4 |
|---|---|---|---|---|---|
| energy above ground, per site | 0.928 | 0.091 | 1.006 | 0.932 | 0.950 |
| frequency / width | – | 91 | – | – | – |

- **Numeric.** One minimum, at d = 0.4. With the weaker rule, whose own time is 35, delays of 1.6 to 6.4 still do not cool: the upper edge did not move with the rule.
- **Numeric.** A weaker rule gives a sharper mode at the same delay (91 against 22). It does not give a colder strip: the 0.091 above was taken before the steady state, which is 0.154 for both strengths (S27).

**Reading (corrects S22 and S23).** The window is set by the strip. The late field cools while the delay is short against the tunnelling, dg below about 0.7; a quarter of the flip's period is π/(4g) = 0.79. The rule's own time is a second limit, seen in S22 at short delays. If the delay is a distance over a speed, bodies whose own motion is slow against the crossing time of their field are cooled, and fast ones are not.

## S25: the late field beyond first order (in `t18_retard.py` and `t18_stripw.py`)

S22's formula was first order in the delay, and S24's window was measured, not derived. For a rule that is slow against the pair both can be done.

- **Argument.** If κ + g² ≪ Γ, the pair turns by θ = 2Γd about X between the record and its feedback, so the operator fed back is Z cos θ − Y sin θ. Then L = (√κ − i g cos θ) Z + i g sin θ Y, and for an attractive field with |g| = √κ the lean is ⟨X⟩ = sin θ (S27; an earlier version of this line gave a closed form in a that was wrong, the numbers below were not affected). At small θ this is Rule F with a = Γd, which is S22's τ = d/2.
- **Numeric.** Trajectories at κ = g² = 0.05, Γ = 1 against sin θ times S22's factor exp(−(κ + g²)d):

| 2Γd | 0.4 | 0.8 | π/2 | 2.4 | π | 3π/2 | 2π |
|---|---|---|---|---|---|---|---|
| ⟨X⟩ simulated | 0.384 | 0.692 | 0.922 | 0.594 | −0.003 | −0.773 | 0.004 |
| formula | 0.382 | 0.689 | 0.924 | 0.599 | 0 | −0.790 | 0 |

- **Reading.** For one pair the friction is periodic in the delay, with the pair's own period. A quarter period late cools the pair almost to its ground state; half a period late does nothing; three quarters late heats it (the friction has the wrong sign). The bound a = 0.14 of S22 belonged to its fast rule, not to the late field. The factor exp(−(κ + g²)d) is still fitted.
- **Numeric (the strip, G = κ/10, single runs).** S24's delays 1.6, 3.2, 6.4 lie near half and whole periods of a flip, where one pair is not cooled either, so they did not decide between "one window" and "periodic". At 2gd = π/2, 3π/2, 5π/2 (d = 0.785, 2.356, 3.927) the energy above the ground state per site is 0.571, 0.944, 0.844, against 0.928 with no delay and 0.091 at d = 0.4.
- **Negative.** The strip has no second window. A period later it is 0.08 below the value with no delay, an echo at most (S27: 0.012 in the steady state). Its flips have a band of frequencies, and only a delay short against all of them cools. So the single window of S24 is not the pair's quarter period; it is narrower, and the best delay (0.4) is half of the pair's (0.79).

## S26: the window, derived (`t18_window.py`)

S25's argument for one pair, made for the strip. Between the record and its feedback the strip moves by H0 = κQ − gΣX, so the operator fed back, referred to the time of the record, is B_m = exp(iH0d) O_m exp(−iH0d), with O_m = Σ_j v_mj Z_j the monitored mode. The rule for feedback gives a generator with nothing fitted:

    dρ/dt = −i[H0 + Σ_m (g_m√k_m/2)(O_m B_m + B_m O_m), ρ] + Σ_m D[√k_m O_m − i g_m B_m] ρ,   k_m = c_m/2, g_m = −√(c_m/2).

At d = 0 it is Rule D with the sourced field of S8 (**Exact**, up to a constant); for one pair it is S25's formula (**Exact**).

- **Numeric.** It reproduces the trajectories of S23 to S25 (energy above the ground state per site, same protocol):

| G = κ/10, delay d | 0 | 0.4 | 0.785 | 1.6 | 2.356 | 3.2 | 3.927 | 6.4 |
|---|---|---|---|---|---|---|---|---|
| trajectories | 0.928 | 0.091 | 0.571 | 1.006 | 0.944 | 0.932 | 0.844 | 0.950 |
| generator | 0.939 | 0.084 | 0.571 | 1.025 | 0.937 | 0.942 | 0.861 | 0.991 |

| G = κ/2, delay d | 0 | 0.2 | 0.3 | 0.4 | 0.5 | 0.6 | 0.8 | 1.6 |
|---|---|---|---|---|---|---|---|---|
| trajectories | 1.109 | 0.455 | 0.233 | 0.144 | 0.202 | 0.348 | 0.658 | 1.144 |
| generator | 1.124 | 0.466 | 0.226 | 0.118 | 0.167 | 0.317 | 0.641 | 1.164 |

  The largest differences are 0.041 and 0.034; the trajectories are single runs. The echo of S25 at d = 3.927 is in the generator too (0.861 against 0.939), so it is not noise; S27 shows it is a slower heating, 0.012 in the steady state.
- **Argument.** A transition of frequency w is cooled as sin(wd). A body with one frequency is cooled again a period later; a body with a band is not, because a delay that suits one transition again heats another. That is the single window.
- **Negative.** The simplest number from that argument fails. If the free band e(k) = 2√(g² + κ² − 2gκ cos k) and its fastest flip decided, the best delay would be π/(4(g + κ)). From the generator (G = κ/10, steps of 0.05): at (g, κ) = (1, 1) the best delay is 0.40 against 0.393; at (1, 0.5) it is 0.60 against 0.524; at (1, 2) it is 0.20 against 0.262. Right at the massless point, wrong on both sides of it. The best delay does shorten for a stiffer strip.

**Reading.** The window of S24 is a property of a generator with nothing fitted, valid here even at G = κ/2. What sets the best delay away from the massless point is open.

## S27: the late field as a bath with a temperature for each frequency (`t18_rates.py`)

The two points left open by S26: what sets the best delay, and the mode from the generator.

- **Argument (a slow rule).** Between eigenstates of the strip, ⟨b|B_m|a⟩ = e^{iwd}⟨b|O_m|a⟩ with w = E_b − E_a, so S26's generator gives the rate W(a→b) = S_ba (1 − sin wd), with S_ba = Σ_jk C_jk ⟨b|Z_j|a⟩⟨a|Z_k|b⟩. Down over up is (1 + sin wd)/(1 − sin wd): each transition sees a bath of its own temperature, tanh(w/2kT) = sin(wd).
  - wd small: kT = 1/(2d), which is Rule F's kT = 1/(4τ) (S17) at τ = d/2 (S22). **Exact.**
  - wd = π/2: kT = 0. wd = π: kT infinite, as with no delay. Beyond π: negative.
  - G is one overall factor of the rates, so the steady state does not depend on G.
- **Numeric.** The rates give the steady state of S26's generator (energy above the ground state per site):

| G, κ, d | 0.1, 1, 0.4 | 0.5, 1, 0.4 | 0.02, 1, 0.4 | 0.5, 1, 0.2 | 0.5, 1, 0.8 | 0.1, 0.5, 0.6 | 0.1, 2, 0.2 |
|---|---|---|---|---|---|---|---|
| generator, steady | 0.1536 | 0.1527 | 0.1539 | 0.5390 | 0.6602 | 0.0843 | 0.1659 |
| rates | 0.1535 | 0.1527 | 0.1537 | 0.5279 | 0.6621 | 0.0840 | 0.1650 |

- **Corrections to S23 to S26.** Their energies were taken after a burn-in and are not steady. At d = 0.4 the steady energy is 0.154 for G = κ/50, κ/10 and κ/2: a weaker rule is not colder, it warms more slowly. With no delay the steady energy is 1.284 and at d = 3.927 it is 1.272: the echo is a slower heating. The closed form for one pair in S25 was wrong; the lean is sin(2Γd).
- **Numeric: what sets the best delay.** From the rates, in steps of 0.01:

| g, κ | least steady energy at | least heating of the ground state at | π/(2 w_mean) | top of the free band gives | S26 (steps of 0.05) |
|---|---|---|---|---|---|
| 1, 1 | 0.39 | 0.39 | 0.418 | 0.393 | 0.40 |
| 1, 0.5 | 0.63 | 0.59 | 0.611 | 0.524 | 0.60 |
| 1, 2 | 0.20 | 0.20 | 0.200 | 0.262 | 0.20 |

  w_mean is the mean frequency of the transitions the rule drives out of the ground state, weighted by the energy they carry: 3.76, 2.57, 7.86. The best delay is a quarter period of it. It is not the top of the free band because Z is not one flip of that band; in the ordered strip (κ = 2) it makes pairs of walls, near 4κ.
- **Numeric: the response from the generator.** With S23's protocol (a kick after the burn-in) it reproduces the trajectories: largest |χ| 0.129, 0.598, 0.096, 0.810 against 0.128, 0.560, 0.090, 0.802; frequency 0.283, 0.281, 0.215, 0.266 against 0.292, 0.280, 0.221, 0.266; width 0.047, 0.0133, 0.108, 0.0025 against 0.033, 0.0127, 0.103, 0.0029 (G = κ/2 at d = 0.2, 0.4, 0.8; G = κ/10 at d = 0.4).
- **Numeric: the mode in the steady state (qualifies S23).** The eigenvalue of the generator at the mode: frequency 0.281, width 0.0135 at G = κ/2 (ratio 21); 0.267 and 0.0026 at G = κ/10 (ratio 101). The mode is as sharp as S23 found. But its weight is not: the largest |χ| from the steady state is 0.170 and 0.192, against 1.176 from the ground state. The mode is the slowest transition, wd = 0.12 at d = 0.4, so its two levels are filled almost equally (0.42 and 0.33), while the fast flips are frozen out.

**Reading.** For a slow rule a field late by d is a bath at kT = 1/(2d) for motion slow against d, at zero for motion of period 4d, and hot or inverting for faster motion. One sharp delay cannot cool the slow and the fast motion of a body together. Lockwood's particle at the massless point is the slow mode: the short delay that freezes the flips leaves it warm, and a delay that would cool it (d near 5.4) heats the flips. Open: a field with a spread of delays.

## S28: a field with a spread of delays (`t18_kernel.py`)

A body of some size sends its field back to itself after a spread of delays, not one. The record acts back through a kernel, H_fb = g O ∫K(s) I(t − s) ds, with K ≥ 0, ∫K = 1 and mean delay d̄.

- **Argument (a slow rule).** With φ(w) = ∫K(s) e^{iws} ds the rate is ½ S_ba (1 + |φ|² − 2 Im φ), so p(w) = tanh(w/2kT) = 2 Im φ(w)/(1 + |φ(w)|²). A sharp delay gives S27.
- **Exact.** p(w) = 1 only if φ(w) = i: every delay in the kernel is a quarter period of w plus whole periods. A kernel with any spread is nowhere at zero temperature, and no kernel is on an interval of w.
- **Exact.** Over a band from w1 to r·w1 the mean of Im φ with weight dw/w is at most Si(π)/ln r = 1.852/ln r. No kernel is cold across a band without limit.
- **Numeric.** The formula holds on trajectories. One pair (w = 2, κ = g² = 0.05): exponential kernel at d̄ = 0.25, 0.707, 2 gives ⟨X⟩ = 0.432, 0.682, 0.436 against 0.444, 0.707, 0.444; box at 0.5, 1.2 gives 0.798, 0.335 against 0.829, 0.352; four relaxation times in a row at 0.6, 2 gives 0.864, 0.019 against 0.906, 0. The strip with an exponential kernel (G = κ/2, S23's burn-in): 0.333, 0.450 against 0.319, 0.445 from the rates run for the same time.

Kernels: sharp; gamma4 (four relaxation times in a row); ball (the retarded self-field of a uniform ball, pair distances weighted by 1/r); gauss (the same for the Gaussian body of S13); box (uniform from 0 to 2d̄); exp (one relaxation time).

| one frequency | sharp | gamma4 | ball | gauss | box | exp |
|---|---|---|---|---|---|---|
| largest p | 1 | 0.958 | 0.961 | 0.949 | 0.928 | 0.707 |
| at w·d̄ | π/2 | 1.54 | 1.48 | 1.49 | 1.39 | 1.41 |
| least p beyond | −1 | −0.138 | 0 | 0 | 0 | > 0 |

| least p over a band of ratio r, best d̄ | sharp | gamma4 | ball | gauss | box | exp | Si(π)/ln r |
|---|---|---|---|---|---|---|---|
| 2 | 0.861 | 0.842 | 0.828 | 0.828 | 0.785 | 0.666 | 2.67 |
| 4 | 0.582 | 0.592 | 0.564 | 0.577 | 0.520 | 0.563 | 1.34 |
| 10 | 0.281 | 0.307 | 0.277 | 0.297 | 0.249 | 0.407 | 0.80 |
| 30 | 0.100 | 0.119 | 0.105 | 0.118 | 0.091 | 0.249 | 0.54 |

| the strip, g = κ = 1, steady state | sharp | gamma4 | ball | gauss | box | exp |
|---|---|---|---|---|---|---|
| least energy per site | 0.153 | 0.194 | 0.204 | 0.211 | 0.256 | 0.435 |
| at d̄ | 0.39 | 0.41 | 0.39 | 0.40 | 0.37 | 0.47 |
| filling of the mode there, p0 − p1 | 0.063 | 0.131 | 0.117 | 0.130 | 0.118 | 0.106 |
| largest filling | 0.272 | 0.251 | 0.246 | 0.240 | 0.214 | 0.116 |
| at d̄ | 0.52 | 0.55 | 0.52 | 0.53 | 0.48 | 0.60 |
| energy at d̄ = 1.6 | 1.277 | 0.938 | 0.917 | 0.902 | 0.867 | 0.690 |

- **Negative.** A spread of delays does not make the strip colder. The sharp delay gives the least energy and the largest filling of the mode. For one frequency any spread lowers the best polarisation.
- **Numeric.** What the spread buys is the far side of the window. The kernels of a body never invert, and at four times the best delay they leave the strip at 0.90 to 0.92 where the sharp delay leaves it fully hot (1.28). For a band wider than about 4 one relaxation time is the best of the six, and still warm (0.41 at a decade).
- **Numeric (qualifies S27).** The weight of the mode depends on the delay. From the steady state of S26's generator at G = κ/2 the largest |χ| is 0.170 at d = 0.40 (energy 0.153) and 0.337 at d = 0.52 (energy 0.255), against 1.176 from the ground state: a sixth at the coldest delay, more than a quarter at a delay a third longer.

**Reading.** The retarded field of a body of finite size is a thermostat that cannot be cold across a band. It is coldest for motion whose quarter period is the mean crossing time, warm at kT = 1/(2d̄) for slower motion, and, unlike a sharp delay, harmless for faster motion. Lockwood's mode under such a field is sharp and partly filled.

## S29: a retarded field between bodies (`t18_retpair.py`)

S22 to S28 used one delay for every record: on the strip the field of a diamond came back to it, and reached every other diamond, after the same time. A field of finite speed reaches a farther body later. Here the record of site j acts on site k after its own delay d_jk.

- **Definition.** The modes of the kernel C are monitored as before; the record of site j is dY_j = Σ_m (A⁻¹)_jm dI_m, and H_fb = Σ_jk V_jk Y′_j(t − d_jk) Z_k with V = −C/2. With all d_jk equal this is S23 (**Exact**, and the trajectory code returns S23's 0.144).
- **Exact (two bodies, C = [[a, b], [b, a]], self delay d_s, cross delay d_x, a slow rule).** ⟨X⟩ = sin(w d_s) / (1 + 2b² sin²(w(d_x − d_s)/2)/(a² − b²)).
  - Only a body's own record, coming back to it, cools it. The field of the other body cools nothing at any delay.
  - If the cross field arrives at another time than the self field, it heats. The least-noise rule of S10 works by a cancellation between the noises that the two fields carry, and a difference of delays undoes it, without bound as b approaches a.
- **Numeric.** Two bodies on trajectories (w = 2, a = 0.1): equal delays 0.920 and 0.918 (formula 1; the 8% is S25's shortfall); cross field half a period after the self field 0.554 (b = 0.05, formula 0.600) and 0.200 (b = 0.08, formula 0.220); a quarter period after, 0.307 (formula 0.360); no self delay 0.006 (formula 0).
- **Negative: the strip with a delay that grows with distance,** d_jk = 0.4 + t_c |j − k|. Steady energy per site from the rates:

| t_c | 0 | 0.05 | 0.1 | 0.2 | 0.4 | 0.8 |
|---|---|---|---|---|---|---|
| least-noise rule | 0.153 | 0.336 | 0.582 | 0.909 | 1.126 | 1.201 |
| best strength of measurement λ | 1.0 | 1.2 | 1.4 | 2.2 | 3.4 | 4.7 |
| energy at that λ | 0.153 | 0.332 | 0.546 | 0.809 | 0.996 | 1.068 |

  With no delay at all the energy is 1.284. A step of one eighth of the self delay doubles the energy; a step equal to it leaves the strip hot. The kernel of the strip has eigenvalues from 0.0103 to 0.997, which is the "b near a" of the two-body formula. On trajectories with a delay for each pair of sites (G = κ/2, S23's burn-in): 0.144, 0.559, 1.126 at t_c = 0, 0.1, 0.4, against 0.113, 0.494, 1.110 from the rates run for the same time.
- **Numeric (rates only).** A local rule, each site monitored on its own with independent noise, is robust and warmer: 0.371, 0.417, 0.504, 0.364 at t_c = 0, 0.1, 0.4, 1.6. It does not fill the mode.

**Reading (corrects the reading of S22 to S24).** The friction of a late field is each body's own record coming back to it. "The delay is a length over a speed" holds for that self term, with the length the size of the body. It does not extend to the field between bodies: in the least-noise rule the fields of different bodies must arrive together, and a field of finite speed does not. S23's cooling of the strip took one delay for all pairs of diamonds, a rigid delay and not a retarded field. The rule with the least noise is the one that a finite speed breaks; a local rule survives it at 0.37 to 0.50 per site instead of 0.15.

## Figures (`t18_figures.py`)

`python3 t18_figures.py` draws five figures into `figures/` from the `results_*.json` files; it computes nothing. Proposed captions:

- **`arrow_lean.png`.** The lean of the film of one pair. (a) Under Rule D the lean E[zy] (filled circles) equals (κ/Γ)E[y⁴] (open squares) and is largest near κ = 2Γ; triangles are the jump rule. (b) Under Rule F the lean falls with the friction a = 2Γτ and vanishes at a = 1 (κ = 2Γ). (c) The same films: E[z²], how reduced the pair is, falls to zero, while E[x] rises along 2a/(1 + a²) (line). Standard errors are smaller than the markers; 3000 films per point.
- **`matter_fall.png`.** Matter whose rest energy is made of hops. (a) The acceleration of a packet at rest in a clock gradient, over −v²N∇N, for four hopping ratios s/t whose gaps span a factor 23. (b) The difference between the falls of the two valleys at equal velocity, in units of v², against the speed; it is linear in the speed and smaller for the smaller gap. Panel b is read from the band, not from a moving packet.
- **`strip_mode.png`.** The mode of the strip at the massless point g = κ: frequency over width against the friction time τ. Open markers at τ = 0 are Rule D (ring of 8 diamonds); filled markers are Rule F (ring of 6). Fits at τ < 0.1 are left out because one damped cosine does not fit them.
- **`late_field.png`.** A field that arrives late, against the delay d. (a) One pair: the steady polarisation for an attractive field (filled), a repulsive one at d = 0.1 (open square), and the first-order prediction (dashed). (b) The strip at its massless point: energy above the ground state per diamond; dotted, the fully mixed state. (c) The same runs: the largest response of the strip to a small rotation of one diamond. Panels b and c are single runs.
- **`frames.png`.** One body on a ring under Rule D (open markers, dashed) and Rule F (filled, solid), τ = 0.2, masses 1 and 2. (a) The heating rate over Rule D's value: Rule D heats alike at every speed; Rule F cools a moving body. (b) The acceleration the rule gives: none under Rule D; under Rule F a drag that at equal speed decelerates the body of mass 2 twice as much as the body of mass 1. Three speeds per series.

## Where v18 stands

| requirement or connection | status |
|---|---|
| R1, one ontology | not empty (S0); met by a state vector with a rule (S4), at the price of events with put-in weights (Rule J) or a noise field (Rule D) |
| R2, equivalence | met on the chain if the clock multiplies the rest energy, all matter reads one clock, and events run on rates (S1); Penrose's cubic phase is there |
| what two branches share | a function of (g₂ − g₁)² only; their relative energy is not defined without a choice (S2) |
| one constant | G sets the clock of a mass, the fall in it, the coupling of pairs and the reduction (S8); gravity entangles only if a cosine exceeds 1/√2 (proved in S9; it is the published Diósi–Penrose criterion), and the tile's is at most 0.28 |
| a number from the tile | E_Δ = 4 G q² R, R between 0.149 and 0.153 for interior pairs; one constant G (S3) |
| quantum or classical | a threshold E_Δ = 4Γ in the nonlinear equation, which signals; a crossover up to 8Γ in rules that do not (S3, S4) |
| an arrow | one bit of input, of a new kind, visible in the film of the state and not in the density matrix (S5) |
| the register (S0) | a real field once the uniform part is dropped; the superposition of tilings lasts about 5/G for every G (S12) |
| the noise | the price of sourcing one classical field from a state vector; least at η = 1, which is the convention used throughout (S10) |
| the probe | free fall and reduction commute exactly; on a lattice the rule heats as much as it reduces (S11) |
| matter with a rest energy from hops (Lockwood) | falls at −v²N∇N at rest for any gap; valleys differ at first order in the speed (S14) |
| Lockwood's mass under a clock | proportional to a uniform clock, exactly; under a clock that differs by kind of edge the gap's exponents range from −1.94 to +1.82 for five classes, and are −0.008 and +1.008 for edges at a hole and away from one (S16, S16b) |
| the strip's massless point | sharp without the rule at κ − 0.080 G; a crossover with it, on a vacuum that heats at 0.282 G (S15) |
| heating | Rule D heats without bound; Rule F (one more constant, a time τ) heats to kT = ħ/4τ, and Lockwood's mode is then sharp at the massless point (S17) |
| Rule F on ψ | Born's weights to second order in Γτ; a floor 8Γ²τ on how long a pointer holds; the lean survives; the sign of τ is a second arrow, seen in the average (S18) |
| Rule F and R2 | friction has a rest frame, the lattice: a boost defect linear in τ; at the strengths tried the probe still falls better than under Rule D (S19) |
| reduction, equivalence, bounded energy | within rules built on the mass density, no rule has all three; friction against the centre of mass is Rule D for one body (S20) |
| the friction as a late field | the field of S10 arriving late gives the friction and its sign (S22) and restores the strip's mode in a window of delays (S23); for one pair it is periodic in the delay, for the strip there is one window (S25), which a generator with nothing fitted reproduces (S26); for a slow rule it is a bath with kT = 1/(2d) for slow motion and zero at a quarter period, so the strip's slow mode stays sharp and keeps a sixth to a quarter of its weight (S27, S28); a spread of delays, as from a body of finite size, is no colder and no kernel is cold across a band (S28); between bodies only a body's own record cools it, and a delay that grows with distance heats the strip under the least-noise rule (S29) |
| a smearing length | one length sets the reduction of a small body, whether gravity can entangle two, and the heating of a probe; ℓ = 0 is the extreme for all three (S13) |
| the 4D hierarchy | not a record of rate-driven events: reversible in the limit, 2-adic in time (S6) |
| v1's timelines | with clocks and rates, the strong-reduction limit of a state over timelines; an event is a pin; no arrow in that limit (S7) |

**Open.**
1. What sets the smearing length ℓ (S13): the tile's own shape, an inflation level, or a principle like S10's.
2. The proof of S9 for other product states and with tunnelling.
3. The record form of S10 on the register and on the timelines of S7: the field as a record of where the cones, or the nodes, are.
4. Retardation and waves: the sourced field of S8 is static.
5. Rule F (S17 to S19): the late field of S22 and S23 for a rule that is not slow (the damping factor of S25 is fitted) and between two bodies; the best kernel of delays for a given band, and kernels that are not positive (S28: no positive kernel is cold across a band); rules between least noise and local noise under a field of finite speed (S29); a proof of S20's trade-off beyond rules built on the mass density; whether the two constants ℓ and τ are one.
6. Lockwood's planar particle moving in two dimensions on the lattice, and under Rule D; which of the five edge classes of his corner sector are seams and which are tile edges (S16), and with that the clock dependence of his mass under S1's rule.
7. The sources. Checked against the texts on 2026-12-27 for the final paper: Trillo and Navascués, Tilloy and Diósi 2016 and 2017, Tilloy's review, Kafri, Taylor and Milburn, Donadi et al., Smirne and Bassi, Bahrami et al. Penrose 2014 on the publisher's page only (its figures not read). Not opened: Diósi 1989, Gisin 1990, Wiseman and Milburn 1993, Peres, the Horodeckis, and *The Road to Reality*.
8. What is model-dependent in S14 to S25 is sorted, statement by statement, in Section 16 of the final paper (structural, within a family, or a choice of discretization). Two points from it: the mapping τ = d/2η of S22 holds to first order only (at η = 1.25 reached two ways the formula gives 0.159 and the films 0.141 and 0.093); and S20's trade-off is a statement about rules built on the mass density and its first time derivative.

## Reproduce

    python3 t18_ontology.py --tests-only      # 30 s
    python3 t18_ontology.py                   # 2.5 minutes; writes results_ontology.json
    python3 t18_equivalence.py --tests-only   # 20 s
    python3 t18_equivalence.py                # 1.5 minutes; writes results_equivalence.json
    python3 t18_pair_energy.py                # 3 s; writes results_pair_energy.json (needs ../toymodel_v6, ../toymodel_v4, ../../models)
    python3 t18_smear.py                      # 2 minutes; writes results_smear.json
    python3 t18_corner_split.py               # a few seconds; writes results_corner_split.json (needs Monotile_Check.py here)
    python3 t18_planar.py                     # 2 minutes; writes results_planar.json
    python3 t18_strip.py                      # 2 minutes; writes results_strip.json
    python3 t18_friction.py                   # 2 minutes; writes results_friction.json
    python3 t18_rulef.py                      # 80 s; writes results_rulef.json
    python3 t18_stripd.py                     # 5 minutes; writes results_stripd.json
    python3 t18_window.py                     # 6 minutes; writes results_window.json (needs results_stripd.json, results_stripw.json)
    python3 t18_rates.py                      # 3 minutes, 2 GB; writes results_rates.json (needs t18_window.py and the two strip result files)
    python3 t18_kernel.py                     # 3 minutes, 2 GB; writes results_kernel.json (needs t18_rates.py)
    python3 t18_retpair.py                    # 4 minutes; writes results_retpair.json (needs t18_rates.py)
    python3 t18_stripw.py                     # 9 minutes; writes results_stripw.json (needs results_stripd.json)
    python3 t18_retard.py                     # 3 minutes; writes results_retard.json
    python3 t18_bellf.py                      # a second; writes results_bellf.json
    python3 t18_frames.py                     # 2 minutes; writes results_frames.json
    python3 t18_figures.py                    # seconds; draws figures/*.png from the result files
    python3 t18_probef.py                     # 6 minutes; writes results_probef.json
    python3 t18_corner.py                     # 20 s; writes results_corner.json (needs Monotile_Check.py in this folder)
    python3 t18_eta.py                        # 6 s; writes results_eta.json
    python3 t18_probe.py                      # 20 s; writes results_probe.json
    python3 t18_register.py                   # 30 s; writes results_register.json
    python3 t18_chair4d.py                    # 2 s; writes results_chair4d.json (needs ../toymodel_v17)
    python3 t18_threshold.py                  # 3 s; writes results_threshold.json
    python3 t18_sourced.py                    # 15 s; writes results_sourced.json
    python3 t18_timelines.py                  # 10 s; writes results_timelines.json (needs ../toymodel_v2)
    python3 t18_arrow.py                      # 40 s; writes results_arrow.json
    python3 t18_reduction.py                  # 5 s; writes results_reduction.json (needs ../toymodel_v7 as well)
    python3 t18_two_fields.py                 # 50 s; writes results_two_fields.json (`--tests-only`: the same checks, no file)
