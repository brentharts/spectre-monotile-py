# Lockwood's mass-shell note and toymodel_v18: where they connect

Status: notes, revision 0. Source: J. Lockwood, *Can geometry give a particle its mass? A test of the energy–momentum relation on the moving-curvature register*, research note, 26 December 2026 (7 pages; file `Monotile_Mass_Shell.pdf`). Its scripts (`Monotile_Check.py`, `corners.json`, `Flip_Paths.py`) are not in this repository and nothing of the note was recomputed here. Three small numbers were computed for this document with v18's own modules; they are marked **computed here**. Labels as in `PLAN.md`: **Exact**, **Numeric**, **Definition**, **Argument**, **Hypothesis**, **Negative**.

## 1. What the note says

In its own terms, with its own caveats:

1. **The flips alone fix no energy.** A diagonal flip on an equilateral mesh moves two units of angle deficit and conserves their sum. That gives adjacency. The rate, phase and duration of a transition stay free; counting the 19 shortest histories gives neither a time per flip nor an amplitude.
2. **A solvable strip.** On a triangular torus, a row of flippable diamonds gives bits n_j. The deficit charges are differences of the bits, and the squared curvature is Q = Σ(1 − Z_jZ_{j+1}). *Choosing* H = κQ − gΣX_j gives the transverse-field Ising chain and E² = 4(g − κ)² + 16gκ sin²(ap/2ħ): rest energy 2|g − κ|, and a speed from gκ. With κ = 0 the same flips give a flat band.
3. **A certificate on the sphere.** The signed hopping matrix on 380 corners has a twelve-dimensional lowest sector. Compressed onto the twelve hole probes it is K = tA + sB + bC with s/t = 0.51312708… (strict rational bounds). Mixing antipodal probes rotates A into B and changes s/t while the spectrum stays fixed.
4. **A planar hypothesis.** One Majorana mode per vertex of the triangular lattice, signed hops at lengths a and √3a, no on-site term. Then E² = 4‖t**f** + s**g**‖² exactly; the minimum is Δ = √3|t − 2s|, the p² coefficient is isotropic with v² = 3a²(t² + 4ts − 6s²)/ħ², and the next term is −√3(t² + 4ts)ρ³cos 3θ. The gap closes at s/t = 1/2.
5. **A conditional continuum limit.** If a·t_a → τ > 0 and t_a − 2s_a → η, then E² = 3η² + (9τ²/2ħ²)p². Holding the sphere's ratio fixed does not give this limit.
6. **Tests it asks for.** Scaling on independent geometries with a clock that is not refitted; the angular (cubic) correction; that the excitation keeps spectral weight in a curvature or matter observable; and a comparison with the cone mass of 2+1 gravity, m = c²/24G₃ at deficit π/3.

## 2. The connections at a glance

| in the note | in v18 | what follows |
|---|---|---|
| a gap from signed hops alone, no on-site mass | S1: matter must have a rest energy, and the clock must multiply it | the rest energy no longer has to be put in, and a clock on the hops is a clock on the mass (C1, C2) |
| isotropic p² term, cubic cos 3θ term | S1: free fall is universal up to lattice corrections; S11 | a formula for the fall in two dimensions, and a valley-dependent correction to test (C3) |
| the strip: H = κQ − gΣX | S3, S8: pair qubits with tunnelling Γ and a coupling from one kernel | Q is the field energy with the identity for a kernel; v18's kernel gives its own couplings (C4) |
| the massless point g = κ | S3: localised states iff E_Δ > 4Γ | S3's threshold is the mean-field form of that critical point (C5) |
| a dispersing mode | S4, S9, S10: Rule D and its noise | the mode has a width fixed by the same constant as any gravitational coupling (C6) |
| "neither a time per flip nor an amplitude" | S1, S4, S7: events on rates; v1's chain | a time per flip in the strong-reduction limit, not a phase (C7) |
| s/t depends on the probe convention | S2: what depends on the identification and what does not | the mass sits on the convention-dependent side (C8) |
| the scaling test | S13: a smearing length; S3: the inflation ladder | two candidate sequences on which to run it (C9) |
| the cone mass, G₃ | S8, S12: masses source the clock; μ and q put in by hand | a unit for the charge, and a tension about the field of a cone (C10) |
| "a low energy level alone cannot identify the particle" | S0: which observables see a superposition | the same demand, already met for the register (C11) |

## 3. The connections

### C1. A rest energy that is not put in (Argument)

S1 found that the hopping particle of the earlier clock, h = −2t cos k, is massless: it falls towards fast clocks, as light does. The cure there was a two-band chain with a mass term Mσ_z, put in by hand. Lockwood's planar model is two bands from signed hops only, and near a minimum it is h ≈ [η **n** + (τ/ħ)(p_x **e**_x + p_y **e**_y)]·σ with the three vectors orthogonal. That is the structure S1 needed, in two dimensions, with the mass a difference of two hoppings: Δ = √3|t − 2s|.

*Use:* replace the probe of S1, S2, S8 and S11 by this model. The on-site M goes away.

### C2. A clock on the hops is then a clock on the mass (Hypothesis)

S1's first condition for the equivalence principle was that the clock multiplies the rest energy as well as the hopping. If the rest energy *is* a combination of hoppings, any clock factor on the hops does that by itself, provided t and s read the same clock. In v6 a hop past a seam carries the overlap c. If the first-neighbour hop carries c and the second-neighbour hop c², then η(c) = c·t₀ − 2c²·s₀, the mass is not proportional to the clock, and it vanishes at c = t₀/2s₀.

*Test:* find how t and s each depend on the overlap in the microscopic corner model. *Kill for the equivalence principle:* s/t depends on c. *If it does:* at the sphere's ratio the massless point would be c = 0.974, a clock 2.6% slow (arithmetic from the note's s/t).

### C3. The fall in two dimensions (Exact algebra; not yet checked numerically)

For H = N(x)h(k), Hamilton's equations give ẍ_i = N ∂_jN (∂_ih ∂_jh − h ∂_i∂_jh). For the limiting branch h = √(Δ² + c★²ħ²k²) with velocity **u**,

    ẍ_i = N ∂_jN ( 2 u_i u_j − c★² δ_ij ).

At rest the acceleration is −c★² N∇N whatever η is: towards slow clocks, independent of the mass. This is S1's result in the plane. At fixed lattice spacing the cubic term −√3(t² + 4ts)ρ³cos 3θ changes sign between the two valleys, so particles in opposite valleys should fall differently at the next order. That is a lattice violation of universality of the kind S1 found between seam and tile particles, and the note already names the angular dependence as the way to tell the model from a relativistic particle.

*Test:* put the planar model in N = 1 + αx (a strip, or the exact band in the semiclassical equations) and measure the fall at rest for several η, and for the two valleys. *Kill:* the acceleration at rest depends on η at leading order.

### C4. The strip is the pair-qubit model, and Q is a field energy with the identity for a kernel (Exact, with numbers computed here)

The bits n_j with the toggle X_j and the coefficient g are v18's pair qubits with tunnelling Γ. The charges of a flip are a neutral set of four unit deficits, +1 at (0, j) and (1, j), −1 at (0, j+1) and (1, j−1). v18's field energy of a difference is E_Δ = G·q K q with K = L⁺. Lockwood's Q = Σ q_v² is the same form with K the identity. So there is one family, indexed by the kernel.

**Computed here** (triangular lattice, `t18_smear.tri_resistance`), the Gram numbers M_k = q_0 K q_k of two flips k diamonds apart:

| k | 0 | 1 | 2 | 3 | 4 |
|---|---|---|---|---|---|
| K = identity (the note's Q) | 4 | −2 | 0 | 0 | 0 |
| K = L⁺ (v18) | 0.5640 | −0.2440 | −0.0302 | −0.0053 | −0.0014 |

- **Exact:** in both rows M_0 + 2Σ_{k≥1} M_k = 0, because flipping every diamond makes no charge (−0.998 of M_0 from the five terms computed).
- With v18's kernel the strip is still an Ising chain, nearly nearest-neighbour: the second coupling is 12% of the first.
- **The sign.** The note's κQ is a cost. The gravity of S8 has the opposite sign: the energy of a charge distribution in its own sourced field is −(G/2) q K q, so it favours charge. In Ising form it contributes +(G/4)|M_1| Z_jZ_{j+1} = +0.061 G Z_jZ_{j+1}, against the note's −κ Z_jZ_{j+1}. Gravity as in S8 lowers the stiffness: κ_eff = κ − 0.061 G for nearest neighbours.

*Use:* the strip is the cleanest place to put Lockwood's dynamics and v18's rule in one Hamiltonian.

### C5. The massless point and S3's threshold (Argument)

S3 put a pair in the field of its own mean charge, H[z] = −Γτˣ − (E_Δ/4) z τᶻ, and found localised stationary states iff E_Δ > 4Γ. That equation is the mean-field theory of an Ising model in a transverse field, and its threshold is the mean-field critical point. The strip has the exact one: the gap 2|g − κ| closes at g = κ. So the threshold between "quantum" and "classical" of S3 and the point where Lockwood's particle becomes massless are the same kind of point. S4 showed that a rule that does not signal turns S3's sharp threshold into a crossover; the exact chain says what is sharp there, a gap that closes.

*Test:* the strip with Rule D on: does the closing of the gap survive as a sharp feature, or does it become S4's crossover?

### C6. The mode has a width, set by the same constant (Hypothesis, with numbers computed here)

Under Rule D the coherence between "diamond j flipped" and "not flipped" decays at E_Δ/2 = G M_0/2 = 0.282 G. A particle of the strip is a superposition of a flip at different places, so it is reduced at a rate of this order, and it is a sharp excitation only if its gap is large against it: 2|g − κ| ≫ 0.3 G. Near the massless point it is never sharp, unless G → 0.

The gravitational part of the coupling cannot make up for this. In S9's terms the cosine of two neighbouring flips is M_1/M_0 = −0.433, below the 1/√2 at which a coupling from this kernel can entangle. A smearing length does not help here: the cosine is −0.113 at ℓ = 1 and +0.075 at ℓ = 2 (**computed here**), because neighbouring diamonds share charges of opposite sign. So the propagation of the strip mode has to come from a κ that is not the gravity of S8.

*Test:* a ring of 6 to 8 diamonds with H = κQ − gΣX and Rule D with C = (G/4)M: the spectral function of a flip, its width against its gap. *Kill:* the width is small against the gap at g = κ for G of order κ.

### C7. A time per flip (Argument)

The note says the flip graph supplies no time per flip. v18 supplies one, in one regime. S1 showed events must run on rates. S7 showed that under strong reduction a state over histories becomes a classical chain with rate 4g²/E_Δ for each rewrite. For one flip of the strip, E_Δ = 0.564 G, so the rate is 7.09 g²/G (**computed here** from M_0). This gives each of the 19 shortest histories a duration and a weight. It does not give a phase: that regime is exactly the one in which the amplitudes have been reduced away, and S7 found it has no arrow.

*Test:* the six-flip example of `Flip_Paths.py` with Rule D: the distribution of times and of paths, against the count 19.

### C8. The mass is on the convention-dependent side (Argument)

S2 separated what every identification of two branches agrees on (a function of the squared field difference) from what depends on the identification (their relative energy). The note has the same split. The invariant on the sphere is λ = 5t² + 5s² + b². The ratio s/t changes when antipodal probes are mixed, and the planar mass Δ = √3|t − 2s| depends on that ratio. The note is explicit that fixing the local probes is physical input.

Two numbers from its formulas at the sphere's ratio (**computed here**; the note warns that carrying the ratio to the plane is a separate extrapolation): the Compton length ħv/Δ is 46 lattice spacings, and a rotation of the probes by 0.60° reaches the massless point s/t = 1/2. A light particle is what a lattice probe needs (S1, S8 and S11 all required momenta small against the lattice). It also means the mass is small against the freedom in the convention.

*Test:* a local prescription for the probes, and the mass as a function of the mixing angle.

### C9. The scaling test and the two sequences v18 has (Hypothesis)

The note's decisive test is on a family of finer geometries: a·t_a and t_a − 2s_a must converge. v18 has two families. S13's smearing length ℓ changes every coupling made from the kernel while the lattice stays fixed. The inflation ladder of S3 changes the size of the tile at fixed shape. Neither is a refinement of the mesh in the note's sense, but both are sequences on which a hop and a detuning can be followed without refitting, which is the property the note asks for.

*Test:* the corner hoppings t and s on two inflation levels of one patch. *Kill:* a·t_a does not converge.

### C10. The cone mass gives a unit, and a tension (Hypothesis)

v18 put its charges in by hand: q = h for a pair, μ for a cone of the register (S12). The note's dictionary, deficit = 8πG₃m/c², gives the unit: a deficit of π/3 is the mass c²/24G₃. With S8's "masses source the clock" this ties the note's η to v18's G, since the rest energy of the excitation must be the mass that sources: √3|η| = c★⁴/24G₃.

The tension: in 2+1 Einstein gravity a mass makes a cone and the space outside is flat. There is no clock gradient and no force. S8's sourced clock on a planar graph has a logarithmic potential and attraction, and S5 already noted that it has no far region where N = 1. These are two different gravities for the plane. Penrose's measure, the squared difference of free-fall accelerations, is zero outside two cones.

*Test:* define the mismatch of two cone geometries directly (for instance the length of the cut along which two flat metrics with the cone at different places cannot be matched, which grows linearly with the separation) and compare with S8's logarithm. *What it decides:* whether E_Δ on the register should be S12's or something that grows faster.

### C11. The identity of the excitation (Argument)

The note asks that a curvature or matter observable keep spectral weight on the proposed branch. S0 did the corresponding thing for the register: it listed which gauge-invariant operators distinguish a superposition of tilings from a mixture (the pair moves), and S12 gave their decay. The same audit applies to the twelve hole modes: which gauge-invariant observable creates the mode from the ground state, and with what weight.

## 3a. What has been run since (27 Dec 2026)

- **C1, C3: confirmed** (`t18_planar.py`, S14). The planar particle at rest falls at −v²N∇N for gaps from 1.04 to 0.045. New: the two valleys fall differently at first order in the speed, by 6.0 λ u with λ = √3(t² + 4ts)·gap/v³. The note's cubic term is therefore also a test of universal free fall.
- **C4: confirmed, with a correction** (`t18_strip.py`, S15). The massless point moves to κ − 0.080 G, not κ − 0.061 G: the second coupling counts twice.
- **C5: confirmed.** Without the rule the point is sharp; with Rule D the steady state is maximally mixed for all g and κ, so nothing sharp remains.
- **C6: the kill test fails, and more strongly than guessed.** The width is not small against the gap at g = κ, and the vacuum itself loses its polarisation at 0.282 G whatever the gap.

- **`Monotile_Check.py` rerun** (27 Dec 2026): passes as written. Its strip check confirms the flip charges used in S15.
- **C2: holds exactly for a uniform clock** (`t18_corner.py`, S16), with no assumption: t and s are projections of one operator, so both scale with it. The massless clock rate guessed in C2 (c = 0.974 if s ∝ c², t ∝ c) does not arise this way. What replaces it: under a clock that differs by kind of edge, the gap has exponents from −1.94 to +1.82 across five classes of edge, while s/t itself barely moves.
- **C8: revised.** s/t does not depend on how the corners inside a hole are weighted. It depends on mixing a hole with its neighbours, which turns s into the antipodal term b. The note's probes have b/s = −1.4e-4, so "no antipodal term" fixes the convention. Reaching s/t = 1/2 takes a mixing of 6.49° and b/s = −0.516.

- **C6, continued** (`t18_friction.py`, S17). With friction in the rule (Rule F, one more constant τ) the vacuum is heated only to kT = ħ/4τ, and the strip mode at g = κ has frequency over width 15.9 (G = κ/2) and 70.7 (G = κ/10) on a ring of 6, against 1.4 and 5.9 under Rule D. The mode is a particle again.

## 4. What to do, in order

1. *(done, S15)* **C4 and C6 together (M).** A module `t18_strip.py`: Lockwood's strip with v18's kernel and Rule D. Outputs: the couplings, the gap, the width of a flip's spectral function, and the massless point with the rule on. This needs only what is in the note's page 2 and v18's modules.
2. *(done, S14)* **C3 (M).** The fall of the planar Majorana particle in a clock gradient, at rest and in both valleys. Needs the planar Bloch Hamiltonian of the note's page 4, which is fully specified there.
3. **C7 (S).** Times and weights of the shortest flip histories under the rule. Needs `Flip_Paths.py` or its six-flip example.
4. *(C2 done in part, S16; C9 open)* **C2 and C9 (L).** How t and s depend on the clock and on the inflation level. Needs the corner model of the moving-curvature paper and `corners.json`.
5. **C10 (L).** A mismatch measure for two cone geometries.

## 5. What this changes in v18 and in the paper

- The probe of `quantgrav_reduction.tex` (a two-band chain with M put in) should be presented as a stand-in, with Lockwood's planar model as the intended matter once item 2 is done.
- Result 5 of the paper (the threshold E_Δ = 4Γ) should say that it is a mean-field critical point, and cite the strip's exact one.
- The open question "what sets ℓ" gains a companion: what sets η. The note's answer is that the geometry must, and that the sphere's fixed ratio does not.

## 6. Caveats

- The note's strip and planar results each rest on a dynamical hypothesis that the note states (a chosen local energy; a chosen planar continuation). This document adds its own: that v18's kernel and rule apply to those models.
- Everything marked Argument or Hypothesis above is unchecked. The numbers computed here use the unsmeared triangular-lattice kernel (and ℓ = 1, 2 where stated), not the tile graph.
- The note's arithmetic and certificates were not rerun.
