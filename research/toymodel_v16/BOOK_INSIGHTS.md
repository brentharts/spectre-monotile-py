# Insights from the book that might carry over, and terms that act on the potential

https://doi.org/10.5281/zenodo.25615565

**Status: suggestions, not results.** Nothing here has been run. Written on 24 December 2026, after README S36 and `PLAN_3PLUS1_GRAVITY.md` v5, while the simple edition of *The Hidden State Has No Address* was being drafted. Labels as in the plan; almost everything below is **Argument** or **Hypothesis**, and each item says which. The arithmetic in Section 2 is mine and unchecked by any run.

## 1. The problem, in one formula

S34 to S36 reduce Phase 2b to one number. With the effective transfer matrix between neighbouring slices written as

    −ln ⟨n|M|m⟩ = (n − m)² / (Γ (n + m)) + μ ((n + m)/2)^{1/3} − λ (n + m)/2,

the thin histories have the kinetic term (Γ = 15.3 at k2s = 1, k2t = 0.5, δ = −1.5) and slices of CDT's kind (S36), and they lack a clear μ. The plan's option (ii) is to add a term to the action that acts on μ directly. **This changes the model**, and every item in Section 4 says how.

## 2. How large a term is needed (Argument)

Take the continuum form of the formula above, L = ṅ²/(2Γn) + μ n^{1/3} − λ n, at fixed total slice volume N3 = Σ_t N_t. Its solution is n(t) = A cos³(ωt) with

    ω = (2Γμ/9)^{3/8} (3 N3/4)^{−1/4},     A = 3 ω N3 / 4,     λ = 9 ω² / (2Γ),

so the support of the blob is π/ω slices, growing as N3^{1/4}, and it shrinks only as μ^{−3/8}. With Γ = 15.3 and N3 = 0.82 N4 (the move fraction of S35 is 0.18):

| μ | support at N4 = 2000 | at 8000 | at 32000 | peak slice at 8000 |
|---|---|---|---|---|
| 0.25 | 19.8 | 28.0 | 39.5 | 550 |
| 0.5 | 15.2 | 21.6 | 30.5 | 720 |
| 1 | 11.8 | 16.6 | 23.5 | 930 |
| 2 | 9.1 | 12.8 | 18.1 | 1200 |
| 4 | 7.0 | 9.9 | 14.0 | 1560 |

Two things follow.

* **A term of order one is enough.** μ between 0.5 and 2 gives blobs of 13 to 22 slices at N4 = 8000, which fit on T = 40 with a stalk.
* **The weak term S34 measured is already of that order, if it is N^{1/3}.** With T = 2, P ∝ M², so −ln Z₂ contains 2μ(0.41 N4)^{1/3} = 1.49 μ N4^{1/3}. S34's c = −0.55 ± 0.16 is +1.65 N4^{1/3}, that is **μ ≈ 1.1 ± 0.3**, and the table then gives a support of about 16 slices and a peak slice near 930 at N4 = 8000. S31's core at δ = −1.5 had 13.5 to 16.5 occupied slices and a largest share of 0.14 (about 1100 cubes). The match may be a coincidence: that core did not grow as N4^{1/4}, S33 found it to be the unfavoured state on 80 slices, and S34 could not separate N^{1/3} from ln N. But it suggests the open question is less "is μ large enough" than "is it N^{1/3}, and does the two-slice kernel compose into a chain". S34's failed cross-check (Var(N_{t+1} − N_t)/s is 8 to 22 inside chains, not Γ/2) points the same way.

So before anything is added, one cheap test is worth having:

* **Composition test (no change to the model).** Run T = 3 and T = 4 at the S34 couplings and compare P(n₁, …, n_T) with the product of two-slice kernels fitted at T = 2. If it composes, the minisuperspace reading holds and the table above is a prediction. If it does not, the effective action has terms beyond nearest slices, and a term added per slice will not act the way Section 4 assumes.

The action differences involved are of order 100 at N4 = 8000 (blob: kinetic 37, potential 111; a stalk slice of 8 cubes costs 2μ), the same order as the k4c difference that decided between core and chain in S33. Mean-field estimates are therefore marginal at these sizes, which is a reason for the positive control of 4A.

## 3. Insights from the book (Hypothesis unless marked)

1. **The kinetic term is a relative entropy (Argument).** The book's Nariai chapter ends on "the only entropy is relational, a divergence between two states, and gravity responds to it." For counts with variance proportional to the mean, the divergence between neighbouring values is (n − m)²/(2 · mean) to leading order, the χ² form, and the Fisher metric on n is dn²/n. S34's kinetic term is exactly that, with Γ the variance scale, and its "harmonic oscillator in √n" is geodesic motion in the Fisher metric. So the potential-free model is the pure-divergence model, and the chains are its straight lines. The missing μ is whatever is *not* a divergence between neighbours: a property of one slice.
2. **What a region has to show is its boundary.** The book arrives at a boundary with a count on it from four directions (the blanket bound, the Gauss law of the 2D register, the horizon, the cell). A one-slice term that scales as N^{1/3} is a count on a set of dimension one inside the slice. In a cube complex the natural such set is the hinge lines: edges of degree other than 4 (Section 4B).
3. **A law can be a condition on the whole history.** The book's constraints chapter and the closure are all-at-once conditions with no local rule. Here that suggests measuring, or imposing, a condition on the whole profile instead of adding a local term (Section 4C).
4. **The sign is an input.** The Nariai chapter found that which way the area moves is a boundary condition. In S35 the sign of c follows the phase (positive in the blob phase, negative towards the spread phase), crossing zero between δ = −0.5 and −1.5. A two-slice run with open time (fixed end slices) instead of the T = 2 circle would show whether that sign depends on the time boundary.
5. **Order plus number.** S16 made a step a partial order, and S21 found that deep steps hide time. In causal set theory the proper time between two events is the length of the longest chain. The height of a deep step's partial order is that hidden time, and its levels are antichains, that is, sets of pairwise independent moves: thin layers. This is S25 seen from the other side and needs nothing new; it is a reason to report the height of steps wherever deep histories are still used.
6. **Where the count is not kept (the book's own postulate, tagged a guess there).** Big Bangless ties expansion to decisions: da/dt = k dS/dt. On the register the bubble moves are bijections or projectors (plan, Section 1). A term that ties N_{t+1} − N_t to the number of projecting moves in step t would be that postulate on the lattice. It acts on the kinetic term, not on μ, so it is listed here and not in Section 4.

## 4. Terms that act on the potential directly

Each is tested first in the two-slice system of S34 and S35 (`t16_tm2.py scan`): the fitted c in k4c = λ + c N4^{−2/3} should become clearly negative and scale with the new coupling, with Γ unchanged. Only then chains.

### 4A. The minisuperspace term, put in by hand (Definition)

- **Term.** S → S + μ₀ Σ_t N_t^{1/3}.
- **What it changes.** The action stops being a sum of local terms: it depends on each slice's total volume, as the volume-fixing term eps (N4 − N̄4)² already depends on the total. It derives nothing. It is the same step S6 took when the Regge term was "put in by hand."
- **Why do it.** It is the **positive control** that Phase 2 of the plan asked for and the 3+1 track never had: does this engine, with these updates and diagnostics, produce a cos³ blob of extent N4^{1/4} when the effective action is known to have one? If it does, the table in Section 2 is checked and the remaining problem is where μ comes from. If it does not, the obstacle is in the kinetic sector, the updates or the sizes, and no term will help.
- **Engine.** One line: `slice_action` gains `+ MU * cbrt((double) s->n)` under a new `CAUSAL_MU` (default 0, output byte-identical without it). Every update I read takes dS from `slice_action` before and after; the relocation and slide updates need checking for the same.
- **Pass.** At μ₀ = 0.5, 1, 2 and N4 = 2000, 8000 on T = 40 and 80, two starts: occupied slices following the table within 20 percent, exponent of the extent 0.25 ± 0.08, cos³ preferred over cos² and cos⁴.
- **Kill.** Chains persist at μ₀ = 2, or the profile freezes (then report mean |dS| of shifts, plan Section 3).

### 4B. A curvature-squared term on the hinges of a slice (Hypothesis)

- **Term.** S → S + g Σ_t Σ_{edges e of slice t} (deg e − 4)², the cubical R² term. Local.
- **Why it could give N^{1/3}.** For a closed slice, Σ_e (4 − deg e) = 4 (V_t − N_t), which the action already carries linearly through k2t. The square is new. Edges of degree other than 4 form lines that cannot end inside the slice, and a three-sphere cannot be flat, so the hinge lines have a length of at least the order of the diameter. On the round reference of S36 (the boundary of an L⁴ block, N = 8L³) they are the 32 box edges of degree 3: Σ (deg − 4)² = 32 L = **16 N^{1/3}**, and V − N = 4 N^{1/3}. A branched slice has a number of hinges proportional to N. So at large g the cheapest slices are the smooth ones and their cost is a potential with μ of order 16 g; at small g the term only shifts λ. Somewhere between, c should turn negative and grow.
- **What it changes.** A higher-curvature term outside the Regge action of S12 to S14, with one new constant. The register may fix it: S3 lists which hinge degrees decorated chairs cover, and S6 found that summing the directors induces a hinge term of Regge sign, about 0.025 per radian per layer. Whether the directors also induce a term even in the deficit is a count that can be done before any Monte Carlo.
- **Risks.** Large g may freeze the slices as k2s ≥ 2 did (S35). Higher-curvature terms did not cure Euclidean dynamical triangulations; the difference here is that the term is asked only to move c, in a causal ensemble that already has the kinetic term.
- **Engine.** Needs the edge degrees of a slice and their change under each bubble move. Check whether the strict manifold conditions already hold them.
- **Pass.** In the two-slice scan at g = 0.02 to 0.3: c < −1 growing with g, moves fraction above 0.1, Γ within a factor two. Then S36's measurement on the slices (d_H, d_s closer to the round sphere) and the scaling test of S31.
- **Kill.** c stays within ±1 until the slices freeze.

### 4C. Measure the potential for the width (no change to the model), or constrain it (Definition)

- **Term.** A bias on the second moment of the profile, W = Σ_t N_t d(t, t_cm)² / N3 on the time circle: either a Wang–Landau bias B(W), removed by reweighting, or a fixed term κ (W − W̄)².
- **Why.** With the bias removed this adds nothing to the model: it returns the free energy F(W) at fixed N4, which is the object the de Sitter question is about. A minimum at W ∝ N4^{1/2} is a four-sphere; a slope towards large W at every size is the chain, and the size of the slope says how much μ is missing, in units that can be compared with 4A. Kept as a term, it is an all-at-once condition on the history (Section 3, item 3) and changes the model as 4A does.
- **Engine.** `CAUSAL_WL` already learns a bias on one variable; W needs the centre of mass on a circle, which can be taken from the largest slice.
- **Pass.** F(W) from two starts agreeing at N4 = 2000 and 4000.

### 4D. Not recommended as written

- **A shape term N_t / r_t²**, with r_t the mean distance of S36. It equals N^{1/3} on a round slice, but it needs a search of the whole slice at every update, and at fixed volume it rewards branched slices (larger r).
- **A linear term in V_t − N_t.** It is already in the action (k2t), and nothing bounds it below on a three-sphere, so it cannot have its minimum at the round slice.
- **The matter free energy.** The register's count, 3^{cubes}, is linear in N and shifts λ only. A sub-leading term from the face law would need long-range order of the directors, and nothing known makes it N^{1/3}. Phase 6 should still be run for its own sake.

## 5. Suggested order

1. Composition test at T = 3, 4 (Section 2). Hours.
2. 4A as the positive control. One line of engine, then the S31 runs with μ₀ = 1.
3. 4C if 4A passes, to put a number on the missing μ at the S33 couplings.
4. 4B, two-slice scan in g first.

If 4A fails, stop: the problem is not the potential.

## 6. References for this note

- J. Ambjørn, J. Gizbert-Studnicki, A. Görlich, J. Jurkiewicz, arXiv:1205.3791 and 1403.5940: the effective transfer matrix (as in README S34).
- L. Bombelli, J. Lee, D. Meyer, R. Sorkin, *Space-time as a causal set*, Phys. Rev. Lett. 59, 521 (1987): order and number.
- B. Hartshorn, *The Hidden State Has No Address, Only the Words We Left* (micro and simple editions, December 2026): the chapters on the event horizon of the self, laws as constraints, gravity from a divergence, and counting on tilings. https://doi.org/10.5281/zenodo.25615565
