# Plan: 3+1-dimensional quantum gravity on the Chair44 register

This plan continues Section 3 of `PLAN_2PLUS1_GRAVITY.md` (its Phases 8 to 12) as a track of its own. The 2+1 plan keeps the 2+1 phases and the record of how the 3+1 track got here; this one starts from the state reached in `research/toymodel_v16/README.md` S3 to S20 and lays out what comes next. The goal is unchanged: **a sum over 3+1-dimensional histories, built on the register of the three-dimensional einstein Chair44, with a phase that behaves like four-dimensional de Sitter space, the matter of the register coupled to it, and a Newtonian limit.** Labels as in the paper: **Exact**, **Numeric**, **Negative**, **Definition**, **Argument**, **Hypothesis**.

## 1. Where the track stands

| Ingredient | Result | Where | Label |
|---|---|---|---|
| A substrate in 3D | Chair44 is a strongly aperiodic monotile in R^3 (Tsiokos; matching rules by Flicker); the decorated chair carries the rules face by face | `chair44_core.py`; 2+1 plan, Section 3 | Exact (external) |
| Curvature on hinges | Hinges of degree 3, 5, 6, 7, 8 are covered by decorated chairs; open columns only at degree 4, 8, 12 | README S3 | Numeric |
| A register on every closed 3-manifold | Any closed oriented cube complex K, cut into 4x4x4 cells with the corner cells open, has at least 3^(cubes of K) tilings: one director (a trit) per cube. Exactly 3^(cubes) on 14 complexes (edge degrees 2, 3, 4, 6, 8; spheres, covers, tori), one SAT question each | README S8, S9 | Exact (construction), Numeric (equality); conjecture: always |
| Matter law | A face between two cubes costs 1 when their directors are equal and lie in the face: an anisotropic three-state Potts coupling, local on curved space, no term on the hinges | README S5, S6 | Exact |
| Gravity from matter | Summing the directors gives a hinge free energy of Regge sign and form, but small (about 0.025 per radian per layer) and position-dependent; the Regge term is therefore put in by hand | README S6 | Numeric |
| Moves that change curvature | Funar's bubble moves on cube complexes (ergodic within a cobordism class, Adiprasito–Liu); on the register they are local bijections or projectors | README S7, S10 | Exact |
| Euclidean 3D ensemble | Spectral dimension 1.4 to 1.8 at every coupling and volume: low-dimensional, as in Euclidean dynamical triangulations | README S11 | Numeric, Negative |
| Causal histories | T cubulated 3-spheres joined by prism layers; every bubble move between two slices is one 4-cube. The 4D Regge action of unit cubes splits exactly into slice terms and a fixed cost per move; separate couplings k2s, k2t for spacelike and timelike squares | README S12 to S14 | Exact (action), Definition |
| The right measure | A step is a partial order of commuting moves, and a history is counted once, not once per ordering | README S16 | Exact; S12 to S15 ensembles carry the old bias |
| Engine | `causal.c`: checked at every measurement (each step reaches the next slice, slices closed and regular, strict conditions, flags); detailed balance tested by agreeing update mixes; validated against the Python engine | README S15 to S20 | Numeric |
| Phase structure | Uncorrelated slices (like CDT's phase A), one condensed slice (like B), near-products, frozen spikes; with the prism coupling δ the dynamics equilibrate, starts from A and B converge to the condensate, and a first-order transition separates a moving condensate from a flat, nearly static history (δ ≈ −6.7 at k2s = 1, k2t = 0.5) | README S16 to S20 | Numeric |
| The construction itself | One dimension down (Phase 2) the deep construction is not 2D CDT: steps can be arbitrarily deep, so the history between two slices hides time. Thin layers (one time unit per cell) with a two-layer re-tiling update do have the 2D CDT continuum limit, exactly by transfer matrix | README S21, S25 | Negative (deep), Exact (thin, 1+1) |
| De Sitter phase | **Not found in deep histories** (spectral dimension never above about 3, never rising with scale; no extended blob; S15 to S20). **In thin histories:** a spectral dimension rising with scale (1.4 → 2.0 → 2.8–3.1), independent of the start. The slice profile is frozen at δ = 0, k2t = 0.5 (two starts disagree) and bistable at k2t = 1; at δ = −3, k2t = 0.5 long runs from two starts agree on a flat profile with weakly correlated slices, also at T = 40. **A blob phase for −1.5 ≤ δ ≤ −0.5:** flat starts form, by themselves, a blob of strongly correlated slices (+0.6 to +0.8) with a stalk of minimal slices when T exceeds the blob (N4 = 1000 to 4000, T = 20, 40); boundary to the spread phase near δ = −2 with hysteresis. **No de Sitter phase in this action as far as scanned** (two-slice potential weak at eleven couplings, S34, S35). **The blob's scaling is not that of a four-sphere at any of five couplings** (k2t = 0.5, δ = −0.5 to −1.5; k2t = 1, δ = −0.5): the volume is an elongated chain of slices of 90 to 170 cubes whose extent grows as N4^{0.56 to 0.82} (S32, S33; the fixed-duration core of S31 was the unfavoured of two states). Untested: k2s ≠ 1, k2t > 1 | README S15 to S20, S26 to S33 | Negative (deep); Numeric, open (thin) |

## 2. What "working" means in 3+1

1. **A de Sitter phase.** (In the continuum and in string theory the same target is pursued by other routes; for example De Luca, Silverstein and Torroba construct an explicit metastable de Sitter vacuum of M-theory, arXiv:2612.30255. That is context for the target, not a method used here.) A region of couplings where the slice volumes form one extended blob: a profile close to `cos^3` of time (the Euclidean de Sitter solution), a time extent that grows like `N4^(1/4)` (Hausdorff dimension 4), and a spectral dimension near 4 at large scales falling toward 2 at short ones, as in CDT (Ambjørn, Jurkiewicz, Loll 2005).
2. **A continuum limit.** A second-order transition bounding that phase, as CDT's B–C transition (Ambjørn, Jordan, Jurkiewicz, Loll 2011; first order for A–C, second order for B–C, arXiv:1205.1229).
3. **Matter.** The directors as matter on the history, with a measurable back-reaction on the geometry.
4. **A Newtonian limit.** Two heavy defects in the blob whose correlation follows the Newtonian potential.
5. **Few constants.** Today the action has k2s, k2t, δ, k4 (volume) and the director coupling; the aim is to derive δ and the ratio k2t/k2s from one geometric input (Phase 3) rather than tune them.

## 3. Lessons that bind every later build

These come from S12 to S20 and apply to any new update, coupling or observable.

* **Count histories, not orderings.** An update must act on histories modulo commutation of moves with disjoint vertex sets (S16). The ordering bias of S12 to S15 was large enough to change the phases.
* **Test balance by agreement, not by inspection.** Two or three update mixes at the same fixed k4 must give the same N4, move count, largest-slice share and fraction of equal neighbours, on a history small enough to mix (T = 4 to 6). This caught a real bug in S19.
* **Never read a profile from one run.** Frozen copies of slices made flat histories look peaked (S15); a 10x longer run turned a correlated profile into a product (S16). Always record the fraction of equal neighbouring slices, whether the largest slice moves, and the result from two starting phases (hysteresis, S17).
* **Elementary updates must cost order one.** If a single shift costs tens in action, the profile freezes whatever the update set (S16 to S19). Report the mean |dS| of shifts at the Metropolis step; the prism coupling δ is the knob that brings it down (S20).
* **Equilibrium first, physics second.** Below δ ≈ −4 at the couplings tried, starts from phases A and B converge; above it they do not. Any phase claimed must pass the two-start test.

## 4. Phases

Numbering restarts here. Phases 1 to 2 decide whether the construction can have a de Sitter phase at all; 3 and 4 change the model if it cannot; 5 to 8 are what a found phase must then show.

### Phase 1. The coupling space with the prism coupling

- **Construction.** Scans of (k2t, δ) at k2s = 1, and of k2s at fixed (k2t, δ), at T = 10 to 20 and N4 = 2000 to 8000, all updates (po = 5) with δ. At each point: two starts (from the condensate and from the flat side), the mobility of the largest slice, the centred profile, the correlation of neighbouring volumes, equal neighbours, the spectral dimension, and the histogram of the largest-slice share (two peaks at a first-order transition, one at a second-order one).
- **Fisher information on the couplings** (after J. Lockwood's notes; see Section 7 of this plan). The Fisher matrix of the ensemble in its couplings (k2s, k2t, δ, k4) is the covariance matrix of their conjugates (the sums the action multiplies: Σ_t (V_t + 2 N_t), Σ_t N_t, Σ_moves s_m, N4), which the engine can record per measurement. Its peaks locate transition lines without choosing an order parameter in advance. The order of a transition is read from the connected fourth cumulant of the same quantities, normalized by the square of the Fisher information (Lockwood's split of a fourth moment into a Wick part built from the Fisher matrix and a connected cumulant): strongly negative where two phases coexist (first order), small with a size-independent limit at a continuous transition.
- **Status of the diagnostic (README S23):** built and validated. On the 2D Potts benchmark it separates the continuous q = 2 transition (Fisher information growing slowly, g4 → 0) from the first-order q = 10 one (Fisher growing like the volume, g4 ≈ −1.3). On the histories it shows the condensate-to-flat δ transition to be first order: tunnelling with g4 = −1.43 at N4 = 500, coexisting phases without tunnelling at N4 = 1000, a jump in the slice fraction that does not shrink. That line therefore gives no continuum limit.
- **Deliverable.** A phase diagram with the order of every transition line, at two volumes.
- **Pass.** A region whose histories agree from both starts and have one extended blob: more than one slice above the mean, correlated neighbours, few equal neighbours, the largest slice moving. Then Phase 5.
- **Kill.** Only condensate, flat or uncorrelated phases, with first-order boundaries everywhere at both volumes. Then Phases 3 and 4 change the model before any further scan.
- **First target.** The neighbourhood of the condensate-to-flat transition at k2t = 0, 0.25, 1 (S20 located it only at k2t = 0.5).
- **Status (README S21): paused.** Two points done (k2t = 0: condensates at δ = −5 and −6). The scan uses deep steps, which Phase 2 rules out; it resumes on thin layers (Phase 2b).

### Phase 2. Check the method on a case with a known answer

Every diagnostic in S15 to S20 was developed on this model alone. Nothing yet shows that this machinery would find a de Sitter phase where one exists.

- **Construction.** The same construction one dimension down: slices are cycles of edges (1D cube complexes), moves are the 1D bubble moves (split an edge, merge two), histories are 2D square complexes foliated in time, counted as partial orders, run by the same engine design with the same tests. Its triangulated counterpart, 2D causal dynamical triangulations, is solved exactly on the lattice; its continuum limit is 2D gravity quantised in proper-time gauge (Ambjørn, Loll 1998).
- **Pass.** The 1+1 cubical histories reproduce the exact results: the distribution of slice lengths and the Hausdorff dimension 2. Then the construction and the diagnostics are trusted.
- **Kill.** A different universality class: then the cube-complex version of causal histories is not CDT in disguise, and the reason (the square cells, the bubble moves, the partial-order measure) has to be found before the 3+1 results mean anything.
- **Cost.** Small: a few hundred lines of C, hours of Monte Carlo.
- **Status (README S21): kill criterion met, reason found.** `causal2.c` (checked) gives, on histories of T = 200: at δ = 0 slices pinned at the minimum with 96 to 99 percent of the area in moves; at δ = −1 and −2, ⟨L²⟩/⟨L⟩² = 1.21 to 1.37 (2D CDT: 1.5) and a correlation length along time that grows much more slowly than ⟨L⟩ (ξ/⟨L⟩ from 0.22 to 0.085, and from 1.11 to 0.24, as ⟨L⟩ goes from 10 to 40). The reason: nothing limits the depth of a step, so the history between two slices hides time. Every 3+1 history of S12 to S20 has deep steps.

### Phase 2b. Thin layers and their moves

- **Construction.** Steps in which every move is independent of every other (a set of moves acting directly on the slice before it), so every cell spans one time unit, as in CDT. The present updates freeze such histories (S21), so the layers need moves of their own: updates that rewrite the cells of one layer, or two neighbouring layers, keeping every cell one time unit thick, together with a proof (or a numerical check) that they connect all thin histories with given slices at the two ends of a stretch. Build in 1+1 first.
- **Pass.** In 1+1: the whole slice-length distribution of 2D CDT, L exp(−cL), which fixes every cumulant (⟨L²⟩/⟨L⟩² = 3/2, skewness √2, connected fourth cumulant κ4/κ2² = 3; the Wick/connected split after J. Lockwood's notes; see Section 7 of this plan), and ξ ∝ ⟨L⟩ on long histories, with the balance and consistency tests of the deep engine. Then the same layering in 3+1, where Phases 1, 3 to 5 restart.
- **Kill.** No local move set connects thin histories: then cube complexes cannot be layered as CDT's simplices are, and the 3+1 track needs simplicial layers (a subdivision of the cubes) to carry the register.
- **Status (README S25): passed in 1+1.** A thin layer in 1+1 is a cyclic word of blocks (P, B1, B2, B3); the update re-tiles a window of two neighbouring layers by exact enumeration and heat bath (detailed balance exact, nothing freezes; checked; window sizes 3 and 4 agree). Its exact transfer matrix (symmetric form, by time reversal of layers) gives, toward k4_c ≈ 0.6226, ⟨L²⟩/⟨L⟩² → 1.5, skewness → √2, κ4/κ2² → 3 with deficits falling like 1/⟨L⟩ (1.461, 1.392, 2.91 at ⟨L⟩ = 82), and ξ/⟨L⟩ levelling off near 1.1: the continuum limit of 2D CDT. The Monte Carlo agrees with the matrix where it equilibrates. Next: the same layering in 3+1, where enumerating the re-tilings of a window of two layers is the hard part.
- **Status in 3+1 (README S26): begun.** Thin mode in `causal.c` (`CAUSAL_THIN=1`): every step holds pairwise independent moves only. With the existing updates (not the window re-tiling, which is not built in 3D) thin 3+1 histories do not freeze; they pass the checked runs and the balance test. At small δ and k2t they are neither condensed nor frozen: an extended, correlated profile and a spectral dimension that rises with scale. The δ transition, first order in deep histories (S23), is a smooth crossover at N4 = 2000 in thin ones. Open: ergodicity of the old updates on thin histories, finite-size scaling of the profile (width ∝ N4^{1/4}) and of d_s, and a size sequence through the δ crossover. If the updates turn out not to connect thin histories, build the two-layer window catalogue (with prism cells c × I).
- **Two-start test (README S27).** The profile found in S26 at δ = 0, k2t = 0.5 is a memory of the start (a flat start stays flat; memory 0.8–0.98 over a run), and at k2t = 1 two starts settle into a concentrated and a spread state. At δ = −3, k2t = 0.5 two starts agree (one broad bump, no stalk), though still slowly moving. The spectral dimension is the same from both starts. So the existing updates do not equilibrate the thin profile at N4 = 8000: the window re-tiling (or a thin-step move carrying volume between neighbouring slices) is needed after all, and until it exists every point is run from two starts.
- **The window, searched (README S28).** An exhaustive search of two-layer windows (one move against one or two dependent moves, 209 windows) finds no re-tiling by different 4-cubes; the only new freedom is the order of layers of two dependent 4-cubes (a re-layering), now an update of the engine (po = 7; checked and balanced). It applies to 0.1–0.2 % of moves, so it does not speed up the profile: the pace is set by the action cost of shifting unpaired moves, not by a missing move. Long two-start runs at δ = −3, k2t = 0.5 (N4 = 2000, 4000; T = 20, 40) give the equilibrium there: a flat profile with weakly correlated slices (like CDT's phase A), d_s rising to about 3, no blob. Open: the interval between δ = 0 (frozen) and δ = −3 (flat), which needs a sampling method (exchange of volume between distant slices at fixed total, or tempering in δ), not a new local move.
- **Between δ = 0 and −3 (README S29).** At δ = −2 (T = 20, N4 = 2000) the grown start settles into a blob of about ten slices with a stalk of small slices, neighbour correlation +0.76, the blob drifting round the time circle: the first de Sitter-like profile of the project. The flat start stays spread at the same couplings: two long-lived states. Tempering in δ is built (`t16_thin3_pt.py`; 15 rungs from −1.5 to −5, swap acceptance 0.1 to 0.5, 6 round trips): every rung settles into the spread state and the blob does not re-form, so at this size the blob is long-lived but not shown stable. Next: ladder up to δ = 0, longer runs, histogram of f1 per rung (two peaks and their weights), then N4 = 4000.
- **The blob phase (README S30).** Single runs from a flat start form the blob by themselves at δ = −0.5, −1 and −1.5 (N4 = 1000, 2000, 4000); at T = 40 the rest of the time circle is a stalk of slices at exactly the minimal size (8 cubes). At N4 = 4000, T = 40, δ = −1.5: one blob of 22 slices with 98 % of the volume above the stalk, neighbour correlation +0.81. k4c is the same at all sizes there (6.821 to 6.825). The boundary to the spread phase is near δ = −2, with hysteresis. The full tempering ladder (δ = 0 to −5) made one round trip and only followed the spread branch, so S29's reading from tempering is withdrawn. Not shown: the scaling of a four-dimensional de Sitter space (extent ∝ N4^{1/4}, cos³ profile); the blobs were still contracting at the end of the runs, and d_s at long scale is 2.6 to 2.7. Next: stationary blobs at T = 40 to 80, N4 = 2000 to 8000, two starts, then the scaling.
- **The scaling test (README S31): negative at δ = −1.5.** T = 40, N4 = 1000 to 8000. The number of slices the blob effectively occupies is 16.0 and 16.5 at N4 = 2000 (two starts, agreeing), 16 to 19 at 4000 (two starts, not yet agreeing), 13.5 at 8000 (one start, steady): no growth as N4^{1/4} (which would give 23 at 8000); the slices grow instead (largest share 0.10 → 0.14). At N4 = 1000 the volume fragments into about three lumps. The profile keeps long-lived lumps and no cos^p form is preferred (residuals 0.3 to 0.45 for all). d_s at long scale rises with volume, 1.6 → 2.7. So the blob here has fixed duration, not the scaling of a four-sphere. Next: the same test at other points of the blob phase (δ = −0.5, −1; k2t = 0.25, 1), where CDT's analogue would be the difference between its de Sitter and bifurcation phases.
- **Across the blob phase (README S32): negative at δ = −0.5 and −1 too.** N4 = 2000 and 8000, T = 40 and 80, flat starts. On 40 slices the N4 = 8000 blob fills the circle; on 80 slices the volume breaks into about four lumps occupying 36.5 and 37.4 slices against 15.3 and 13.0 at N4 = 2000: exponents 0.63 and 0.76 (a four-sphere has 0.25). So the blob phase has two regimes, a chain of lumps for δ ≥ −1 and a core of fixed duration at δ = −1.5, and neither scales as a four-dimensional de Sitter space. Next: the interval −1.5 < δ < −1 at three sizes, and the k2t direction.
- **The interval and the k2t direction (README S33): negative, and one correction.** On 80 slices at N4 = 8000: δ = −1.25: 42.7 occupied slices; δ = −1.5: 34.9, a chain of lumps, not the core of 13.5 slices seen on 40 slices in S31, whose k4c is lower by 0.014 ± 0.003 (the unfavoured state); k2t = 1, δ = −0.5: 51.8, filling the circle. Exponents of the extent from N4 = 2000 to 8000: 0.56 to 0.82 at every coupling (a four-sphere: 0.25). So there are not two regimes: the whole blob phase at k2s = 1, k2t = 0.5 and 1 is an elongated chain with slices of 90 to 170 cubes. k2t = 0 is frozen at the blob's edges. Next: k2s ≠ 1 and k2t > 1, and the dimension of the chain's slices.
- **Why the chains (README S34).** The effective transfer matrix between two slices, measured with T = 2 after Ambjørn et al. (arXiv:1205.3791): the kinetic term has the CDT form, Var(n − m) = (Γ/4)(n + m) with Γ = 15.3; the potential is nearly absent: k4c(N4) changes by 0.024 at most from N4 = 150 to 1800 (a term of CDT's sign at four standard errors, N^{1/3} not separable from ln N). Without the N^{1/3} potential the effective action is a harmonic oscillator in √n whose cheapest solution at fixed volume is the longest one, which is the elongated chain. Next: scan the couplings (k2s first, the coefficient of the slices' own curvature) with two slices for a clear N^{1/3} term in k4c(N4); run chains only where it is found.
- **The two-slice scan (README S35): negative.** Eleven couplings in k2s (0 to 3), k2t (0 to 2), δ (0 to −3): wherever the two-slice system equilibrates, k4c changes by 0.02 to 0.07 over a factor 16 in volume, |c| ≤ 1.6 in k4c = λ + c N4^{−2/3}, and the sign of c follows the phase the wrong way round: positive or zero in the blob phase, CDT's negative sign only towards and in the spread phase. The kinetic term is present everywhere there are moves (Γ = 4 to 17). k2s ≥ 2 freezes. The spread phase is flat also on 80 slices at N4 = 2000 (not a blob wider than the circle). So this action has no region with the potential a de Sitter phase needs. Next: the dimension of the slices in the chains (the N^{1/3} term is the curvature of a round three-sphere and needs slices that are three-dimensional at large scales), and what term or what volume could supply it.
- **The slices (README S36): they pass.** Single slices of 60 to 800 cubes have Hausdorff dimension 2.2 to 3.0 (a round cubulated three-sphere of the same sizes shows 2.65 to 2.9) and spectral dimension 1.33 at short walks rising to 1.8, in the blob phase and in the spread phase alike. CDT's slices in its de Sitter phase have d_h ≈ 3 and d_s = 1.56 ± 0.1 (hep-th/0505154), so fractal slices are not the obstacle. What separates thin histories from a de Sitter phase is the potential term alone. Next: its coefficient at higher precision where it has CDT's sign, or a term in the action that acts on it.

### Phase 3. Derive the action instead of tuning it

- **Construction.** Give timelike edges a length `alpha` against spacelike ones, as CDT does, and compute the Lorentzian Regge action of the two kinds of 4-cube: prisms over slice cubes (two spacelike facets, six timelike) and the tilted 4-cubes of moves (every facet spacelike: bottom or top). After the Wick rotation the action is a function of the bare Newton constant, the cosmological constant and `alpha`; read off k2s, k2t, δ and k4 from it.
- **Pass.** The couplings of the phases found in Phase 1 correspond to real values of `alpha`, so δ is the geometric counterpart of CDT's asymmetry parameter and not an extra constant.
- **Kill.** The relevant region needs a complex or negative `alpha`: then δ is an effective term outside the Regge framework, to be labelled as such.

### Phase 4. Moves inside a layer

- **Construction.** The 4D bubble moves that change no slice: one move replaced by nine, two by eight, three by seven, with the same bottom and top (S20: they exist for every move type and every bottom, with at least 51 orderings each). In the engine they need a 4D coordinate map of a move's vertices, to recognise nine moves as the rest of a 5-cube's boundary, and a measure that does not overcount: the nine moves do not commute, so their orderings are different histories with the same 4D complex. Either the update sums over orderings, or the state is redefined as the 4D complex.
- **Pass.** Balanced (update mixes agree), and the phase diagram of Phase 1 either unchanged (the layer geometry was already ergodic) or changed with the new region identified.
- **Kill.** No consistent measure: the foliated-history count and the 4D-complex count cannot be reconciled without a nonlocal weight.

### Phase 5. The de Sitter test

Only after Phase 1 (or 3 and 4) gives a candidate region.

- **Construction.** Finite-size scaling at N4 = 2000 to 32000 and T = 20 to 80: the width of the blob against `N4^(1/4)`, the fit of the averaged profile to `cos^3`, the effective action of the slice volumes from their covariance (as in AJL 2005), and the spectral dimension against diffusion time at the largest volume.
- **Pass.** Hausdorff dimension 4 within errors, a `cos^3` profile, a spectral dimension that rises with scale toward 4 and falls to about 2 at short scales, and the order of the transition that bounds the phase.
- **Kill.** A dimension other than 4, or a profile that changes shape with volume (as S15's smooth profile did).

### Phase 6. Matter on the histories

- **Construction.** The director register on every slice: one trit per slice cube, the face energy of S6 per slice, carried along the prisms; a bubble move resets the directors on the cubes it creates (their states summed, so the register's counting enters the weight). Coupling β, scanned across the phase diagram.
- **Isotropy of the matter (after J. Lockwood's notes; see Section 7 of this plan).** A quartic coupling summed over a set of directions is rotation invariant only if the directions form a spherical 4-design (Lockwood's notes use this for the Leech lattice, whose shells are 11-designs, Venkov). The six face directions of a cube are a 3-design but not a 4-design, so the face law of S5, S6 leaves a quartic anisotropy at large scales unless the directors' fluctuations average it out. Test: the fourth-moment tensor of coarse-grained director correlations against its isotropic part, on flat Z^3 and on the histories.
- **Status of the isotropy test (README S24):** done on flat Z³. The law's quartic anisotropy is D = d/c2 ≈ −0.54 to −0.70, against −0.06 to −0.11 for a plain three-state Potts reference and −1/12 for the lattice Laplacian, unchanged as the correlation length grows from 2 to 6. As the design argument predicted, the face law leaves a quartic anisotropy about seven times the lattice's; it is suppressed at long wavelengths only like any quartic gradient term, so the matter becomes isotropic on scales several superchairs across. Still open: the same measurement on the histories, and whether the anisotropy is relevant at the antiferromagnet's critical point.
- **Pass.** The directors' ordering shifts the phase boundaries and the blob's shape in a measurable way: the matter back-reacts on the geometry. Compare with the Ising model on 2D dynamical triangulations, which moves the string susceptibility from −1/2 to −1/3 (2+1 plan, Phase 2).
- **Kill.** No effect at any β: the register is a spectator on these histories.

### Phase 7. A Newtonian limit

- **Construction.** Two heavy defects in the blob: fixed hinge deficits, or clusters of ordered directors with a large β. Measure their mean geodesic separation and the free energy as a function of it, and compare with the random-walk lead (`1/r` clock factor on Z^3, `QUANTUM_GRAVITY.md`, v3 Stage 6b).
- **Pass.** An attractive free energy that falls like `1/r` at separations of several lattice units. **Kill.** No attraction, or a range set by the lattice.

### Phase 8. Quantum amplitudes

- The registers of the slices as the boundary labels of a 4D state sum, and the Lorentzian amplitudes of Phase 3 before the Wick rotation. **Hypothesis** until Phase 5 passes.

## 5. Order and cost

| Phase | Depends on | Size of the computation | First target |
|---|---|---|---|
| 1 | — | Monte Carlo, about 10 minutes per point at T = 10, N4 = 2000 on two cores; days for a diagram at two volumes | the transition at k2t = 0, 0.25, 1 |
| 2 | — | a new small engine, hours | the slice-length distribution of 1+1 histories (done: S21, fails, reason found) |
| 2b | 2 | layer moves in 1+1 (done: S25, passes, exactly); thin mode in 3+1 (built: S26, runs, mobile); next a size sequence: about half an hour of CPU per point at T = 20, N4 = 8000 | blob phase mapped at k2s = 1 (S30 to S33): elongated chains; two-slice effective action (S34, S35): kinetic term present, N^{1/3} potential weak everywhere; slices fractal as in CDT (S36). Next: a decision between measuring the potential at ten times the statistics near δ = −1.5 to −3 (3 h of CPU per coupling) and adding a term to the action |
| 3 | — | analytic, with a check of the angles by computer | the action of one prism and one tilted 4-cube |
| 4 | 3 | engine work: the 5-cube map, the measure, balance tests | one move ↔ nine |
| 5 | 1 (or 3, 4) | Monte Carlo, days to weeks | width against `N4^(1/4)` |
| 6 | 1 | Monte Carlo, days | β at the candidate region |
| 7 | 5 | Monte Carlo | two defects |
| 8 | 5 | — | — |

Phases 1 and 2 first and in parallel: Phase 1 is the direct search, and Phase 2 is the only test so far of whether this machinery can find a known answer. Phase 3 is cheap and can run alongside; Phase 4 waits for it. **Revised after S21:** Phase 2 failed with a structural reason, so Phase 2b (thin layers) comes before everything else; Phase 1 and Phase 4 are redone on thin layers.

## 6. Code and tests

| File | What it does | Test |
|---|---|---|
| `research/toymodel_v16/causal.c` | The history engine: updates po = 0 (S15 lists), 1 to 4 (partial orders, hops, relocations), 5 and 6 (cluster slides); couplings k2s, k2t, k4, δ (`CAUSAL_DELTA`); starting couplings for hysteresis (`CAUSAL_K2T0`, `CAUSAL_DELTA0`); replica server (`CAUSAL_SERVE`), Wang–Landau bias (`CAUSAL_WL`) | `check = 1` verifies the whole history at every measurement |
| `research/toymodel_v16/t16_causal_c.py` | Build, checked runs, update-mix balance tests, comparison with Python, analysis of runs | `python3 t16_causal_c.py --tests-only` (about 20 minutes) |
| `research/toymodel_v16/t16_causal_pt.py` | Parallel tempering over replicas | `python3 t16_causal_pt.py --test` |
| `research/toymodel_v16/causal2.c`, `t16_causal2.py` | The 1+1 version of the construction (deep and thin steps), and its comparison with 2D CDT | `python3 t16_causal2.py --tests` |
| `research/toymodel_v16/thin2.c`, `t16_thin2.py`, `t16_transfer.py` | Thin 1+1 histories (window re-tiling of two layers) and their exact transfer matrix | `python3 t16_thin2.py --tests` |
| `research/toymodel_v16/t16_phase1.py` | Phase 1 scan points and their analysis | — |
| `research/toymodel_v16/t16_fisher.py`, `potts2d.c` | Fisher matrix and connected cumulants of the conjugates `causal` prints ("X" lines); the 2D Potts benchmark | `python3 t16_fisher.py --bench` |
| `research/toymodel_v16/director3d.c`, `t16_isotropy.py` | The register's directors on Z³ (and a Potts reference); quartic anisotropy D = d/c2 | checked against the exact lattice Gaussian (D = −1/12) |
| `research/toymodel_v16/t16_layer_moves.py` | Exhaustive search for 4D bubble moves that fit in a layer | `python3 t16_layer_moves.py 2` |
| `research/toymodel_v16/t16_thin3.py` | Thin 3+1 runs (`CAUSAL_THIN=1`): scan, profile (memory, two starts), tests of the re-layering update (po = 7) | `python3 t16_thin3.py tests` |
| `research/toymodel_v16/t16_window3.py` | Exhaustive search for the re-tilings of a two-layer window of a thin 3+1 history | `python3 t16_window3.py --tests` |
| `research/toymodel_v16/t16_thin3_pt.py` | Parallel tempering in δ for thin 3+1 histories | `python3 t16_thin3_pt.py --test` |
| `research/toymodel_v16/t16_tm2.py` | Effective transfer matrix from two-slice thin histories: kinetic term and k4c(N4) | `python3 t16_tm2.py analyse DIR` |
| `research/toymodel_v16/t16_slicedim.py` | Hausdorff and spectral dimension of single slices (`CAUSAL_SLICEDIM=1`), with a round three-sphere reference | `python3 t16_slicedim.py reference` |
| `research/toymodel_v16/cubical.c`, `t16_cubical.py` | The 3D spatial ensemble (S10, S11) | as in README S10, S11 |
| `research/toymodel_v16/t16_census.py`, `t16_closed3.py` | The register on closed cube complexes (S4 to S9) | as in README S8, S9 |

Results of each section are in `research/toymodel_v16/results_causal_c*.json`; the paper's step 11 (`quantgrav_moving_curvature.tex`) summarises S11 to S20.

## 7. Ideas from other work, and credit

**James Lockwood**, notes *The Leech Lattice, Fisher Information, and Quartic Couplings Across Bosonic String, Superstring, and M-Theory* (shared with the project, December 2026). Used here:
* the Fisher information of an ensemble in its couplings, and the split of a fourth moment into a disconnected Wick part built from the Fisher matrix and a connected fourth cumulant (his Section 0.2, there for the tilted Leech exponential family). In this plan: the Fisher-matrix diagnostic of Phase 1 (built and validated in README S23; it shows the δ transition to be first order), and the cumulant pass test of Phase 2b. First applied in README S22: the deep 1+1 histories miss the 2D CDT skewness (√2) and connected quartic (3) by more than they miss the second moment, and move toward a Gaussian as they grow;
* spherical designs as the criterion for an isotropic quartic coupling (his Sections 0.1 and 3.2). In this plan: the isotropy test of Phase 6 (README S24: the face law's quartic anisotropy is about seven times the lattice's).

Not used: the Leech, Niemeier, Conway and Monster structures, the modular integrals, the thermofield-double quantum Fisher information, the Narain moduli spaces and the heterotic and M-theory thresholds. Nothing in the causal histories carries a rank-24 lattice or a modular structure, so those parts have no counterpart here.

**G. B. De Luca, E. Silverstein, G. Torroba**, *A Frontier de Sitter model in M theory*, arXiv:2612.30255: cited in Section 2 as a continuum construction of the de Sitter target; no method taken from it.

## 8. Reading

- J. Ambjørn, J. Jurkiewicz, R. Loll, *Reconstructing the universe*, Phys. Rev. D 72, 064014 (2005), arXiv:hep-th/0505154; *The spectral dimension of the universe is scale dependent*, Phys. Rev. Lett. 95, 171301 (2005), arXiv:hep-th/0505113. Section 6 gives the fractal slices of the de Sitter phase (d_h ≈ 3, d_s = 1.56 ± 0.1), used in S36.
- J. Ambjørn, A. Görlich, J. Jurkiewicz, R. Loll, *Nonperturbative quantum gravity*, Phys. Rep. 519, 127 (2012), arXiv:1203.3591: the formalism, the phase diagram and the asymmetry parameter.
- J. Ambjørn, S. Jordan, J. Jurkiewicz, R. Loll, *A second-order phase transition in CDT*, arXiv:1108.3932 (2011); and *Second- and first-order phase transitions in CDT*, arXiv:1205.1229 (2012).
- J. Ambjørn, R. Loll, *Non-perturbative Lorentzian quantum gravity, causality and topology change*, Nucl. Phys. B 536, 407 (1998), arXiv:hep-th/9805108: 2D causal triangulations, solved exactly.
- S. Zohren, *Analytic results in 2D causal dynamical triangulations: a review*, arXiv:hep-th/0609177: the Hamiltonian, its ground state and the Hausdorff dimension 2.
- L. Funar, *Cubulations, immersions, mappability and a problem of Habegger*, Ann. Sci. ENS 32, 681 (1999); K. Adiprasito, G. Liu, arXiv:2001.01108: bubble moves and their ergodicity.
- T. Regge, *General relativity without coordinates*, Nuovo Cimento 19, 558 (1961).
- I. Tsiokos, arXiv:2609.19214; F. Flicker, arXiv:2609.23783: Chair44 and its matching rules.
- J. Lockwood, *The Leech Lattice, Fisher Information, and Quartic Couplings Across Bosonic String, Superstring, and M-Theory*, notes (2026): see Section 7 of this plan.
- G. B. De Luca, E. Silverstein, G. Torroba, *A Frontier de Sitter model in M theory*, arXiv:2612.30255 (2026).
- B. B. Venkov, on the Leech lattice shells as spherical designs (cited in Lockwood's notes).
- M. S. S. Challa, D. P. Landau, K. Binder, *Finite-size effects at temperature-driven first-order transitions*, Phys. Rev. B 34, 1841 (1986): the energy-cumulant test of the order of a transition.
- J. Ambjørn, J. Gizbert-Studnicki, A. Görlich, J. Jurkiewicz, *The transfer matrix in four-dimensional CDT*, JHEP 09 (2012) 017, arXiv:1205.3791; *The effective action in 4-dim CDT. The transfer matrix approach*, arXiv:1403.5940. Used in S34.
