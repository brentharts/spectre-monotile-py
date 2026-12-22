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
| De Sitter phase | **Not found.** Spectral dimension never above about 3, never rising with scale; no extended blob at any coupling tried | README S15 to S20 | Negative so far |

## 2. What "working" means in 3+1

1. **A de Sitter phase.** A region of couplings where the slice volumes form one extended blob: a profile close to `cos^3` of time (the Euclidean de Sitter solution), a time extent that grows like `N4^(1/4)` (Hausdorff dimension 4), and a spectral dimension near 4 at large scales falling toward 2 at short ones, as in CDT (Ambjørn, Jurkiewicz, Loll 2005).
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
- **Deliverable.** A phase diagram with the order of every transition line, at two volumes.
- **Pass.** A region whose histories agree from both starts and have one extended blob: more than one slice above the mean, correlated neighbours, few equal neighbours, the largest slice moving. Then Phase 5.
- **Kill.** Only condensate, flat or uncorrelated phases, with first-order boundaries everywhere at both volumes. Then Phases 3 and 4 change the model before any further scan.
- **First target.** The neighbourhood of the condensate-to-flat transition at k2t = 0, 0.25, 1 (S20 located it only at k2t = 0.5).

### Phase 2. Check the method on a case with a known answer

Every diagnostic in S15 to S20 was developed on this model alone. Nothing yet shows that this machinery would find a de Sitter phase where one exists.

- **Construction.** The same construction one dimension down: slices are cycles of edges (1D cube complexes), moves are the 1D bubble moves (split an edge, merge two), histories are 2D square complexes foliated in time, counted as partial orders, run by the same engine design with the same tests. Its triangulated counterpart, 2D causal dynamical triangulations, is solved exactly on the lattice; its continuum limit is 2D gravity quantised in proper-time gauge (Ambjørn, Loll 1998).
- **Pass.** The 1+1 cubical histories reproduce the exact results: the distribution of slice lengths and the Hausdorff dimension 2. Then the construction and the diagnostics are trusted.
- **Kill.** A different universality class: then the cube-complex version of causal histories is not CDT in disguise, and the reason (the square cells, the bubble moves, the partial-order measure) has to be found before the 3+1 results mean anything.
- **Cost.** Small: a few hundred lines of C, hours of Monte Carlo.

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
| 2 | — | a new small engine, hours | the slice-length distribution of 1+1 histories |
| 3 | — | analytic, with a check of the angles by computer | the action of one prism and one tilted 4-cube |
| 4 | 3 | engine work: the 5-cube map, the measure, balance tests | one move ↔ nine |
| 5 | 1 (or 3, 4) | Monte Carlo, days to weeks | width against `N4^(1/4)` |
| 6 | 1 | Monte Carlo, days | β at the candidate region |
| 7 | 5 | Monte Carlo | two defects |
| 8 | 5 | — | — |

Phases 1 and 2 first and in parallel: Phase 1 is the direct search, and Phase 2 is the only test so far of whether this machinery can find a known answer. Phase 3 is cheap and can run alongside; Phase 4 waits for it.

## 6. Code and tests

| File | What it does | Test |
|---|---|---|
| `research/toymodel_v16/causal.c` | The history engine: updates po = 0 (S15 lists), 1 to 4 (partial orders, hops, relocations), 5 and 6 (cluster slides); couplings k2s, k2t, k4, δ (`CAUSAL_DELTA`); starting couplings for hysteresis (`CAUSAL_K2T0`, `CAUSAL_DELTA0`); replica server (`CAUSAL_SERVE`), Wang–Landau bias (`CAUSAL_WL`) | `check = 1` verifies the whole history at every measurement |
| `research/toymodel_v16/t16_causal_c.py` | Build, checked runs, update-mix balance tests, comparison with Python, analysis of runs | `python3 t16_causal_c.py --tests-only` (about 20 minutes) |
| `research/toymodel_v16/t16_causal_pt.py` | Parallel tempering over replicas | `python3 t16_causal_pt.py --test` |
| `research/toymodel_v16/t16_layer_moves.py` | Exhaustive search for 4D bubble moves that fit in a layer | `python3 t16_layer_moves.py 2` |
| `research/toymodel_v16/cubical.c`, `t16_cubical.py` | The 3D spatial ensemble (S10, S11) | as in README S10, S11 |
| `research/toymodel_v16/t16_census.py`, `t16_closed3.py` | The register on closed cube complexes (S4 to S9) | as in README S8, S9 |

Results of each section are in `research/toymodel_v16/results_causal_c*.json`; the paper's step 11 (`quantgrav_moving_curvature.tex`) summarises S11 to S20.

## 7. Reading

- J. Ambjørn, J. Jurkiewicz, R. Loll, *Reconstructing the universe*, Phys. Rev. D 72, 064014 (2005), arXiv:hep-th/0505154; *The spectral dimension of the universe is scale dependent*, Phys. Rev. Lett. 95, 171301 (2005), arXiv:hep-th/0505113.
- J. Ambjørn, A. Görlich, J. Jurkiewicz, R. Loll, *Nonperturbative quantum gravity*, Phys. Rep. 519, 127 (2012), arXiv:1203.3591: the formalism, the phase diagram and the asymmetry parameter.
- J. Ambjørn, S. Jordan, J. Jurkiewicz, R. Loll, *A second-order phase transition in CDT*, arXiv:1108.3932 (2011); and *Second- and first-order phase transitions in CDT*, arXiv:1205.1229 (2012).
- J. Ambjørn, R. Loll, *Non-perturbative Lorentzian quantum gravity, causality and topology change*, Nucl. Phys. B 536, 407 (1998), arXiv:hep-th/9805108: 2D causal triangulations, solved exactly.
- L. Funar, *Cubulations, immersions, mappability and a problem of Habegger*, Ann. Sci. ENS 32, 681 (1999); K. Adiprasito, G. Liu, arXiv:2001.01108: bubble moves and their ergodicity.
- T. Regge, *General relativity without coordinates*, Nuovo Cimento 19, 558 (1961).
- I. Tsiokos, arXiv:2609.19214; F. Flicker, arXiv:2609.23783: Chair44 and its matching rules.
