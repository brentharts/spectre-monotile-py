# toymodel_v14: time asymmetry on the register (plan, revision 0)

Status: S1 to S3, S5 to S9, S11 and S14 done (see `README.md`); S4 answered in the negative by one route (S7). Labels as in v13: **Exact**, **Numeric**, **Definition**, **Hypothesis**, **Negative**. Nothing here is a derivation of gravity or of an arrow of time.

## 0. Why v14

v13 ends with a register on any triangulated surface, a gauged joint model with every term defined, and a level-2 model with a gap. The oldest negative of the programme is untouched: nothing distinguishes a direction of time (requirement R6 of the qwla roadmap; `quantgravbits_arealaw.tex`, Conclusion). The only time-reversal-odd quantity found so far is the sign of the level-2 flux, which the tiling does not choose. Three references were proposed as ways in:

| reference | what it says (as read from the abstract pages and a summary of the HTML) | what it suggests here |
|---|---|---|
| Castagnino, Lara, Lombardi, *The cosmological origin of time-asymmetry*, quant-ph/0211162 | the arrow is global and geometric: it needs a time-orientable spacetime and a cosmic time, and shows locally as a time-asymmetric energy flux; other arrows are defined after it | which global property of the surface does the flux need, and is there a local one-way flux? (S1) |
| Mukherjee, Hance, *Limits of absoluteness of observed events in timelike scenarios*, arXiv:2510.26562 | a timelike Wigner's-friend scenario; absoluteness of events, no retrocausality, a time symmetry and a screening assumption give `|S| <= 2`; quantum mechanics gives `2 sqrt 2` | in the gauged model the matter is a standing record of the geometry: are tilings absolute events? (S2) |
| Wolfson, *Quantum inaccessibility*, arXiv:2511.03843 | irreversibility from inaccessibility: reversed states exist but cannot be selected after a critical time `t_c = ln(delta_0 / l_hbar) / lambda`; Lanczos coefficients, hence the Krylov exponent, are the same forward and backward; a sigmoid fidelity decay is predicted | an echo experiment on the register: is reversal of a flip sequence operationally lost, and when? (S3) |

## 1. Stages

| stage | content | progress means | stop if |
|---|---|---|---|
| S1 (done) | **Orientation and flux** (`t14_orientation.py`). (a) Non-orientable surfaces through the double cover. (b) Modes on the rim of a cap at level 2 and their direction | (a) a count of invariant tilings; (b) a one-way rim current whose direction is the sign of the flux | (b) no modes in the gap, or no preferred direction |
| S2 (done) | **Absoluteness of tilings** (`t14_friend.py`): the timelike inequality on the gauged K4 | `S` for an observer with pair moves and for one with tilings only | the gauge law forbids any operator conjugate to a bit (it does not) |
| S3 (done) | **Echo and Krylov growth.** Lanczos coefficients of a ring flip under the joint and gauged Hamiltonians on the 12-bit register and on the gauged octahedron; Loschmidt echo `|<psi| e^{iH't} e^{-iHt} |psi>|^2` for a perturbation of one coupling; compare the decay with the predicted sigmoid and extract a critical time | a decay law and a time scale as functions of the size of the perturbation; whether the register is chaotic at all (level statistics) | the register is integrable or too small for a Lyapunov regime (then report the echo only) |
| S4 | **A flux that the surface chooses (Hypothesis).** The uniform flux needs an orientation of the faces; the hat fixes a hand, hence an orientation of the surface (S1a). Is there a rule that ties the sign of the flux to the hand of the hat, for instance through the four-bit term `chi4` at second order (v13: only even orders appear), or through the seam, where the rim current of S1b has a direction? | a `K`-odd quantity fixed by the tiling, or a proof that there is none at this level | the symmetry argument of the paper (`chi4` is `K`-even) already excludes it: then S4 is a **Negative** restated |

## 2. Hypotheses kept apart

* H14.1. The register exists only on orientable surfaces (S1a: **Exact** for the projective plane through the icosahedron; the general statement rests on "the hands never mix", verified on eight surfaces).
* H14.2. The local expression of the flux is a one-way current on boundaries (S1b: **Numeric**); it is `K`-odd by construction, so it expresses the sign of the flux and does not explain it.
* H14.3. Tilings are absolute for observers who see tilings only (S2: **Exact** on K4). This is the statement that such observers have commuting observables.
* H14.4. No arrow follows from any of this. S3 can at most give an operational irreversibility, as in the reference.

## 3. Rules

As v2 to v13: define then compute; every stage has a test that can fail; a Negative is a deliverable; single-file modules with `--tests-only`; v13 modules are imported by path, nothing is copied; no commits unless asked.

## 4. Revision 1: S3

`t14_echo.py`: the gauged octahedron has random-matrix level statistics (`<r>` = 0.546), linear Krylov growth for about 13 steps, and a sigmoid echo whose half-life falls as `eps^-1.4`; the 12-bit register is intermediate and shows revivals. No logarithmic critical time: at 4096 states there is no Lyapunov regime. H14.4 stands. Each model takes about 15 minutes on two cores.

## 5. Revision 2: S5, the trace of the substitution

Added after S3. The idea is that the substitution proof of aperiodicity is a computation with an order, and that the order can be drawn as a curve through the tiles (the trace of `spectre_tiles_blender.py` in the `spectre` repository, found through `SPECTRE_DIR`).

| stage | measure | pass | fail |
|---|---|---|---|
| S5 | forward and backward step words of the trace: closure of the alphabet under inverse, divergence of n-grams, nesting of levels, sense round each supertile, step lengths, writhe of the lifted curve | a difference between the two directions that survives dropping the hierarchy labels | the words agree once labels are dropped, or the difference is only that of one chosen order |

Result: passes without labels; under a change of the order of the children the difference is reduced, not removed (see `README.md`). The order of visit and the lift are Definitions. Not a dynamical arrow: the tests that could make it one are listed in the README (collar lost on composing, order of gates in an echo, invertibility of the lifted knot).

## 6. Revision 3: S6, S7, S8

| stage | measure | pass | fail |
|---|---|---|---|
| S6 `t14_collar.py` | discs in the level-5 patch: tiles dropped and bits lost, `H(P | C_j)`, on composing `j` times; `H(C_j | P)`; arrangements per supertile | composing loses bits and substituting none | composing a disc loses nothing, or substituting is not a function |
| S7 `t14_gates.py` | Majorana circuit on the tile graph following the trace by a causal rule, forward and backward: inverse or not; drift in the tile's frame; flux signs of the order | a quantity that separates the directions and is not shared by shuffled orders | the backward circuit is the inverse and nothing else separates them |
| S8 `t14_knot.py` | knot type of the closed lifted trace (Blender rule, and alternating); invertibility by SnapPy | a knot that differs from its reverse | unknot, or a knot equal to its reverse |

Results: S6 passes (small in bits). S7: the backward circuit is exactly the inverse (the planned comparison of echoes is empty); the drift separates the directions for hierarchical orders, not specially for the trace; no flux. S8 fails both ways: unknot with the Blender rule, an invertible sum of small knots with the alternating lift. Figures: `t14_figures.py` writes `fig_trace.png`, `fig_collar.png`, `fig_gates.png`, `fig_knot.png` from the results files.

## 7. Revision 4: the overlap of consecutive levels (S9 onwards)

Proposal and stages S9 to S15: `OVERLAP_DIRECTIONS.md`. It starts from `OVERLAP.md`, `spectre_overlap.py` and `spectre_overlap_offset.py` of the `spectre` repository (found through `SPECTRE_DIR`).

| stage | measure | pass | fail |
|---|---|---|---|
| S9 `t14_overlap.py` | `D = sum of area * (c(new tile) - c(old tile))` over the paired and the unpaired fragments, steps 1 to 4, and under offsets | zero along the axis on the paired part, non-zero with a stable direction on the unpaired part | no stable direction, or only a restatement of which level is larger |

Result: passes as written and fails as an arrow. `D` is exactly a boundary term of the overlap, falls per unit area (0.74, 0.14, 0.05, 0.01 on the unpaired part), and points to where the patch grows. H14.5 is a **Negative** as a local quantity. Kept: the along-axis part of `D` on the paired part vanishes exactly when the glide of the placement does.

| stage | measure | pass | fail |
|---|---|---|---|
| S11 `t14_discs.py` | discs of S6 on levels k and k+1 together (k = 4, 5): classes and entropies of the old patch `A`, the new patch `B`, the joint `J`, the pose of the nearest new tile; subsamples; pictures of step k found at step k+1 | bits in the overlap that neither level holds alone, growing with the radius | the overlap in a disc is a function of the old patch |

Result: neither as planned. The overlap is far from a function of the old patch, but every disc of it occurred once (19035 of 19035), so the entropies measure the number of positions and not the radius: one bit per doubling of the sample. 99% of the poses of one new tile on one old tile are different. A window of the overlap is an address. Every picture of step k recurs at step k+1 (**Exact** per level), so a window bounds the step from below and no more.

| stage | measure | pass | fail |
|---|---|---|---|
| S14 `t14_lift.py` | lift of levels 2 to 6 to `Z[zeta_12]`; fit of the conjugate against the position; lifted pose of a new tile on an old tile against position, steps 3 to 5; same-level control | a limiting distribution of fragment classes, or the overlap as a model set | the classes keep growing and no lattice description exists |

Result: a third outcome. A lattice description exists and it shows why there are no frequencies: each level lies within 3.8 of a plane `x* = c' conj(x)`, `c'` = 0.1637 -+ 0.4911 i, the mirror conjugates `c'`, and the lifted pose of a new tile on an old one is `0.98 i conj(x)` plus a bounded term (R2 0.9997 at step 5). Every pose is different (19035 of 19035; 48 for two tiles of one level), and one pose gives the position to 7.6 edges. Open: `abs(c')^2` tends to 0.26793, and `2 - sqrt 3` = 0.26795; not derived.

## 8. Revision 5: S16, the knots of the trace, and the stages K1 to K6

| stage | measure | pass | fail |
|---|---|---|---|
| S16 `t14_census.py` | prime summands of the alternating knot of the closed trace, levels 2 to 4, by splitting the crossing sequence; SnapPy symmetry group of each; relation between copies; the Blender height rule with other thresholds and two other heights | a summand that differs from its reverse and is not cancelled by its reverse | every summand the same as its reverse, as at levels 2 and 3 |

Result: passes at level 4 (five kinds of summand with no symmetry, 16 to 96 crossings; copies have the same direction). This corrects the reading of S8, which stopped at level 3. Caveat recorded with the result: a large knot without symmetry is generic. Write-up and next stages (K1 level 5 and growth law, K2 controls, K3 mirror against reverse across levels, K4 two-level link, K5 a step that is not reversible, K6 bilayer): `TRACE_KNOTS.md` §7. Figures: `t14_knot_figures.py`.

