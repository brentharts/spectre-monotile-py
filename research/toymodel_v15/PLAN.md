# toymodel_v15: dynamics (plan, revision 0)

Status: S1 to S10 and the four items left over (L1 to L4) done (see `README.md`). Labels as in v13 and v14: **Exact**, **Numeric**, **Counted**, **Definition**, **Hypothesis**, **Negative**. Nothing here is a derivation of gravity or of an arrow of time. Every stage has a test that can fail. Single-file modules with `--tests-only`; other repositories by environment variable (`SPECTRE_DIR`); v14 modules are imported from `../toymodel_v14`.

## 0. Why v15

v13 gave the model its kinematics (ring flips, the gauge-invariant pair move, Majorana hopping) and static tests. v14 looked for an arrow and found it only in records: a directed step word (S5), a loss on composing (S6), a knot that differs from its reverse from level 4 (S16); every dynamics tried was unitary and reversed exactly (S3, S7). The notes on `quantgravbits_arealaw.tex` (2026-12-01) list where dynamics could come from. v15 takes them in order of cost and keeps one rule from v14: an arrow that is put in by hand (a measurement, a discarded collar, a complex phase) is labelled as such, and the question asked of each stage is what the tiling adds to it.

## 1. References read for this plan

Read from the arXiv abstract pages, and for the first also about the first half of the PDF through a machine summary; not read in full. Statements here should be checked against the papers before they are quoted.

| reference | what it says (as read) | use here |
|---|---|---|
| Seifnashri and Shao, *Non-Invertible Quantum Cellular Automata I*, arXiv:2611.22928 (the INSPIRE record 3230627 is the same paper) | a non-invertible QCA is a quantum channel on the algebra of local operators that is locality-preserving on intervals, dualizable (its dual for the trace is again locality-preserving; equivalent to trace-preserving) and pure (extremal among completely positive maps). Automorphisms are the invertible case. Example: the Kramers-Wannier map `X_j -> Z_(j-1) Z_j`, `Z_j Z_(j+1) -> X_j`, whose dual is itself composed with a translation. Conjecture: every such channel comes from dualizable defects or dualizable sequential circuits; a sequential circuit that is not dualizable can fail to be locality-preserving. Section 6: higher dimensions, including Wegner duality | S2. The Gauss-law gauging of v13 is a map of this Kramers-Wannier and Wegner kind; the sweeps of v14 S7 and of S1 here are sequential circuits. Their three conditions are a test that a map of ours can pass or fail |
| Holdhusen, McAmis and Rahmani, *Classical Cellular Automaton for Measurement-Only Entanglement Transitions*, arXiv:2609.28743 | a chain measured by single-site and long-range Bell measurements stays a product of Bell pairs and single qubits; the entropy is given by a classical matching, the outcomes change labels only; volume-law, fractal and area-law regimes | S1 (done): the same mechanism for Majorana pairs on the tile graph. S5: competing measurements and a transition |
| Bailey and Lindsey, *A Game of Life on Penrose tilings*, arXiv:1708.09301 | local rules on multigrid quasiperiodic tilings equivalent to Conway's Life; a glider on a Penrose tiling | S3: a local classical rule on the Spectre tile graph and on the cone-point register |
| Grandjean and Grente, *Descriptive complexity for minimal time of cellular automata*, arXiv:1902.05720 | logical characterisations (Horn fragments of existential second-order logic) of the real-time classes of one-dimensional cellular automata, through grid circuits | S10: "the substitution needs something that computes" made into a question about the complexity of the trace word |
| Grente, slides *Conjunctive grammars, cellular automata and logic* (LACL, 7 December 2021; with Grandjean and Terrier) | conjunctive grammars over a unary alphabet are recognised in real time by cellular automata; in general by real-time two-dimensional one-way automata; whether all conjunctive languages are real-time is open | S10 |

Not in the list and quoted from memory, to be checked before use: Nahum and Skinner (2020) on measurement-only dynamics of Majorana pairings as loop models.

## 2. Stages

| stage | content | measure | progress means | stop if |
|---|---|---|---|---|
| S1 (done) | **Measurement sweeps along the trace.** v14 S7 with the rotation of a pair of modes replaced by the measurement of its parity. The state stays a pairing; the sweep is a map on pairings | exhaustive at level 1; transient, period, share of modes forgotten, entropy of discs at levels 2 to 4; forward against backward; other orders | a dynamics that is not reversible, exact at 4401 tiles, with something the order of the tiling fixes | the sweep is a bijection, or everything measured is the same for shuffled orders |
| S2 | **Is any map of the model a non-invertible QCA?** Candidates: (a) the gauging map of the Gauss law of v13, from vertex bits to links (`X_p ->` star of `tau^x`, `Z_p Z_q -> tau^z_pq`); (b) composing (v14 S6) as the dual of substituting; (c) the sweep of S1 with outcomes averaged | on K4 and the octahedron, exactly: completely positive and unital, trace-preserving (dualizable), range of the map and of its dual on operators supported on a face, extremality (rank of the Choi matrix) | (a) passes all three and is not an automorphism: the gauging is a non-invertible symmetry in their sense, with a fusion rule to compute | (a) fails locality on a closed surface for the reason their Section 6 gives for Wegner duality (loops to membranes): then record which condition fails; (c) is expected not to be pure |
| S3 | **A local classical rule.** (a) Life-like rules on the Spectre tile graph (neighbours by shared edge or by shared vertex). (b) On the cone-point register: flip a ring when a local condition on the neighbouring bits holds, each flip moving `V` by the exact term of the paper | number of states with no predecessor in small patches (exhaustive at level 1, sampled above); entropy per tile against time; existence of moving finite patterns; a second-order reversible version as control | a rule whose irreversibility rate (bits lost per tile and step) is intensive and differs from the same rule on a periodic graph of the same degree distribution | the rates are those of a random graph with the same degrees: then the tiling adds nothing local |
| S4 | **A seam that moves.** v13 fixed the missing cone point. Let it hop: a term that exchanges the hole with a neighbouring cone point through the seam link | on the icosahedral register with 11 punctures: is there a local move between the tilings with the hole at `p` and at `q` (count of tiles changed); spectrum of the hopping model; does the hole carry the zero mode | a hop that changes a bounded number of hats, and a band for the hole | every hop re-tiles a number of hats that grows with the patch (as the planar ribbons do) |
| S5 | **Competing measurements.** S1 with a second kind of measurement at rate `q`: on-tile parities with the outside (or pair moves `Y_pq` on the gauged register) | entropy of discs against boundary and area as `q` varies; the regimes of Holdhusen et al. | a transition, and the paper's bound `S <= boundary x ln 2` holding on one side of it | no transition at the sizes reached |
| S6 | **Two layers** (S12 of v14's `OVERLAP_DIRECTIONS.md`): one mode per tile of each of two consecutive levels, coupled by fragment area; measurements or rotations between layers | modes on the unpaired frontier; a `K`-odd quantity fixed by which layer is older | as stated there | as stated there |
| S7 | **A drive that is odd under time reversal.** The flux sign of the level-2 model is free (v13, v14 S7). Put it in by a complex pair-move amplitude and ask what chirality then does | rim current and its dependence on the hand of the tiling (`chi4`); whether the hand selects a sign of the response at first order | a response linear in the hand | zero by the symmetry argument of the paper's Section 6 (expected; then it is that argument restated with a drive) |
| S8 | **One state space for links and Majoranas.** The Gauss-law links and the level-2 punctures are two descriptions of the cone points | a model on K4 with both, and the operator that maps pair moves to bilinears `i g_p g_q` | an algebra homomorphism, exact on K4 | none exists that respects the Gauss law |
| S9 | **Creation and annihilation of punctures** (`N <-> N + 2`) with a geometric move, and a step along a null direction | deferred until S4 says whether a hole can move at all | | |
| S10 | **How hard is the trace to compute?** The step word of v14 S5 is produced by the substitution. Is it an automatic sequence (step `i` a finite-state function of the digits of `i` in the numeration of the hierarchy)? | size of the minimal automaton reading the address of a tile and writing its step; the same for the backward word | a finite automaton for forward and none of the same size for backward, or the reverse: an asymmetry of computation, which is the form of the original idea | both automatic with the same number of states (then the word is as easy backward as forward) |

Suggested order: S2 and S10 (exact, small), then S3, then S4. S5 to S9 depend on what those show.

## 3. Left over from v14

K1 to K4 of `toymodel_v14/TRACE_KNOTS.md` (the knot census at level 5, controls, mirror against reverse across levels, the two-level link) are unchanged and independent of this plan.

## 4. Hypotheses kept apart

* H15.1. The measurement dynamics forgets its start at a rate set by the tile graph and not by the order (S1 controls decide).
* H15.2. The gauging map of the model is a non-invertible symmetry in the sense of Seifnashri and Shao (S2).
* H15.3. The trace is easier to compute forward than backward (S10).
* H15.4. No stage gives an arrow that was not put in by a measurement, a discarded region or a complex phase.

## 5. Rules

No commits unless asked. Numbers quoted in the paper come from the results files here. A stage that fails is written up as a **Negative** with the number that failed it.

## 6. Revision 1: S2 and S10

S2: the gauging map passes the first and third conditions exactly (one isometry; local on connected regions) and the second up to one operator, the flip of all spins, on a closed finite surface. On K4 it is the paper's Gauss-law model on flat states. H15.2 holds with that exception. Open: a second map from links to the vertices of a finer graph, so that the gauging can be iterated.

S10: both words are computed by a finite automaton (rotations) plus the same counter (lengths). H15.3 is a **Negative**: no asymmetry of computation; the small difference at the construction's order (28 against 25 states) has the opposite sign for 34 of 40 other orders.

Next: S3 (a local classical rule), S4 (a seam that moves), and the iteration of S2.

## 7. Revision 2: the puncture

S2 extended: with one bit removed the gauging map is unitary and not local (strings to the hole, range = distance), which is v13 S4 read as a map. Closed: local and not invertible. Written up at the top of the repository in `NONINVERTIBLE_GAUGING.md`, with three next tests: gauging followed by subdivision as an automaton in scale; a sequential circuit for `D` along the trace; a hole that hops (S4).
S2b (`t15_sequential.py`): the map as a two-layer reversible circuit along the trace on the tile graph. The emptying layer runs against the order; the trace has 7, 45, 317, 2333 roots forward and 8, 63, 496, 3905 backward (the number of height-1 supertiles); every tile is within 6 (3) steps of a root. Dense roots make the map invertible and local.
S2c (`t15_limits.py`): the limits. (A) `H_gauge` at `J = kappa = 0` on flat states is the transverse-field Ising model of the register graph (pair move = coupling, `g` = field): a duality, not a symmetry; iterating `phi* phi` is a projection. (B) The circuit along the trace has range 1 and its inverse range at most 7 (4 backward): dualizable; one root: inverse range 10, 30, 85, 243. (C) Over all 40320 orders, forward has fewer roots in 59% at level 3; the trace is in the best 12%.
S2d (`t15_open.py`): (1) ground states with `J`, `kappa` keep 0.82 to 1 of their weight on the flat sector; (2) Ising crossover at `g` = 2.1, 3.7, 5.9 `Gamma` on K4, octahedron, icosahedron, the default `g = 0.5 Gamma` being on the pair-move side; (3) S4 done: a hole that hops without changing a flux has a band `t x overlap` (overlap 0.95 to 1), moves coherently, and holds 2 to 4 times the charge of a closed vertex when `g` dominates; (4) refinement to the midpoint subdivision embeds states and charges but no fine pair move preserves the image: a **Negative** for an automaton in scale.
S2e (`t15_more.py`): (I) Ising crossover on nine registers of 4 to 20 bits: `g / Gamma` from 2.1 to 7.2, still rising. (II) Hole with the level-2 Majoranas: free in the parity of the closed ground state; in the other parity it carries the unpaired mode, hops with `-+ i t A / sqrt z`, has two flat bands and never leaves the neighbours of its start. (III) The current there has a hand set by the sign of the flux; reversible with the mirror: a **Negative** for an arrow. Three kinds of dynamics so far: real unitary, handed unitary, and irreversible by a measurement put in.

## 8. Revision 3: S3, S5 and the Ising model by Monte Carlo

S3 (`t15_rules.py`): the two linear rules lose 1 bit per step out of 4401 and at most 7 ever; rewired graphs of the same degrees lose the same. **Negative**: no rate per tile, nothing from the tiling. Life-like rules not tried.

S5 (`t15_rules.py`): two modes per tile, on-tile against between-tile parity measurements. Boundary law for `q >= 0.68`; entanglement per edge cut growing with the logarithm of the radius for `q <= 0.6`; change between 0.64 and 0.68. No comparison with a periodic lattice.

S2f (`t15_qmc.py`): Binder curves of icosahedral registers of 12, 42, 92, 162 bits cross at `h` = 4.77, 4.83, 4.88: the Ising transition of the register is near `g = 9.7 Gamma`.

K4 of v14 (the two-level link) closed as not defined: the curve of level `k` is, with a reflection, exactly the start of the curve of level `k + 1` (`toymodel_v14/TRACE_KNOTS.md`).

## 9. Revision 4: S6 to S9

S6: **Negative**. Which layer is the older is a gauge choice; no flux depends on it; low modes are not on the unpaired frontier.

S7: a phase on single links can be rotated away (no response). A phase depending on a third bit gives, with a field on the hand, a circulation `-0.04 mu lambda`: the hand selects its sign at second order. H15.4 stands: the drive is put in.

S8: passes on K4. Pair moves dressed by fluxes carry the algebra of the Majorana bilinears on 8 of 64 states fixed by four commuting constraints (plaquette flip times fluxes).

S9: two holes gain 0.45 at distance 1 at level 2, falling by 4.4 per two links; their modes split by twice that. In the gauged model holes lower the energy and attract where `g` dominates.

Left: Life-like rules; S5 on a periodic lattice; S8 beyond K4; a geometric move creating two holes.

## 10. Revision 5: the four items left over (`t15_left.py`)

L1, Life-like rules: one step forgets a finite share of the bits (2.3 of 18 at once, 4.0 tile after tile along the trace, 4.5 in a random order; 224 rules). Along the trace loses 0.02 bits less than against it (55 of 68 windows). At scale the tile graph gives the classes of the triangular lattice (220 of 224 rules). The rule does nothing special to the tiling; the direction shows only through the order of updates, weakly.

L2: the threshold is 0.68 on the tile patches and on the triangular torus, 0.64 to 0.66 on the square torus. **Negative** for a threshold special to the tiling.

L3: the dressed pair moves carry the bilinear algebra on every triangulated sphere tried (4 to 162 bits), with `F - 1` independent, consistent face constraints. `n/2 - 1` qubits stay idle. Known as the Bravyi-Kitaev and Chen-Kapustin-Radicevic encodings.

L4: two holes on one link are made by one parity measurement (probability 0.7, fidelity 0.995) or by turning off links without closing the gap; one hole is not. No move of the triangulation was found.

Nothing is left on the list. H15.4 stands: every irreversibility found is put in by a measurement or a discard, and the directions found are those of an order (the trace) and of a hand.
