# Plan: the monotile register as 2+1-dimensional quantum gravity via Turaev–Viro, and a track toward 3+1

This plan turns the open list of `quantgravbits_arealaw_short.tex` (Section 11) into a sequence of computations that can each pass or fail. It replaces the goal "a quantum gravity theory" with a narrower one that has a known answer to be compared against: **Riemannian 2+1-dimensional quantum gravity with point particles and a positive cosmological constant**, quantised as the Turaev–Viro state sum. Labels follow the paper: **Exact**, **Numeric**, **Negative**, **Definition**, **Argument**, **Hypothesis**.

## 1. Why 2+1, and what is already in place

| Ingredient of 2+1 gravity | In the register | Status |
|---|---|---|
| Point particles are conical defects; a particle of mass `m` makes a cone of deficit `8 pi G m` (Deser, Jackiw, 't Hooft 1984) | The holes of the register are cone points of the flat kite metric, deficit `60 deg (6 - d)` at a vertex of degree `d` | Exact (Results 4, 16) |
| Space is flat away from the particles; the only data are the cone points and their holonomies | The kite complex is flat away from the holes | Exact |
| The quantum theory at `Lambda > 0` is the Turaev–Viro state sum of `U_q sl(2)` at a root of unity, `sqrt(Lambda) = 2 pi / k` (Witten; Turaev–Viro; Pranzetti, arXiv:1402.2384) | The skein levels `H_k`, loop value `d_k = 2 cos(pi/(k+2))`, Verlinde dimensions `1, 32, 89, 122, 131, 132` for 12 punctures | Exact for the dimensions (Result 7); the identification with Turaev–Viro is the goal of Phase 4 |
| The theory has no local degrees of freedom and **no Newtonian limit**; a particle feels the others only through holonomy | The paper lists "no Newtonian limit" as a shortcoming | In 2+1 this is correct physics, not a defect |
| Curvature moves: particles travel and scatter ('t Hooft's polygon model; Deser–Jackiw–'t Hooft scattering) | **Missing.** Ring flips change vertices and pairs, never a hole | The main gap (Phase 1) |

What a "working" 2+1 theory means here, concretely:

1. a Hilbert space containing all triangulations of a surface, with local moves that change cone angles and conserve the total deficit (Gauss–Bonnet);
2. amplitudes equal to the Turaev–Viro amplitudes at level `k` in a stated limit;
3. a semiclassical regime in which cone points move on geodesics of the flat metric and scatter as conical particles do;
4. one dimensionless constant: the level `k` fixes `G sqrt(Lambda)` in units of the tile, and nothing else is put in by hand.

Out of scope until Phase 7: 3+1 dimensions, gravitons, the Newtonian limit, the Einstein equations with local degrees of freedom.

## 2. Phases

Every phase has a deliverable, a test that passes or fails, and a criterion that stops or redirects the plan.

### Phase 1. Curvature moves: the 2–2 Pachner flip on the register

**Status: passed** (`research/toymodel_v16/t16_pachner.py`, **Exact**). All 66 legal flips of the bipyramid, octahedron, a random 10-vertex sphere, a genus-2 surface and the icosahedron are bijections of the register that keep every bit, change the vertex count by `sigma_a sigma_b - sigma_c sigma_d`, and move 60 degrees of deficit from `c, d` to `a, b` with the total at `360 chi`. So the flip is `|G, sigma> -> |G', sigma>` on `bigoplus_G C^(2^|V|)`. Still open in this phase: flips at degrees 2 and 12, and the flip amplitude (Phase 3).

- **Construction.** For an edge `ab` of `G` with faces `abc`, `bad`, the flip replaces them by `adc`, `dbc`; the degrees of `a, b` fall by one and those of `c, d` rise by one, so deficit `60 deg` moves from `c, d` to `a, b` and the total is unchanged. On the (3,0) subdivision this re-cuts 18 small triangles. Find, by exact cover (`research/toymodel_v13/t13_square_sphere.py`), how each of the `2^|V|` tilings of `G` continues to the `2^|V|` tilings of `G'` with the rest of the surface fixed.
- **Pass.** Every flip acts on the register by a local map: each tiling of `G` agrees outside the two faces with exactly one tiling of `G'`, so the flip is a permutation (unitary) of `{0,1}^V` up to a relabelling of the four bits it touches. Total deficit conserved (**Exact** by construction). Flips connect all triangulations of the sphere with a fixed number of vertices (Wagner), so the full space is `bigoplus_G C^(2^|V|)`.
- **Kill.** No local continuation for some flip: then curvature stays a background in this substrate and the plan moves to the boundary reading (Phase 7a).
- **Constraint to record.** A hole of degree `d` carries a ring for `d = 2 .. 12` (Result 16); flips that would make a degree 1 or 13 are excluded, which is the restricted-degree ensemble of dynamical triangulations.

### Phase 2. A classical check against exact 2D quantum gravity

**Status: code ready, full run pending** (`research/toymodel_v16/dt_ising.c`, `t16_dt_ising.py`, README S2). One correction to the construction below: in spin variables the register's weight is Ising **plus a field `K (deg_p - 6) s_p` that couples each spin to the curvature of its vertex**. Phase 2 therefore runs three variants: A, the pure Ising model on dynamical triangulations (Kazakov's, the benchmark of the code); B, the register's own weight; Q, a frozen random lattice (the control). A smoke run suggests B is not in A's class (spin–curvature segregation); the full run decides.

- **Construction.** Weight each pair (triangulation, tiling) by `exp(-beta V(sigma))`. Since `V(sigma) = 7|F| - sum_<pq> sigma_p sigma_q`, this is an Ising model on the vertices of a random triangulation, which Kazakov and Boulatov solved exactly (Phys. Lett. A 119, 140, 1986; Phys. Lett. B 186, 379, 1987): critical exponents `alpha = -1, beta = 1/2, gamma = 2, delta = 5`, related to the flat ones by KPZ, and string susceptibility `-1/2` for pure gravity and `-1/3` at the Ising point.
- **Deliverable.** A Monte Carlo of the register with the flips of Phase 1 and single bit flips, on spheres of 100 to 10^4 vertices.
- **Pass.** The exponents above within errors. **Kill.** Different exponents: the geometry sector is not in the universality class of 2D quantum gravity, and the reason (degree restriction, the ring constraint, chirality) has to be found before going on.
- Note: this is 2D Euclidean (Liouville) gravity, the statistical shadow of the 2+1 theory, and the cheapest test that the geometry sector has the right continuum limit.

### Phase 3. One Hilbert space: bits, links and corner fermions

- **Inputs.** The Z2 links of Result 11, the level-2 punctures of Result 7, and the corner Majoranas of `qwla/CORNER_MAJORANA.md` (Stage 13), which already give the icosahedral coupling of the bits (`J = 0.115`), a field term (`-0.099` per bit), a parity rule for the chirality, and the level-2 structure below the bulk.
- **Construction.** `H = H_geometry(sigma, G) + H_Majorana(sigma, u)` with the Gauss law and the face-flux constraint `prod_f W_f = 1`; compute the flip amplitude `Gamma` from fermion overlaps `<psi(sigma)|psi(sigma')>` (Born–Oppenheimer), and the Pachner amplitude from the overlaps across Phase 1's flips.
- **Pass.** The Z2-charge reading (Result 11) and the puncture reading (Results 7–9) are limits of one model, and `Gamma`, `g`, `J` are outputs. **Kill.** The constraints together leave no states, or the two readings need incompatible fermion parities.

### Phase 4. The quantisation is Turaev–Viro

- **Construction.** The Turaev–Viro state sum on `S^2 x I` triangulated so that the two boundaries are `G` and `G'` (one Pachner flip apart), with the 12 punctures as Wilson lines of spin `1/2`, at level `k`. The boundary Hilbert space of `S^2` with 12 spin-`1/2` punctures has the Verlinde dimension, which the register already reproduces.
- **Pass.** The register's amplitudes for a flip (Phase 3) equal the Turaev–Viro amplitude, up to a normalisation fixed once; then `k` sets `Lambda` through `sqrt(Lambda) = 2 pi / k` and the tile sets the length unit. **Kill.** The amplitudes disagree for every normalisation: the skein levels are an analogy with Turaev–Viro and not its realisation.

### Phase 5. Particles move: the semiclassical limit

- **Construction.** Sequences of Pachner flips that transport one unit of deficit across the surface; the flat metric of the kite complex fixes the geodesics.
- **Pass.** A deficit pair moved by local flips follows a geodesic to within a lattice spacing, and two deficits scatter by the angle of Deser–Jackiw–'t Hooft for conical particles. **Kill.** Flips cannot transport deficit along a straight line at all.

### Phase 6. Entanglement equilibrium (the test of the notes, sharpened)

- **Construction.** Perturb the **geometry** by one Pachner flip (not the coupling `g`, which prices pairs and does not deform the geometry) and compute `delta S(R)` and `delta <K_R>` for regions `R` of the corner-fermion model, where entropies are cheap at thousands of sites. (The gauged icosahedron has `2^30` physical states, out of reach of exact diagonalisation.)
- **Pass.** The ratio `delta S / delta <K>` is the same for all cuts: a candidate dimensionless `G_eff`. **Kill.** It depends on the cut or the parity sector: the missing piece is the dynamics of the seams and defects, not the couplings.

### Phase 7. Decision gate

- **7a, boundary reading.** The Turaev–Viro bulk is a 3-manifold whose boundary is the register: the honest version of a holographic map from the 2D register to a 3D bulk.
- **7b, 3+1.** A 4D state sum (Crane–Yetter, spin foams) with a monotile substrate does not exist: there is no strict 3D einstein tile. Attempted only if Phases 1–6 pass, and labelled **Hypothesis** throughout.

## 3. The 3+1 track (the end goal)

**Continued in `PLAN_3PLUS1_GRAVITY.md`** (December 2026), which takes the 3+1 track from the state of README S20 onward; the phases below are kept as the record of how it got there.

2+1 is the proving ground; 3+1 is the goal. Three facts make a 3+1 track concrete now rather than a hope:

* **A 3D einstein exists.** Chair44 (Tsiokos, arXiv:2609.19214, September 2026) is a strongly aperiodic monotile in R^3: its tilings have no symmetry of infinite order, unlike the Schmitt–Conway–Danzer biprism. Flicker (arXiv:2609.23783) gives equivalent matching rules with three colours of arrow that force chairs into superchairs of twice the linear size. `chair44_core.py` already has its exact geometry and 8-child substitution.
* **In 3D the curvature of a piecewise-flat space sits on edges** (Regge, 1961): the deficit at a hinge is `2 pi` minus the dihedral angles around it. In a cube complex an edge with `k` cubes around it has deficit `(4 - k) 90` degrees. This is the 3D analogue of the 2D register's cone points.
* **3+1 dynamical triangulations already work as a benchmark.** In causal dynamical triangulations the de Sitter phase has Hausdorff dimension `d_H = 4.01 +- 0.05` (Ambjørn, Jurkiewicz, Loll 2005) and a spectral dimension that falls from about 4 at large scales to about 2 at short ones. Unlike 2+1, 3+1 has a Newtonian limit to recover; the repository's random walk on the Chair44 tile graph, which gives a `1/r` clock factor on Z^3 (`QUANTUM_GRAVITY.md`, v3 Stage 6b), is a lead there.

### Phase 8. Curvature on hinges: chairs around a non-flat edge

**Status: passed on coverage, no register yet** (`research/toymodel_v16/t16_hinge.py`, README S3). With the pyramids of the decorated solid enforced face by face, a bare hinge of `k = 3, 5, 6, 7, 8` cubes (deficit +90 to −360 degrees) is covered; an open column along the hinge is covered only for `k = 4, 8, 12` and is impossible for `k = 3, 5, 6, 7` (an exact local obstruction). Sleeves are not two-state: hundreds of local covers. Every solution passes an independent face-by-face pyramid check; a negative control fails it.

- **Construction.** The cube complex around one edge with `k` cubes (`k = 3, 5, 6`; `k = 4` is flat), to a radius of a few chairs, with the column of cells along the edge left open (the 3D hole). Exact cover by chairs in the decorated form or with Flicker's arrow rules, as `research/toymodel_v13/t13_cone_cover.py` did for hats around a cone point.
- **Pass.** Some `k != 4` is coverable, ideally with exactly two states of the "sleeve" of chairs around the hinge: one bit per hinge, the 3D register. **Kill.** No `k != 4` is coverable by the rules: then the 3D einstein cannot carry curvature on hinges, and the fallback is curvature in the internal (phason) space of a cut-and-project lift (**Hypothesis**; the Spectre itself lives in `Z[zeta_12] = Z^4`).

### Phase 9. A 3D register on closed cubulated 3-manifolds

**Status: passed, on flat space and on curvature of both signs** (`research/toymodel_v16/t16_closed3.py`, README S4; S5, S6). Without holes the decorated chair tiles no closed complex tried (six tori that bare chairs tile, the smallest S^3 4-box boundaries). With open 2x2x2 blocks on the superchair lattice `4 Z^3` of a flat 3-torus the tilings number exactly `3^(holes)` (3, 9, 27, 81): one trit per hole, the 3D analogue of the 2D bit per cone point. The curved test, the tesseract boundary with its 16 vertices open, is tiled by bare chairs and not by the decorated chair. Next: curved holes compatible with the superchair hierarchy (open columns at hinges of degree 8), what the three states are, and whether the trits carry an interaction law.

**Update (README S5).** All three answered. (1) The register survives negative curvature: a branched double cover with two hinges of degree 8 (deficit −360 degrees) has exactly `3^(superchairs)` tilings (81, 6561), with chairs meeting across the cut, holes on the hinges or away from them. Positive curvature (degree 3) still fails. (2) The three states are one orbit of the 120-degree rotation about the hole's diagonal; they share their cells and differ only in the orientation of the decoration. (3) An exact law: on each plane between neighbouring superchairs along axis `a`, 12 faces use the one contact outside the hierarchy iff `t_i = t_j != a`, an anisotropic three-state Potts coupling, the 3D counterpart of `V(sigma)`. On the branched cover its minimum falls from 48 to 36: the law feels the curvature.

**Update (README S6): Phase 9 passes on both signs of curvature.** (1) A superchair is the 4-cube minus its 8 corner cells, and the holes are the vertices of the lattice of superchairs, as in 2D (S4's "missing corner" was wrong; counts unchanged). The trit is a director: the axis of the superchair's four-fold symmetry. (2) The law on curved space is exact and local: a face between two superchairs costs 1 when their directors are equal and perpendicular to it. Checked tiling by tiling on 2- and 3-sheeted covers (hinges of degree 8 and 12 along x, y, z, through holes and on cube faces, slits that split planes); no term sits on the hinges. Hinges through cube interiors kill the register. (3) Positive curvature is tiled: flat orbifolds `T^3 / G` with rotation axes on the cube lattice, curvature +180 and +270 degrees on hinges of degree 2 and 1, including a 3-sphere (the double of one superchair cube, 9 tilings) and one superchair alone (56 cells, 3 tilings); every tiling independently checked. Degree 3 (the tesseract) remains untiled. (4) Summing the trits induces a free energy at the hinges that has the sign and form of a Regge term, `dF ~ −kappa * eps` with `kappa` about 0.025 per radian per layer, only for hinges through holes whose holonomy fixes the directors; it depends on where the hinge sits and reverses under quarter turns. For Phase 11 the Regge term is therefore put in by hand, `S = −(1/8 pi G) sum l eps + N_def(t)`.

**Update (README S8): every closed orientable 3-manifold carries the register.** S4's negative result on the tesseract was a facet-orientation bug (half the facets held mirror chairs); fixed, the 4-cube boundary with open vertices (32 hinges of degree 3, +90 degrees) has exactly 3^8 tilings. More generally, for any closed oriented cube complex K, cutting each cube into 4x4x4 cells and opening the corner cells at the vertices gives at least 3^(cubes of K) tilings, one director per cube (a construction, verified face by face on two complexes; equality on everything counted), and every closed orientable 3-manifold has a cubulation. This is the 3D counterpart of the 2D register on every triangulated surface.

**Update (README S9): exactly one director per cube.** On 14 complexes (4-box boundaries up to 24 cubes, doubles of polycubes with edges of degree 2 and 6, covers, tori) no tiling has a chair crossing between cubes: the count is exactly 3^(cubes), decided by one SAT question each. Conjecture: always. Phase 11 can then work at the scale of the cubulation K: geometry = K (Regge on its edges), matter = a 3-state director per cube with energy 12 per face of K across which the directors agree and lie in the face.

- **Construction.** Cube complexes of `S^3` (the boundary of the tesseract: 8 cubes, every edge of degree 3) and of the 3-torus with defects; subdivide, leave the hinge sleeves open, count tilings.
- **Pass.** `2^(number of hinges)` tilings, or another exact count with a local law (the analogue of `V(sigma) = 7|F| - sum sigma_p sigma_q`).

### Phase 10. Moves that change 3D curvature

**Status: passed in its first form** (`research/toymodel_v16/t16_moves.py`, README S7). Lengthening a slit of a 2-sheeted cover moves one hinge of −360 degrees by one cell, and creates a pair from flat space. A hinge may sit on every line with an odd coordinate except the centre lines of the superchair cubes; it cannot enter the interior of a chair's 2x2x2 box. Along a cube plane the move is the identity on the register; through the cubes it is a local bijection that carries the directors; reaching the centre of a cube it is the projector `sum_t |t t><t t|`, fusing the two sheet copies' trits into one. No force of the matter on a hinge survives a change of the period across the cut. Next: moves of positive curvature and of hinge lines that bend and meet.


- The cubical analogue of Phase 1: local moves of the cube complex (or the 2–3 and 1–4 Pachner moves after a simplicial subdivision) that move deficit between hinges, tested to act on the register as bijections.

### Phase 11. 3+1 histories

- **Construction.** Foliated histories of 3D registers (the causal structure of CDT), weighted by the Regge action of the hinge deficits plus the register's own law; Monte Carlo.

**Status: stage 1 built** (`research/toymodel_v16/t16_cubical.py`, README S10). The spatial ensemble: a Monte Carlo over cubulated 3-spheres with a director per cube, moves = Funar's np-bubble moves (ergodic within their cobordism class, Adiprasito–Liu), weight `exp(k0 V − k3 N − beta N_def)` with `k0 = 2 pi kappa` the Regge coupling of unit cubes. Validated: manifold checks, reversibility, proposal symmetry, and every state is a decorated chair tiling (re-checked face by face on complexes of 30 and 60 cubes). First runs (250 to 1000 cubes): two regimes, few vertices for `k0 <~ 0` and many for `k0 >~ 4`, no crumpled or branched-polymer signature at these sizes; ordering the directors lowers V/N (matter acts on curvature). Stage 2: layers of 4-cubes between slices (Regge on squares), a C engine for volumes of 10^4 and more, then the pass criteria. **Update (README S11):** the C engine (validated against the Python one at fixed k3) at 1000 to 8000 cubes: the spatial ensemble is low-dimensional at every k0 (spectral dimension 1.4 to 1.8, independent of the volume; 3.1 for the same estimator on the cubic lattice), approaching the branched-polymer value on the vertex-rich side; the director energy shifts V/N but not the dimension. The Euclidean slice ensemble therefore meets the kill criterion, as Euclidean dynamical triangulations do, and the causal construction of stage 2 is required, not optional. **Update (README S12): stage 2 built, first form fails the pass test.** Histories: T slices (cubulated 3-spheres) joined by prism layers K_t x I, with np-bubble moves (each one 4-cube) turning K_t into K_{t+1}: foliated cubulations of S^3 x S^1. The 4D Regge action of unit 4-cubes splits exactly into a 3D Regge action per slice plus a fixed cost per move. Allowing all histories gives a foam of degenerate move/inverse pillows with slices collapsing to 2 cubes; excluding a move followed by its inverse within a step keeps slices macroscopic, but the 4D spectral dimension stays at 1.3 to 1.6 at every k2 (T = 8, N4 up to 8000). Next: a stronger manifold condition (no two 4-cubes of a step sharing more than one 3-face), a bound on moves per step, then larger T and N4 in C. **Update (README S13):** with regular slices and no two 4-cubes of a step sharing more than one 3-cube, and a negative Regge coupling, the history's spectral dimension rises to about 2 (stable in volume, not crumpled), still far from 4. The slices remain low-dimensional (1.4 to 1.8) under every condition tried, regular 3D ensembles included (1.2 to 1.7), and the time layering adds a few tenths. Not yet tried: separate couplings for timelike and spacelike squares, many more slices and larger volumes in C, moves that keep slices extended. **Update (README S14):** separate couplings for timelike and spacelike squares are in (the action stays exact and split); the best history so far reaches spectral dimension 2.8 at short scales, falling with scale at T = 8. A correction: CDT's de Sitter phase also has spatial slices of spectral dimension about 1.5, so low-dimensional slices are not the obstacle; the order parameter is the slice-volume profile, and the test needs T of tens and N4 of 10^4 to 10^5. Next: a C engine for histories. Also tried in 3D: negative k0 (floor at V/N = 1.10, d_s 1.7 to 1.8) and a curvature-squared term (flatter edges, chain-like geometry). **Update (README S15):** the C history engine (validated against Python at fixed k4; checked at every measurement) at T = 20 to 40 and N4 = 10^4 to 1.6 x 10^5: no de Sitter phase. Mixing histories have flat, weakly correlated profiles; apparently peaked ones are frozen copies of slices; the one smooth correlated profile (k2s = 1, k2t = 2, N4 = 2 x 10^4) does not survive finite-size scaling (spiky at 10^4, flat at 4 x 10^4 and above). Spectral dimension 1.3 to 2.5 everywhere. Before calling the construction negative: volume control at large N4, longer runs, and moves that transfer volume between neighbouring slices directly. **Update (README S16):** volume control fixed by treating each step as a partial order of commuting moves (the list updates could cancel moves only at the ends of ~800-move lists, and weighted each history by its number of orderings, a spurious entropy). Checked; two update mixes agree. Under the corrected measure at T = 20, N4 = 2 x 10^4 (22 couplings) and in 10x longer runs: an uncorrelated phase (like CDT's A), a one-slice phase (like B), a near-product phase at negative k2s, and frozen spikes at the A-B transition. No de Sitter phase; S15's smooth profile becomes phase B. Open: updates that move or split a spike at the transition. **Update (README S17):** hop (delete a pair at one slice, insert one at the neighbour, together) and relocation (move a repeated slice) updates, balanced and checked, do not free the spikes; reaching the transition from phase A and from phase B gives different states that do not converge (largest share 0.11 against 0.26 at k2t = 0.25, 0.12 against 0.31 at 0.5): a metastable, first-order-like transition. Next tool: parallel tempering in k2t. **Update (README S18):** parallel tempering built and checked, but no replica makes a round trip: no coupling, overall coupling strength (down to pure entropy) or volume gives a mixing end, and a multicanonical bias in the slice-volume spread and tempering in the volume constraint fail too. The slice-volume arrangement is effectively non-ergodic under these updates. Next: genuinely 4D local moves (cubical bubble moves that keep the foliation) that pass volume between slices in one step, as CDT's mixed moves do. **Update (README S19):** a 4D cluster slide (a tower of straddle pairs moved to the neighbouring slice in one update) is built, checked and balanced (three update mixes agree; it improves mixing in small histories), but the profile stays frozen at T = 10, N4 = 2000 and the hysteresis remains: a big slice's volume sits in net moves, which only single-move shifts can move, at a cost of tens in action. Remaining: a 4D move reorganizing net moves across two consecutive steps, or an action whose elementary updates cost order one. **Update (README S20):** a prism coupling δ (CDT's asymmetry counterpart) makes single shifts cost order one; the dynamics then mix, starts from phases A and B converge (to the condensate at δ = −4), and a first-order transition from a moving condensate to a flat, nearly static history sits at δ ≈ −6.7. No extended blob. Layer moves (one move ↔ nine, two ↔ eight, three ↔ seven) exist for every move type (exhaustive search); not yet in the engine. Open: the (k2t, δ) plane near the transition.
- **Pass.** A de Sitter-like phase with `d_H = 4` and a spectral dimension running from 4 toward 2, as in CDT. **Kill.** Only crumpled or branched-polymer phases.

### Phase 12. Quantum amplitudes and the Newtonian limit

- The hinge bits as the labels of a 4D state sum (in spin-foam models the area quanta sit on the triangles of the 4D triangulation, which are the hinges of 4D Regge calculus); the Newtonian potential of a defect from the walk on the substrate. **Hypothesis** throughout until Phases 8–11 pass.

## 4. Order and cost

| Phase | Depends on | Size of the computation | First target |
|---|---|---|---|
| 1 | — | exact cover on a few surfaces, seconds to minutes per flip | octahedron, bipyramid, random 10-vertex sphere |
| 2 | 1 | Monte Carlo, hours | `gamma_str` at the Ising point |
| 3 | 1 | free fermions, minutes | Born–Oppenheimer `Gamma` on the Hat Trick ball |
| 4 | 1, 3 | quantum 6j symbols, small | one flip of the tetrahedron and of the octahedron |
| 5 | 1 | flip sequences on large spheres | one deficit pair |
| 6 | 1, 3 | free fermions, minutes | `delta S / delta K` for 10 to 100 regions |
| 7 | 1–6 | — | decision |
| 8 | — | exact cover around one hinge, minutes to hours | `k = 3` and `k = 5` |
| 9 | 8 | exact cover on small 3-manifolds | the tesseract boundary |
| 10 | 9 | as Phase 1 | one move |
| 11 | 10 | Monte Carlo, days | `d_H` |
| 12 | 11 | — | — |

Phases 1 and 2 first: Phase 1 is the structural gap the paper names first, and Phase 2 is a pass/fail test against exactly known numbers. Phase 8 can run in parallel with the 2+1 track, since it needs only the Chair44 geometry: it decides early whether the 3+1 track has a substrate at all.

## 5. Corrections to the paper that follow already

- "Of the scales only `g` follows from the geometry": the corner fermions now give `J` and a part of `g` (`qwla/CORNER_MAJORANA.md`).
- "No Newtonian limit": correct, and expected, in 2+1; the paper should say that the target theory has none.
- Section 10, "a model with both readings is not constructed": the corner model is a candidate bridge (Phase 3).

## 6. Reading

- S. Deser, R. Jackiw, G. 't Hooft, *Three-dimensional Einstein gravity: dynamics of flat space*, Ann. Phys. 152, 220 (1984).
- H.-J. Matschull, M. Welling, *Quantum mechanics of a point particle in 2+1 dimensional gravity*, arXiv:gr-qc/9708054.
- V. G. Turaev, O. Y. Viro, *State sum invariants of 3-manifolds and quantum 6j-symbols*, Topology 31, 865 (1992).
- D. Pranzetti, *Turaev–Viro amplitudes from 2+1 loop quantum gravity*, arXiv:1402.2384.
- V. A. Kazakov, *Ising model on a dynamical planar random lattice: exact solution*, Phys. Lett. A 119, 140 (1986); D. V. Boulatov, V. A. Kazakov, Phys. Lett. B 186, 379 (1987).
- K. Wagner, *Bemerkungen zum Vierfarbenproblem*, Jahresber. DMV 46, 26 (1936): 2–2 flips connect the triangulations of the sphere with a given number of vertices.
- I. Tsiokos, *A strongly aperiodic monotile in three dimensions*, arXiv:2609.19214; F. Flicker, *Matching rules for a three-dimensional strongly aperiodic monotile*, arXiv:2609.23783.
- T. Regge, *General relativity without coordinates*, Nuovo Cimento 19, 558 (1961).
- J. Ambjørn, J. Jurkiewicz, R. Loll, *Reconstructing the universe*, Phys. Rev. D 72, 064014 (2005), arXiv:hep-th/0505154; *The spectral dimension of the universe is scale dependent*, Phys. Rev. Lett. 95, 171301 (2005), arXiv:hep-th/0505113.
- G. 't Hooft, *Causality in (2+1)-dimensional gravity*, Class. Quantum Grav. 9, 1335 (1992): the polygon model.
