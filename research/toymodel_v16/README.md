# toymodel_v16: moving curvature (Phase 1 of `PLAN_2PLUS1_GRAVITY.md`)

Plan: `../../PLAN_2PLUS1_GRAVITY.md`. Labels: **Exact**, **Numeric**, **Definition**, **Hypothesis**, **Negative**. Needs `../toymodel_v13`. Nothing here is a derivation of gravity.

## S1: the 2–2 Pachner flip acts on the register (`t16_pachner.py`, 4 checks)

The register of v13 S9 holds one bit per vertex of a triangulated surface `G`, and its holes are cone points of deficit `60 (6 - deg)` degrees that never move. The 2–2 flip of an edge `ab` with faces `abc`, `bad` replaces them by `adc`, `bcd`: `a` and `b` lose a degree, `c` and `d` gain one, so 60 degrees of deficit move from `c`, `d` to `a`, `b`, and the total, `360 chi`, is unchanged. A flip is legal when `cd` is not already an edge and `a`, `b` keep degree at least 3.

Kites are named combinatorially, so a kite in a face the flip leaves alone has the same name before and after. For every tiling of `G`, the tilings of `G'` that cut the kites of the untouched faces in the same way were listed. Results (**Exact**, all 66 legal flips of the five surfaces with flips, all tilings; about 30 minutes):

| surface | vertices | tilings | legal flips | all pass |
|---|---|---|---|---|
| bipyramid | 5 | 32 | 3 | yes |
| octahedron | 6 | 64 | 12 | yes |
| random sphere | 10 | 1024 | 18 | yes |
| torus | 7 | 128 | 0 (the 1-skeleton is K7) | — |
| genus 2 | 11 | 2048 | 3 | yes |
| icosahedron | 12 | 4096 | 30 | yes |

* **F1, a bijection.** Every tiling of `G` agrees away from the two faces with exactly one tiling of `G'`, and conversely. A flip is a permutation of the `2^|V|` tilings: a unitary.
* **F2, the bits ride along.** `sigma'_p = sigma_p` at every vertex. A ring's two states differ in every hat, so any face of `p` that the flip keeps decides its bit, and `a`, `b`, `c`, `d` each keep one.
* **F3, the vertex law follows the triangulation.** `V'(sigma) - V(sigma) = sigma_a sigma_b - sigma_c sigma_d`: the edge `ab` leaves the sum `sum_<pq> sigma_p sigma_q` and `cd` enters it.
* **F4, Gauss–Bonnet.** Degrees change by `(-1, -1, +1, +1)` at `(a, b, c, d)` and the total deficit stays `360 chi`.

**Reading.** On `bigoplus_G C^(2^|V|)` the flip is `|G, sigma> -> |G', sigma>`. The geometry now has a move that changes curvature, locally and unitarily, with the matter bits carried along, and the coupling graph of the vertex law is the triangulation itself. That is a dynamical triangulation with an Ising spin on every vertex, the model of Phase 2, and the paper's "the holes never move" (Section 4, Section 11) no longer holds for this space.

**Limits.** The flip moves deficit in units of 60 degrees between neighbours, and a deficit pair, not a single deficit: a flip lowers two cone angles and raises two. Degrees stay between 3 and 12 because rings exist for holes of 2 to 12 kites (v13 S7); flips that would leave this range are not tested. The amplitude of a flip is a **Definition** until Phase 3 computes it from the matter.

## S2: Ising spins on dynamical triangulations, the register's weight, and Kazakov's exponents (`dt_ising.c`, `t16_dt_ising.py`; to be run)

S1 makes `exp(-beta V(sigma))` over triangulations and bits a spin model on a dynamical triangulation. With `s = 2 sigma - 1` and `K = beta / 4`,

    -beta V - g sum_p (1 - sigma_p) = K sum_<pq> s_p s_q + sum_p (K deg_p + g/2) s_p + const ,

so the register is **not** plain Ising: every spin feels a field proportional to its vertex's degree. `g = -3 beta` removes the mean and leaves `K (deg_p - 6) s_p`: each spin is coupled to the curvature of its own vertex (`deg - 6 = -deficit / 60 degrees`). `dt_ising.c` samples three variants (2–2 flips with degrees in `[3, 12]`, a Wolff cluster and a Metropolis sweep of the spins):

| variant | weight | expected at `K_c` (finite-size scaling in the number of vertices `N`) |
|---|---|---|
| A | `K sum s s` on dynamical triangulations | Boulatov–Kazakov: `<|m|> ~ N^(-1/6)`, `chi ~ N^(2/3)` (from `beta = 1/2`, `gamma = 2`, `nu d_H = 3`) |
| B | A plus the curvature field `K (deg - 6) s` (the register) | the same as A if the field is irrelevant: this is the test |
| Q | `K sum s s` on one frozen random triangulation | Onsager: `<|m|> ~ N^(-1/16)`, `chi ~ N^(7/8)` |

**Smoke run (Numeric, N = 125 to 1000, short; not a result).** `dt_ising test` checks the triangulation after thousands of flips (degree sum `6N - 12`, neighbours, orientations). A crosses near `K = 0.242`, Q near `0.264`. B does not look like A: it orders already near `K = 0.05`, its degree spread grows with `K` (`<|deg - 6|>` from 2.11 to 2.20, A's stays 2.12), and for `K >= 0.18` `|m|` stays at 0.3 to 0.6 with `U` near 2/3. The reading is **spin–curvature segregation**: up-spins gather on high-degree vertices, and the fixed sum of the degree excess (`-12` on the sphere) sets their share. If the full run confirms it, the register's own weight is not in the 2D-gravity Ising class, and Phase 2 fails for B in an informative way: the bits are not matter on the geometry but are bound to its curvature.

**To run (about 40 CPU-hours; about 5 hours on 8 cores):**

    python3 t16_dt_ising.py --run --jobs 8          # N = 250 .. 8000, 13 couplings per variant, 4 seeds, 20000 sweeps
    python3 t16_dt_ising.py --analyse               # results_dt_ising.json and fig_dt_ising.png (commit these two; data/ is ignored)

Options: `--sizes 250,500,1000,2000,4000` (drop 8000 to cut the time by about 2.5), `--seeds 2`, `--variants A,B`, `--kmin/--kmax/--nk` per run. Runs already in `data/` are skipped, so a scan can be resumed.

## S3: curvature on a hinge of the 3D einstein (`t16_hinge.py`; Phase 8)

In 3D the curvature of a piecewise-flat space sits on edges. In a cube complex an edge with `k` cubes around it has deficit `(4 - k) 90` degrees. The question is whether the decorated Chair44 (Tsiokos, arXiv:2609.19214), whose pyramids force its aperiodicity, can cover the neighbourhood of such an edge.

**Construction (Definition).** `k` quadrant prisms glued cyclically about the z-axis, with flat charts of three consecutive wedges. A chair never reaches the absent fourth quadrant of a chart, so every chair lies in at most two wedges and is a flat placement. Two chairs fit when their pyramid apexes coincide on every unit face they share, the test by which `chair44_independent/c44core.py` reduces 2388 candidate contacts to the 44-contact atlas. The test is face-local and is encoded face by face in SAT (CaDiCaL), with the apexes carried between wedge frames along paths that never go round the axis. Two variants: **edge** (every cell covered, curvature on the edge alone) and **column** (the `k` cells along the edge open in every layer, the 3D analogue of the 2D register's hole). The question is a local cover: every cell with `max(x, y) < R - 1` and `1 <= z < H - 1` exactly once.

**Checks.** Every solution is re-checked face by face with a separate route: each chair's pose is carried into its neighbour's chart by pose composition through the shared face, and the apex sets of `c44core.Geometry.apexes` are compared. Chairs that touch on both sides of the axis have no single relative pose (their frames differ by the holonomy), so a face-by-face test is the only meaning a contact has there. Negative control: with the pyramid rule off, 128 of 141 shared faces fail the check. All solutions below pass with no failing face.

**Results (Exact for the unsatisfiable cases; local existence for the satisfiable ones).**

| `k` | deficit | edge (`R = 5, H = 6`) | column (`R = 5, H = 6`) |
|---|---|---|---|
| 3 | +90 | covered (also at `R = 7, H = 8`) | **impossible** |
| 4 | 0 | covered | covered |
| 5 | −90 | covered (also at `R = 7, H = 8`) | **impossible** |
| 6 | −180 | covered | **impossible** |
| 7 | −270 | covered | **impossible** |
| 8 | −360 | covered | covered |
| 12 | −720 | — | covered |

* **A bare hinge carries curvature of either sign.** For odd `k` every chair of the solution lies inside one wedge, and the pyramids fit across all `k` wedge boundaries.
* **An open column needs `k` divisible by 4**, i.e. a deficit that is a multiple of 360 degrees: the hole is allowed only where the space is a branched cover of flat space. An unsatisfiable case is a genuine obstruction: every chair that covers an inner cell lies in the `R = 5, H = 6` box, so no larger region can be covered either.
* **No two-state sleeve (Numeric).** Distinct sets of chairs on the cells next to the axis, by blocking clauses: at least 274 for `k = 3` and one inner layer, and the cap of 300 everywhere else (`k = 3, 4, 5`, one or two inner layers). Local covers are far from unique, unlike the 2D ring with exactly two states. The hierarchy is not forced in a finite neighbourhood; whether closed 3-manifolds force a register is Phase 9.

**Reading.** Phase 8 passes on coverage: the 3D einstein can carry curvature on hinges of every degree tested, so the 3+1 track has a substrate. It does not yet give a register: one bit per hinge is not what the local covers show. The parallel with 2D is close but inverted. In 2D an open hole was needed at odd cone points, and an even one (480 degrees) could be covered. In 3D a bare hinge of any degree can be covered, and an open column only at multiples of 360 degrees.

## S4: the 3D einstein on closed 3-manifolds, and a trit register (`t16_closed3.py`; Phase 9)

**The engine (Definition).** A complex is a list of unit cubes by their doubled centres in R^3 or R^4 and their three spanning axes. Cells are neighbours when they have a face centre in common, and crossing a face carries directions by the face normals (the parallel transport of the piecewise-flat metric). A chair is placed wherever its 2x2x2 box unfolds without ambiguity around its missing corner (24 proper frames of every anchor cell). The pyramids are compared face by face in absolute in-face coordinates plus the signed offset across the face, so no global frame is used. A face counts as interior to a chair only if it is interior to the chair's own box. A chair that touches a periodic image of itself is checked like any other contact. (An earlier version treated every face between two of a chair's own cells as interior, and on tori of 7 cells it let the decorated chair tile periodically; the search over lattices exposed it.)

**Checks (Exact).**
* An open flat box of side 6 is covered, and every touching pair passes `c44core.Geometry.fits` with global poses. With the pyramid rule off, 34 of 34 touching pairs fail it.
* **Strong aperiodicity, computed.** Six tori `R^3 / L` of volume 7 and 14 that bare chairs tile, found by a search over Hermite normal forms (all 8 bare-tileable lattices of volume 7 and 82 of volume 14 were tried): the decorated chair tiles none of them, as it must, since a tiling of a torus lifts to a periodic tiling of space.
* On tori, every solution is re-checked by lifting each pair of chairs that share a face into R^3 and running `fits`. A bare solution fails that check on 96 of 168 faces.

**Closed curved 3-manifolds without holes: no tiling.** The boundary of a 4-box `a x b x c x d` is a cube complex of S^3 whose 32 box edges are hinges of degree 3. A chair has 7 cells, so the cell count `2(bcd + acd + abd + abc)` must be divisible by 7; the six smallest such boxes were tried. Bare chairs tile only `2x3x4x5` (308 cells), and the decorated chair does not tile even that one (re-checked after the orientation fix of S8: still none). (The cube `n^4` needs `n = 7`, 2744 cells; that case did not finish in 30 minutes and is left to `--large`.) This matches 2D: hats do not tile closed surfaces without holes either.

**A register on the flat 3-torus: one trit per hole (Exact).** Leave open 2x2x2 blocks of cells at the points of `4 Z^3` (the 8 cells around a lattice vertex):

| torus | open blocks | cells | decorated tilings | bare tilings |
|---|---|---|---|---|
| 4x4x4 | 1 | 56 | **3** | at least 1000 |
| 8x4x4, 4x8x4, 4x4x8 | 2 | 112 | **9** | — |
| 12x4x4 | 3 | 168 | **27** | — |
| 8x8x4 | 4 | 224 | **81** | — |
| 8x4x4, blocks at `(0,0,0)` and `(4,2,2)` | 2 | 112 | **0** | — |

Every tiling passes the lifted check (up to 672 shared faces, none failing). So the tilings are `3^(number of holes)`: **one trit per hole**, the holes independent, as the 2D register is one bit per cone point. A 4x4x4 cube with a 2x2x2 corner open is exactly a superchair, the first supertile of 8 chairs. So each cell of `4 Z^3` with its hole is a superchair, the hole is its missing corner, and the holes must sit on the superchair lattice (the offset arrangement has no tiling). The three states are presumably the three rotations by 120 degrees about the body diagonal, which map the domain to itself: the chair's own three-fold symmetry, broken by its pyramids and restored as a choice. This is an **Argument**, not yet checked state by state.

**The curved version fails (Exact). Withdrawn: see S8.** ~~The tesseract boundary with `n = 4`, with every cell that touches one of its 16 vertices left open (4 cells per vertex, against 8 at a flat vertex), has 448 cells. Bare chairs tile it, and the decorated chair does not.~~ This came from a bug in `tesseract_complex`: half the facets carried the opposite orientation, so their placements were mirror chairs. With the facets oriented consistently the decorated chair tiles it, with exactly `3^8 = 6561` tilings.

**Reading.** Phase 9 gives a 3D register, a trit per hole on the superchair lattice, the analogue of the 2D bit per cone point. But it is flat: the curvature that the 2D register carried at its holes is absent here, and the one curved closed complex with holes that bare chairs tile is not tiled by the decorated chair. (Superseded: S5 to S8 tile curved space of every sign, and the tesseract result was a bug, S8.) Open: whether a curved hole compatible with the superchair hierarchy exists (a hole at a hinge of degree 8, the only non-flat degree that S3 allows an open column at; or larger curved complexes), what the three states are, and whether the trits carry an interaction law like `V(sigma) = 7|F| - sum sigma_p sigma_q`.

## S5: what the trits are, the law that couples them, and the register on curved space (`t16_trits.py`, `t16_closed3.py`)

**The three states (Exact, `t16_trits.py` T1).** The three tilings of the 4x4x4 torus with one hole are one orbit of the rotation by 120 degrees about the body diagonal of the hole, the cyclic permutation `(x, y, z) -> (z, x, y)`, which carries tiling 0 to 2, 2 to 1 and 1 to 0. All three cut the cells into the **same** 8 chairs. They differ only in how each chair is turned about its own three-fold axis, all 8 together. A bare chair is symmetric under that rotation, and the pyramids are not. So the trit is the orientation of the decoration of one superchair, and no count made of cells alone can see it.

**Independence (Exact, T2).** Placing one of the three fillings in every superchair, in all `3^h` ways, gives tilings whose every shared face passes the lifted pyramid check: all 81 assignments on 8x8x4 and 60 random ones on 8x8x8.

**The law (Exact, T3).** Of the 24 contact classes of the atlas (the 44 contacts up to swapping the two chairs), the substitution hierarchy uses 17 (the same at depths 2, 3 and 4). Between two neighbouring superchairs only 6 classes occur, and one of them is outside the hierarchy. On a plane between superchairs `i` and `j` along axis `a` (x = 0, y = 1, z = 2), that class occurs on exactly

    12 faces  if  t_i = t_j != a ,     and on none otherwise ,

so the number of faces with a contact outside the hierarchy is

    N_def(t) = 12 * sum_a sum_<ij> along a  [ t_i = t_j != a ] :

an anisotropic three-state Potts coupling. Equal neighbours cost 12 unless their common trit is the one that labels the axis of the bond, which is what a trit is: a rotation that permutes the axes. It is the 3D counterpart of the 2D law `V(sigma) = 7|F| - sum sigma_p sigma_q`. Checked on 2-superchair tori along each axis (all 9 assignments each) and against direct counts on 8 random assignments of 8x8x8 (8 of 8 agree). On 8x8x8, 234 of the 6561 assignments have `N_def = 0`.

**The register on curved space (Exact, `t16_closed3.py`).** A branched double cover: two copies of the 8x4x4 torus glued crosswise along a slit between two z-lines. Each line becomes a hinge of degree 8 (deficit −360 degrees), the one non-flat degree at which S3 allows an open column. The lattice points on the lines get curved holes, every cell touching the point (16 cells, against 8 at a flat point).

| complex | cells | decorated tilings | faces across the cut |
|---|---|---|---|
| unbranched control (two flat tori) | 224 | 81 | 0 |
| branched, holes on the hinges | 224 | **81** | 24 |
| branched, 8x4x8, holes on the hinges | 448 | **6561** | 48 |
| branched, hinges away from the holes | 224 | **81** | — |

Every face of every tiling checked passes an independent check: each chair is unfolded into R^3 by walking its own cells and `c44core.fits` is run on every shared face. A bare solution fails it on 212 of 336 faces. So the register counts one trit per superchair (224 / 56 = 4, 448 / 56 = 8), on space with negative curvature as on flat space. The positively curved test of S4 (the tesseract boundary, hinges of degree 3) still has no decorated tiling.

**Curvature enters the law (Numeric).** Over the 81 tilings, the number of faces with a contact outside the hierarchy ranges over 48 to 96 in the unbranched control and over **36 to 96** in the branched cover, with 24 such faces at the cut in 18 tilings. The branch cut makes superchairs of different sheets neighbours, and the lowest count falls from 48 to 36. Read as an energy, the trits are coupled to the curvature. The form of the law on the cover is not yet fitted.

## S6: the law on curved space, positive curvature, and the term the law induces (`t16_regge.py`, `t16_orbifold.py`)

**Correction to S4 and S5: what a superchair is (Exact, `t16_regge.py` R1).** The 8 chairs that change together fill the 4x4x4 cube `[1, 5)^3 + 4 Z^3` **minus its 8 corner cells**, not a chair scaled by 2. A hole, the 2x2x2 block at a point of `(1 + 4 Z)^3`, is a vertex of this cube lattice and takes one corner cell from each of the 8 cubes that meet there. So the holes sit at the vertices of the lattice of superchairs, as the 2D register's holes sit at the vertices of its triangulation. S4's "each hole is the missing corner of a superchair" is wrong; the counts are unchanged.

**The trit is a director (Exact, R1).** Filling `t` is invariant under 8 rotations of its cube about the cube's centre, the quarter turns among them about axis `t` (x, y, z for t = 0, 1, 2). The 24 rotations of the cube permute the three fillings as they permute the axes: the 120 degree rotation of S5 cycles them, a quarter turn about z swaps x and y, a half turn about any axis fixes all three. The trit is the axis of its superchair's four-fold symmetry, an unoriented direction.

**The law on curved space (Exact, R2).** Every face between chairs of two different superchairs lies on a plane of the cube lattice (12 per 4x4 plane, the four corner faces bordering holes), and its contact is outside the hierarchy exactly when the two directors are equal and perpendicular to the face:

    N_def(t) = sum over faces f between superchairs A(f), B(f)  [ t_A = t_B  and  t_A != axis(f) ] .

On a flat torus this is S5's `12 [t_i = t_j != a]` per plane. On covers it was checked tiling by tiling (superchairs found by walking inside each cube, their trits read from the rotations of their chairs, `c44core.fits` re-run on every face of the first tilings):

| cover (`Cover`: N sheets of a torus, slits shift the sheet) | hinges | tilings | faces between superchairs | N_def | law |
|---|---|---|---|---|---|
| 2 sheets of 8x4x4, unbranched | — | 81 | 144 | 48..96 | every tiling |
| z hinges through holes | 2 x degree 8 (−360) | 81 | 144 | 36..96 | every tiling |
| x hinges, y hinges through holes | 2 x degree 8 | 81 each | 144 | 36..96 | every tiling |
| z hinges on cube faces, slit on a cube plane | 2 x degree 8 | 81 | 144 | 36..96 | every tiling |
| z hinges on cube faces, slit through the cubes | 2 x degree 8 | 81 | 144 | 36..96 | every tiling |
| z hinges at a hole and a cube face, half a plane | 2 x degree 8 | 81 | 144 | 42..96 | every tiling |
| z hinges through cube interiors | 2 x degree 8 | **0** | — | — | — |
| 3 sheets, z hinges through holes | 2 x degree 12 (−720) | 729 | 216 | 60..144 | every tiling |

So the fit asked for in S5 has no term in the deficits. The cover changes only which superchairs meet across each face; the number of such faces is that of the unbranched cover, and no term sits on the hinges. A slit that covers part of a plane splits that plane's 12 faces between the pairs that now meet across them (on one cover the 48 faces of four y planes go 10, 10, 2, 2 to self-bonds and 4, 20 to two bonds across the cut), each part with the same Potts form. S5's minimum of 36 against 48 is a finite-size effect: on the 4-periodic directions a superchair is its own neighbour, and the cut replaces two such self-bonds by one bond between different superchairs. Where curvature may sit: hinges of degree 8 on the 2-skeleton of the cube lattice (through holes, on cube faces) keep the register; one through the interiors of cubes kills it.

**Positive curvature (Exact, `t16_orbifold.py`).** The flat orbifolds `T^3 / G`, G generated by rotations of order 2 or 4 about lines of the cube lattice and the translations of the torus, are closed spaces whose curvature is positive and sits on hinges of degree 2 (+180 degrees) and 1 (+270). A tiling of `T^3 / G` is a tiling of the torus that G maps to itself, found by SAT with `x_k = x_g(k)`; with the cube-lattice vertices open, G permutes the `3^h` tilings of S4 (the rules are invariant under proper rotations), and invariant ones exist unless a superchair fixed by G carries a director its stabilizer moves. Every tiling found passes S4's lifted check on the torus and is checked to be G-invariant; a bare invariant tiling fails the check on more than half its faces.

| space | G, axes | hinges | cells | decorated tilings |
|---|---|---|---|---|
| pillowcase x circle | half turn about z, through the holes, 8x4x4 | 4 x degree 2 (+180) | 56 | **3** |
| pillowcase x circle | same, 8x8x4 | 4 x degree 2 | 112 | **9** |
| pillowcase x circle | half turn, axes on cube faces | 4 x degree 2 | 112 | 9 |
| pillowcase x circle | half turn, axes through cube centres | 4 x degree 2 | 112 | 81 |
| S^2(4,4,2) x circle | quarter turn about z, through the holes | degree 1 (+270) x 2, degree 2 | 56 | **3** |
| S^2(4,4,2) x circle | quarter turn, axes through cube centres | same | 56 | 3 |
| **3-sphere**, the double of a superchair cube | half turns about x and y, through the holes | the cube's 12 edges, degree 2 | 112 | **9** |

The last is the orientation double cover of the cube `[1, 5]^3` with mirror faces, `R^3 / G` with G the index-2 rotation subgroup of the reflection group of the cube. It is a 3-sphere: every translation of G is a product of two half turns about parallel axes, so G is generated by elements with fixed points and the underlying space is simply connected (Armstrong), and its local groups (cyclic on edges, the Klein four-group at vertices) leave it a manifold. It is two superchairs glued along their boundary, the 8 holes at the cube's vertices, curvature +180 degrees on its 12 edges, one director per superchair. The smallest closed positively curved space tiled is one superchair (56 cells, 3 tilings). The quarter-turn quotient through cube centres has 3 tilings, not 81: a superchair fixed by the quarter turn must have its director along z. With the axes off the cube lattice (through (0, 0)) the register holes are not invariant, and none of the 64 invariant patterns with one open corner per 4-cube (all tiled by bare chairs) is tiled by the decorated chair. Hinges of degree 3 (+90 degrees) cannot come from a quotient by rotations (270 degrees is not 360/n); S8 tiles them directly on the boundary of the 4-cube.

**What the law induces (Numeric, R3).** With the law as the energy and the trits summed over at inverse temperature beta, the free energy per layer of superchairs along z hinges is exact by transfer matrices (up to 3^16 states; orbifolds as one site per orbit of superchairs, energies divided by |G|, directors twisted by G). Its excess `dF` over flat space of the same volume (the unbranched cover, or the torus divided by |G|) belongs to the hinges. As beta grows `dF` tends to minus the excess entropy of the ground states, whose energy is 0 in every case but one:

| hinges (all along z) | deficit each | base (superchairs) | dF per hinge per layer, beta = 0.1 | beta -> infinity |
|---|---|---|---|---|
| cover, through holes | −360 | 2x2 / 4x2 | +0.111 / +0.112 | +0.194 / +0.163 |
| cover, through holes | −720 | 2x2 | +0.178 | +0.336 |
| pillow, through holes | +180 | 2x2 / 4x2 / 4x4 | −0.038 / −0.051 / −0.071 | −0.049 / −0.062 / −0.074 |
| pillow, through cube centres | +180 | 2x2 / 4x2 / 4x4 | −0.47 / −0.49 / −0.52 | −0.28 / −0.31 / −0.34 |
| pillow, on cube faces | +180 | any | frustrated | ground energy 12 per layer |
| quarter turn, through holes (all three hinges together) | +270, +180, +270 | 2x2 / 4x4 | +0.306 / +0.289 | +0.561 / +0.618 |

* Through the holes, with a holonomy that fixes every director (covers, half turns), `dF ~ −kappa * deficit`, with `kappa` between 0.016 and 0.031 per radian per layer over these sizes and not converged (0.026 for −360 degrees on 4x2, 0.027 for −720 on 2x2, 0.024 for +180 on 4x4 at beta -> infinity). In form and sign that is a Euclidean Regge term, `−(1/8 pi G) sum_h l_h eps_h`, with `1/8 pi G = kappa > 0`.
* It is not universal. The same +180 degrees costs about five times more at a cube centre than at a hole, and frustrates the ground state on a cube face, where the fold of the pillowcase runs along a cube plane and a superchair meets its own image across it. A quarter turn, which swaps the x and y directors, reverses the sign. The director feels the holonomy, not only the deficit.

**Reading.** The answers to S5's open points: N_def on curved space is the flat law on the glued cube lattice, exactly, with no curvature term of its own; positive curvature is tiled, on the pillowcase, on a 3-sphere and on one superchair, with curvature on hinges of degree 1 and 2. Read as a Regge-plus-matter action, `S = −(1/8 pi G) sum_h l_h eps_h + N_def(t)`, the first term must be put in by hand: the matter induces one of the right sign only for hinges through holes with trivial holonomy on the directors, with a coefficient that is not yet a number. Open: hinges of degree 3; the size dependence of `kappa`; moves that carry deficit between hinges (step 10).

Run: `python3 t16_regge.py --tests-only` (about 3 minutes; full run about 40 minutes, `results_regge.json`, the 3^16-state transfer matrices need about 8 GB) and `python3 t16_orbifold.py --tests-only` (about 3 minutes; full run about 25 minutes, `results_orbifold.json`). Both need the `spectre` repository beside this one, as S3 to S5 do.

## S7: moves that carry curvature (Phase 10, `t16_moves.py`)

On a 2-sheeted cover a slit ends in two hinges of degree 8 (−360 degrees). Lengthening the slit by one column of cells moves one hinge by one cell, and a slit of length 0 is flat space, so the first step creates a pair. Unlike the 2D flip (S1), which moves deficit in pairs, this moves a single hinge. All tilings of every complex were listed (SAT); the torus is 8x4x4 with the cube-lattice vertices open.

**Where a hinge may be (Exact, M2).** With `(u, v) = (x − 1, y − 1) mod 4` the place of a z-hinge in its cube:

| place | tilings | |
|---|---|---|
| `u` and `v` both odd | 0 | the hinge passes through the interior of a chair's 2x2x2 box (each chair is one such box of its cube minus the cube's corner cell) |
| `(2, 2)`, the centre line of the cube | 27 | the cube's two sheet copies merge into one superchair of 112 cells with 3 states |
| any other | 81 | free |

Checked for slits in the planes y = 1, 2, 3, 4 with the far hinge at every x (32 complexes, one of them per plane a whole-plane twist with no hinges, which always has 81).

**The moves (Exact, M1, M4, M5).**

* **Along a cube plane (y = 1) a move is the identity.** For every slit length the tilings are the same sets of placements as in flat space: chairs never cross a cube plane, and any two superchairs fit across it whatever their directors. Every face of the 81 tilings, re-checked on the cover with a slit of length 3, passes the unfolded `c44core.fits` check (1620 of them across the cut).
* **Through the cubes, a move between free places is a local bijection.** Every tiling before agrees, away from the 16 or 24 cells whose faces are re-glued, with exactly one tiling after, and conversely (slits in y = 2, ends 1 → 3 → 5 → 7; y = 3, ends 1 → 2 and 4 → 5), the directors carried along.
* **Reaching the centre of a cube is a projection.** Of the 81 tilings exactly the 27 in which the cube's two sheet copies have equal directors continue, and after the move the copies are one superchair of 112 cells carrying that director (9 tilings for each). The move is `P = sum_t |t t><t t|`, and the move out again is its adjoint (each of the 27 continues uniquely, 54 tilings after it have no partner). A hinge of −360 degrees through the centre of a superchair fuses two trits into one.

**What moving a hinge costs (Numeric, M3).** By the face law the energy of each trit configuration changes only on the re-glued faces. Summed over the trits (transfer matrices along z, 3x2 superchairs, 12 sites), the free energy per layer of a slit rises in steps, one each time the slit enters a new superchair, by about 0.21 per superchair at beta = 0.1, up to the value of the whole-plane twist. This is not a tension: with a y-period of 3 superchairs instead of 2 the slit lowers the free energy (−0.10 per superchair at beta = 0.1, −0.61 as beta → infinity). A slit makes a region whose period across the cut is doubled, and the cost follows the parity of the period, an odd period frustrating the directors on flat space and its double relieving them. So on these sizes the matter exerts no measurable force on a hinge beyond finite-size effects.

**Reading.** Phase 10 passes in its first form: a single hinge of −360 degrees moves on the register, freely and unitarily on a grid of lines of spacing 2 cells (every line with an odd coordinate), and pairs are created and annihilated from flat space. Two places are special: the interiors of the chairs' boxes, which curvature cannot enter, and the centre lines of the superchairs, where the move is a projector that fuses two trits. The 2D analogue was a flip that moved deficit in pairs; here deficit moves alone. Open: moves of positive curvature (orbifold hinges cannot move continuously; their axes are fixed by the group) and moves of hinges along other axes that would let hinge lines bend and meet.

Run: `python3 t16_moves.py --tests-only` (about 6 minutes; full run about 10 minutes, `results_moves.json`).

## S8: the register on every closed cube complex; hinges of degree 3 (`t16_cubecx.py`)

**A bug and its fix.** `tesseract_complex` gave every facet of the 4-box boundary the axes `e_j` in increasing order. As the boundary of the 4-box a facet is oriented when (outward normal, axes) is a positive basis of R^4, which holds for half the facets only: 96 of the 384 directed faces of the `n = 2` boundary flipped the orientation. Placements are made only in frames proper for each cell's own axes, so in the other half of the facets every placement was a mirror chair. The decorated chair is chiral and the bare chair is not, so bare chairs still tiled while the decorated chair could not. Two axes are now swapped in those facets (0 of 384 flip). Affected: S4's tesseract with open vertices (now tiled) and S4's hole-free 4-box boundaries (re-run: still no decorated tiling of `2x3x4x5`, the only one bare chairs tile). Not affected: tori, covers and orbifolds (one frame everywhere) and S3's hinges (wedges built by proper rotations).

**Hinges of degree 3 (Exact).** The boundary of `[0, 4]^4` with its 16 vertices open (448 cells; 8 cubes, 32 edges of degree 3, +90 degrees) has exactly `3^8 = 6561` decorated tilings. In the one SAT tiling examined no chair crosses a cube, and it is the constructed tiling below for its directors.

**The register on every closed cube complex (Exact: a construction, verified).** Let K be a closed oriented cube complex. Cut each cube into 4x4x4 cells and open the corner cells at every vertex of K (one per cube at the vertex). Put in each cube one of the three flat fillings, in the cube's own frame. This is a tiling:

* every chair lies inside its cube, so only faces between cubes need checking;
* the rules are face-local (apex sets must coincide on each shared face);
* two cubes glued along a face unfold into two adjacent cubes of the flat register, and since every rotation of a cube maps a filling to a filling, the second carries one of the three fillings with some director; S4's torus has every pair of directors across every face, so every such pair fits.

So **K_4 has at least `3^(cubes of K)` decorated tilings**, whatever the degrees of its edges (any curvature of either sign), with equality on everything counted: flat tori (S4), branched covers through the holes (S5, S6), orbifold quotients through the holes (S6), the 4-cube boundary (here). Since every closed orientable 3-manifold has a cubulation (subdivide a triangulation, each tetrahedron into 4 cubes), **every closed orientable 3-manifold carries the register**. This is the 3D counterpart of the 2D Result 1, `2^|V|` hat tilings on every subdivided triangulated surface; there a bit per vertex, here a trit per cube, with the holes at the vertices in both.

Verified: the construction on the 4-cube boundary (20 random director choices) and on the boundary of a 4-box of `2 x 1 x 1 x 1` superchairs (14 cubes, 784 cells, edges of degree 3 and 4; 10 choices), every shared face re-checked with `c44core.fits` on charts unfolded across the faces (25200 faces, none failing; bare tilings fail on 596 of 672 and 1122 of 1176). The lower bound is a proof given the flat facts; equality beyond the complexes counted is not.

**The law (Exact on these samples).** N_def is S6's face law with directors carried across faces: the number of faces between cubes whose directors, carried into one chart, are the same line and perpendicular to the face (on all 30 constructions).

**Reading.** Phase 9's open item is closed: curvature of every degree is tiled, and the register exists on every closed orientable 3-manifold at the scale of a cubulation, one director per cube. The gravitational content is then in the cubulation K, the matter in the directors, and the coupling in the face law; S6's induced term and S7's moves are what is known of their dynamics. Hole-free closed complexes still have no tiling among those tried.

Run: `python3 t16_cubecx.py --tests-only` (about 2 minutes; full run about 5 minutes, `results_cubecx.json`).

