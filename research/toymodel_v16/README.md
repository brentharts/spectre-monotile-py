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

## S9: exactly one director per cube (`t16_census.py`)

S8 proved at least `3^(cubes)` tilings on every closed oriented cube complex K_4. Equality means that no tiling has a chair crossing between cubes or a cube filled otherwise, which is one SAT question, far cheaper than counting: add a clause asking for some cube in none of its three fillings. UNSAT means exactly `3^(cubes)`.

New complexes: **doubles of polycubes** (two copies of a polycube of superchair cubes glued along their boundary by the identity, the second with the opposite orientation; 3-spheres). Their edges have degree 2 (+180 degrees) where the polycube is convex and **degree 6 (−180 degrees)** at its reflex edges, a degree no earlier complex had; the tripod and the 2x2x2 cube minus one have a reflex corner, the 2x2x2 cube an interior vertex. Edge degrees are found by walking round every edge of cells.

| complex | cells | cubes | edge degrees (cell edges) | tilings |
|---|---|---|---|---|
| double of one cube | 112 | 2 | 2: 24, 4: 264 | exactly 3^2 |
| double of a 2x1x1 bar | 224 | 4 | 2: 32, 4: 536 | exactly 3^4 |
| double of an L tromino | 336 | 6 | 2: 42, 4: 804, 6: 2 | exactly 3^6 |
| double of a 2x2x1 square | 448 | 8 | 2: 40, 4: 1084 | exactly 3^8 |
| double of a T tetromino | 448 | 8 | 2: 52, 4: 1072, 6: 4 | exactly 3^8 |
| double of a 3D corner (tripod) | 448 | 8 | 2: 54, 4: 1068, 6: 6 | exactly 3^8 |
| double of a 2x2x2 cube | 896 | 16 | 2: 48, 4: 2184 | exactly 3^16 |
| double of a 2x2x2 cube minus one | 784 | 14 | 2: 54, 4: 1896, 6: 6 | exactly 3^14 |
| boundary of the 4-box 1x1x1x1 superchairs | 448 | 8 | 3: 64, 4: 1056 | exactly 3^8 |
| boundary of the 4-box 2x1x1x1 superchairs | 784 | 14 | 3: 80, 4: 1872 | exactly 3^14 |
| boundary of the 4-box 2x2x1x1 superchairs | 1344 | 24 | 3: 96, 4: 3240 | exactly 3^24 |
| boundary of the 4-box 3x1x1x1 superchairs | 1120 | 20 | 3: 96, 4: 2688 | exactly 3^20 |
| 2-sheet 8x4x4 torus | 224 | 4 | 4: 552 | exactly 3^4 |
| 2-sheet 8x4x4 with slit | 224 | 4 | 4: 544, 8: 4 | exactly 3^4 |

**Result (Exact on these 14 complexes).** Every tiling is one of the director fillings: no chair ever crosses between cubes, and each cube is in one of its three fillings. So the count is exactly `3^(cubes of K)`, for edges of degree 2, 3, 4, 6 and 8, on complexes of up to 24 cubes (1344 cells), with all four director constructions also confirmed as tilings by the solver. Conjecture: equality holds on every closed oriented cube complex. The register of a cubulated 3-manifold is then exactly a 3-state director on each cube, and its energy, by S6 and S8, is

    N_def(t) = 12 * sum over faces F of K between cubes A, B   [ t_A = t_B (carried across F) and perpendicular to F ] ,

a director model on the dual graph of K, 12 chair faces per face of K.

**A fix in the face encoding.** `exposed` named a face by its pair of cells, which merges faces when two cells share more than one (a cell and its mirror along an edge of a doubled polycube; small tori). Faces are now named by their two sides, (cell, outward direction) each. The merge could only over-constrain, so it never produced a false tiling; S4's negatives were re-run with the fix and stand (the six hole-free tori of volume 7 and 14 and the hole-free 4-box boundaries are still not tiled), and every other suite passes unchanged.

Run: `python3 t16_census.py --tests-only` (under a minute; full run about 5 minutes, `results_census.json`).


## S10: dynamical cubulations with the director register (Phase 11, stage 1; `t16_cubical.py`)

By S8 and S9 the register of a closed cube complex K is exactly a director per cube, with defect count 12 for every square of K across which the two directors agree and lie in the square. So sums over histories can be run at the scale of K, and this section builds the engine for them: a Monte Carlo over cube complexes K of the 3-sphere with directors, weighted by a Regge term plus the director energy. It is the ensemble of a spatial slice; the foliated 4D histories of the plan are stage 2.

**Moves (Exact).** The np-bubble moves of Funar (Ann. Sci. ENS 32, 1999): in the boundary of the 4-cube, the star of a facet, square, edge or vertex (1, 2, 3, 4 cubes) and its complement (7, 6, 5, 4); a move replaces a subcomplex of K isomorphic to one by the other. They preserve the parity of the number of cubes, and two cubulations of the same manifold are related by them exactly when their associated immersed hypersurfaces are cobordant (conjectured by Funar, proved by Adiprasito and Liu, arXiv:2001.01108); a run samples the move class of its start, the boundary of the 4-cube. A move is matched by labelling the template from one cube and propagating across squares; it is legal when every vertex and edge interior to the template has in K exactly its star there, and no face the replacement would create from old vertices already exists (needed for m = 5, 6, whose replacements are stars joining existing vertices). Faces are keyed by vertex sets, which excludes complexes in which two faces share all their vertices.

**Weights.** `S = −k0 V + k3 N + beta N_def + eps (N − Nbar)^2`. On a closed 3-manifold of unit cubes `E = V + 2N`, so the Regge action `−kappa sum_e eps_e`, `eps_e = (4 − deg e) pi/2`, is `2 pi kappa (N − V)`: `k0 = 2 pi kappa` is the gravitational coupling, and `k3` is tuned during thermalization to its critical value (first estimate `4 k0/3 + 2.5`). New cubes get uniform directors; detailed balance gives the acceptance `min(1, N/N' 3^(8−2m) e^(−dS))`. Director moves: Metropolis on one cube.

**Checks (Exact, `--tests-only`).**
* Grown from the 4-cube boundary to 720 cubes with every move type accepted, K stays a closed 3-manifold (every square in two cubes, every vertex link a 2-sphere, `V − E + F − N = 0`, `F = 3N`).
* Reversibility: after each applied move the inverse template matches exactly the new cubes (112 moves).
* Proposal symmetry, the assumption behind the acceptance: on 41 applied moves the number of (cube, anchor facet, labelling) choices matching the removed cubes is `m |Aut|` and the number matching the new cubes `(8 − m) |Aut|`, with `|Aut|` = 48, 16, 12, 24 for the facet, square, edge and vertex templates (the stabilizers in the symmetry group of the 4-cube).
* The director energy tracked through 6000 moves equals a fresh count.
* **Back to the chairs.** Two complexes produced by the Monte Carlo (30 and 60 cubes), oriented consistently and filled cube by cube with the fillings of their directors: all 3240 chair faces across squares pass `c44core.fits` with the chair across carried into the cube's chart, and the contacts outside the hierarchy (216, 444) equal the engine's N_def. With one cube filled by mirror chairs all 72 of its faces across squares fail. So every state of the Monte Carlo is a decorated chair tiling of a curved 3-sphere, and its energy is the tiling's defect count.

**First runs (Numeric).** Volumes 250, 500, 1000 cubes, 1000 sweeps of thermalization and 1000 of measurement (`results_cubical.json`; errors from 5 blocks, underestimates since the geometry acceptance is 0.1 to 5 percent):

| k0 | Nbar | V/N | mean edge degree | mean distance in the dual graph |
|---|---|---|---|---|
| 0 | 250 / 500 / 1000 | 1.175 / 1.119 / 1.132 | 3.78 / 3.85 / 3.83 | 7.05 / 8.94 / 11.47 |
| 4 | 250 / 500 / 1000 | 1.352 / 1.331 / 1.313 | 3.58 / 3.60 / 3.62 | 7.58 / 9.45 / 10.21 |
| 8 | 250 / 500 / 1000 | 1.387 / 1.364 / 1.352 | 3.54 / 3.57 / 3.58 | 7.41 / 8.57 / 10.19 |
| −4, 12, 16 | 500 | 1.142, 1.367, 1.380 | 3.82, 3.56, 3.55 | 8.35, 8.89, 8.83 |

* Two regimes, with a crossover between k0 = 0 and 4: fewer vertices and edges of higher degree below it, more vertices above. The mean distance grows like `N^0.35` below and `N^0.22` above between 250 and 1000 cubes; at these sizes and correlation times no Hausdorff dimension is quoted. No sign of the crumpled phase of 3D dynamical triangulations (the largest vertex star stays at 34 to 110) nor of a branched polymer (which would give `N^0.5`). *(Superseded by S11: at 1000 to 8000 cubes the spectral dimension is 1.4 to 1.8 at every k0, so the geometries are low-dimensional; these short runs were also far shorter than the correlation times.)*
* **The matter acts on the geometry.** At k0 = 4, N = 500, turning on the director energy orders the directors (defects per square 0.222 → 0.127, 0.070, 0.025, 0.0007, 0 for beta = 0.05, 0.1, 0.2, 0.5, 1) and lowers V/N from 1.331 ± 0.003 to 1.303, 1.313, 1.284, 1.268, 1.253 (mean edge degree 3.60 → 3.69): ordered matter favours fewer vertices, that is less positive curvature per edge. Above beta = 0.2 the geometry moves are rarely accepted (0.1 percent), so those points are not well sampled.

**Reading.** Stage 1 of Phase 11 is built and validated: an ergodic-within-its-class Monte Carlo over cubulated 3-spheres carrying the director register, every state of which is a decorated chair tiling, with the Regge coupling and the matter coupling as parameters. It shows two geometric regimes and a back-reaction of the matter on the curvature. Not yet: the foliated 4D histories (stage 2: layers of 4-cubes between slices, so that a history's Regge action has hinges on squares), large volumes (the engine is Python, about 10^4 proposals per second; a port to C is the next practical step), and the pass criteria of Phase 11 (`d_H = 4`, spectral dimension running to 2), which are statements about stage 2.

Run: `python3 t16_cubical.py --tests-only` (about 30 seconds); a run: `python3 t16_cubical.py --run --N 500 --k0 4 --beta 0 --eps 0.01 --therm 1000 --meas 1000 --every 20 --nsrc 20 --out run.json` (about 100 seconds).

## S11: the engine in C; the spatial ensemble is low-dimensional (`cubical.c`, `t16_cubical_c.py`)

**The engine.** `cubical.c` is S10's engine with the same moves, weights, acceptance and k3 tuning; its tables (the boundary of the 4-cube, the cube's symmetries, the seven templates) are generated from `t16_cubical.py` by `gen_cubical_tables.py`. Squares and edges sit in open-addressing hash tables; about 3 x 10^5 proposals per second, 30 times the Python engine. With `check = 1` it verifies at every measurement that the complex is a closed 3-manifold (every square in two cubes, every vertex link a 2-sphere, `V − E + F − N = 0`, `F = 3N`) and that the tracked N_def equals a fresh count; the tests run it so at volumes 250 to 2000.

**Validation against the Python engine.** The two engines at the same fixed k3 (N about 60, 20000 sweeps; C over 8 seeds, Python one run):

| k0, beta, k3 | C: N, V, N_def per square | Python |
|---|---|---|
| 0, 0, 2.6 | 62.17 ± 0.20, 73.88 ± 1.04, 0.2222 | 61.74 ± 0.53, 72.86 ± 0.64, 0.2224 |
| 4, 0, 7.7 | 58.58 ± 0.35, 83.75 ± 1.50, 0.2218 | 58.63 ± 0.71, 83.59 ± 1.20, 0.2218 |
| 4, 0.2, 7.5 | 53.01 ± 0.46, 75.71 ± 0.98, 0.0191 | 51.59 ± 0.43, 72.86 ± 1.06, 0.0201 |

within 1 sigma at beta = 0 and about 2 sigma with the matter on (the single Python run's errors are underestimates). An earlier comparison with k3 tuned separately in each engine disagreed: the tuned k3 differs between runs, and at small volume V/N depends strongly on N. (`--validate` repeats this; `results_cubical_c_validation.json`.)

**The scan (Numeric).** Volumes 1000, 2000, 4000, 8000 at k0 = 0, 2, 4, 6, 8, beta = 0; 5000 sweeps of thermalization and 10000 of measurement, 100 measurements each (`results_cubical_c.json`). Spectral dimension from the return probability `P(sigma)` of a lazy random walk on the dual graph (stay with probability 1/2, else to one of the 6 neighbours), `d_s = −2 d ln P / d ln sigma` over sigma = 10 to 30; the walk is far from saturation (`P(150) N` between 20 and 110), and the same estimator gives **3.11 on the cubic lattice**.

| k0 | V/N (N = 8000) | mean edge degree | d_s(10..30) at N = 1000 / 2000 / 4000 / 8000 |
|---|---|---|---|
| 0 | 1.102 | 3.87 | 1.70 / 1.80 / 1.76 / 1.76 |
| 2 | 1.199 | 3.75 | 1.59 / 1.53 / 1.53 / 1.57 |
| 4 | 1.328 | 3.61 | 1.53 / 1.49 / 1.44 / 1.49 |
| 6 | 1.353 | 3.58 | 1.56 / 1.55 / 1.49 / 1.53 |
| 8 | 1.351 | 3.58 | 1.50 / 1.46 / 1.46 / 1.49 |

* **The spatial ensemble is low-dimensional at every coupling**: `d_s` between 1.4 and 1.8, independent of the volume, against 3 for flat space; for k0 >= 4 it approaches the branched-polymer value 4/3, and the vertex-rich side (V/N about 1.35) is where it does. The mean dual distance does not settle into a power law (it is not monotone in N at k0 = 2 and 6), a sign that the large volumes are not equilibrated in their global shape: the geometry acceptance is 10^-4 to 10^-2, and only about 10^3 volume-changing 1 <-> 7 moves are accepted per run at N = 8000. No Hausdorff dimension is quoted.
* **The matter.** At N = 4000, k0 = 4, turning on the director energy orders the directors (defects per square 0.222, 0.123, 0.021 at beta = 0, 0.05, 0.2) and lowers V/N (1.333, 1.324, 1.283), as S10 found at 500 cubes; it does not lift the spectral dimension (1.44, 1.45, 1.54).

**Reading.** This is the cubical counterpart of a known result: Euclidean dynamical triangulations in 3 and 4 dimensions have no extended phase, only crumpled and branched-polymer-like geometries, and the causal (foliated) version of CDT was introduced to cure exactly that. The spatial ensemble of the register, with the Regge coupling and the director energy as its only couplings, behaves the same way here. So Phase 11's kill criterion ("only crumpled or branched-polymer phases") is met by the Euclidean slice ensemble, and the plan's construction, foliated histories with causal structure, is not optional. Stage 2 builds it: 3D slices joined by layers of 4-cubes, with moves that respect the foliation, and the pass criterion is a phase with `d_H = 4` and `d_s` running from 4 toward 2.

Run: `python3 t16_cubical_c.py --tests-only` (builds `cubical`; checked runs and a short comparison, about 2 minutes); `--scan DIR` (about an hour on two cores); `--analyse DIR`.


## S12: causal histories (Phase 11, stage 2; `t16_causal.py`)

**The construction (Exact).** A history has T spatial slices `K_0 .. K_{T-1}` (cubulated 3-spheres, periodic in time). Between slice t and t+1 lies a layer of prisms `K_t x [t, t+1]`, one 4-cube per cube of `K_t`, so every region of space has time extent; on top of the prisms a sequence of np-bubble moves turns `K_t` into `K_{t+1}`. A move is exactly one 4-cube: the template X and its complement X' make up the boundary of a 4-cube, glued along X, leaving X' as the new surface. A history is therefore a cubulation of `S^3 x S^1` by unit 4-cubes, foliated with fixed spatial topology and no baby universes. (All 4-cells cannot be prisms: a layer made only of prisms is `K x I`, and the slices could never change.)

**The action (Exact).** The 4D Regge action of unit 4-cubes has its hinges on squares, deficit `2 pi − n pi/2`, so `−kappa sum eps = −2 pi kappa F2 + 12 pi kappa N4`; with a cosmological term, `S = −k2 F2 + k4 N4`. Counting squares and 4-cubes on these histories, it splits into slices and moves:

    S = sum_t [ −k2 (V_t + 5 N_t) + k4 N_t ]  +  sum over moves [ k4 − k2 s_m ],       s_m = 18, 13, 9, 6, 3, 1, 0  for m = 1 .. 7

(a prism layer adds `N_t` 4-cubes and `E_t + F_t = V_t + 5 N_t` squares; a move adds one 4-cube and the `s_m` squares of X' that X lacks). Each slice contributes its own 3D Regge action with shifted couplings, and each move a fixed cost.

**Updates.** Insert or delete a move with its inverse; shift a move across a slice (from the start of step t+1 to the end of step t, applied to `K_{t+1}`, or back); commute adjacent moves of a step whose vertex sets are disjoint. Each keeps every step consistent: applying step t's moves to `K_t` gives `K_{t+1}` with the same cube and vertex labels. Insertion hits a configuration with probability `|Aut_m| / (7 48 N_t)` as in S10. Tests: after 20000 updates every step is consistent, every slice a closed 3-manifold, and the dual graph of the 4D complex (4-cubes adjacent across common 3-cubes, built from the move records) is 8-regular, as a cubulation by 4-cubes must be.

**All histories: a foam (Numeric).** With pairs inserted anywhere, a move followed at once by its inverse is two 4-cubes on the same 16 vertices, a degenerate pillow with no extent, and its insertion entropy `7 48 N / |Aut|` is large. In pilot runs (T = 8, N4 about 2000 to 9000, k2 = 0 to 5, k4 tuned) moves make up 60 to 90 percent of the 4-volume, slices collapse to the smallest 3-sphere (the double of one cube, 2 cubes) at every k2, and the spectral dimension of the 4D dual graph is 1.2 to 2.0.

**Regular histories (Numeric).** Causal dynamical triangulations exclude degenerate configurations by working with simplicial manifolds. The cubical counterpart used here: no move is followed in its step by its exact inverse. Pairs are then inserted across a slice (the move at the end of step t, its inverse at the start of step t+1, the slice between them changed), so the two 4-cubes are separated by the prisms over the changed region. The slices stop collapsing (the smallest slice seen is 62 to 242 cubes; volumes spread evenly over T = 8), but moves still make up 60 to 70 percent of the 4-volume and the spectral dimension stays at 1.3 to 1.6 at every k2 and every scale measured (sigma = 5 to 60):

| k2 | N4 | moves | slice volumes | d_s (5..15, 10..30, 20..60) |
|---|---|---|---|---|
| 0 | 2044 | 1324 | 62 to 134 | 1.50, 1.48, 1.62 |
| 1 | 3016 | 1888 | 96 to 238 | 1.42, 1.39, 1.55 |
| 3 | 5073 | 3648 | 96 to 257 | 1.32, 1.37, 1.49 |
| 5 | 7646 | 4818 | 293 to 464 | 1.42, 1.38, 1.51 |

(`results_causal.json`; pilot runs of 300 + 300 sweeps in the Python engine, k4 tuned during thermalization but not holding N4 at its target for k2 >= 1.)

**Reading.** Stage 2 is built and its histories are genuine foliated cubulations of `S^3 x S^1` with an exact split of the 4D Regge action, but in this first form it **fails the pass test**: no phase with `d_H = 4`; the spectral dimension stays below 2 at every coupling, as the spatial ensemble's does (S11). Two structural reasons stand out. The slices carry the low-dimensional geometry of S11, and the prism layers add one dimension only on scales longer than the walk reaches at T = 8. And the moves, each a 4-cube attached at a single time, carry most of the 4-volume, so the history is mostly a foam of bubbles on the slices rather than an extended spacetime. What causal dynamical triangulations add, and this does not yet, is a stronger manifold condition (two 4-cells meeting in at most one face) and the tuning of the move entropy against the prism volume. The next tries, in order of cost: forbid any two 4-cubes of a step that share more than one 3-face; bound the moves per step relative to the slice; then larger volumes and T in C.

Run: `python3 t16_causal.py --tests-only` (about 5 seconds); `python3 t16_causal.py --run --regular --T 8 --N4 2000 --k2 1 --eps 0.002 --therm 300 --meas 300 --out run.json` (about 2 minutes).

## S13: manifold conditions, and where the dimension is lost

S12's histories failed the pass test. Two manifold conditions of the kind causal dynamical triangulations rely on were tried here.

**Regular slices (3D, C engine).** `cubical.c` takes a `regular` flag: a move is rejected if a new cube would share two squares with one neighbour (the 3D engine had allowed such non-regular gluings; S10 met one at the first 4 -> 4 move). The full manifold check, now including regularity, passes at every measurement. The regular ensemble is *lower*-dimensional than S11's on the vertex-rich side: at k0 = 4 and 8 essentially only 1 <-> 7 moves are accepted, which build stacked, tree-like 3-spheres, and the spectral dimension falls to 1.22 to 1.28, the branched-polymer value 4/3 (S11: 1.44 to 1.49), with distances growing faster (20.6 against 14.7 at N = 4000). At k0 = 0 it is 1.66 (S11: 1.76).

**Strict histories (4D, `t16_causal.py --strict`).** Regular slices, and no two 4-cubes of a step sharing more than one 3-cube (a move consumes at most one cube that an earlier move of its step created), on top of S12's regular rule. Tests: after 20000 updates every condition holds and the 4D dual graph is 8-regular. Moves fall to about a quarter of the 4-volume. Pilot runs (T = 8, 300 + 300 sweeps; `results_causal_strict.json`):

| k2 | N4 | d_s of the history (5..15, 10..30, 20..60) | |
|---|---|---|---|
| 5, 3, 1 | 8857, 5265, 710 | 1.58, 1.36, 1.49; 1.54, 1.34, 1.49; 1.59, 1.38, 1.52 | as before |
| 0, −1 | 1953, 2002 | 1.93, 1.65, 1.65; 1.99, 1.66, 1.64 | |
| −3 | 2026 / 3782 | 2.31, 2.14, 2.18 / 2.34, 2.14, 2.12 | above 2, flat in N4 |
| −5 | 1977 / 3943 | 2.43, 2.18, 2.01 / 2.04, 1.84, 1.90 | |
| −8 | 2056 / 4553 | 2.47, 2.39, 2.45 / 2.33, 2.08, 2.01 | |

Negative k2 (each slice then weighted toward fewer vertices) lifts the spectral dimension of the history to about 2, the first time above 2 in this track, and it does not grow with the volume, so this is not a crumpled phase; the largest vertex star in any slice is 31 at k2 = −5 against 61 at k2 = 3. But it is far from 4.

**Where the dimension is lost** *(corrected in S14: low-dimensional slices are not by themselves the obstacle)*. The largest slice of a strict history, on its own, has spectral dimension 1.84 at k2 = −5 and 1.40 at k2 = 3, and the history's is that plus a few tenths. Across S11, S12 and S13 the spatial 3-spheres made by np-bubble moves are low-dimensional under every condition and coupling tried, and the causal layering adds little on top. In causal dynamical triangulations the extended phase is a property of the whole history, whose slices are not distributed like the Euclidean 3D ensemble; here the action splits into a 3D Regge action per slice and a cost per move (S12), so the slices see little of the 4D structure beyond the move entropy.

**Status.** The pass test of Phase 11 is not met by any version so far. Levers not yet tried: a separate coupling for timelike and spacelike squares (the counterpart of the asymmetry parameter of causal dynamical triangulations), which would let the time layers weigh against the slices; many more slices and larger volumes (the history engine is Python, and k4 tuning does not hold N4 at its target for k2 >= 1); and moves designed to keep slices extended.

Run: `python3 t16_causal.py --tests-only` (about 6 seconds, now including strict mode); `./cubical N k0 beta eps therm meas every nsrc seed smax check - 1` for the regular 3D ensemble.

## S14: separate couplings for timelike and spacelike squares; a correction

**The asymmetry (Exact).** The squares of a history are timelike (an edge of a slice times the time interval: `E_t = V_t + 2 N_t` per prism layer) or spacelike (in a surface: the top copy of each slice, `F_t = 3 N_t`, and the `s_m` new squares of each move, whose 4-cube sits at a single time). With separate couplings, the counterpart of the asymmetry parameter of causal dynamical triangulations,

    S = sum_t [ −k2t (V_t + 2 N_t) − 3 k2s N_t + k4 N_t ]  +  sum over moves [ k4 − k2s s_m ] ,

which is S12's action at `k2t = k2s`. `k2t` alone weights each slice's vertices; `k2s` sets the move costs, and with them the move entropy that ties neighbouring slices together. (`t16_causal.py --k2t`; the test checks both forms of the slice action.)

**The grid (Numeric).** Strict histories, T = 8, N4 about 2000, `k2s` = −3, 0, 3 against `k2t` = −5, −2, 0, 2 (`results_causal_asymmetry.json`). The highest spectral dimension of a history so far is at `k2s = −3, k2t = −2`: 2.77, 2.45, 2.08 over sigma = 5..15, 10..30, 20..60, well mixed (62000 accepted shifts), its largest slice alone 1.92, so at short scales the time direction adds about 0.85. Where few moves survive (`k2t >= 0`) the history is close to a product `K x S^1` with neighbouring slices equal in up to 60 percent of samples, which is not equilibrium. Across the grid the slices alone have spectral dimension 1.33 to 1.93, and the dimension of a history falls with scale (compact time, T = 8) instead of rising to 4.

**Can the slices be extended? (3D, C engine.)**
* **Negative k0** (−4, −8, −16; N = 2000, 4000): V/N reaches a floor at 1.10, the spectral dimension stays at 1.7 to 1.8 (sigma 10..30) and 1.4 to 1.6 (40..120), the largest vertex star 108 to 168: neither a crumpled nor an extended phase.
* **A curvature-squared term** `gamma sum_e (4 − deg e)^2` (the cubical counterpart of an R^2 term; `cubical.c`, its bookkeeping checked against a fresh count): it flattens the edges (mean `(4 − deg)^2` per edge 2.3 at gamma = 0.1, 0.8 at gamma = 0.3 to 3) but not the geometry: the spectral dimension is 1.6 to 2.0 at short scales and 1.1 to 1.3 at long ones (chain-like), and above gamma = 1 the acceptance falls to 10^-4.

**The correction.** In four-dimensional causal dynamical triangulations the spatial slices of the de Sitter phase also have a spectral dimension of about 1.5 at large diffusion times, below their Hausdorff dimension 3, while the spacetime spectral dimension runs to 4 at large scales and about 2 at short ones (Ambjorn, Gorlich, Jurkiewicz, Loll; see arXiv:1111.6938 and the review arXiv:1510.08719). So S13's reading, that the low dimension of the slices is what is lost, was wrong: slices of dimension 1.4 to 1.9 are what the successful phase has too. What separates the phases there is the volume profile: in the branched-polymer phase the volumes of neighbouring slices are uncorrelated, in the crumpled phase the volume sits in one slice, in the de Sitter phase it follows `cos^3 t`. Here, at T = 8, the correlation of neighbouring slice volumes is between −0.74 and +0.48 across the grid, negative where the histories are well mixed (alternating large and small slices) and positive only where they are near-frozen; no profile resembles the de Sitter one, but T = 8 and N4 = 2000 cannot show one.

**Status.** Not passed. The asymmetry is in, and the obstacle is now understood to be the scale of the runs and the phase structure, not the slices: the test needs T of tens and N4 of 10^4 to 10^5, as in causal dynamical triangulations, with the slice-volume profile as the order parameter. That is a C engine for the histories, the next build.

