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


## S15: the history engine in C, at the scale of causal dynamical triangulations (`causal.c`, `t16_causal_c.py`)

**The engine.** `causal.c` is `t16_causal.py` in strict mode with S14's two couplings: the same updates, conditions, acceptance and k4 tuning, cube and vertex labels global and persistent, each slice with its own hash tables. About 3 x 10^5 updates per second. With `check = 1` it verifies at every measurement that each step applied to `K_t` gives `K_{t+1}`, that every slice is a closed regular 3-manifold, the strict conditions, and that the 4D dual graph is 8-regular; the tests run it so on three histories. Against the Python engine at the same fixed k4 (T = 4, N4 about 300, k2s = k2t = 0, k4 tuned first): N4 303.8 ± 4.4 against 306.2 ± 2.5, moves 114.5 ± 5.4 against 116.9 ± 8.1, mean slice 47.3 in both. (A second point, k2s = −3, k2t = −2, froze into a near-product history in both engines, agreeing within about 2 sigma.)

**Indicators.** The slice-volume profile, each measurement centred on its centre of volume (circular in time) and then averaged; the correlation of neighbouring slice volumes; the share of the largest slice; the spectral dimension of the 4D dual graph over sigma windows up to 180 (not saturated: `P(180) N4` between 35 and 70). And one that S14 lacked: the fraction of neighbouring slices with *equal* volume. A step without moves leaves slice t+1 an exact copy of slice t, and a stretch of such copies is a frozen piece of history, not a smooth profile.

**The scan (Numeric).** T = 20, N4 = 2 x 10^4, k2s = −3, −1, 0, 1 against k2t = −3, −1, 0, 2, 1000 + 1000 sweeps (`results_causal_c.json`).
* Where the histories mix (equal neighbours at most 5 percent), the profiles are flat (peak over mean 1.1 to 1.6) and the neighbouring volumes weakly correlated (−0.24 to +0.42).
* Two points look peaked (k2s = −3, k2t = 0 and 2: peak over mean 3.0, correlation +0.4 to +0.5), but 32 and 40 percent of their neighbouring slices are exact copies: frozen stretches, not a blob (a cos^3 fit leaves an rms residual of 65 to 75 percent of the mean).
* The spectral dimension of the history is 1.3 to 2.5 at every point, highest at short scales, and falls toward 1.6 to 1.9 at sigma = 60 to 180.

**Longer time, and finite size (Numeric).** At T = 40 one point, k2s = 1, k2t = 2, gave a smooth correlated profile at N4 = 2 x 10^4 (a broad hump of about 30 slices around 600 cubes with a thin region of 60 to 140; neighbour correlation +0.58; 9 percent copies), qualitatively like the de Sitter phase of causal dynamical triangulations. The test CDT uses for d_H, the growth of the blob's time extent like `N4^(1/d_H)`, then fails: at N4 = 10^4 the profile is frozen spikes (74 percent copies, most slices at the 8-cube minimum), at 2 x 10^4 the hump, at 4 x 10^4 and 8 x 10^4 flat and uncorrelated (correlation −0.01 and 0.00). Spectral dimension 1.3 to 1.7 at every size. (At the two largest sizes the k4 tuning did not hold the volume: N4 reached 7.4 x 10^4 and 1.6 x 10^5, so the effective couplings shifted; the tuning needs a larger gain or eps there.)

**Status.** At the scale of causal dynamical triangulations, across 16 couplings at T = 20, four at T = 40 and a finite-size series, no de Sitter phase appears: the histories are flat and weakly correlated (like CDT's branched-polymer phase), frozen into copies, or smooth at one size only, and the spectral dimension never exceeds 2.5. The pass test of Phase 11 is not met. What would still be worth doing before calling the construction a negative result: fix the volume control at large N4; much longer runs at the points with correlated profiles; and moves that transfer volume between slices directly (CDT's moves change the volumes of two neighbouring slices at once, while here a slice changes only through a straddled pair of bubble moves), since slow mixing of the profile could hide a phase.

Run: `python3 t16_causal_c.py --tests-only` (builds `causal`; checked runs and a short comparison, about 2 minutes); `./causal T N4bar k2s k2t - eps therm meas every nsrc smax seed` for a run; `--analyse DIR`.

## S16: volume control, the step as a partial order, and long runs (`causal.c` po = 1, `t16_causal_c.py`)

**Why the volume control failed.** A trace of S15's k4 tuning at N4bar = 4 x 10^4: in the first 10 sweeps (k4 still at its start value) the history grows to 1.2 x 10^5 cubes, and after that it cannot shrink. At k4 = 121 per cube it loses 1600 cubes in 290 sweeps, while the tuner keeps raising k4 (to 380 and 410 by the end of thermalization in S15's runs at 4 x 10^4 and 8 x 10^4). So the tuner was not the problem: the history could not shed volume. A move could be cancelled only as the last move of its step against its exact inverse as the first of the next, and the steps held about 800 moves each, reordered one random adjacent swap at a time.

**The step as a partial order (po = 1).** Moves with disjoint vertex sets commute, so a 4D history is a step modulo such commutations, not a list. Two consequences:
* S15's list updates weighted each 4D history by its number of orderings of commuting moves. That is a spurious entropy favouring many independent moves in one step; the 4D cube complex does not know their order. The S12 to S15 ensembles carry this bias. The po updates weight each history once.
* Every update can act on any *maximal* move of a step (vertex-disjoint from all later ones, so it can be commuted to the end) or any *minimal* one. Each move carries a maximal and a minimal flag, kept up to date when moves enter or leave a step; insertion, deletion and the shifts select uniformly among the flagged moves, and the acceptance carries the ratio of the numbers of extremal moves before and after. The strict rule becomes a property of the class: no step holds a move together with its exact inverse. The k4 tuning is also clamped (at most 1 per window).

With these updates N4 settles at 40000 ± 50 from sweep 130 on at the same point (k4 = 10.1).

**Checks.** Checked runs at three points (as in S15, plus: the flags and their counts against a full recomputation, and no inverse pair in any step). Detailed balance: two different update mixes (insertion and deletion 60 percent of updates, or 20 percent) at the same fixed k4 give the same N4 and move count (643.1 ± 4.0 against 641.9 ± 3.4, 151.0 ± 1.0 against 150.7 ± 0.9 at T = 6, k2s = 1, k2t = 2, six runs of 6000 sweeps each; `results_causal_c_validation.json`), as they must if every update is balanced against the same measure. At T = 6, k2s = k2t = 0 the largest-slice share is 0.91 in all six runs of the fast mix and in four of six of the slow one; the other two stay at about 0.5 (two big slices the slow mix does not merge within the run). The S15 comparison with `t16_causal.py` stays valid for po = 0.

**Was a transfer move needed?** The plan was moves that transfer volume between neighbouring slices directly. The diagnosis above showed the bottleneck was the order of the list, and the po updates move volume between a slice and its neighbouring layers wherever an extremal move sits. A separate two-slice move was not added: a bump moves from slice u to slice u+1 as two shifts in sequence, which the po updates allow whenever the moves involved are extremal.

**The scan (Numeric).** T = 20, N4 = 2 x 10^4, the 16 couplings of S15 plus six between k2t = 0.5 and 3 at k2s = 1 and 2 (`results_causal_c_s16.json`). Under the new measure there are three regions, as in CDT's phase diagram, but not CDT's de Sitter phase:
* uncorrelated slices (k2t <= 0, apart from k2s = −3): neighbour correlation −0.36 to +0.17, no frozen copies, spectral dimension 2.0 to 2.5 (1.4 to 1.8 at k2s = 1), like CDT's phase A;
* all volume in one slice (k2t >= 1 at k2s = 1, 2): largest share 0.91 to 0.99, the other slices at the 8-cube minimum, like CDT's phase B;
* nearly no moves at negative k2s with k2t >= −1: the history close to a product K x S^1, with stretches of exact copies of slices.

Between A and B (k2s = 1, k2t = 0.25 to 0.5) the volume sits in a few separate spikes: big slices of 700 to 7700 cubes between 8-cube slices, each built in one step and torn down in the next. No point has an extended, correlated profile without copies.

**Long runs (Numeric).** 1200 + 12000 sweeps (10 times S15), 300 measurements:
* k2s = −3, k2t = −1 (the highest spectral dimension of the scan, 3.1 at short scales, correlated profile): relaxes to the product. Moves 1 percent of the volume, 93 percent of neighbouring slices exact copies (99 percent in the second half), every slice 1000 to 1160 cubes. Spectral dimension 3.3 at every scale: a fixed 3D slice times a circle, not 4D.
* k2s = 1, k2t = 2 at T = 40 (S15's smooth correlated profile): phase B. One slice holds 14800 of 20100 cubes, the other 39 have 8, identical in both halves of the run.
* k2s = 1, k2t = 0.25 and 0.5 (the transition): the spikes stay where they are. The last measurement is the averaged profile shifted in time (a slice of 7652 cubes on average is 7638 at the end), and the two halves agree to two decimals. Here the profile does not mix: 150 of 1.05 x 10^8 proposed shifts were accepted; 95 x 10^6 were blocked because the move's exact inverse is in the target step (which the 4D regularity rule also forbids), and most of the rest fail the Metropolis step, since at these couplings a slice cube costs about +2.75 and the smallest bubble move about −12. Slices change only through insertion and deletion of fresh pairs, and a spike can neither travel nor split.

**Status.** The volume control works and the updates are now correct for the 4D history and checked, but the pass test of Phase 11 is not met: across 22 couplings at T = 20 and four long runs, the histories are uncorrelated, condensed into one slice, nearly products, or (at the transition) frozen spikes. The spectral dimension never rises with scale. What remains untested: the transition region with updates that let a spike move or split (a bump moving two slices at once, a composite of two shifts accepted together), and larger T at the transition.

Run: `python3 t16_causal_c.py --tests-only` (about 5 minutes); `./causal T N4bar k2s k2t - eps therm meas every nsrc smax seed 0 1` for a run with the po updates.

## S17: updates that move or split a spike, and hysteresis at the A-B transition (`causal.c` po = 3)

**Two new updates.**
* *Hop*: a cancellable pair straddling slice u (a maximal move of step u−1 and its exact inverse, minimal in step u) is deleted and a fresh pair straddling slice u+1 or u−1 is inserted, accepted together. Volume moves from one slice to its neighbour with the 4D volume nearly fixed. The acceptance is the product of S16's deletion and insertion ratios (the reverse hop picks the new pair among the maximal moves of its step, goes the other way, and proposes on slice u after the deletion).
* *Relocation*: an empty step repeats a slice unchanged. One such repeat (uniformly among the E empty steps) is removed and the slice at a uniformly random position of the other T−1 is repeated instead. E is unchanged, so the proposal is symmetric and the acceptance is exp(−dS). Repeating one minimal slice instead of another costs nothing, so a spike between minimal slices could slide along time freely.

po = 3 uses insertion, deletion, shifts, hops and relocations; po = 4 is another mix (35 percent hops, 15 percent relocations against 21 and 3).

**Checks.** Checked runs at four points, two of them in the spiky region, with thousands of accepted relocations. Balance: mixes 3 and 4 at the same fixed k4 agree within 1.1 sigma in N4, moves, largest-slice share and fraction of equal neighbours, at T = 6 (k2s = 1, k2t = 2) and at T = 8 in the spiky region (k2s = 1, k2t = 0.5); `results_causal_c_s17.json`, and in the tests.

**They do not free the spikes (Numeric).** At k2s = 1, k2t = 0.25 and 0.5 (T = 20, N4 = 2 x 10^4) the spike positions and sizes stay put across 26 measurements (about 1000 sweeps). The diagnostic run at k2t = 0.5: 48000 hops accepted out of 3.4 x 10^6, but no empty step at all during measurement, so relocation has nothing to act on (the minimal slices look alike but are different complexes, each step holds moves). The hops move small pairs among small slices; moving a spike pair by pair means a long uphill path, because the insertion entropy of a slice grows with its size, the same entropy that makes spikes form.

**Hysteresis (Numeric).** The same couplings reached from both sides: the first 1200 thermalization sweeps at k2t = 0 (phase A) or k2t = 2 (phase B), then 1200 sweeps and the measurements at the target.

| target k2t | started in | slices > 300 cubes | minimal slices | largest share | four largest slices |
|---|---|---|---|---|---|
| 0.25 | A | 13.0 | 4.0 | 0.11 | 1551, 1460, 1395, 1271 |
| 0.25 | B | 8.0 | 8.0 | 0.26 | 3675, 2433, 2169, 2043 |
| 0.5 | A | 12.6 | 4.0 | 0.12 | 1576, 1482, 1432, 1286 |
| 0.5 | B | 4.0 | 10.9 | 0.31 | 4532, 3491, 3114, 2746 |

Neither start drifts toward the other: the largest share is the same in the first and second halves of each run (15 to 31 measurements, runs stopped there). Starting from B the single condensate did split, into 4 to 8 spikes, within 1200 sweeps, so the updates can break a spike; but the A-side and B-side states then coexist without converging. The transition region is metastable on all time scales reached, the signature of a first-order transition (CDT's A-B and A-C transitions are first order too).

**Status.** The transition cannot be settled with local updates: what sits there depends on where the history came from. The tool for this is a method that crosses the barrier itself, such as parallel tempering in k2t (replicas at neighbouring couplings swapping configurations), with the slice-volume statistics compared between the A-side and B-side branches. Nothing seen so far on either branch is an extended blob: the A branch has a dozen comparable slices with uncorrelated volumes, the B branch a few spikes between minimal slices.

Run: `CAUSAL_K2T0=x ./causal ...` thermalizes the first half at k2t = x; `./causal T N4bar k2s k2t - eps therm meas every nsrc smax seed 0 3` for hops and relocations.

## S18: parallel tempering, and why the slice-volume profile does not equilibrate (`causal.c` server mode, `t16_causal_pt.py`)

**Parallel tempering.** Each replica is a `causal` process in server mode (`CAUSAL_SERVE`): it runs blocks of sweeps at the couplings it is given and reports A = sum_t (V_t + 2 N_t) and N4. The coupling-dependent part of the action is −k2t A + k4 N4 (+ eps (N4 − N4bar)^2), so exchanging the couplings of two replicas is accepted with probability min(1, exp(−[(k2t_j − k2t_i)(A_j − A_i) + (k4_j − k4_i)(N4_i − N4_j)])). `t16_causal_pt.py` runs the ladder: each coupling's k4 is tuned during warm-up on whichever replica holds it and then fixed; swaps alternate between even and odd neighbour pairs; it records every replica's position on the ladder after every block, round trips between the two ends, and the slice volumes at every coupling. `--test`: four replicas, every one passes the full consistency check after the run, the ladder stays a permutation.

**It does not connect the branches (Numeric).** T = 20, N4 = 5000, 21 replicas at k2t = 0, 0.05, ..., 1 (k2s = 1), 200 + 400 blocks of 2 sweeps: 9 of the 20 neighbour pairs never swapped, no replica made a round trip, and the largest-slice share is not monotonic along the ladder (0.86 at k2t = 0.60, 0.54 at 0.70, 0.83 at 0.80): every replica stays in its own arrangement. The spread of A within a replica (28, 34, 56 at N4 = 1000, 2000, 5000, decorrelating within a few blocks) asks for Δk2t of about 0.035, 0.03, 0.018. But a finer ladder would not help, because parallel tempering needs one end of the ladder where the histories mix, and there is none:
* T = 10, N4 = 2000 shows the same hysteresis as S17 (largest share 0.20 to 0.27 started from A, 0.91 to 0.95 from B), and every run is frozen: the share agrees to three decimals between the halves.
* Phase A is not a mixing end. At k2t = −1 and −0.5 the profile is identical slice by slice from the first measurement to the last, 4000 sweeps later. At k2t = −1 the tuned k4 is 16.2, a single inserted pair changes the action by about a hundred, and 2000 of 1.5 x 10^6 insertions are accepted: the history is effectively at very low temperature. At k2t = 0 the pattern moves only rigidly (shifted in time as a whole).
* Weaker couplings are not a mixing end either. Along k2s = β, k2t = β/2 with β = 0, 0.1, 0.25, 0.5, 0.75 (β = 0: only entropy and the volume constraint) the largest share stays within ±0.007 during each run and jumps between runs (0.49, 0.65, 0.48, 0.81, 0.36): each run keeps the arrangement it formed.

**Two other ways across, also blocked (Numeric).**
* *Multicanonical (Wang-Landau) in x = sqrt(sum_t N_t^2)/N4bar* (`CAUSAL_WL`; small x = volume spread over many slices, x near 1 = one slice; T = 10, N4 = 1000, k2t = 0.5): the walker stays within x = 0.56 to 0.71. The bias at the lowest visited bin grew to about 1000, yet the unbiased bins just below were never entered. So the obstruction is not a free-energy barrier along x, which a bias would remove.
* *Tempering in the volume constraint* (the A-like states are made whenever a history grows from scratch, so a weakly constrained replica might shrink, forget and regrow): at eps = 2 x 10^-6 the history collapses from about 1100 to about 240 cubes and the largest slice keeps its place (604 cubes shrink to 54, and the minimal slices stay minimal). The arrangement survives shrinking.

**Not an artefact.** Minimal 8-cube slices do grow: at k2t = 0.5, 10193 insertions on them were accepted (of 5.2 x 10^5 proposals: half fail the slice-regularity rule, a quarter find no valid move, the rest fall to Metropolis, with dS about 5 for the smallest move). They grow and shrink back; what does not happen is volume moving between slices on any time scale reached.

**Status.** Which branch is the equilibrium at the A-B transition cannot be decided with these updates. The arrangement of volume among the slices is effectively non-ergodic at every coupling, overall coupling strength and volume tried (T = 10 to 20, N4 = 1000 to 5000), and parallel tempering, a multicanonical bias and volume tempering all fail for that reason. The structural reason is the move set: a slice changes only through a pair of 3D bubble moves straddling it, and there is no local 4D move that passes volume from one slice to the next in a single step, the role played in CDT by the moves that mix the time and space directions. Supplying such moves, 4D cubical bubble moves restricted to keep the foliation, is the change that could make the profile ergodic; without it the de Sitter question is out of reach of this engine.

Run: `python3 t16_causal_pt.py --test`; `python3 t16_causal_pt.py --T 20 --N4 5000 --ladder 0,0.05,...,1 --warm 200 --blocks 400 --sweeps 2 --every 5 --out FILE`; `CAUSAL_WL="lnf0 lnfmin check_sweeps" ./causal ...` for the multicanonical run; `results_causal_c_s18.json`.

## S19: a 4D move that slides a bump to the neighbouring slice (`causal.c` po = 5, 6)

**The move.** A straddle pair, a move a at the end of step t and its exact inverse b at the start of step t+1, is a small 4D bump on slice t+1. Sliding it to slice t+2 is one local 4D change: a moves to the end of step t+1, b to the start of step t+2, slice t+1 loses the bump and slice t+2 gains it. Volume passes from one slice to its neighbour in a single update. As two separate shifts the halfway state carries the bump on two slices (about +16 at the couplings of S16), so it never happened.

Pairs on one slice that overlap (share vertices) form towers; a spike is a tower of nested pairs, and no single pair of a tower can leave it (only the outermost a is maximal in its step, only the innermost b in its own). So the update slides a *cluster*: the connected set, under vertex overlap, of the pairs on one slice that contains a seed. Conditions, which make the reverse slide act on the same cluster:
* forward: the a's upward closed in step t, the b's isolated as a set in step t+1, the a's disjoint from the other moves of step t+1;
* backward (the time mirror): the a's isolated in step t, the b's downward closed in step t+1, the b's disjoint from the other moves of step t, and the a's disjoint from every move of step t−1.

The seed is a uniformly random maximal move of step t, so a cluster is picked with probability k/M (k of its moves maximal among M), and its reverse with k'/M' in the step that receives the a's; the acceptance is (k/M)(M'/k') exp(−dS). A lone pair is a cluster of one.

**Checks.** Checked runs at four points (every step reaches the next slice, slices closed and regular, strict conditions, flags). Balance: the first version of the backward slide lacked the last condition (its reverse grows the cluster in step t−1). The two directions were then accepted unequally (3145 forward, 5383 backward at T = 6) and two update mixes disagreed by 4.7 sigma in the largest-slice share at T = 12. With the condition: 3755 against 3770, and the mixes agree. Three mixes that must share one equilibrium (S17's, which has no slides, and two with slides, 28 and 60 percent of updates) on a history small enough to mix (T = 4, N4 = 200): within 1.7 sigma at k2s = 1, k2t = 0.5, within 2.1 sigma at k2s = k2t = 0. There the slides help mixing: the scatter of the largest share between seeds falls from ±0.032 without slides to ±0.004 (`results_causal_c_s19.json`, and in the tests).

**It does not unfreeze the profile (Numeric).** At T = 10, N4 = 2000, where every earlier run froze:
* the slides are accepted 27700 times each way at k2t = 0 and 230 at k2t = 0.5 (in 5.6 x 10^5 tries each); most attempts fail the closure conditions, because the clusters overlap moves whose inverses are not in the next step;
* the largest slice never changes place in 4000 sweeps at k2t = −1, 0, 0.25 or 0.5, and the profiles change by a few percent;
* the hysteresis stays: largest share 0.35 started from phase A against 0.83 from B at k2t = 0.25, 0.35 against 0.92 at 0.5, equal in both halves.

**Why.** A big slice is not mostly made of towers. Its volume is the running sum of the net moves of all the steps before it, moves whose inverses are several steps away or nowhere (the history's actual evolution), and those move only by shifts of single moves across a slice. A shift changes one slice by 8 − 2m cubes, which costs about k4 (8 − 2m) in action at these couplings, tens of units against an entropy gain of a few. The towers slide now; the net evolution is as rigid as before.

**Status.** The genuinely 4D move asked for in S18 is built and balanced, and it does what it was designed for on towers, but it does not reach the part of the history that holds the volume. Within this model, two further directions remain: a 4D move acting on net moves, which reorganizes two consecutive steps (the cubical counterpart of CDT's moves that change no spatial slice), or a change of the action that brings an elementary update's cost down to order one. Both change the model, not just the sampler.

Run: `./causal T N4bar k2s k2t - eps therm meas every nsrc smax seed 0 5` (po = 5: insertion, deletion, shifts, hops, relocations, slides).

## S20: a coupling that makes single shifts cheap, and the 4D moves inside a layer (`CAUSAL_DELTA`, `t16_layer_moves.py`)

**Why single shifts were suppressed.** A shift of a move of type m across a slice changes that slice by 8 − 2m cubes and costs c_s (8 − 2m), with c_s = k4 − 3 k2s − k2t (2 + V/N) the effective action per slice cube: about 2 at the transition, so 10 to 15 for the common shifts (mean |dS| of shifts reaching the Metropolis step: 10.8 at k2s = 1, k2t = 0.5).

**The prism coupling δ.** The history has two kinds of 4-cube: prisms over slice cubes, and the tilted 4-cubes of moves (every facet of a move is a bottom or a top, none timelike). CDT's asymmetry parameter weights its two kinds of 4-simplex differently; the counterpart here is an extra δ per prism. It is a new direction in coupling space, independent of k2s and k2t, and with k4 retuned to hold the volume, a negative δ lowers the cost of a slice cube relative to a move.

**Scan (Numeric).** T = 10, N4 = 2000, k2s = 1, k2t = 0.5, all updates including slides (`results_causal_c_s20.json`):

| δ | k4 | shift mean \|dS\| | shifts accepted | moves / N4 | largest share | largest slice moved |
|---|---|---|---|---|---|---|
| 0 | 6.44 | 10.8 | 136 | 0.27 | 0.53 | 0 of 199 |
| −3 | 8.68 | 6.1 | 2763 | 0.24 | 0.66 | 45 |
| −4 | 9.41 | 4.4 | 22844 | 0.23 | 0.58 | 103 |
| −6.5 | 11.39 | 1.05 | 398474 | 0.24 | 0.94 | 177 |
| −7 | 11.72 | 0.44 | 1.19 x 10^6 | 0.02 | 0.11 | 183 |
| −8 | 12.72 | 0.43 | 692130 | 0.00 | 0.10 | 164 |
| −10 | 14.71 | 2.15 | 13714 | 0.00 | 0.10 | 2 |

Single shifts become cheap, and for the first time the big slices move: the largest slice changes place in most measurements for δ from −4 to −8.

**Equilibrium is reached, and the S17 question has an answer (Numeric).**
* At δ = −4, k2t = 0.5 reached from phase A (k2t = 0) and from phase B (k2t = 2) converges to the same state: one condensed slice (largest share 0.89 and 0.86, moves 0.25 of N4 in both, the condensate moving around). Where the dynamics mix, the spread A-like branch of S17 does not survive.
* At δ = −6.75 and −6.9, histories started from the condensate (δ = −6) and from the flat phase (δ = −8) agree to three decimals.
* At δ = −6.6 they do not: started condensed the history stays condensed (share 0.94, one slice of about 1430 cubes), started flat it stays flat (0.113, slices 173 to 218), and in both the largest slice moves freely. So there is a first-order transition between δ = −6.6 and −6.75, from a moving condensate (CDT's phase B) to a nearly static history: all slices about equal, moves only 2 to 3 percent of the volume.

No extended blob appears on either side. Along δ the history goes from condensed to flat through a jump, not through a de Sitter phase.

**The 4D moves inside a layer.** A 4D bubble move replaces a set X of 4-cubes of the boundary of a 5-cube by the complement Y. It changes no slice when X and Y can both be run inside one layer: as sequences of 3D bubble moves from the same bottom to the same top, each removing a star of a face of its 4-cube or the complement of one. `t16_layer_moves.py` searches all such splits and orderings exhaustively:
* k = 1 (one move ↔ nine): 144 boundary splits work. Every move type m = 1 to 7, with every allowed bottom (8, 24, 32, 16, 32, 24, 8 of them), has a refinement into nine moves, with at least 51 orderings each.
* k = 2 (two moves ↔ eight): 7664 splits; k = 3 (three ↔ seven): 140544. Two facets of a 5-cube share at most one 3-cube, so the regularity rule of the steps holds automatically.

Not built into the engine: the reverse needs a 4D coordinate map of the moves' vertices to recognize nine moves as the rest of a 5-cube boundary. And the nine moves do not commute, so their orderings are different histories with the same 4D complex, which would bring back the overcounting removed in S16 unless the update sums over orderings. Since δ removes the frozen dynamics that motivated these moves, they are left as a design with its search.

**Status.** The coupling direction asked for exists, makes single shifts cost order one, and with it the histories reach equilibrium: hysteresis gone where the dynamics mix, a real first-order transition located. The pass test of Phase 11 is still not met: no point along δ (at k2s = 1, k2t = 0.5, T = 10) shows an extended blob. Open: the (k2t, δ) plane near the condensate-to-flat transition, where a phase between the two could sit, and larger T and N4 there.

Run: `CAUSAL_DELTA=d [CAUSAL_DELTA0=d0] ./causal T N4bar k2s k2t - eps therm meas every nsrc smax seed 0 5`; `python3 t16_layer_moves.py [kmax]`.

## S21: PLAN_3PLUS1 Phases 1 and 2 begun: the 1+1 test of the construction fails, and why (`causal2.c`, `t16_causal2.py`, `t16_phase1.py`)

**Phase 1 (the coupling space with δ), started and paused.** `t16_phase1.py` runs scan points and records the observables S15 to S20 showed are needed: largest-slice share and whether the largest slice moves, equal neighbours, neighbour correlation, centred profile, sorted volumes, move fraction, mean |dS| of shifts, spectral dimension. Two points done at T = 10, N4 = 2000, k2s = 1, k2t = 0: δ = −5, a condensate (largest share 0.72) that does not move; δ = −6, a condensate (0.92) that moves in half the measurements; spectral dimension 1.3 to 1.8 in both. The scan was stopped after the result below, which concerns the construction every one of these runs uses.

**Phase 2: the construction one dimension down.** `causal2.c` builds 1+1 histories exactly as `causal.c` builds 3+1 ones: slices are cycles of edges; the moves are the 1D bubble moves (a path of m edges replaced by a path of 4 − m edges with the same ends, m = 1, 2, 3: one square of the history each); prism layers between slices; steps as partial orders of moves (each history counted once); the same strict rules (two squares of a step share at most one edge, no move with its inverse in a step, slices of at least 3 edges); the same updates (straddle insertion and deletion, shifts of extremal moves) with k4 per square and δ per prism. A proposed move picks a uniform edge, direction and m, so every path of m edges has probability 1/(3N). Checked runs (`t16_causal2.py --tests`) verify at every measurement that each slice is one cycle, each step turns its slice into the next, the flags and the strict rules.

The benchmark is exactly solved 2D CDT (Ambjørn, Loll 1998; review by Zohren, hep-th/0609177): the ground state of its Hamiltonian is ψ0 ∝ exp(−√(2Λ) L) on the measure L dL, so a slice length is distributed as L exp(−2√(2Λ) L), with ⟨L²⟩/⟨L⟩² = 3/2, and the gap 2√(2Λ) makes the correlation length of L(t) along time grow in proportion to ⟨L⟩ (Hausdorff dimension 2). Tested on histories long in time (T = 200, much longer than the correlation length).

**The result (Numeric, `results_causal2.json`).**
* At δ = 0 no 2D geometry forms: the slices stay at the minimum (⟨L⟩ = 3.7 at N2 = 2000 and at 8000), and 96 to 99 percent of the area is in move squares.
* With a cheaper prism the slices grow, but the scaling is wrong:

| δ | ⟨L⟩ | ⟨L²⟩/⟨L⟩² (2D CDT: 1.5) | ξ in slices | ξ / ⟨L⟩ |
|---|---|---|---|---|
| −1 | 10.5, 19.7, 38.8 | 1.30, 1.27, 1.32 | 2.3, 3.0, 3.3 | 0.22, 0.15, 0.085 |
| −2 | 10.1, 19.9, 40.3 | 1.37, 1.21, 1.22 | 11.2, 7.0, 9.6 | 1.11, 0.35, 0.24 |

The correlation length in units of slices grows far more slowly than the slices (at δ = −2 it is also noisy, but ξ/⟨L⟩ falls by a factor of 4 as ⟨L⟩ quadruples). **Phase 2's kill criterion is met: the construction is not CDT in disguise.**

**Why: steps are not one time unit thick.** Nothing limits how deep a step is: a step may chain moves, each consuming cells the previous one created, so the stretch between two recorded slices can hold any amount of history, and its depth grows with the size of the slices. In CDT every simplex spans exactly one unit of time between neighbouring slices. In 1+1 this shows as slices pinned at the minimum with the area hidden in steps (δ = 0), or as a time extent, counted in slices, that lags the spatial size (δ < 0). In 3+1 it is the towers and spikes of S16 to S20: whole slices built and torn down inside single steps.

**Thin steps (`thin = 1`).** The counterpart of CDT's layering: every move of a step must be independent of every other (neither consumes a cell the other creates, none consumes a common cell). Independent moves give the same result in either order, so a step is a set, every move acts directly on the slice before it, and every cell spans one time unit. Checked runs pass. But with the present updates thin histories are frozen: at δ = 0, −1, −2 insertions are accepted about 50 times in 3.6 x 10^5, and the volume stays at 190 to 280 squares against a target of 2000 while the tuner drives k4 to −38. A new pair can act only on cells that pass untouched through both neighbouring steps; once cells have been created by moves, nothing can act on them again without chaining moves inside a step, which thin steps forbid. The freeze is kinematic.

**Status and consequence.** Every 3+1 history in S12 to S20 is deep, so their phase structure is that of a construction that fails its 1+1 test. The next build is thin layers with moves of their own: updates that rewrite the cells of one layer, or of two neighbouring layers, while keeping every cell one time unit thick (as CDT's local moves do), first in 1+1, where they must reproduce ⟨L²⟩/⟨L⟩² = 3/2 and ξ ∝ ⟨L⟩, then in 3+1.

Run: `python3 t16_causal2.py --tests`; `python3 t16_causal2.py --cdt [--thin]`; `python3 t16_phase1.py run DIR T N4 k2s POINTS`, `python3 t16_phase1.py analyse DIR`.

## S22: the full slice-length distribution, after J. Lockwood's notes (`t16_causal2.py`)

**Credit.** This section uses an idea from **James Lockwood**'s notes *The Leech Lattice, Fisher Information, and Quartic Couplings Across Bosonic String, Superstring, and M-Theory* (shared with the project, December 2026): splitting a fourth moment into a disconnected Wick part built from the Fisher information and a connected fourth cumulant (his Section 0.2, where it is proved for the tilted Leech exponential family, with the connected part proportional to E4 Δ² / Θ²). Here the same split is applied to a much plainer object, the distribution of slice lengths. `PLAN_3PLUS1_GRAVITY.md` (Section 7) records two further uses planned from the notes: a Fisher-matrix diagnostic of the coupling space and its transitions (Phase 1), and spherical designs as the test of isotropy for the matter (Phase 6). The Leech, Conway, Monster, modular-integral, Narain and M-theory content of the notes is not used here.

**The test.** The exact 2D CDT ground state makes the slice length L a Gamma distribution of shape 2, L exp(−cL), so every cumulant is fixed, not only the second moment of S21: ⟨L²⟩/⟨L⟩² = 3/2, skewness √2 ≈ 1.41, and connected fourth cumulant κ4/κ2² = 3 (the fourth moment minus its Wick part 3κ2², over κ2²). The Fisher matrix of the couplings (k4, δ) per slice, the covariance of their conjugates N2 and Σ_t L_t, is recorded too (`results_causal2.json`).

**Result (Numeric).** On the deep 1+1 histories of S21 (T = 200):

| δ | ⟨L⟩ | ⟨L²⟩/⟨L⟩² (1.5) | skewness (1.41) | κ4/κ2² (3) |
|---|---|---|---|---|
| −1 | 10.5, 19.7, 38.8 | 1.30, 1.27, 1.32 | 1.03, 0.61, 0.70 | 1.42, 0.17, −0.08 |
| −2 | 10.1, 19.9, 40.3 | 1.37, 1.21, 1.22 | 1.01, 0.67, −0.09 | 0.55, 0.48, −0.79 |

The higher cumulants fail more sharply than the second moment: as the slices grow their distribution moves toward a Gaussian (skewness and connected quartic toward 0), away from the 2D CDT values. This confirms S21's verdict on deep steps, and the full set of cumulants becomes the pass test for thin layers (Phase 2b).

Run: `python3 t16_causal2.py --cdt`.

## S23: the Fisher-matrix diagnostic, after J. Lockwood's notes (`t16_fisher.py`, `potts2d.c`; `causal.c` prints the conjugates)

**Credit.** The diagnostic follows **James Lockwood**'s notes (see S22): the Fisher information of an ensemble in its couplings, and the split of a fourth moment into a Wick part built from it and a connected fourth cumulant. As a test of the order of a transition, the normalized connected cumulant of an energy-like quantity is the criterion of Challa, Landau and Binder (Phys. Rev. B 34, 1841, 1986) in centred form.

**What is measured.** `causal.c` now prints, at every measurement, the conjugates of its couplings: `X A NS SM N4` with A = Σ_t (V_t + 2 N_t) (conjugate of −k2t), NS = Σ_t N_t (of δ; also part of k2s's), SM = Σ_moves s_m (with NS, of k2s) and N4 (of k4). `t16_fisher.py` turns them into the Fisher matrix per unit volume (their covariance) and, for each, g4 = κ4/κ2². Expected: g4 → 0 as the volume grows away from transitions and at continuous ones, where the Fisher information grows slowly; g4 tends to a negative limit (−2 for two equal peaks) where two phases coexist, where the Fisher information grows like the volume.

**Benchmark (Numeric, `results_fisher_bench.json`).** The 2D q-state Potts model at its exactly known transition β_c = ln(1 + √q), continuous for q = 2 and first order for q = 10, scanned over five β around β_c:

| | Fisher (Var E / N), max | g4, min | Challa-Landau-Binder, min |
|---|---|---|---|
| q = 2, L = 8, 16, 32 | 1.63, 2.07, 2.46 | −0.56, −0.41, −0.26 | −0.011, −0.004, −0.001 |
| q = 10, L = 8, 12, 16 | 12.1, 21.1, 35.1 | −1.40, −1.23, −1.43 | −0.14, −0.15, −0.12 |

The diagnostic separates the two kinds at these small sizes: slow growth and g4 → 0 for the continuous transition, growth like the volume and a stable negative g4 for the first-order one. (The β grid is coarse, so the q = 10 extremes are bounds.)

**The δ transition of the histories (Numeric, `results_fisher_causal.json`).** T = 10, k2s = 1, k2t = 0.5, all updates (po = 5), 3000 + 20000 sweeps, a measurement every 2 sweeps. At these smaller volumes the transition of S20 (−6.6 to −6.75 at N4 = 2000) moves to δ ≈ −6.05 (N4 = 500) and −6.2 to −6.3 (N4 = 1000).
* Approaching it from the flat side, the Fisher information grows steadily (the k2s component from 2.3 at δ = −7 to 6.0 at −6.2, N4 = 500), so it locates the transition without an order parameter chosen in advance.
* At N4 = 500, δ = −6.05 the history tunnels between the phases (167 crossings): the slice fraction NS/N4 has two peaks (near 0.77 and near 0.91), I_NS,NS = 1.42 against 0.23 to 0.27 on either side, and **g4 = −1.43**, the value of the first-order q = 10 Potts benchmark.
* At N4 = 1000 no run tunnels: δ = −6.20, −6.22, −6.26, −6.28 stay condensed (NS/N4 = 0.77) and −6.24, −6.30 stay flat (0.94), with single-peaked histograms. The phases coexist across the window and the barrier between them has grown with the volume.
* The jump of NS/N4 between the phases is 0.17 at N4 = 500 and 1000 and about 0.21 at 2000 (S20): it does not shrink with volume.

**Result.** The condensate-to-flat transition along δ is **first order**: two-peaked distribution, g4 equal to the first-order benchmark, a jump that does not shrink, tunnelling that dies out with volume. A first-order line does not give a continuum limit, so this transition cannot carry a de Sitter phase (PLAN_3PLUS1 Section 2, item 2). The diagnostic is ready for Phase 1 on thin layers (Phase 2b) and for any later scan: one run per coupling, conjugates recorded, Fisher matrix and g4 read off.

Run: `python3 t16_fisher.py --bench`; `CAUSAL_DELTA=d ./causal T N4 k2s k2t - eps therm meas every 0 0 seed 0 5 > F` then `python3 t16_fisher.py --causal F ...`.

## S24: the register's matter is anisotropic at quartic order, after J. Lockwood's notes on spherical designs (`director3d.c`, `t16_isotropy.py`)

**Credit.** The question comes from **James Lockwood**'s notes (Sections 0.1 and 3.2, see S22): a quartic coupling summed over a set of directions is rotation invariant only if the directions form a spherical 4-design (there for the Leech lattice, whose shells are 11-designs by Venkov's theorem). The six face directions of a cube form a 3-design but not a 4-design.

**The test.** Directors t ∈ {0, 1, 2} (the axes x, y, z) on an L³ periodic cubic lattice, one per superchair, with the law of S5: a bond along axis a costs 1 when its two directors are equal and not a. Reference: the plain three-state Potts model with the same mean cost (2/3 for any equal pair). Equal neighbours cost energy, so both are antiferromagnets: they order into a broken-sublattice state, the reference near β ≈ 1.2 and the law near β ≈ 1.45, with critical fluctuations at the staggered momentum Q = (π, π, π). Both are invariant under the cubic group acting on space and directors together, so their correlation functions are isotropic at order k² (the 3-design), and the first allowed anisotropy is the quartic cubic invariant Σ k_i⁴. Measured: G(Q + k) = Σ_s ⟨|φ_s(Q + k)|²⟩/N, averaged over permutations of the components of k, and fitted as 1/G = c0 + c2 k² + c4 k⁴ + d Σ k_i⁴; reported D = d/c2. Yardstick: a Gaussian field with nearest-neighbour coupling has D = −1/12 exactly (the lattice Laplacian); the fit recovers −0.081 for it (truncation bias of a few percent, the same for both models). L = 24, 2000 + 6000 heat-bath sweeps, a measurement every 10, jackknife errors.

**Result (Numeric, `results_isotropy.json`).**

| model | β | ξ | D = d/c2 | G(n_a)/G(n_b) − 1 for equal \|n\| (300/221, 410/322, 411/330, 500/430) |
|---|---|---|---|---|
| reference Potts | 1.00, 1.05, 1.10, 1.15 | 1.67, 2.05, 2.59, 3.86 | −0.107, −0.108, −0.062, −0.089 (± 0.02) | 0.005 to 0.072 |
| register's law | 1.20, 1.30, 1.35, 1.40 | 2.14, 3.01, 4.75, 6.18 | −0.54, −0.62, −0.61, −0.70 (± 0.02 to 0.03) | 0.12 to 0.53 |

The reference shows only the lattice's own anisotropy (D at −1/12 within errors). The law's quartic anisotropy is about seven times larger and does not decrease as the correlation length triples. As predicted from the design argument, the face law leaves a quartic anisotropy beyond the lattice's.

**What it means.** A Σ k_i⁴ term is suppressed at long wavelengths whatever its coefficient (relative to the k² term it falls like D/ℓ² at scale ℓ: from 0.12 to 0.018 between ξ = 2.1 and 6.2), so the matter does become isotropic on large scales, but later than on a plain lattice, as if the lattice spacing were √7 ≈ 2.7 times larger. For Phase 6: the register's matter is isotropic in the continuum limit only at the quartic order that cubic symmetry permits, with a large coefficient, and its coupling to geometry has to be read at scales several times the superchair size. Whether this anisotropy is relevant at the critical point of the antiferromagnet (as opposed to suppressed like any irrelevant operator) is not settled by these sizes.

Run: `./director3d mode L beta therm meas every seed 1` (mode 0 law, 1 reference; last argument 1 for the staggered momentum), `python3 t16_isotropy.py FILES`.

## S25: thin layers with moves of their own reproduce 2D CDT (PLAN_3PLUS1 Phase 2b in 1+1; `thin2.c`, `t16_thin2.py`, `t16_transfer.py`)

**The model.** A thin layer (S21) is a set of independent bubble moves on the slice below it, so every cell spans one time unit. In 1+1 a layer is then a cyclic word of blocks, each taking a run of the slice below to a run of the slice above: P (1 → 1, the edge persists: a prism), B1 (1 → 3), B2 (2 → 2), B3 (3 → 1). Area: one prism square per slice edge plus one square per B block; action (k4 + δ) Σ L_t + k4 #B.

**The update** re-tiles two neighbouring layers in a window. Choose a layer t, an edge of slice t and a length a ≤ amax uniformly. The run of a edges must start and end at block boundaries of layer t, its image in slice t+1 at block boundaries of layer t+1, and slice t+1 must keep an edge outside. Then slices t and t+2 are held and everything between is free: all pairs of block words (layer t on the a inputs, layer t+1 from the middle run of any length b to the fixed output run) are enumerated and one is drawn by heat bath. The selection does not depend on the region's interior, so detailed balance is exact. There are no partner rules and no chains of moves, so nothing freezes. Checked runs (every slice a cycle of at least 3 edges, every layer's blocks tiling its slice in order with outputs tiling the next, counts) pass, and windows up to 3 and up to 4 edges give the same equilibrium (|z| ≤ 1.7). Windows of one edge alone do not connect the space (the volume stalls), so amax ≥ 2. Every block changes the slice length by an even amount, so the parity of each slice is conserved.

**The exact transfer matrix.** For unmarked slices a periodic history weighs Tr Π M(L_t, L_{t+1}), with M(L, L') the weighted number of block tilings of a marked L-cycle with total output L' (marks on all slices multiply by Π L_t and cancel). The layer count between marked cycles, A(L, L') = M(L, L') L' / x^{L'}, is symmetric (reversing a layer in time, B1 ↔ B3, is a bijection; checked to 10^−16), so S = A x^{(L+L')/2} / √(L L') is a symmetric matrix similar to M, and a slice length is distributed as ψ0(L)², with the correlation length 1/ln(λ0/|λ1|), all within the odd sector. With δ = 0 (CDT's setting) the critical point is k4_c between 0.6225 and 0.6227.

**Monte Carlo against exact (Numeric, `results_thin2_mc.json`).** At k4 = 0.63, T = 200, fixed k4 (no volume term): Monte Carlo ⟨L⟩ 9.7, ⟨L²⟩/⟨L⟩² 1.279, skewness 1.29, κ4/κ2² 2.52, ξ 5.9; exact 9.79, 1.285, 1.26, 2.36, 6.7. Near k4_c the Monte Carlo is slow (autocorrelation times of 40 to 130 measurements, the total volume drifting) and a fixed-volume term distorts the slice distribution, which is why the continuum question is answered by the transfer matrix.

**The continuum limit (Exact up to truncation, `results_transfer.json`).**

| k4 | ⟨L⟩ | ⟨L²⟩/⟨L⟩² (2D CDT: 1.5) | skewness (√2 = 1.414) | κ4/κ2² (3) | ξ/⟨L⟩ |
|---|---|---|---|---|---|
| 0.640 | 7.3 | 1.237 | 1.213 | 2.18 | 0.57 |
| 0.630 | 9.8 | 1.285 | 1.256 | 2.36 | 0.68 |
| 0.625 | 15.0 | 1.342 | 1.305 | 2.56 | 0.82 |
| 0.623 | 31.2 | 1.411 | 1.359 | 2.77 | 0.98 |
| 0.6227 | 53.4 | 1.443 | 1.381 | 2.86 | 1.05 |
| 0.62262 | 82.4 | 1.461 | 1.392 | 2.91 | 1.09 |

(Truncation tails below 10^−12; results unchanged between truncations.) Over the three largest sizes the deficits from the 2D CDT values decay like ⟨L⟩^−0.86, ⟨L⟩^−0.97 and ⟨L⟩^−0.96, close to the 1/⟨L⟩ of a lattice correction, and ξ/⟨L⟩ levels off near 1.1 (time and space scale together: Hausdorff dimension 2). **Thin cubical histories have the continuum limit of 2D causal dynamical triangulations.** The whole distribution of a slice length approaches L exp(−cL), checked through its fourth cumulant, the test after J. Lockwood's notes (S22).

**Status.** Phase 2b passes in 1+1: cube complexes can be layered as CDT's simplices are, with moves of their own (two-layer re-tiling of windows) that are exactly balanced and do not freeze. The deep construction of S12 to S20 fails the same test (S21, S22). Next: thin layers in 3+1, where a layer is a set of independent 3D bubble moves on the slice below, and the update must re-tile windows of two neighbouring layers by enumeration; in 3D enumerating the re-tilings of a window is the hard part.

Run: `python3 t16_thin2.py --tests`; `python3 t16_transfer.py --k4 0.623 --lmax 481`; `./thin2 T N2bar k4|- delta eps amax therm meas every seed [check]`.

## S26: thin layers in 3+1, first runs (PLAN_3PLUS1 Phase 2b in 3+1; `causal.c` with `CAUSAL_THIN=1`, `t16_thin3.py`)

**What was built, and what was not.** In thin mode every step of the 3+1 history holds only pairwise *independent* moves: no move consumes a cube that another move of the step creates, and no two consume a common cube. Then every 4-cube of a step acts on the slice below it and spans exactly one time unit, the 3+1 form of S25's layers. The step-membership tests (`ok_append`, `ok_prepend`, the slide's disjointness) use independence in place of the deep rule of S12 (a later move may consume one cube an earlier one created), and the full check dies if any step holds a dependent pair. The updates are the existing ones (insertions and deletions, shifts, hops, cluster slides; po = 5). **The two-layer window re-tiling by exhaustive enumeration, which S25 used in 1+1, is not built in 3+1.** It was not needed to start: with the old updates thin 3+1 histories do not freeze (thin 1+1 did freeze, S25), so these runs come first. Whether the old updates are ergodic on thin histories is not shown; the window catalogue (which needs prism cells c × I with timelike facets, since two move cells of one thin layer can only be opposite facets of a 5-cube) is the fallback if the runs below turn out to be stuck.

**Checks (Numeric).** Checked runs at T = 10, N4 = 2000, δ = 0 and −3 (every step consistent, every slice a closed 3-manifold, every thin step independent) pass; the volume reaches its target, and insertions are accepted 3–4 % of the time and slides 20–30 %. Two update mixes (5 and 6) give the same equilibrium at T = 6, N = 600, k2s = 1, k2t = 0.5, δ = 0: |z| ≤ 0.3 for N4, the move count and the largest share. The engine test suites (`t16_causal.py --tests-only`, `t16_causal_c.py --tests-only`) pass.

**A bug fixed on the way.** Two scan points and the T = 20 run crashed (heap overflow in `sl_remove`). The square map stores at most two cubes per square; a speculative move (a shift, hop or slide tried before its regularity test) could put a third cube on a square, the map lost one, and the undo then read a missing entry. Thin steps let moves be tried on more slices, which exposed it. Every speculative apply now first checks `can_apply` (removed cubes present, created cubes new, no square on more than two cubes) and rejects the move otherwise, which is what the regularity test would have done. Trajectories that never met the case are unchanged: two scan points rerun with the fixed engine and the same seed are byte-identical to the old output. Under AddressSanitizer the crashing run now runs ten times past the old crash point cleanly.

**The scan (Numeric, `results_thin3.json`; k2s = 1, k4 tuned to the volume, 150 measurements each).** Largest slice share (1/T for a flat profile), correlation of neighbouring slice volumes, fraction of 4-cubes that are moves, slice fraction N_slices/N4 with its normalised fourth cumulant g4 (the Fisher-matrix diagnostic of S23, after J. Lockwood's notes), and the spectral dimension fitted over diffusion times 5–15, 15–40, 40–120:

| T, N4 | k2t | δ | share | neighbour corr | moves | slice fraction | g4 | d_s |
|---|---|---|---|---|---|---|---|---|
| 10, 2000 | 0 | 0 | 0.179 | +0.39 | 0.188 | 0.812 | −0.72 | 1.38, 2.05, 2.87 |
| 10, 2000 | 0.5 | 0 | 0.154 | +0.41 | 0.185 | 0.815 | −0.09 | 1.36, 2.03, 3.01 |
| 10, 2000 | 1 | 0 | 0.138 | +0.05 | 0.175 | 0.825 | −0.08 | 1.37, 2.01, 3.12 |
| 10, 2000 | 2 | 0 | 0.124 | +0.24 | 0.101 | 0.899 | −0.35 | 1.83, 2.06, 2.85 |
| 10, 2000 | 0 | −3 | 0.182 | +0.38 | 0.182 | 0.818 | −0.33 | 1.37, 2.06, 2.96 |
| 10, 2000 | 0.5 | −3 | 0.144 | +0.29 | 0.164 | 0.836 | −0.32 | 1.48, 2.03, 2.98 |
| 10, 2000 | 1 | −3 | 0.127 | +0.26 | 0.115 | 0.885 | −0.22 | 1.77, 2.04, 2.87 |
| 10, 2000 | 2 | −3 | 0.104 | +0.32 | 0.003 | 0.997 | −0.07 | 2.72, 2.35, 2.14 |
| 10, 2000 | 0.5 | −5 | 0.125 | +0.27 | 0.102 | 0.898 | +0.11 | 1.85, 2.05, 2.84 |
| 10, 2000 | 0.5 | −6 | 0.116 | +0.31 | 0.054 | 0.946 | +0.35 | 2.15, 2.14, 2.63 |
| 10, 2000 | 0.5 | −7 | 0.109 | +0.37 | 0.018 | 0.982 | +0.36 | 2.58, 2.27, 2.32 |
| 10, 2000 | 0.5 | −8 | 0.103 | +0.28 | 0.004 | 0.996 | −0.17 | 2.68, 2.32, 2.17 |
| 20, 8000 | 0.5 | 0 | 0.107 | +0.80 | 0.187 | 0.813 | −0.54 | 1.40, 2.07, 2.81 |

(With 150 measurements the statistical error of g4 is about ±0.4, so every g4 here is compatible with 0 within two errors.)

**What the runs say (Inferred).**
1. *No condensate and no frozen phase at small δ and k2t.* The largest slice holds 10–18 % of the volume, neighbouring slices are positively correlated (+0.24 to +0.41, except +0.05 at k2t = 1, δ = 0), and the position of the largest slice moves between measurements (14 % to 93 % of intervals), so the profile is extended and correlated. (Corrected in S27: at k2t ≤ 0.5, δ = 0 the profile keeps the shape it was grown with for the whole run, so there the correlation is a memory of the start, not an equilibrium property.) The deep construction's two failure modes, the single-slice condensate and the frozen product (S14–S20), are both absent here.
2. *The δ transition is a smooth crossover at this size.* Lowering δ at k2t = 0.5 moves the slice fraction smoothly from 0.82 to 0.996, the moves dying out (product phase); the fluctuations stay single-peaked (g4 near 0, its spread small). In the deep construction the same coupling gave a first-order jump of 0.17–0.21 in the slice fraction with g4 = −1.43 and tunnelling at N4 = 500 (S23). One size cannot rule out a weak transition; a size sequence at δ ≈ −5 to −7 is the test.
3. *The spectral dimension rises with diffusion time,* from about 1.4 to 2.0 to 2.8–3.1, in the moving phase; in the product phase (moves ≲ 2 %) it falls instead (2.7 → 2.1). A rise with scale is what CDT's phase C shows (about 2 at short scales, 4 at long ones), but at these sizes the short-time value is dominated by the lattice and the long-time value by the finite volume, so this is a qualitative sign only.
4. *At T = 20, N4 = 8000 the profile becomes strongly correlated* (neighbour correlation +0.80 against +0.41 at T = 10, N4 = 2000) and extended over most of the 20 slices (centred profile from about 100 at the edges to 400–700 in the middle), with the largest slice moving 31 % of the time. One run, no size sequence yet. (Corrected in S27: this profile is frozen, and a run from a flat start at the same couplings stays flat.)

**Status.** Phase 2b in 3+1: thin histories are built, checked, balanced and mobile, and at small δ and k2t they are neither condensed nor frozen, the first 3+1 runs of this project with an extended correlated profile and a scale-dependent spectral dimension. Not yet shown: ergodicity of the old updates on thin histories, the profile's finite-size scaling (blob width ∝ N4^{1/4}, d_s at long scale → 4), and the two-start hysteresis at a size where the δ crossover could sharpen. The window re-tiling catalogue in 3D is not built.

Run: `CAUSAL_THIN=1 ./causal T N4bar k2s k2t k4|- eps therm meas every nsrc smax seed [check [po]]`; `python3 t16_thin3.py run DIR`; `python3 t16_thin3.py analyse DIR`. The debugging aid `CAUSAL_CHECK_SWEEPS=n` runs the full check every n sweeps.

## S27: is the thin 3+1 profile an equilibrium? Two starts, memory, and sizes (`t16_thin3.py profile`, `results_thin3_profile.json`)

**The test.** S26 found extended, correlated slice profiles. Before measuring how their width scales, three checks: (a) *memory*: the correlation of the slice volumes (same slice labels) between measurements a lag apart, which must decay if the profile is sampled; (b) *two starts*: the usual start (volume grown at the final couplings) against a flat start (first half of thermalization at δ = −8, the product phase, where every slice is the same; `CAUSAL_DELTA0=-8`); (c) sizes. The profile is summarised by f1 = |first Fourier mode of N_t| / total (0 for a flat profile, larger when the volume is concentrated) and by the r.m.s. width about the circular centre of mass (T/√12 = 5.77 for a flat profile at T = 20). Runs: k2s = 1, 3000 sweeps of thermalization, 150 measurements 20 sweeps apart (450 for the long pair).

| T, N4 | k2t, δ | start | f1 (first / second half) | width | smallest, largest slice | memory at lag 50, 100 |
|---|---|---|---|---|---|---|
| 20, 2000 | 0.5, 0 | grown | 0.54 / 0.57 | 3.42 | 8, 268 | 0.91, 0.87 |
| 20, 4000 | 0.5, 0 | grown | 0.43 / 0.46 | 3.97 | 19, 401 | 0.96, 0.95 |
| 20, 8000 | 0.5, 0 | grown | 0.40 / 0.41 | 4.14 | 54, 699 | 0.98, 0.98 |
| 20, 8000 | 0.5, 0 | flat | 0.10 / 0.08 | 5.55 | 131, 483 | 0.86, 0.83 |
| 40, 8000 | 0.5, 0 | grown | 0.05 / 0.06 | 11.32 (flat 11.55) | 28, 401 | 0.95, 0.93 |
| 20, 8000 | 0.5, −3 | grown | 0.24 / 0.18 | 5.06 | 186, 621 | 0.81, 0.69 |
| 20, 8000 | 0.5, −3 | flat | 0.16 / 0.19 | 5.15 | 189, 530 | 0.78, 0.67 |
| 20, 8000 | 1, 0 | grown | 0.40 / 0.38 | 4.33 | 73, 950 | 0.91, 0.82 |
| 20, 8000 | 1, 0 | flat | 0.22 / 0.29 | 4.67 | 79, 683 | 0.85, 0.70 |
| 20, 8000 | 1, 0 | grown, long | 0.38 / 0.48 | 4.29 | 50, 1143 | 0.90, 0.74 |
| 20, 8000 | 1, 0 | flat, long | 0.21 / 0.16 | 4.98 | 115, 583 | 0.69, 0.57 |

**Findings.**
1. *At k2t = 0.5, δ = 0 the profile is frozen (Numeric, Negative).* Memory stays at 0.83–0.98 over the whole run; the grown start keeps a concentrated profile (f1 0.40) and the flat start a flat one (f1 0.09) at the same couplings. The "blob" at T = 20, N4 = 8000 in S26 is the shape the history was grown with, and at T = 40 the same couplings give several lumps, not one. The size sequence at this point therefore measures the start, and no width scaling can be read from it. This is the non-equilibration of the slice profile of S18, now in thin histories.
2. *At k2t = 0.5, δ = −3 the two starts agree (Numeric).* f1 moves from both sides toward a common value (0.24 → 0.18 from the grown start, 0.16 → 0.19 from the flat one), widths 5.06 and 5.15, the same smallest slice (186, 189), and the same neighbouring-slice correlation, +0.77 in both. The common profile is a single broad bump, about twice the background at its top, over a background of some 230 cubes per slice; no slice is near the minimal size, so there is no stalk. Memory still 0.6–0.8 at the end of the run, so this is agreement within a slowly moving profile, not yet a sampled equilibrium. (Corrected in S28: runs five times longer at N4 = 2000 and 4000 show the bump of the grown start relaxing away over some 10^4 sweeps; the equilibrium at this point is a flat profile, and the agreement at f1 ≈ 0.18 here was a transient.)
3. *At k2t = 1, δ = 0 there are two states (Numeric).* In the short pair the starts approached each other; in the long pair (another seed, 9000 measured sweeps) they separated again: the grown start concentrates (f1 0.38 → 0.50, largest slice above 1100 of 6556) while the flat start flattens (0.21 → 0.15). The shape itself does move here (memory decays to 0 across the long runs), so the two runs differ in how concentrated the volume is, not in a frozen shape: coexistence of a concentrated and a spread state, as at the first-order transition of the deep construction (S17, S23).
4. *The spectral dimension does not depend on the start.* At k2t = 0.5, δ = 0, N4 = 8000: 1.40, 2.07, 2.81 (grown) and 1.35, 2.05, 2.79 (flat); at δ = −3: 1.52, 2.02, 2.96 and 1.48, 2.04, 3.11. The rise with scale is a local property of thin histories and stands.
5. *Memory grows with size.* The points whose profile decorrelated within 10–50 measurements at T = 10, N4 = 2000 (S26: k2t = 0.5, δ = −3 and k2t = 1, δ = 0) keep 0.67–0.82 of it over 100 measurements at T = 20, N4 = 8000 (3000-sweep runs).

**Status.** S26's claim of an extended correlated profile holds at one point so far, k2t = 0.5, δ = −3, where two starts agree on a broad bump with strongly correlated slices; it is withdrawn at k2t = 0.5, δ = 0 (frozen). No de Sitter blob is shown: the bump has no stalk, and its width cannot yet be compared across sizes because the profile moves too slowly. The old updates are the limit again; the two-layer window re-tiling, which is what made thin 1+1 mix (S25), is now needed in 3+1, or failing that a move that carries volume between neighbouring slices in thin steps. Until then the δ ≈ −3 line (between the frozen/bistable side at δ = 0 and the product phase at δ ≤ −7) is where to measure, with two starts at every point.

Run: `python3 t16_thin3.py profile DIR [DIR ...] --out results_thin3_profile.json`; flat start: `CAUSAL_THIN=1 CAUSAL_DELTA0=-8 python3 t16_phase1.py run DIR 20 8000 1 "0.5:-3"`.

## S28: every re-tiling of a two-layer window in 3D, by search; the re-layering move; and the equilibrium profile at δ = −3 (`t16_window3.py`, `causal.c` po = 7, `t16_thin3.py`)

**The question.** S27 ended with the old updates too slow for the thin profile and the two-layer window re-tiling of S25 not built in 3D. The 3D window is now searched exhaustively, the one new move it contains is built, and long two-start runs give the equilibrium the short runs of S26 and S27 could not.

**The search (`t16_window3.py`; Exact within the windows searched, `results_window3.json`).** Hold two slices K0 and K2 fixed. A re-tiling is another middle slice K1' = A'(K0) with K2 = B'(K1'), A' and B' sets of pairwise independent bubble moves, every slice regular. For a window (a move a on a random regular slice of 30 cubes, then one or two moves B each consuming a cube that a created, not a's inverse; at most 8 or 10 cubes consumed in all), the script enumerates every independent set A' of up to three moves on the cubes the window consumes, every independent set B' of up to three moves on what is left and on what A' created, and keeps the pairs whose final slice equals K2 up to renaming the vertices created in between. Test: for independent pairs it finds the pair, the two single shifts and the swap, and nothing else. Result over 209 dependent windows (15 shapes of (m_a; m_b...)):

| solutions | count |
|---|---|
| the window itself | 209 (every window) |
| **re-layering**: the same two 4-cubes in the other order | 33: all 24 windows with a 1 → 7 and b 2 → 6, all 9 with a 2 → 6 and b 3 → 5 |
| a different set of 4-cubes filling the window | **0** |

So within these windows a thin two-layer window has no re-tiling by different 4-cubes: unlike 1+1, where a layer is a word of blocks and re-tilings abound, in 3D the 4-cubes between two fixed slices are rigid, and the only freedom besides the known updates (shifts of single moves, insertion and deletion of a move with its inverse) is the order of layers. Limits: one move in A, at most two in B, sets of at most three moves in the alternatives; larger windows are not searched.

**The re-layering.** Move a of step t creates cubes J that move b of step u consumes (b not a's inverse). The two 4-cubes share J, and either can be the earlier one: b' first, consuming b's other cubes and creating b's cubes and J; then a', consuming a's cubes and J and creating the rest of a's. Only the middle slice changes. It exists when b's cubes outside J and a's cubes with J are again bottoms of bubble moves, and when b is the only move of its step that depends on a (with a second dependent, a' would create in step u a cube that the other consumes in the same step: the windows with two B moves have no re-layering). Single shifts cannot do it: each of the two moves blocks the other's shift.

**In the engine (`causal.c`, po = 7; `relayer`).** Pick a move of step t; it must have exactly one dependent in step u; build b' and a'; require a, b, b', a' each to be a legal bubble move on its slice (template match with the created cubes identified, new vertices absent from the slice), independence in both steps, regular slices; accept with min(1, e^{−ΔS}). The conditions are the same on both sides and the selection is symmetric, so the update is its own reverse. Checked runs pass (every step consistent and independent at every measurement), mixes 5 and 7 agree (T = 6, N = 600, 8 seeds each: N4 561.9 ± 4.3 vs 558.0 ± 4.3, moves 105.5 ± 0.2 vs 105.8 ± 0.2, largest share 0.295 ± 0.009 vs 0.313 ± 0.020, |z| ≤ 0.9), and the outputs of the other modes are byte-identical to the previous engine.

**It hardly ever applies (Numeric, Negative).** In equilibrated thin histories (T = 10, N4 = 2000, k2s = 1, k2t = 0.5) a randomly chosen move has: its own inverse in the next step 62–69 % of the time (a bump of one slice), no dependent 26–37 %, two or more dependents 1–5 %, and exactly one dependent that is not its inverse 0.1–0.2 %; almost all of the last are accepted when tried. So the missing two-layer move exists but is rare, and it does not change the dynamics. **The window re-tiling is not what limits the mixing of the profile.** A slice's volume changes by shifts of unpaired moves, each costing |ΔS| ≈ 6 at δ = 0 (0.1 % accepted) and 2.6 at δ = −3 (4 %); that cost, not a missing move, sets the pace.

**The equilibrium at k2t = 0.5, δ = −3 (Numeric, `results_thin3_long.json`).** Two starts, 30 000 measured sweeps (1500 measurements), last 40 % used:

| T, N4 | start | f1 | width (flat) | smallest, largest slice | neighbour corr | d_s |
|---|---|---|---|---|---|---|
| 20, 2000 | grown | 0.088 | 5.48 (5.77) | 49, 129 | +0.12 | 1.43, 1.97, 2.87 |
| 20, 2000 | flat | 0.144 | 5.24 | 42, 138 | +0.37 | 1.44, 1.98, 2.86 |
| 20, 4000 | grown | 0.078 | 5.49 | 113, 228 | +0.21 | 1.43, 2.00, 3.03 |
| 20, 4000 | flat | 0.056 | 5.57 | 116, 226 | +0.08 | 1.45, 2.01, 3.06 |
| 40, 2000 | grown | 0.071 | 11.09 (11.55) | 18, 76 | −0.01 | 1.40, 1.90, 2.43 |

1. *The grown start's concentrated profile relaxes away:* f1 from 0.40 to about 0.1 over 15 000 sweeps at N4 = 2000, from 0.21 to below 0.1 over 10 000 sweeps at N4 = 4000. The two starts then agree: **the equilibrium profile is flat**, with fluctuations of the lowest mode that are slow (the two N4 = 2000 runs still differ, 0.09 and 0.14) and smaller at the larger volume (about 0.12 → 0.07).
2. *No blob.* At T = 40 the volume does not gather into a blob with a stalk: f1 0.07, width 11.1 of the flat 11.55, the smallest slice at 18 cubes (the minimal slice has 8). Neighbouring slices are weakly correlated (−0.01 to +0.37). This is the picture of CDT's phase A (slices fluctuating nearly independently), not of the de Sitter phase.
3. *The spectral dimension* rises with diffusion time as before, 1.4 → 2.0 → 2.9–3.1 at T = 20, the same from both starts and slightly higher at the larger volume (2.87 → 3.05); at T = 40, N4 = 2000 (thin slices of 40 cubes) the long-time value is 2.4.

**Status.** Phase 2b in 3+1 is answered as far as two-layer windows go: no re-tilings by other cells (in windows of one move against one or two), one re-layering move, built and balanced, which is rare. The thin 3+1 ensemble at the couplings where it equilibrates (δ = −3, k2t = 0.5) has a flat profile with weakly correlated slices and a spectral dimension rising to about 3: no de Sitter phase there. At δ = 0 the profile does not equilibrate (S27), so whether a blob phase exists between δ = 0 and −3 is open, and it is a question of sampling (a volume-conserving exchange between distant slices, or tempering in δ from the side that mixes), not of missing local moves.

Run: `python3 t16_window3.py --tests`; `python3 t16_window3.py --search --size 30 --maxcubes 8`; `python3 t16_thin3.py tests`; `CAUSAL_THIN=1 ./causal ... 0 7` (po = 7 adds the re-layering; line `A rly` gives tries and acceptances, line `Y` the rejections); `python3 t16_thin3.py profile DIR --last 0.4`.

## S29: between δ = 0 and −3: a blob with a stalk at δ = −2, and tempering in δ (`t16_thin3_pt.py`, `results_thin3_d2.json`, `results_thin3_pt.json`)

**The question (from S28).** Thin 3+1 histories at k2s = 1, k2t = 0.5 are frozen at δ = 0 and flat at δ = −3. What lies between, and can it be sampled?

**Two starts at δ = −2 (Numeric; T = 20, N4 = 2000, 30 000 measured sweeps, last half used).**

| start | f1 | width (flat 5.77) | smallest, largest slice | neighbour corr | memory at lag 100, whole run | d_s |
|---|---|---|---|---|---|---|
| grown | 0.41 (0.41 / 0.40) | 4.18 | 15, 200 | +0.76 | 0.83, 0.60 | 1.40, 1.99, 2.71 |
| flat | 0.15 (0.15 / 0.15) | 5.27 | 41, 157 | +0.33 | 0.32, −0.17 | 1.39, 2.00, 2.77 |

The grown start does not relax here as it did at δ = −3: over the run its concentration grows (f1 0.24 → 0.40) and stays. Its profile is **a blob of about ten slices (100 to 200 cubes each) and a stalk of about ten slices of 8 to 50 cubes**, some at the minimal size 8, with neighbouring slices strongly correlated (+0.76); centred on its centre of mass: 27, 28, 34, 41, 59, 85, 106, 110, 117, 132, 148, 164, 171, 140, 94, 56, 37, 37, 30, 28. It is not frozen: the blob travels round the time circle during the run (from slices 5–13 to 15–20 and across the seam) while keeping its shape. This is the first blob-and-stalk profile of the project, and it has the form of the de Sitter phase of CDT. The flat start, at the same couplings, stays spread for the whole run (f1 0.15, no small slices). So at N4 = 2000 there are **two long-lived states** at δ = −2; single runs cannot say which one is the equilibrium.

**Tempering in δ (`t16_thin3_pt.py`; Numeric).** Replicas at a ladder of δ exchange couplings; the conjugate of δ is NS = Σ_t N_t, so a swap between neighbouring rungs is accepted with probability min(1, exp(−[(δ' − δ)(NS_i − NS_j) + (k4' − k4)(N4_i − N4_j)])). The replica server of `causal.c` now takes δ and reports NS. Test: 4 thin replicas, every replica consistent after the run. Run: T = 20, N4 = 2000, 15 rungs from δ = −1.5 to −5 in steps of 0.25, 300 blocks of warm-up and 3000 measured blocks of 5 sweeps. Swap acceptance 0.09 to 0.49 per pair; 6 round trips between the ends.

| δ | f1 (first / second half) | width | smallest, largest slice | neighbour corr |
|---|---|---|---|---|
| −1.5 | 0.228 / 0.130 | 5.10 | 34, 150 | +0.36 |
| −2.0 | 0.174 / 0.087 | 5.30 | 42, 140 | +0.22 |
| −2.5 | 0.147 / 0.087 | 5.35 | 44, 136 | +0.16 |
| −3.0 | 0.106 / 0.071 | 5.46 | 47, 130 | +0.11 |
| −4.0 | 0.090 / 0.069 | 5.49 | 50, 128 | +0.20 |
| −5.0 | 0.091 / 0.083 | 5.46 | 54, 129 | +0.40 |

In the tempered ensemble every rung down to δ = −1.75 settles into the spread state in the second half (f1 0.07 to 0.09; 0.13 at −1.5), and no rung shows the blob (smallest slice 34 to 54 on average). The replicas began concentrated at the upper rungs (first-half f1 up to 0.23), lost that on the way to δ = −5, and did not regain it on return.

**Reading (Inferred, with its limits).**
1. The blob-and-stalk state exists as a long-lived state of thin histories at δ = −2: a history with a de Sitter-like profile, mobile, with slices correlated at +0.76.
2. Tempering favours the spread state as the equilibrium at N4 = 2000 for δ ≤ −1.75. This is not a proof: with six round trips and a first half still drifting, a state that is stable but slow to nucleate would be missed, since replicas arrive from the mixing end already spread. What it shows firmly is that the spread state is at least metastable everywhere on the ladder and that the blob does not form spontaneously there within some 10^4 sweeps. (Corrected in S30: the warning applies. Single runs from a flat start do form the blob at δ = −0.5, −1 and −1.5; the tempered replicas simply did not stay long enough at those rungs.)
3. Two long-lived states with different f1 at the same couplings is the signature of a first-order boundary nearby (as at k2t = 1, δ = 0 in S27, and as CDT's A–C transition, which is first order). The natural guess is that the blob phase is the stable one closer to δ = 0, where single runs freeze, and that δ = −2 at N4 = 2000 lies inside the coexistence region on the spread side.

**Status.** Phase 2b in 3+1: a blob-with-stalk state found (long-lived, not shown stable); tempering in δ built and working (acceptances 0.1 to 0.5 at 15 rungs for N4 = 2000). Open, in order: (i) extend the ladder to δ = 0 and run several times longer, measuring the histogram of f1 at each rung (two peaks and their weights locate the boundary and say which state is stable where); (ii) the same at N4 = 4000, since a blob needs room (T ≫ N4^{1/4}) and volume; (iii) in the blob state, the width against N4^{1/4} and the shape against cos³.

Run: `python3 t16_thin3_pt.py --test`; `python3 t16_thin3_pt.py --T 20 --N4 2000 --ladder=-1.5,-1.75,...,-5 --warm 300 --blocks 3000 --sweeps 5 --every 4 --out results_thin3_pt.json`; two starts: `CAUSAL_THIN=1 [CAUSAL_DELTA0=-8] python3 t16_phase1.py run DIR 20 2000 1 "0.5:-2" --meas 30000`, then `python3 t16_thin3.py profile DIR --last 0.5`.

## S30: the blob forms by itself from a flat start: a blob phase for −1.5 ≤ δ ≤ −0.5 (`results_thin3_blob.json`, `results_thin3_n1000.json`, `results_thin3_pt2.json`, `results_thin3_k4c_d0.json`)

**The question (from S29).** At δ = −2 a blob with a stalk and a spread state both live long, and tempering from δ = −1.5 to −5 settled into the spread state. Which is the equilibrium, and where?

**1. The full ladder δ = 0 … −5 does not answer it (Numeric, Negative).** 21 rungs, T = 20, N4 = 2000, 5000 blocks of 5 sweeps: swap acceptance 0.07 to 0.49, but one round trip only. The rungs δ = 0 and −0.25 hold concentrated histories throughout (f1 0.33 and 0.32, a slice of at most 20 cubes present in 98 % and 72 % of measurements); the rungs from −0.5 down drift to the spread state (f1 0.34 → 0.15 at −0.5 by quarters of the run). Following the replicas: three lost a concentrated profile on the way down, none gained one on the way up. A replica stays only a short time at each rung, so a state that needs some 10^4 sweeps to form never forms; tempering in δ with these run lengths samples the spread branch wherever it is metastable, and says nothing about its stability.

**2. Flat starts form the blob (Numeric).** Single runs from the flat start (first half of thermalization at δ = −8), k2s = 1, k2t = 0.5, last 40 % of 30 000 measured sweeps (60 000 at N4 = 1000; 20 000 at N4 = 4000). "Stalk" is the mean number of slices at the minimal size, 8 cubes; "main run" the longest run of slices above the minimum and the share of the volume above the stalk it holds.

| T, N4 | δ | f1 (halves) | stalk | main run | neighbour corr | k4c | d_s |
|---|---|---|---|---|---|---|---|
| 20, 2000 | −0.5 | 0.37 (0.37 / 0.37) | 1.8 | 18.2, 1.00 | +0.63 | 6.022 ± 0.005 | 1.37, 2.02, 2.60 |
| 20, 2000 | −1 | 0.39 (0.36 / 0.42) | 0.0 | 20, 1.00 | +0.66 | 6.408 ± 0.006 | 1.36, 2.01, 2.67 |
| 20, 2000 | −1.5 | 0.41 (0.40 / 0.42) | 2.9 | 17.0, 1.00 | +0.67 | 6.821 ± 0.003 | 1.36, 2.01, 2.65 |
| 20, 2000 | −2 | 0.14 (0.11 / 0.16) | 0.0 | 20, 1.00 | +0.30 | 7.252 ± 0.004 | 1.39, 2.00, 2.77 |
| 20, 2000 | −2, grown start | 0.41 (0.42 / 0.40) | 0.8 | 19.2, 1.00 | +0.77 | 7.243 ± 0.004 | 1.40, 1.99, 2.71 |
| 40, 1000 | −1.5 | 0.30 (0.26 / 0.33) | 26.0 | 8.7, 0.72 | +0.62 | 6.825 ± 0.008 | 1.18, 1.53, 1.65 |
| 40, 2000 | −1.5 | 0.48 (0.51 / 0.44) | 16.2 | 20.8, 0.92 | +0.70 | 6.821 ± 0.003 | 1.32, 1.86, 2.21 |
| 40, 4000 | −1.5 | 0.62 (0.60 / 0.64) | 15.8 | 22.1, 0.98 | +0.81 | 6.822 ± 0.003 | 1.36, 1.96, 2.57 |

- At δ = −1.5, N4 = 2000, T = 20 the flat start stays flat for about 10 000 sweeps (f1 0.09 to 0.2) and then concentrates (f1 0.34 to 0.43 for the rest of the run), opening a stalk of minimal slices. At δ = −1 the same happens later (f1 0.11 → 0.45 across the run); at δ = −0.5 the history is concentrated from the first measurement. At N4 = 1000 (T = 20, two starts each, `results_thin3_n1000.json`) both starts are concentrated at δ = −0.5, −1 and −1.5 (f1 0.25 to 0.58, 3 to 10 slices at the minimum), and at δ = −2 they stay apart (0.51 and 0.21) as at N4 = 2000.
- At δ = −2 the flat start stays spread and the grown start stays a blob: the boundary between the blob phase and the spread phase lies near δ = −2, with hysteresis, as at a first-order transition (S29).
- **With room in time the stalk is plain.** At T = 40 and δ = −1.5 a flat start ends as one blob and a stalk of about 16 slices at exactly 8 cubes, the kinematic minimum, as in CDT. At N4 = 4000: a blob of 22 slices holding 98 % of the volume above the stalk, slices of 100 to 340 cubes, neighbour correlation +0.81, f1 still rising at the end (0.50 → 0.67). At N4 = 1000 the volume is in a main blob of about 9 slices and smaller lumps.
- **k4c is one number at δ = −1.5:** 6.821 to 6.825 at N4 = 1000, 2000, 4000 and T = 20, 40, within errors of 0.003 to 0.008, as it must be for one phase.

**3. A thermodynamic handle: k4c of a state (`t16_thin3.critical_k4`).** With the volume term eps (N4 − N̄)², a run sitting in one state has k4c = k4 + 2 eps (⟨N4⟩ − N̄), the derivative of that state's ln Z with respect to volume. Of two long-lived states at the same couplings, the one with the larger k4c gains weight as the volume grows. At δ = −2: spread above blob by 0.009 ± 0.006 (N4 = 2000) and 0.018 ± 0.011 (N4 = 1000), not significant. At δ = 0, k2t = 0.5, N4 = 8000 (the frozen pair of S27): the concentrated state above the flat one by 0.040 ± 0.004, ten standard errors, so the flat history at δ = 0 is the unfavoured one. At k2t = 1, δ = 0 (the long pair of S27): spread above concentrated by 0.015 ± 0.004.

**What is and is not shown (Inferred).**
1. **A blob phase exists.** For −1.5 ≤ δ ≤ −0.5 (k2s = 1, k2t = 0.5; N4 = 1000 to 4000) thin 3+1 histories started flat go by themselves to a blob of strongly correlated slices (+0.6 to +0.8) and, when the time circle is longer than the blob, a stalk at the minimal slice. This is the qualitative form of CDT's de Sitter phase, reached from a start that does not contain it. S29's reading that tempering favoured the spread state there is withdrawn.
2. **Its boundary to the spread phase is near δ = −2 and looks first order** (two long-lived states, no tunnelling in 60 000 sweeps even at N4 = 1000).
3. **Not shown: that the blob is a four-dimensional de Sitter space.** The test is the scaling: time extent ∝ N4^{1/4}, slice volumes ∝ N4^{3/4}, profile cos³. The main run at T = 40 is 21 slices at N4 = 2000 and 22 at N4 = 4000, where N4^{1/4} would give a factor 1.19; but the blobs are still contracting at the end of these runs (f1 rising), so no exponent can be read. The spectral dimension inside the blob histories is 2.6 to 2.7 at the long scale (T = 20) against 2.8 to 3.1 in the spread phase, so it is not near 4 either.
4. The profile at δ = 0 is still frozen in single runs; k4c says the concentrated state is favoured there.

**Status.** Phase 2b in 3+1 has its first positive result: a blob-with-stalk phase that forms spontaneously. Next, in this phase (δ = −1 or −1.5): long runs at T = 40 to 80 and N4 = 2000, 4000, 8000 until the blob is stationary (two starts: flat, and a blob too narrow), then the extent against N4^{1/4}, the profile against cos³, the fluctuations of slice volumes about the mean profile, and d_s at larger volume.

Run: `CAUSAL_THIN=1 CAUSAL_DELTA0=-8 python3 t16_phase1.py run DIR 40 4000 1 "0.5:-1.5" --meas 20000`; `python3 t16_thin3.py profile DIR --last 0.4` (prints f1, the blob measures and k4c).

## S31: does the blob scale like a four-dimensional de Sitter space? Extent against volume at δ = −1.5 (`t16_thin3.py scaling`, `results_thin3_scaling.json`)

**The test.** In CDT's de Sitter phase the blob's extent in time grows as N4^{1/4}, its slices as N4^{3/4}, and the mean profile is cos³. Here: T = 40, k2s = 1, k2t = 0.5, δ = −1.5, N4 = 1000 to 8000, flat and grown starts, last half of each run. Measures, all on b_t = N_t − 8 (the stalk subtracted): *occupied* = (Σ b)² / Σ b², the number of slices the volume effectively sits in (1.81 B for a profile A cos³(t/B)); the r.m.s. *width* about the centre; the largest slice's share of the volume; the number of *lumps* (runs of slices above the minimum); the number of slices in the *stalk*. Errors are the spread of four consecutive blocks.

| N4 | start | measured sweeps | occupied (by block) | width | largest share | lumps | stalk | d_s at 40–120 |
|---|---|---|---|---|---|---|---|---|
| 1000 | flat | 80 000 | 9.1 ± 1.0 (11.6, 9.7, 7.5, 7.5) | 7.7 ± 0.4 | 0.127 | 2.9 | 28.0 | 1.65 |
| 1000 | grown | 80 000 | 8.3 ± 0.3 (8.1, 8.1, 9.1, 7.9) | 6.8 ± 0.3 | 0.168 | 3.6 | 25.7 | 1.61 |
| 2000 | flat | 60 000 | 16.0 ± 0.6 (16.6, 17.1, 15.9, 14.2) | 6.9 ± 0.1 | 0.100 | 2.4 | 15.1 | 2.19 |
| 2000 | grown | 60 000 | 16.5 ± 0.3 (17.2, 16.8, 16.2, 15.7) | 8.1 ± 0.8 | 0.097 | 2.2 | 15.6 | 2.20 |
| 4000 | flat | 20 000 | 16.4 ± 0.4 (17.1, 17.0, 16.2, 15.2) | 5.6 ± 0.1 | 0.102 | 2.1 | 15.6 | 2.57 |
| 4000 | grown | 30 000 | 19.3 ± 0.5 (20.7, 19.2, 18.7, 18.4) | 7.7 ± 0.3 | 0.099 | 1.4 | 9.1 | 2.57 |
| 8000 | flat | 40 000 | 13.5 ± 0.2 (13.7, 12.9, 13.7, 13.7) | 5.6 ± 0.1 | 0.136 | 1.3 | 14.9 | 2.69 |

**Findings.**
1. **Stationary, and the same from both starts, at N4 = 1000 and 2000 only.** At N4 = 2000 the two starts agree (occupied 16.0 and 16.5; f1 wandering between 0.2 and 0.5 in both). At N4 = 4000 they have not met (16.4 falling, 19.3 falling); at N4 = 8000 there is one start, steady over its last 20 000 sweeps.
2. **The extent does not grow as N4^{1/4} (Numeric, Negative).** From N4 = 2000 to 8000 a de Sitter blob would widen by 1.41, from 16 occupied slices to 23. It goes to 13.5: the blob at N4 = 8000 is not wider than at 2000, it is taller (largest slice 890 cubes of 6540 against 160 of 1630; largest share 0.10 → 0.14). From 1000 to 2000 the occupied slices double (8.7 → 16.2), but at 1000 the volume is in three lumps, not one blob. So over the range where there is one blob, the time extent stays at 13 to 19 slices while the slices grow in proportion to the volume or faster. That is the scaling of a blob of fixed duration, which becomes a condensate in the large-volume limit, not of a four-sphere. (Corrected in S33: on 80 slices the same volume at the same couplings is a chain of 35 occupied slices, and its k4c is higher; the narrow core on 40 slices is the unfavoured state. The extent does grow, but as N4^{0.56}, still not N4^{1/4}.)
3. **The shape is not cos³ either, as far as it can be seen.** At N4 = 8000 the history is a dense core of about ten slices (300 to 1000 cubes each) with a thin tail of about twelve (50 to 230) on one side, then the stalk. Fits of A cos^p(t/B) to the centred mean profile leave residuals of 0.3 to 0.45 for p = 1, 2, 3, free p, and a Gaussian alike: the profiles keep long-lived lumps, the runs hold too few independent shapes, and no form is preferred.
4. **Small volumes fragment.** At N4 = 1000 the volume sits in about three lumps of five to ten slices separated by minimal slices; at 2000, two; at 4000 and 8000, one to two. Single blobs need N4 ≳ 4000 at this coupling.
5. **The spectral dimension at the long scale rises with volume:** 1.6, 2.2, 2.6, 2.7 for N4 = 1000 to 8000 (the same from both starts where both exist). Still below 3 at 8000, and still rising.
6. k4c is 6.803 to 6.822 in all seven runs (errors 0.002 to 0.007); the runs that are still relaxing sit 0.01 to 0.015 below the stationary ones.

**Status.** The blob phase of S30 is confirmed at four sizes and from two starts where runs are long enough, but its scaling is not that of CDT's de Sitter phase at this point of the coupling space: fixed extent, growing slices. What this leaves open, in order of cost: (i) other points of the blob phase (δ = −0.5 and −1, and k2t ≠ 0.5), since CDT's phase C also has a subregion (the bifurcation phase) where the blob narrows; (ii) two starts at N4 = 4000 and 8000 run to agreement, which needs several times 10^5 sweeps at these sizes; (iii) T = 80 at N4 = 8000, to be sure the tail and the periodic time are not shaping the core.

Run: `CAUSAL_THIN=1 [CAUSAL_DELTA0=-8] python3 t16_phase1.py run DIR 40 8000 1 "0.5:-1.5" --meas 40000`; `python3 t16_thin3.py scaling DIR --last 0.5`.

## S32: the extent across the blob phase: δ = −0.5 and −1 (`results_thin3_scaling2.json`)

**The question (from S31).** At δ = −1.5 the blob's extent does not grow with the volume. Does another part of the blob phase scale as N4^{1/4}?

**Runs.** k2s = 1, k2t = 0.5, flat starts, δ = −0.5 and −1, N4 = 2000 (60 000 measured sweeps) and 8000 (40 000), T = 40 and 80; last half used; measures as in S31.

| δ | N4 | T | occupied (by block) | largest share | lumps | stalk | neighbour corr | d_s at 40–120 |
|---|---|---|---|---|---|---|---|---|
| −0.5 | 2000 | 40 | 15.2 ± 0.5 (15.6, 15.8, 15.6, 13.8) | 0.101 | 4.0 | 19.7 | +0.69 | 2.19 |
| −0.5 | 2000 | 80 | 15.5 ± 0.2 (15.4, 15.5, 16.0, 15.0) | 0.082 | 8.4 | 59.6 | +0.56 | 1.61 |
| −0.5 | 8000 | 40 | 24.9 ± 0.3 (25.3, 25.3, 25.0, 24.1) | 0.065 | 1.0 | 6.0 | +0.79 | 2.83 |
| −0.5 | 8000 | 80 | 36.5 ± 0.6 (37.3, 37.6, 36.1, 35.0) | 0.054 | 4.4 | 22.6 | +0.73 | 2.57 |
| −1 | 2000 | 40 | 13.0 ± 0.5 (12.9, 11.8, 14.0, 13.4) | 0.114 | 2.2 | 21.6 | +0.72 | 2.18 |
| −1 | 8000 | 40 | 26.1 ± 0.4 (26.1, 25.5, 27.2, 25.5) | 0.069 | 1.0 | 2.5 | +0.74 | 2.83 |
| −1 | 8000 | 80 | 37.4 ± 0.8 (39.5, 37.5, 37.3, 35.5) | 0.050 | 3.6 | 23.8 | +0.78 | 2.59 |
| −1.5 (S31) | 2000 | 40 | 16.0, 16.5 (two starts) | 0.10 | 2.3 | 15 | +0.70 | 2.19 |
| −1.5 (S31) | 8000 | 40 | 13.5 ± 0.2 | 0.136 | 1.3 | 14.9 | +0.83 | 2.69 |

**Findings.**
1. **At δ = −0.5 and −1 the extent grows much faster than N4^{1/4} (Numeric, Negative).** At N4 = 8000 on 40 slices the blob fills the circle (34 to 38 slices above the minimum, a stalk of 2 to 6): the time circle, not the volume, sets its length. On 80 slices the same volume occupies 36.5 and 37.4 slices against 15.3 and 13.0 at N4 = 2000: factors 2.4 and 2.9 for four times the volume, exponents 0.63 and 0.76, where a four-sphere has 0.25 (factor 1.41). The slices grow little: the typical slice of the occupied part holds about 90 to 100 cubes at N4 = 2000 and 160 to 170 at N4 = 8000.
2. **With room in time the volume breaks into lumps.** On 80 slices at N4 = 8000 there is not one blob but about four lumps separated by minimal slices (3.6 and 4.4 on average); at N4 = 2000 on 80 slices, about eight. On 40 slices at N4 = 8000 the single blob is the circle forcing the lumps together. A chain of lumps whose number grows with the volume is the opposite of one four-sphere.
3. **Two regimes inside the blob phase.** For δ = −0.5 and −1: a chain of lumps, extent growing as N4^{0.6 to 0.8}. For δ = −1.5: one dense core whose extent does not grow (13.5 slices at N4 = 8000 against 16 at 2000, exponent about −0.1) and whose slices grow with the volume. The fourth-root law lies between the two as a number, but neither regime has it, and a value met only at one tuned coupling between −1 and −1.5 would be a crossing, not a phase. (Corrected in S33: there are not two regimes. At δ = −1.25 and −1.5 on 80 slices the volume is a chain of lumps as well.)
4. The spectral dimension at the long scale is the same in both regimes at equal size: 2.2 at N4 = 2000 and 2.6 to 2.8 at N4 = 8000 (T = 40), lower on 80 slices (thinner slices). Neighbouring slices stay strongly correlated (+0.6 to +0.8).
5. Limits: flat starts only; the N4 = 8000 runs at T = 80 are still contracting slowly (occupied 39.5 → 35.5 at δ = −1 across the last 20 000 sweeps), so the exponents 0.63 and 0.76 are upper estimates, though far from 0.25; k2t = 0.5 only.

**Status.** Phase 2b in 3+1: thin histories have a blob phase with strongly correlated slices and a stalk, but in none of the three couplings measured does the blob scale as a four-dimensional de Sitter space. It is a chain of lumps at weak |δ| and a core of fixed duration at δ = −1.5. Open: the interval −1.5 < δ < −1, where the behaviour changes (is there a transition between the two regimes, and what is the extent's exponent there at N4 = 2000, 8000 and a third size); and the other coupling, k2t, which in CDT's phase diagram is the direction (the asymmetry Δ) along which the de Sitter phase opens up.

Run: `CAUSAL_THIN=1 CAUSAL_DELTA0=-8 python3 t16_phase1.py run DIR 80 8000 1 "0.5:-1" --meas 40000`; `python3 t16_thin3.py scaling DIR --last 0.5 --out results_thin3_scaling2.json`.

## S33: the interval −1.5 ≤ δ ≤ −1 and the k2t direction (`results_thin3_scaling3.json`)

**Runs.** Flat starts, k2s = 1; N4 = 8000 on 80 slices (40 000 measured sweeps) at (k2t, δ) = (0.5, −1.25), (0.5, −1.5), (1, −0.5), with N4 = 2000 partners on 40 and 80 slices; and a survey at N4 = 2000, T = 40 (30 000 sweeps) at k2t = 0 and 1. Last half used; measures as in S31.

| k2t, δ | N4 | T | occupied (by block) | lumps | stalk | largest share | neighbour corr | k4c | d_s at 40–120 |
|---|---|---|---|---|---|---|---|---|---|
| 0.5, −1.25 | 2000 | 40 | 16.0 ± 0.5 | 2.5 | 16.9 | 0.101 | +0.68 | | |
| 0.5, −1.25 | 2000 | 80 | 13.7 ± 0.4 | 5.7 | 60.5 | 0.085 | +0.66 | 6.581 ± 0.008 | 1.64 |
| 0.5, −1.25 | 8000 | 80 | 42.7 ± 0.3 (43.4, 42.5, 42.5, 42.2) | 2.6 | 20.1 | 0.044 | +0.73 | 6.614 ± 0.002 | 2.61 |
| 0.5, −1.5 | 8000 | 80 | 34.9 ± 0.6 (35.4, 33.7, 34.2, 36.3) | 2.3 | 32.4 | 0.057 | +0.82 | 6.823 ± 0.001 | 2.57 |
| 0.5, −1.5 (S31) | 8000 | 40 | 13.5 ± 0.2 | 1.3 | 14.9 | 0.136 | +0.83 | 6.810 ± 0.003 | 2.69 |
| 1, −0.5 | 2000 | 40 | 17.1 ± 0.5 | 1.5 | 15.1 | 0.099 | +0.74 | | |
| 1, −0.5 | 2000 | 80 | 19.3 ± 0.8 | 4.5 | 50.6 | 0.071 | +0.70 | 7.382 ± 0.004 | 1.64 |
| 1, −0.5 | 8000 | 80 | 51.8 ± 0.7 (50.1, 53.3, 52.2, 51.5) | 1.2 | 5.0 | 0.040 | +0.78 | 7.396 ± 0.003 | 2.72 |

Survey at N4 = 2000, T = 40: k2t = 0, δ = −1: occupied 21.4, one lump; k2t = 0, δ = −1.5: 19.9; k2t = 1, δ = −1: 22.4 (still forming); k2t = 1, δ = −1.5: no blob (f1 0.04, no slice below 18 cubes on average, neighbour correlation −0.12: the spread phase).

**Findings.**
1. **S31's narrow core was the unfavoured state; the correction.** At k2t = 0.5, δ = −1.5, N4 = 8000, the run on 80 slices gives a chain of 34.9 occupied slices (2.3 lumps, slices of about 170 cubes), not the dense core of 13.5 slices found on 40 slices in S31. Both runs have a stalk, so the time circle is not what separates them; they are two long-lived states. Their k4c differ: 6.823 ± 0.001 (chain) against 6.810 ± 0.003 (core), 0.014 ± 0.003 in favour of the chain. So the "fixed duration" of S31, and the "two regimes" of S32, are withdrawn: at δ = −1.5 the favoured state is the chain, as at the other couplings. With the N4 = 2000 value of 16 the extent's exponent at δ = −1.5 is 0.56.
2. **No coupling between δ = −0.5 and −1.5 gives the fourth-root law.** At δ = −1.25 the extent goes from 13.7 to 16.0 (N4 = 2000, T = 80 and 40) to 42.7 (N4 = 8000): exponent 0.71 to 0.82. Collected at k2t = 0.5 with N4 = 2000 → 8000: δ = −0.5: 0.63; −1: 0.76; −1.25: 0.71 to 0.82; −1.5: 0.56. A four-sphere has 0.25.
3. **k2t = 1 is the same, and longer.** At (1, −0.5), N4 = 8000 fills even 80 slices: one connected run of about 75 slices with a stalk of 5, occupied 51.8, against 17.1 to 19.3 at N4 = 2000: exponent at least 0.71 to 0.80 (the circle limits it). The boundary to the spread phase moves with k2t: between δ = −1 and −1.5 at k2t = 1, near δ = −2 at k2t = 0.5, beyond −1.5 at k2t = 0.
4. **k2t = 0 is frozen at its edges.** At (0, −1) the blob's two ends sit on the same slices for the whole run (occupied 21.3, 21.4, 21.4, 21.4 by block; the stalk is slices 14 to 27 at every measurement shown) while the interior fluctuates. Its numbers are not equilibrium values and it is left out of the scaling.
5. **One picture for the blob phase:** the volume sits in slices of a typical size that grows slowly with the volume (about 90 to 100 cubes at N4 = 2000, 130 to 170 at 8000), strung along the time direction in one or several lumps, strongly correlated from slice to slice (+0.7 to +0.8), with a stalk of minimal slices filling the rest. The extent grows as N4^{0.6 to 0.8}: closer to a tube (exponent 1) than to a four-sphere (1/4). The spectral dimension at the long scale is 2.6 to 2.7 at N4 = 8000 at every coupling.
6. Limits: flat starts only at N4 = 8000 (the two-state finding at δ = −1.5 shows a second start matters); N4 = 8000 runs of 40 000 sweeps; two sizes per exponent.

**Status.** Phase 2b in 3+1: the blob phase of thin histories is mapped at k2s = 1 for k2t = 0.5 and 1 and does not contain a de Sitter phase: its histories are elongated chains, extent ∝ N4^{0.6 to 0.8}. Untested: k2s ≠ 1; k2t > 1; and whether the chain's slices themselves are three-dimensional (their spectral and Hausdorff dimensions), which would say whether the object is a thin tube of 3-spheres or something more ramified.

Run: `CAUSAL_THIN=1 CAUSAL_DELTA0=-8 python3 t16_phase1.py run DIR 80 8000 1 "0.5:-1.25" --meas 40000`; `python3 t16_thin3.py scaling DIR --last 0.5 --out results_thin3_scaling3.json`.

## S34: why the blob elongates: the effective transfer matrix from two slices (`t16_tm2.py`, `results_tm2.json`)

**The idea (after Ambjørn, Gizbert-Studnicki, Görlich, Jurkiewicz, JHEP 09 (2012) 017, arXiv:1205.3791; all phases: arXiv:1403.5940).** In CDT the profile of the de Sitter blob follows from an effective transfer matrix between neighbouring slices that depends only on their volumes,

  −ln ⟨n|M|m⟩ = (n − m)² / (Γ (n + m)) + μ ((n + m)/2)^{1/3} − λ (n + m)/2,

a kinetic term and a potential. The N^{1/3} potential is what holds the blob together: with it the extent is ∝ N4^{1/4} and the profile cos³. With T = 2 the two steps join the same two slices, so P(n, m) ∝ ⟨n|M|m⟩² (M is symmetric here too: reversing a thin layer is a bijection, S25), and both terms can be measured in a small system. Here: k2s = 1, k2t = 0.5, δ = −1.5, k4 = 6.90, two slices, ten volumes N̄4 = 60 to 1800 (slices of 24 to 740 cubes).

**1. The kinetic term has the CDT form (Numeric).** Var(n − m) at the ten volumes is 3.6 to 4.1 times s = n + m throughout: as a power law Var ∝ s^{0.98}; as a line, Var = (Γ/4)(s − s0) with **Γ = 15.3**, s0 = −2 (15.35 with the complete data). The distribution of n − m is close to Gaussian (excess kurtosis −0.31 to +0.08). So the slice-to-slice coupling is (n − m)²/(Γ(n + m)), the form found in CDT. (Corrected in S37: chains of 3, 6 and 20 slices do not have the fluctuation spectrum of this coupling. Most of Var(n − m) is noise of each slice on its own, and the stiffness of the long modes is several times smaller than Γ = 15.3 suggests.)

**2. The potential is nearly absent (Numeric).** With the volume term eps (N4 − N̄4)² a run settles where d ln Z₂/dN4 = k4c(N4) = k4 + 2 eps (⟨N4⟩ − N̄4). A term μ N^{1/3} in the potential gives k4c = λ + c N4^{−2/3}; a power of the volume in Z (a term in ln N4) gives c / N4.

| N̄4 | 60 | 100 | 150 | 220 | 300 | 450 | 600 | 900 | 1200 | 1800 |
|---|---|---|---|---|---|---|---|---|---|---|
| k4c | 6.851 | 6.903 | 6.889 | 6.893 | 6.887 | 6.903 | 6.896 | 6.897 | 6.911 | 6.902 |
| ± | 0.002 | 0.002 | 0.004 | 0.008 | 0.010 | 0.005 | 0.005 | 0.005 | 0.004 | 0.003 |

From N̄4 = 150 to 1800 k4c moves by 0.024 at most. Fits over that range: c = −0.55 ± 0.16 with N4^{−2/3} (χ²/dof 1.34), c = −2.5 ± 0.7 with 1/N4 (1.36), and p = 0.5 or a free power fit as well (1.35, 1.34). (Corrected in S39: two further ladders with different seeds give c = −0.01 ± 0.15, with the spread between seeds as the error; the three and a half standard errors below are not reproduced, and the term is compatible with zero.) So a volume dependence beyond the linear term is there at three and a half standard errors, with the sign of CDT's term (as −ln Z₂ ∋ +1.6 ± 0.5 N4^{1/3}), but the data cannot tell N^{1/3} from ln N, and either way it is small against the linear term (0.024 in 6.9). (How it compares in size with CDT's measured μ is not worked out here: the units of volume differ.)

**3. Why this gives chains (Inferred).** Without the potential the effective action per step is (ṅ)²/(Γ n) − λ n. In x = √n this is a harmonic oscillator, (4/Γ) ẋ² − λ x², whose solutions at fixed total volume V are n = A² cos²(ωt) with any ω; their action is (4/Γ) V ω², smallest for ω → 0. Nothing but the minimal slice and the length of the time circle stops the blob from stretching, so the volume spreads along time in slices of whatever size the cut-off allows: an extent growing almost in proportion to the volume, which is what S32 and S33 measured (exponents 0.56 to 0.82, slices of 90 to 170 cubes, the circle filled at k2t = 1). It is the N^{1/3} term that would make a short fat blob cost less than a long thin one. The same reasoning says where a de Sitter phase would have to come from: a part of the coupling space where the two-slice potential has a clear N^{1/3} term.
(A cross-check that fails: inside the long chains Var(N_{t+1} − N_t) / s is 8 to 22 and grows with s, more than Γ/2 = 7.7; the chains' lumps add systematic slopes to the neighbour differences, so the chains do not test Γ.)

**Status.** The elongation of the blob (S31 to S33) has a cause that can be measured in a system of two slices: the kinetic term is right, the potential that should hold the blob together is at most weakly present at these couplings. This turns the search for a de Sitter phase into a search in a small system: scan k2s, k2t, δ with two slices for a large N^{1/3} term in k4c(N4), then go to chains only there. Cost: about 20 minutes of CPU per coupling at the present precision (±0.003 to 0.01 in k4c), which is too coarse to separate N^{1/3} from ln N; ten times the statistics is needed for that.

Run: `python3 t16_tm2.py run DIR [--T 2 --k2t 0.5 --delta -1.5 --k4 6.90]`; `python3 t16_tm2.py analyse DIR --out results_tm2.json`.

## S35: two-slice scan of the couplings for the potential term (`t16_tm2.py scan`, `results_tm2_scan.json`)

**The scan.** For each coupling: a pilot run finds k4c, then two slices at N̄4 = 100, 200, 400, 800, 1600 give k4c(N4), the spread of k4c over the five volumes, the coefficient c of a fit k4c = λ + c N4^{−2/3} (CDT's potential has c < 0), and the kinetic coefficient Γ. Errors on c are formal (they come from block errors of the mean volume and are dominated by the smallest volume); read c to about ±0.2. (Corrected in S39: k4c scatters between seeds and between volumes by 0.01 to 0.05 at these run lengths, so single-seed values of c are good to about ±1 at best, and the signs in the table below are not established.)

| k2s | k2t | δ | k4c at 100 … 1600 | spread | c | Γ | moves | phase of long chains |
|---|---|---|---|---|---|---|---|---|
| 0 | 0.5 | −1.5 | 3.540, 3.483, 3.501, 3.511, 3.512 | 0.056 | −0.8 | 0 | 0.000 | product (no moves) |
| 0.5 | 0.5 | −1.5 | 5.006, 5.034, 5.025, 5.042, 5.038 | 0.036 | −0.6 | 4.0 | 0.058 | not run |
| 1 | 0.5 | −1.5 | (ten volumes, S34) | 0.024 | −0.55 | 15.3 | 0.18 | blob (chain) |
| 1.5 | 0.5 | −1.5 | 9.120, 9.102, 9.076, 9.067, 9.090 | 0.053 | +1.4 | 15.9 | 0.186 | not run |
| 2 | 0.5 | −1.5 | 9.77, 8.97, 9.17, 8.25, 7.79 | 1.97 | — | 0 | 0.200 | frozen: not equilibrium |
| 3 | 0.5 | −1.5 | 13.04, 11.84, 11.24, 9.54, 10.34 | 3.50 | — | 0 | 0.200 | frozen: not equilibrium |
| 1 | 0 | −1.5 | 5.612, 5.592, 5.611, 5.587, 5.583 | 0.029 | +0.9 | 17.0 | 0.188 | blob (frozen edges) |
| 1 | 1 | −1.5 | 8.267, 8.290, 8.292, 8.294, 8.296 | 0.029 | −0.7 | 11.4 | 0.145 | spread |
| 1 | 2 | −1.5 | 11.433, 11.403, 11.417, 11.419, 11.420 | 0.030 | −0.5 | 0.2 | 0.003 | product |
| 1 | 0.5 | 0 | 5.741, 5.725, 5.670, 5.686, 5.707 | 0.070 | +1.6 | 16.7 | 0.188 | blob (frozen) |
| 1 | 0.5 | −0.5 | 6.116, 6.101, 6.116, 6.096, 6.118 | 0.022 | +0.1 | 15.6 | 0.183 | blob (chain) |
| 1 | 0.5 | −3 | 8.134, 8.162, 8.174, 8.185, 8.174 | 0.051 | −1.0 | 10.8 | 0.146 | spread |

**Findings.**
1. **No coupling has a strong potential term (Numeric, Negative).** Wherever the two-slice system equilibrates, k4c changes by 0.02 to 0.07 over a factor 16 in volume, and |c| ≤ 1.6. The kinetic term is present wherever there are moves: Var(n − m) ∝ (n + m)^{0.96 to 1.00}, Γ from 4 to 17.
2. **The sign of the weak term follows the phase, the wrong way round for a de Sitter blob.** c is positive or zero in the blob phase (δ = 0: +1.6; δ = −0.5: +0.1; k2t = 0: +0.9) and negative, CDT's sign, towards and inside the spread phase (δ = −1.5: −0.55; δ = −3: −1.0; k2t = 1: −0.7). So the slices pull together where c > 0 (larger slices are favoured: the volume gathers in few thick slices, the blob and the stalk) and spread where c < 0, without the N^{1/3} term ever being strong enough to give a blob of finite width. In CDT's terms the blob phase here is on the collapsing side of the potential and the spread phase on the side where the potential would have to be much larger to hold a blob.
3. **The spread phase is not a wide blob.** If the spread phase were a de Sitter blob wider than the time circle, more room would show it. At δ = −3, N4 = 2000 on 80 slices (mean slice 20 cubes) the history relaxes to a flat profile (f1 0.25 → 0.03, width 22.6 of the flat 23.1). At N4 = 4000 on 80 slices the grown start is still relaxing after 30 000 sweeps (f1 0.30 → 0.25), so that size is not settled.
4. **k2s ≥ 2 freezes** in the two-slice system (the mean volume sits at exact multiples of the measurement grid, Var(n − m) = 0, moves fraction exactly 0.200): no update is accepted, and those rows are not equilibrium values. k2s = 0 at δ = −1.5 and k2t = 2 have no moves (product phase).

**Status.** The two-slice measurement explains the chains (S34) and, scanned over k2s, k2t and δ, finds no region of this action with the potential a de Sitter phase needs. Within the action S = Σ_t[−k2t(V_t + 2N_t) − 3 k2s N_t + (k4 + δ) N_t] + Σ_moves(k4 − k2s s_m), thin histories give: a product phase, a spread phase (flat profile, weakly correlated slices), and a blob phase of elongated chains; the kinetic term of CDT's minisuperspace action, and at most a weak potential of either sign. What could add the missing term is outside this action: a coupling to the slices' large-scale shape (in CDT the N^{1/3} term is the spatial curvature of a round three-sphere, so it needs slices that are three-dimensional at large scales, which slices of 100 to 200 cubes were presumed not to be; measured in S36: the slices are fractal in the same way as CDT's own slices, so this is not the obstacle), or larger slices altogether (the blob phase at N4 ≫ 10^4). The dimension of the chains' slices is the next thing to measure, since it decides whether the N^{1/3} term can arise at all.

Run: `python3 t16_tm2.py scan DIR --points 0.5:0.5:-1.5,1.5:0.5:-1.5,... --out results_tm2_scan.json` (points are k2s:k2t:δ; about 17 minutes of CPU each).

## S36: are the slices three-dimensional? Hausdorff and spectral dimension of single slices (`causal.c` with `CAUSAL_SLICEDIM=1`, `t16_slicedim.py`, `results_slicedim.json`)

**The question (from S35).** The N^{1/3} potential of CDT is the curvature of a round three-sphere. Are the slices of the thin histories anything like three-dimensional?

**Measures.** On the dual graph of each slice (cubes joined across squares, 6-regular): the mean distance r from a random cube to all others, binned by slice size, whose growth r ∝ N^{1/d_H} gives the Hausdorff dimension; and the return probability of a lazy random walk, whose decay gives the spectral dimension d_s = −2 d ln P / d ln σ. Unit check: the minimal slice (8 cubes) has r = 1 exactly. Reference, with the same code path in Python: the boundary of an L⁴ block of 4-cubes, a cubulated three-sphere of 8 L³ cubes as round as cubes allow. Its finite-size values are what "three-dimensional" looks like at these sizes: local d_H 2.65, 2.82, 2.90, 2.91 between N = 64, 216, 512, 1000, 1728; d_s 2.75 to 3.09 (σ = 5 to 15) for N = 216 to 1728.

**Runs.** Chains on 20 slices, N4 = 4000, k2s = 1, k2t = 0.5, 20 000 measured sweeps: δ = −1 and −1.5 (blob phase), δ = −3 (spread phase). Slices from 8 to about 600 cubes.

| slice size N | 50 | 98 | 196 | 281 | 397 | 548 |
|---|---|---|---|---|---|---|
| r, δ = −1 | 2.82 | 3.92 | 5.34 | 6.16 | 6.90 | 7.75 |
| r, round sphere | 2.63 | 3.52 | 4.58 | 5.22 | 5.90 | 6.61 |

| | d_H, N 60–250 | d_H, N 200–800 | d_s at σ 5–15 | 10–30 | 20–60 (N ≥ 256) |
|---|---|---|---|---|---|
| δ = −1 (blob) | 2.25 | 2.99 | 1.33 | 1.53 | 1.82 |
| δ = −1.5 (blob) | 2.30 | 2.66 | 1.33 | 1.54 | 1.82 |
| δ = −3 (spread) | 2.56 | — | 1.35 | 1.44 | 1.68 |
| round sphere | 2.65 | 2.83 | 2.75 to 3.09 | 2.43 to 2.97 | — |

**Findings.**
1. **The slices are fractal: Hausdorff dimension near 3, spectral dimension near 1.3 to 1.8.** Distances in a slice are 10 to 20 % longer than in a round sphere of the same size and grow with a d_H of 2.2 to 2.3 for slices of 60 to 250 cubes and 2.7 to 3.0 for 200 to 800, where the round sphere itself shows 2.83. The random walk is far from three-dimensional: d_s = 1.33 at short walks at every slice size (4/3 is the value for branched polymers), rising to 1.5 and 1.8 at longer walks. The same in the blob phase and in the spread phase.
2. **This is what CDT's own slices look like.** In the de Sitter phase of CDT the slices of constant time have d_h ≈ 3 and d_s = 1.56 ± 0.1, and share features with branched polymers (Ambjørn, Jurkiewicz, Loll, *Reconstructing the Universe*, Phys. Rev. D 72, 064014, hep-th/0505154, Section 6). So the fractal slices are not what separates these histories from a de Sitter phase; S35's suggestion that the slices would have to be smooth three-spheres is withdrawn.
3. **What is left as the difference is the potential alone.** Kinetic term: present, of CDT's form (S34). Slices: of CDT's kind (this section). Stalk at the kinematic minimum, strong slice-to-slice correlation, a phase structure with a spread phase and a blob phase: present (S30). The N^{1/3} term in the two-slice effective action: weak or of the wrong sign at every coupling scanned (S35), and with it the fourth-root scaling.

**Status.** The slices pass. The open problem of Phase 2b is now one number: the coefficient of the N^{1/3} term in the effective transfer matrix, which this action does not make large. Two ways on: (i) measure that coefficient properly where it has CDT's sign (δ ≈ −1.5 to −3, k2t ≈ 0.5 to 1; ten times the statistics separates N^{1/3} from ln N) and test whether the spread phase near the blob boundary is a blob of width ≫ T at accessible sizes; (ii) add to the action a term that acts on it directly.

Run: `CAUSAL_SLICEDIM=1 CAUSAL_THIN=1 python3 t16_phase1.py run DIR 20 4000 1 "0.5:-1" --meas 20000`; `python3 t16_slicedim.py analyse DIR/*.txt --out results_slicedim.json`; `python3 t16_slicedim.py reference`.

## S37: the composition test, and the N^{1/3} term put in by hand (`BOOK_INSIGHTS.md` Sections 2 and 4A; `t16_tm2.py compose`, `causal.c` with `CAUSAL_MU`; `results_tm2_compose.json`, `results_thin3_mu.json`)

`BOOK_INSIGHTS.md` (B. Hartshorn, 24 December 2026) works the minisuperspace action through with the Γ of S34 and proposes an order of tests. This section runs the first two.

**0. The note's formula, checked.** For L = ṅ²/(2Γn) + μ n^{1/3} − λ n, inserting n = A cos³(ωt) into the Euler–Lagrange equation (sympy) leaves λ − 9ω²/(2Γ) + (1/cos²)(3ω²/(2Γ) − μ/(3A^{2/3})), which vanishes for λ = 9ω²/(2Γ) and A^{2/3} = 2Γμ/(9ω²); with N3 = 4A/(3ω) this is the note's ω = (2Γμ/9)^{3/8}(3N3/4)^{−1/4}, and its table follows (μ = 1, N4 = 8000: support 16.6, peak 929). The reading of S34's c as μ ≈ 1.1 is arithmetic on the same formula and also holds.

**1. The composition test: it does not compose (Numeric, Negative).** If the weight of a ring of T slices were a product of two-slice kernels with the kinetic term (n − m)²/(Γ(n + m)), small fluctuations about equal slices would obey Var(n_i − n_{i+d}) = Γ n̄ d(T − d)/T, with one Γ for every T and d; mode by mode, ⟨|n_k|²⟩/n̄ = Γ/(2λ_k) with λ_k = 2 − 2cos(2πk/T), largest for the longest mode. Runs at the S34 couplings (k2s = 1, k2t = 0.5, δ = −1.5, k4 = 6.85), n̄ ≈ 200 cubes per slice:

| T | samples | Γ_eff = Var(n_i − n_{i+d}) T / (n̄ d (T − d)) | ⟨|n_k|²⟩/n̄, k = 1 … T/2 |
|---|---|---|---|
| 2 | 80 000 | d = 1: 13.5 ± 0.2 | 3.39 |
| 3 | 29 000 | d = 1: 19.3 ± 0.1 | 6.43 |
| 6 | 25 000 | d = 1: 10.6 ± 0.3; d = 2: 4.8 ± 0.2; d = 3: 5.4 ± 0.2 | 4.06, 3.87, 7.25 |

and, from the long runs of S28 in the spread phase (δ = −3; last half):

| T, N4 | ⟨|n_k|²⟩/n̄, k = 1 … T/2 |
|---|---|
| 20, 2000 (flat start) | 37.9, 7.5, 5.9, 5.1, 4.0, 3.8, 4.1, 4.8, 5.5, 6.1 |
| 20, 4000 (flat start) | 11.6, 5.2, 4.6, 3.6, 3.7, 3.8, 4.0, 4.5, 5.3, 5.6 |
| 20, 4000 (grown start) | 22.9, 3.8, 3.5, 3.0, 3.2, 3.6, 4.2, 4.4, 5.0, 5.7 |

- Γ_eff is not one number: 13.5, 19.3, 10.6 at T = 2, 3, 6, and at T = 6 slices two apart differ *less* than neighbours (Γ_eff 4.8 against 10.6).
- The spectrum is not Γ/(2λ_k). At T = 20 it would fall by a factor 40 from k = 1 to k = 10; it is flat at 3 to 4 from k = 3 to 7 and *rises* to 5.5 to 7 at the staggered mode (k = T/2). Only k = 1 and 2 stand above the floor.
- So the fluctuations of a chain are, to a first approximation, n_t = smooth part + noise of each slice on its own, the noise having variance of about 3.5 to 4 times n̄ (and an extra soft staggered mode). What S34 measured at T = 2 is that noise: 2 × 3.4 n̄ is Var(n − m) = (Γ/4)(2n̄) with Γ = 13.5. The stiffness of the long modes, read from the excess of k = 1, 2 over the floor, is Γ_long ≈ 1 to 5 (it differs between runs: the k = 1 mode is slow), several times smaller than 15.3.
- A physical reading: about two thirds of the moves come as a move in one step and its inverse in the next (S28), a bump of one slice that its neighbours do not share. That is noise of single slices, and an alternating pattern.
- Consequence for the note's table: a smaller Γ widens the blob (support ∝ Γ^{−3/8}): with Γ = 3 and μ = 1, about 30 slices at N4 = 8000 instead of 16.6. The two-slice reading of the potential (k4c against volume) is a statement about ln Z₂ and stands as measured, but the per-slice noise adds a term in ln N to it, which is one more reason the N^{1/3} form cannot be read off at this precision.

**2. The term put in by hand (4A).** `CAUSAL_MU=μ0` adds μ0 Σ_t N_t^{1/3} to the action (`slice_action`; every update takes its dS from it; output with μ0 = 0 is byte-identical; checked runs pass at μ0 = 1). Check on two slices: at N̄4 = 400 the term must lower k4c by (2μ0/3)(0.41)(0.41 N4)^{−2/3} = 0.038 at μ0 = 4; measured −0.027 ± 0.012. (A variant with (N_t − 8)^{1/3}, free at the minimal slice, `CAUSAL_MU_N0=8`, was tried first and froze the blob's edges: a stalk slice growing from 8 to 14 cubes then costs 7.3. It is not used below.)

Runs: μ0 = 4, k2s = 1, k2t = 0.5, δ = −1.5, T = 40, last 40 %:

| N4 | start | occupied (by block) | largest slice | lumps | stalk | f1 | d_s at 40–120 | without the term (S31 to S33) |
|---|---|---|---|---|---|---|---|---|
| 2000 | flat | 5.1 ± 0.4 (6.1, 5.2, 4.7, 4.5) | 448 | 2.1 | 29 | 0.74 | 2.06 | 16.0, in 2 to 3 lumps |
| 2000 | grown | 6.0 ± 0.1 (6.2, 5.9, 5.9, 5.9) | 315 | 1.0 | 31 | 0.78 | 2.08 | 16.5 |
| 4000 | flat | 12.5 ± 0.3 (13.2, 12.4, 12.3, 12.0) | 380 | 3.0 | 20 | 0.44 | 2.53 | 16 to 19 |
| 4000 | grown | 8.5 ± 0.1 (8.8, 8.5, 8.3, 8.2) | 598 | 1.3 | 22 | 0.80 | 2.44 | |
| 8000 | flat | 19.0 ± 0.2 (19.2, 19.3, 19.0, 18.5) | 553 | 1.0 | 13 | 0.61 | 2.80 | 35 on 80 slices; 13.5 (unfavoured core) on 40 |

- **The term does what the minisuperspace picture says, at N4 = 2000 (Numeric).** From both starts the chain of 16 occupied slices becomes one compact blob of 5 to 6 occupied slices (8 to 9 slices above the minimum, peak 290 to 450 cubes) with a stalk of 30. The note's formula with μ = 4 gives 4.0 occupied slices for Γ = 15.3 and 6.1 for Γ = 5; the measured 5 to 6 sits where the smaller stiffness of part 1 puts it. So the engine does produce a compact blob when the action has the term: the positive control passes at this size.
- **The scaling cannot be read yet (Numeric, open).** N4 = 4000: the flat start is still three lumps coarsening (12.5 occupied) and the grown start one blob of 8.5 and falling; N4 = 8000 (flat start): one broad blob of 19, falling slowly. (Corrected in S40: at 10^5 sweeps these become 5.2 and 5.9; the 0.50 was a transient.) From the grown starts, 6.0 → 8.5 is an exponent of 0.50, above 0.25, but the larger blob is still contracting (8.8 → 8.2 across the last 12 000 sweeps) and the two starts at 4000 disagree. Separate lumps merge only by passing volume through the stalk, which the updates do slowly.
- **The shape is not cos³ in these runs:** the grown N4 = 4000 blob is a ramp rising over ten slices to its peak and dropping in three; fits leave residuals of 0.13 to 0.4 with no power preferred.
- The spectral dimension at the long scale is lower with the term at equal volume (2.06 against 2.19 at N4 = 2000; 2.8 at 8000).

**Status.** (i) The two-slice kernel does not compose into the chain: S34's Γ is mostly single-slice noise, and the chain's long-mode stiffness is several times smaller. (ii) The positive control passes where it equilibrates: with μ0 N^{1/3} in the action, N4 = 2000 gives a compact blob of the predicted size from two starts. (iii) Whether that blob scales as N4^{1/4} is open and is an equilibration problem: lumps and wide blobs relax over more than 4 × 10^4 sweeps at N4 ≥ 4000. By the note's rule ("if 4A fails, stop") the search does not stop: 4A has not failed. Next in the note's order is 4C (the free energy of the width by a bias, which is also a way round the slow contraction), with a move that passes volume between lumps across the stalk as its engine counterpart; then 4B. (S38: the move across the stalk was a wrong diagnosis; slice volumes are not conserved locally, and what is slow is changing several consecutive slices together.)

Run: `python3 t16_tm2.py compose FILE [FILE ...] --out results_tm2_compose.json`; `CAUSAL_MU=4 CAUSAL_THIN=1 [CAUSAL_DELTA0=-8] python3 t16_phase1.py run DIR 40 2000 1 "0.5:-1.5" --meas 60000`; `python3 t16_thin3.py scaling DIR --last 0.4 --out results_thin3_mu.json`.

## S38: the free energy of the width (4C), and towers (`causal.c`: `CAUSAL_WL_RANGE`, `CAUSAL_WL_FIXED`, `CAUSAL_XBIAS`, po = 8; `t16_thin3.py width`, `sweep`; `results_thin3_sweep.json`)

**The aim (BOOK_INSIGHTS 4C).** Measure the free energy F of the width of the profile at fixed N4, with and without the hand-put term of S37, and so get round the slow contraction of the blobs. The width variable is the one the engine already tracks: x = √(Σ_t N_t²) / N̄4 (small x: volume spread over many slices; the occupied slices are about (0.82/x)²; it needs no centre on the circle).

**1. Wang–Landau on x does not converge (Numeric, Negative).** T = 40, N4 = 1000, δ = −1.5, μ0 = 0 and 4. With the flatness rule of S18 the histogram never becomes flat (min/mean falls from 0.22 to 0.12 over 40 000 sweeps while the walk widens). With the walk confined to bins (`CAUSAL_WL_RANGE`) and stages of fixed length (`CAUSAL_WL_FIXED`, 20 000 sweeps each, ln f from 0.2 to 0.025) each stage visits a different part of the range, and in the final fixed-bias stage the walker sits in a narrow band (x = 0.18 to 0.23 without the term, 0.30 to 0.42 with it) on a bias it has not learned. No F can be read from it.

**2. A moving harmonic bias gives F only up to a large hysteresis (Numeric).** `CAUSAL_XBIAS="k xa xb"` adds k (x − x0)²/2 and moves x0 from xa to xb and back; the mean force of the unbiased free energy at the visited x is k (x0 − x). T = 40, N4 = 1000, k = 15 000, x0 from 0.16 to 0.42 and back, 100 000 sweeps each way:

| x | 0.184 | 0.21 | 0.236 | 0.262 | 0.288 | 0.314 |
|---|---|---|---|---|---|---|
| occupied slices | 10.6 | 7.2 | 5.4 | 4.3 | 3.7 | 3.4 |
| μ0 = 0: force up / down | 255 / −221 | 720 / −249 | 718 / −64 | 747 / 327 | 1000 / 748 | 1444 / 1370 |
| μ0 = 4: force up / down | −226 / −400 | 102 / −458 | 184 / −98 | 359 / 95 | 652 / 512 | 1521 / 1408 (x = 0.30) |

- The way up and the way down disagree by 300 to 900 in the force over most of the range (integrated: about 65 in F across the sweep without the term, 30 with it), with different numbers of lumps on the two ways (2 to 3 up, 4 down, without the term). The free energy is therefore known only to within tens of units, at N4 = 1000, after 2 × 10^5 sweeps.
- What survives the hysteresis: the mean of the two forces vanishes at **x ≈ 0.18 (about 10.6 occupied slices) without the term and x ≈ 0.23 (about 5.4) with μ0 = 4**; and beyond x ≈ 0.28 (fewer than 4 occupied slices) both ways agree on a steep rise, the same with and without the term: the cost of squeezing the volume into 3 slices is kinetic.
- **How much the term can do (Inferred, from the μ0 = 0 run alone).** To first order the term shifts F(x) by μ0 ⟨Σ_t N_t^{1/3}⟩_x. That mean changes only from 101.5 at x = 0.17 to 95.1 at x = 0.31, because most slices are stalk slices contributing 2 each whatever the blob does: the whole range of widths is worth about 6 μ0, against a kinetic rise of several tens. The measured shift of the force by the term, −410 at x = 0.21, agrees with μ0 times the slope of that mean (about −80 per unit x, so −320). This is why μ0 = 4 narrows the blob only from about 10 to about 5 slices at this size, and it puts a number on what is missing at the S33 couplings: the term's leverage on the width is small at N4 = 1000 and grows as N4^{1/3}.

**3. Towers (po = 8): built, checked, rare, no speed-up.** The diagnosis of S37 was wrong: slice volumes are not conserved locally (an inserted pair changes one slice by itself), so nothing needs to be carried across the stalk. What is slow is changing several consecutive slices together, which the updates do by building a tower (a move in step t, its inverse L steps later) one shift at a time. `tower_insert` and `tower_delete` do it in one update for L = 2 to 10: the move must be independent of every move of the steps it passes and applicable with a regular result on every slice; deletion is refused unless insertion could have proposed the same move. Checked runs pass. Balance against mix 5 (T = 6, N = 600, k4 fixed): |z| ≤ 1.7 with 16 seeds each and 10 000 sweeps; an earlier test with 8 seeds and 6000 sweeps gave 2.3 (N4) and 3.0 (moves), and the two together are about 2.5 standard errors in both, so **the update is not validated and is not used for any number in this README**. It is accepted once in a thousand tries (39 insertions in 38 431 at T = 10, N4 = 2000), and a flat start at N4 = 2000 with μ0 = 4 contracts no faster with it (f1 0.53, width 7.1 after 22 000 sweeps, against 0.54 and 7.9). The reason is general: the action of the added cubes is paid in the acceptance at once, while the entropy that compensates it (k4c is an entropy per cube) is gained only afterwards, by further moves on the new cubes. Any local update that adds volume coherently to L slices pays e^{−cL} first.

**Status.** 4C is not achieved: with these dynamics the free energy of the width cannot be measured to better than tens of units even at N4 = 1000. Its by-products are a second estimate of the equilibrium width with and without the term, and the leverage of the N^{1/3} term on the width (about 6 μ0 at N4 = 1000). The slow variable is identified more sharply than before: the coherent volume of consecutive slices, which no local update changes cheaply. Left in the note's order: 4B (the hinge term), which can be tested in the two-slice system where equilibration is not the problem.

Run: `CAUSAL_XBIAS="15000 0.16 0.42" CAUSAL_MU=4 CAUSAL_THIN=1 CAUSAL_DELTA=-1.5 ./causal 40 1000 1.0 0.5 - 0.004 10000 200000 100 0 0 7 0 5 > FILE`; `python3 t16_thin3.py sweep FILE --k 15000 --out results_thin3_sweep.json`; `CAUSAL_WL="0.2 0.02 20000" CAUSAL_WL_FIXED=1 CAUSAL_WL_RANGE="15 42" ./causal ...` then `python3 t16_thin3.py width FILE`; towers: update mix 8 (line `T`: tries and acceptances of insertion and deletion, then the four kinds of rejection).

## S39: the hinge term (BOOK_INSIGHTS 4B) in the two-slice system (`causal.c` with `CAUSAL_G`; `t16_tm2.py ladder`, `hinge`; `results_tm2_hinge.json`)

**The term.** S → S + g Σ_t Σ_{edges e of slice t} (deg e − 4)². The engine already kept the number of cubes on every edge of a slice; the sum h2 = Σ_e (deg e − 4)² is now carried by each slice and updated when a cube is added or removed, so every update gets its dS from `slice_action`. Checks: output with g = 0 is byte-identical; the full check recomputes h2 from the edge table at every measurement of the checked runs (g = 0, 0.1, 0.3); the minimal slice has h2 = 32 = 16 · 8^{1/3}, the note's value for the round reference.

**Runs.** Two slices, k2s = 1, k2t = 0.5, δ = −1.5, N̄4 = 100 to 1600 (slices of 41 to 690 cubes), k4 from a pilot.

| g | h2 / n at n ≈ 41, 84, 165, 330, 660 | fit h2 = a n + b n^{1/3} | k4c at the five volumes | moves |
|---|---|---|---|---|
| 0 (two seeds) | 3.53, 4.41, 5.33, 5.91, 6.17 | a 6.37, b −34.1 (χ²/dof 82: not this form; h2/n saturates slowly) | 6.898, 6.892, 6.897, 6.898, 6.903 (± 0.003 to 0.012 between seeds) | 0.179 |
| 0.3 | 2.68, 2.72, 2.76, 2.76, 2.81 | a 2.81 ± 0.01, b −1.6 ± 0.1 (χ²/dof 1.7) | 6.070, 6.073, 5.989, 5.939, 5.986 | 0.163 to 0.124 |
| 1.0 | 2.14, 2.74, 3.09, 3.07, 3.35 | not equilibrated (see 3) | 3.93, 3.28, 2.78, 2.85, 2.35 | 0.17 |
| round sphere | 1.35, 0.83, 0.53, 0.34, 0.21 | a 0, b 16 | | |

Acceptance of insertions in a short run at N̄4 = 400 (640 000 tries each): g = 0: 16 908; 0.3: 24 725; 1.0: 3076; 3.0: 930; there h2 / n is 5.2, 2.65, 2.2, 1.85.

**Findings.**
1. **Without the term the slices are full of hinges, and more so the larger they are.** At g = 0 a slice of 660 cubes has h2 = 4060, against 139 for the round sphere of that size: 6.2 per cube and still rising with the size (3.5 at 41 cubes). To first order in g the term therefore adds to the potential a piece that grows *faster* than the volume, the opposite of N^{1/3}.
2. **At g = 0.3 the hinges are halved and become a fixed number per cube: the term only shifts λ (Numeric, Negative).** h2 = 2.81 n − 1.6 n^{1/3} over a factor 16 in size: the hinge density no longer depends on the size, the sub-leading piece is 1 % of the round sphere's 16 n^{1/3} and has the wrong sign. The slices have become more regular locally (and the updates are accepted *more* often than at g = 0), but nothing in h2 scales as n^{1/3}: no hinge lines of a length set by the diameter appear, the hinges stay spread through the volume at 2.8 per cube. k4c at g = 0.3 falls with the volume (c = +3 from one seed, uncertain by about ±1), not the direction asked for.
3. **Larger g freezes before it smooths.** At g = 1 and 3 insertions are accepted 5 and 18 times less often than at g = 0, the hinge density is still 2.2 and 1.85 per cube at 175 cubes (the round sphere: 0.5), and the g = 1 ladder shows h2 / n rising with the size and k4c drifting by 1.6 across the volumes: these runs keep the hinges they were grown with and are not equilibrium values.
4. **The kill condition of the note is met.** c does not go below −1 at any g where the system equilibrates, and the slices freeze near g ≈ 1. The assumption that fails is that large g selects smooth slices: it lowers the hinge density by a factor 2 to 3 and then stops the dynamics, with the hinges at a fixed density, not on lines.
5. **A by-product on the errors of S34 and S35.** The two seeds at g = 0 give c = −0.01 ± 0.15 with the spread between seeds as the error, where S34's ten-volume ladder gave −0.55 ± 0.16. Single runs of this length scatter in k4c by 0.01 to 0.05 beyond their block errors. So the weak potential of S34 is compatible with zero, and the signs of c in S35's scan are not established. S34's conclusion (the term is weak) and S35's (no coupling makes it strong) are unchanged; "it has CDT's sign towards the spread phase" is withdrawn.

**Status.** Of the note's three terms: 4A (N^{1/3} by hand) gives a compact blob at N4 = 2000 and is unequilibrated above (S37); 4C (the width's free energy) is limited by hysteresis (S38); 4B (hinges) fails its own kill condition (this section). The engine with the hinge term is kept (`CAUSAL_G`, default 0): at g ≈ 0.3 it gives locally more regular slices at no cost in mobility, which is a different use from the one proposed.

Run: `CAUSAL_G=0.3 python3 t16_tm2.py ladder DIR --seed 5`; `python3 t16_tm2.py hinge DIR [DIR ...] --out FILE` (several directories: seeds of one coupling).

## S40: the term put in by hand at 10^5 sweeps: does the positive control scale? (`results_thin3_mu2.json`)

**The question (from S37, S39).** With μ0 Σ_t N_t^{1/3} in the action the blob is compact at N4 = 2000. Run long enough, does its extent grow as N4^{1/4}? This is the one test left in the note's plan that can show the fourth-root law in this engine.

**Runs.** μ0 = 4, k2s = 1, k2t = 0.5, δ = −1.5, 100 000 measured sweeps (150 000 at N4 = 1000 on 20 slices; 60 000 for the second seed at 4000), last 30 % used.

| N4 | T | start | occupied (by block) | lumps | stalk | largest slice's share | d_s at 40–120 |
|---|---|---|---|---|---|---|---|
| 500 | 40 | grown / flat | 2.95 / 1.97, frozen | 3 / 2 | 37 / 38 | 0.12 | 1.2 |
| 1000 | 20 | grown | 3.50 ± 0.07 (3.39, 3.48, 3.46, 3.69) | 1.0 | 15.0 | 0.32 | 2.11 |
| 1000 | 40 | grown | 4.14 ± 0.16 (4.63, 4.03, 4.01, 3.90) | 2.1 | 33.7 | 0.24 | 1.64 |
| 1000 | 40 | flat | 3.82 ± 0.14 (4.22, 3.72, 3.63, 3.70) | 2.0 | 33.7 | 0.26 | 1.63 |
| 2000 | 40 | grown | 5.16 ± 0.09 (5.36, 5.17, 5.14, 4.95) | 1.0 | 32.0 | 0.24 | 2.06 |
| 2000 | 40 | flat | 4.56 ± 0.09 (4.37, 4.75, 4.65, 4.48) | 1.8 | 30.2 | 0.28 | 2.03 |
| 4000 | 40 | grown, seed 7 | 5.92 ± 0.03 (5.97, 5.90, 5.84, 5.96) | 1.0 | 25.7 | 0.25 | 2.41 |
| 4000 | 40 | grown, seed 11 (60 000 sweeps) | 9.18 ± 0.09 (9.15, 8.96, 9.42, 9.18) | 1.0 | 21.2 | 0.19 | 2.44 |

**Findings.**
1. **The blobs keep contracting for 10^5 sweeps, and S37's exponent was a transient.** N4 = 2000 (grown): 6.0 occupied slices at 60 000 sweeps (S37), 5.2 at 100 000 and still falling; the flat start has come down to 4.6 with one small satellite left. N4 = 4000 (grown, seed 7): 8.5 at 30 000 sweeps (S37), 5.9 at 100 000, steady over the last 30 000. The exponent 0.50 read from 6.0 and 8.5 in S37 is withdrawn.
2. **N4 = 1000 to 2000, the two sizes where two starts agree: exponent about 0.4 to 0.5 (Numeric).** One clean lump at N4 = 1000 (T = 20): 3.50 ± 0.07. N4 = 2000: 4.6 to 5.2. Ratio 1.30 to 1.47, exponent 0.38 to 0.56 in N4. But these blobs are three to five slices across; at that size the lattice, not a continuum profile, sets the shape.
3. **N4 = 4000 is not equilibrated: two seeds, 5.9 and 9.2 (Numeric, open).** Seed 7 ends as one peak (slices 164, 312, 506, 812, 550, 164); seed 11, after 60 000 sweeps, is a blob with two humps (peaks of 218 and 534 cubes five slices apart) that has not changed over its last 18 000 sweeps. With 5.9 the step from 2000 to 4000 has a ratio of 1.14 to 1.29 (exponent 0.19 to 0.37, the fourth-root law inside the range); with 9.2 it has 1.8 to 2.0. The data do not decide.
4. **N4 = 500 on 40 slices is all stalk** (320 of its 410 slice cubes): two or three single slices of 40 cubes, frozen. Not a test.
5. **The shape is more peaked than cos³** in every equilibrated run: a slow ramp on one side, a sharp peak, a steep fall; free-power fits run to their upper limit (p = 7) and a Gaussian fits better than cos³ (residual 0.10 to 0.18 against 0.12 to 0.20).

**What this means for the positive control (Inferred).** It passes in kind and is undecided in scaling. The N^{1/3} term turns chains into single compact blobs at every size from 1000 to 4000, by an amount of the predicted order. But at μ0 = 4 the blobs are 3.5 to 6 slices across at the volumes that can be equilibrated, too narrow for an asymptotic law, and at N4 = 4000 two seeds still disagree after 6 to 10 × 10^4 sweeps. A weaker term would give wider blobs but has even less leverage on the width (S38) and relaxes more slowly. Within the reach of this engine on two cores (N4 ≤ 4000, 10^5 sweeps), the fourth-root law can be neither shown nor excluded, even with the term put in by hand.

**Status of the note's programme.** Composition test: the kernel does not compose (S37). 4A: compact blobs, scaling undecided (S37, this section). 4C: limited by hysteresis (S38). 4B: fails its kill condition (S39). What limits all of them is the same thing, named in S38: the coherent volume of consecutive slices changes only through long sequences of costly local updates, so profiles need more than 10^5 sweeps to settle at N4 = 4000.

Run: `CAUSAL_MU=4 CAUSAL_THIN=1 [CAUSAL_DELTA0=-8] python3 t16_phase1.py run DIR 40 4000 1 "0.5:-1.5" --meas 100000 [--seed 11]`; `python3 t16_thin3.py scaling DIR --last 0.3 --out results_thin3_mu2.json`.

## S41: what the stalk is made of, and a start from below (`SAMPLING_IDEAS.md` Sections 1 and C; `causal.c` with `CAUSAL_STEPS`, `CAUSAL_MU0`, `CAUSAL_RAMP`; `t16_stalk.py`, `results_stalk.json`)

**The questions.** `SAMPLING_IDEAS.md` (B. Hartshorn's note of 25 December 2026) reports from one run at N4 = 1000 that every stalk step is a 1-move plus a 7-move, that none is empty, that relocation therefore stops when the stalk forms, and that lumps do not move. It asks for a check on long histories at N4 = 4000, and proposes a start narrower than equilibrium (a quench in μ0) to bound the blob's width from below.

**New in the engine** (all off by default; output without them is byte-identical on a spot run). `CAUSAL_STEPS=1` prints per measurement the number of moves in each step (line `N`) and the types of the moves in every step of three moves or fewer (line `O`). `CAUSAL_MU0=x` runs the first half of the thermalization at μ0 = x. `CAUSAL_RAMP=n0` moves the target volume linearly from n0 to N̄4 over the first half of the thermalization.

**Runs.** N4 = 4000, T = 40, k2s = 1, k2t = 0.5, δ = −1.5, μ0 = 4, update mix 5, 20 000 sweeps of thermalization, one seed each. Flat start, 60 000 measured sweeps. "Quench" as the note has it: flat start, μ0 = 16 for 10 000 sweeps, then 4; 60 000 sweeps. Two grown starts: volume ramped from 500 to 4000 over 10 000 sweeps at μ0 = 16, then μ0 = 4; 50 000 sweeps. Configurations every 200 sweeps.

| start | stalk steps `[1,7]` / empty / other | relocation accepted | occupied, whole history (by block) | main lump alone (by block) | lumps at the end | k4c |
|---|---|---|---|---|---|---|
| flat, seed 11 | 5578 / 122 / 0 | 20 % | 9.5, 9.9, 10.3, 10.6, 10.4 | the same | 1 | 6.779 ± 0.003 |
| flat, μ0 16 → 4, seed 12 | 6803 / 1 / 0 | 7 % | 10.3, 10.0, 10.4, 9.8, 8.7 | 9.0, 10.0, 10.4, 9.8, 8.7 | 1 | 6.787 ± 0.003 |
| grown, seed 21 | 5660 / 4 / 0 | 3 % | 6.4, 6.3, 6.1, 5.8, 5.7 | 4.85, 5.53, 5.65, 5.55, 5.59 | 2 | 6.757 ± 0.004 |
| grown, seed 22 | 6175 / 4 / 0 | 1 % | 4.7, 4.6, 4.4, 4.5, 4.4 | 3.67, 3.78, 3.83, 4.33, 4.21 | 3 | 6.760 ± 0.005 |

**Findings.**
1. **The stalk is made of `[1,7]` steps: confirmed (Numeric, four seeds).** Of 24 347 steps between two minimal slices, 24 216 are a 1-move plus a 7-move, 131 are empty, and none is anything else. The note's arithmetic for the cause stands (move_cost(1) + move_cost(7) = 2 k4 − 18 k2s ≈ −4.5 here).
2. **Empty steps are rare, long-lived defects, and where one exists relocation works (Numeric, one seed).** 122 of the 131 empty steps are in one run (seed 11), which has 0.3 to 0.5 of them per configuration throughout; the other three runs have 1, 4 and 4. In seed 11 relocation is accepted in 20 % of tries over the whole run (1.30 of 6.40 million); in the others in 1 to 7 %, which is the burst before the stalk forms. So "dead once a stalk exists" holds in three runs of four. The note found no empty step at N4 = 1000 and an expected share of e^{−4.6}/8 ≈ 0.1 %; seed 11 has 2 %, so their number there is a leftover of the start, not an equilibrium value. Turning an empty stalk step into a `[1,7]` step needs the 8 vertices renamed in all later slices, the same operation the note's corrected shuffle needs.
3. **Lumps do not slide unless an empty step carries them (Numeric).** Without empty steps a lump keeps its slices: 281 of 315 lump-to-lump matches between consecutive configurations are on identical slices in seed 12, 568 of 671 in seed 21, 720 of 750 in seed 22; the rest are growth or loss of a slice at an end, splits and merges. A lump that loses a slice at one end and gains one at the other is seen 2, 4 and 5 times. Satellites are born and die in place (3, 6 and 7 births). In seed 11 the single lump is seen on 53 different slice ranges and its centre travels 20.5 slices (r.m.s. step 0.66 per 200 sweeps, so 11 expected from a random walk over 300 steps). With one lump this is a relabelling of the time circle and changes nothing physical; with several lumps the same update would change the lengths of stalk between them.
4. **μ0 = 16 for 10 000 sweeps from a flat start does not give a narrow start.** That run begins its measurements at 10.3 occupied slices, as wide as the plain flat start. The blob that forms in 10 000 sweeps is the wide two-humped one whatever μ0 is.
5. **Grown starts are narrow, and they widen only a little (Numeric, two seeds).** Ramping the volume up gives a main lump of 3.7 and 4.9 occupied slices with 400 to 440 cubes in satellites. Over 50 000 sweeps the satellites drain into the main lump (38 and 64 cubes left) and it widens to 5.6 (seed 21, steady over the last 40 000 sweeps) and 4.2 to 4.3 (seed 22, still rising slowly).
6. **The width at N4 = 4000 is stuck from both sides (Numeric, six runs with S40).** From below: 4.2 and 5.6. From above: 5.9 (S40, seed 7, after 10^5 sweeps), and 8.7 to 10.6 in three runs of 6 × 10^4 sweeps (the two here and S40's seed 11 at 9.2) with no trend. Nothing between 5.9 and 8.7 is visited by a stationary run. One run has crossed from wide to narrow (S40 seed 7: 8.5 at 30 000 sweeps, 5.9 at 100 000) and none from narrow to wide.
7. **k4c is higher in the wide states (Numeric, one seed each; not a free-energy difference).** 6.779 and 6.787 (± 0.003) against 6.757 and 6.760 (± 0.004 to 0.005, rising to 6.762 and 6.770 ± 0.007 over the last 40 % as the satellites drain). k4c is the derivative of ln Z with respect to the volume, so the wide state gains weight relative to the narrow one as the volume grows; it does not say which has the larger weight at 4000. The narrow runs still carry satellites, which may lower their value.

**Reading (Inferred).** The note's case C has its bad outcome: "if the condensed start does not widen, the width is stuck from both sides". Narrow starts settle at 4 to 6 occupied slices and wide ones at 9 to 10, and 5 × 10^4 sweeps do not connect them. The narrow state is consistent with the single peak that S40's seed 7 reached from above (5.9 against 5.6), so 5.5 to 6 is a stationary width at N4 = 4000; whether the two-humped state near 10 is a second, metastable one or the favoured one is not decided, and finding 7 forbids assuming the first. For the fourth-root law, 5.6 to 5.9 at 4000 against 4.6 to 5.2 at 2000 (S40) is a ratio of 1.08 to 1.28, exponent 0.11 to 0.36.

**What this changes in the plan for a non-local update.** (i) The stalk shuffle has to move a `[1,7]` step with its slice and rename 8 vertices downstream, as the note says; the version with empty steps acts only on leftover defects. (ii) The slow variable at N4 = 4000 is not the position of lumps (one lump, in five of six runs) but the split of one lump's volume between one peak and two humps; relabelling moves do not touch it. That points to the note's ideas A (one excursion, k4c against volume), D (the kernel in a core variable) and B (pinned profiles) before any shuffle.

Run: `CAUSAL_STEPS=1 CAUSAL_MU=4 CAUSAL_THIN=1 CAUSAL_DELTA=-1.5 [CAUSAL_MU0=16] [CAUSAL_RAMP=500] ./causal 40 4000 1.0 0.5 - 0.001 20000 60000 200 0 0 SEED 0 5 > FILE`; `python3 t16_stalk.py analyse FILE [FILE ...] --blocks 5 --json results_stalk.json`; `python3 t16_stalk.py --tests`.
