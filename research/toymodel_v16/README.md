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

**Closed curved 3-manifolds without holes: no tiling.** The boundary of a 4-box `a x b x c x d` is a cube complex of S^3 whose 32 box edges are hinges of degree 3. A chair has 7 cells, so the cell count `2(bcd + acd + abd + abc)` must be divisible by 7; the six smallest such boxes were tried. Bare chairs tile only `2x3x4x5` (308 cells), and the decorated chair does not tile even that one. (The cube `n^4` needs `n = 7`, 2744 cells; that case did not finish in 30 minutes and is left to `--large`.) This matches 2D: hats do not tile closed surfaces without holes either.

**A register on the flat 3-torus: one trit per hole (Exact).** Leave open 2x2x2 blocks of cells at the points of `4 Z^3` (the 8 cells around a lattice vertex):

| torus | open blocks | cells | decorated tilings | bare tilings |
|---|---|---|---|---|
| 4x4x4 | 1 | 56 | **3** | at least 1000 |
| 8x4x4, 4x8x4, 4x4x8 | 2 | 112 | **9** | — |
| 12x4x4 | 3 | 168 | **27** | — |
| 8x8x4 | 4 | 224 | **81** | — |
| 8x4x4, blocks at `(0,0,0)` and `(4,2,2)` | 2 | 112 | **0** | — |

Every tiling passes the lifted check (up to 672 shared faces, none failing). So the tilings are `3^(number of holes)`: **one trit per hole**, the holes independent, as the 2D register is one bit per cone point. A 4x4x4 cube with a 2x2x2 corner open is exactly a superchair, the first supertile of 8 chairs. So each cell of `4 Z^3` with its hole is a superchair, the hole is its missing corner, and the holes must sit on the superchair lattice (the offset arrangement has no tiling). The three states are presumably the three rotations by 120 degrees about the body diagonal, which map the domain to itself: the chair's own three-fold symmetry, broken by its pyramids and restored as a choice. This is an **Argument**, not yet checked state by state.

**The curved version fails (Exact).** The tesseract boundary with `n = 4`, with every cell that touches one of its 16 vertices left open (4 cells per vertex, against 8 at a flat vertex), has 448 cells. Bare chairs tile it, and the decorated chair does not. The register exists on flat space with holes and not, so far, on the curved one.

**Reading.** Phase 9 gives a 3D register, a trit per hole on the superchair lattice, the analogue of the 2D bit per cone point. But it is flat: the curvature that the 2D register carried at its holes is absent here, and the one curved closed complex with holes that bare chairs tile is not tiled by the decorated chair. Open: whether a curved hole compatible with the superchair hierarchy exists (a hole at a hinge of degree 8, the only non-flat degree that S3 allows an open column at; or larger curved complexes), what the three states are, and whether the trits carry an interaction law like `V(sigma) = 7|F| - sum sigma_p sigma_q`.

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
