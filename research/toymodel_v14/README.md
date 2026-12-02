# toymodel_v14: time asymmetry on the register

Plan: `PLAN.md`. Uses the modules of `../toymodel_v13` by path. Labels as in v13.

| script | stage | content | checks | result file |
|---|---|---|---|---|
| `t14_orientation.py` | S1 | tilings of a non-orientable surface through its double cover; rim modes of the level-2 model and their direction | 2 | `results_orientation.json` |
| `t14_echo.py` | S3 | level statistics, Krylov growth and the Loschmidt echo on the 12-bit register and on the gauged octahedron | 3 | `results_echo.json` |
| `t14_friend.py` | S2 | the timelike Wigner's-friend inequality on the gauged K4 register | 1 | `results_friend.json` |
| `t14_overlap.py` | S9 | displacement between the two hands on the overlap of consecutive levels (proposal: `OVERLAP_DIRECTIONS.md`) | 4 | `results_overlap.json` |
| `t14_discs.py` | S11 | the overlap of two levels in the discs of S6: what a window of it holds | 3 | `results_discs.json` |
| `t14_lift.py` | S14 | the 4D lift of two levels: why their overlap does not repeat | 3 | `results_lift.json` |

## S1: orientation and a one-way flux (reference: Castagnino, Lara, Lombardi, quant-ph/0211162)

The reference makes the arrow of time a global, geometric property that needs orientability, and locates its local expression in a one-way energy flux. The model's analogue is spatial; what was computed:

**(a) The register needs an orientable surface (Exact).** A hat tiling of a non-orientable surface is a tiling of its orientation double cover that the covering map `iota` sends to itself, and `iota` turns each hat into a hat of the other hand. For the 6-vertex projective plane the cover is the icosahedron and `iota` the antipodal map (free on the 92 vertices and 180 triangles of the subdivision). All 8192 tilings of both hands were enumerated (4096 per hand; the hands never mix): `iota` maps every one to a tiling of the other hand and **none to itself**. So the projective plane carries no register. The general statement follows wherever tilings are one-handed, which holds on all eight surfaces of v13.

**(b) The flux shows as a one-way current on a boundary (Numeric).** The uniform flux of the level-2 model presupposes an orientation of the faces. On the icosahedral `(n, 0)` sphere with a cap removed in its flat region, the single-particle Hamiltonian `h = iA` has modes inside the bulk gap (1.73), 90 to 94% of whose weight is on the rim. A real wave packet started on one rim site and projected on these modes travels around the rim in one direction:

| sphere | sites kept | rim sites | modes with `|E| < 1.5` | angular rate, flux + | flux - | speed along the rim |
|---|---|---|---|---|---|---|
| `(8, 0)`, cap of depth 3 | 605 | 24 | 7 | -0.4910 | +0.4911 | 1.88 sites per unit time |
| `(12, 0)`, depth 4 | 1381 | 30 | 7 | -0.4028 | +0.4025 | 1.92 |
| `(16, 0)`, depth 5 | 2471 | 36 | 9 | -0.3297 | +0.3297 | 1.89 |

The speed is the same at the three sizes, and reversing the flux (`A -> -A`, which is complex conjugation `K`) reverses the direction. That the direction reverses is automatic, since `-h` generates the reversed evolution; the content is that the motion is one-way at all. So the model has a local `K`-odd flux, on boundaries such as a seam, and its direction is the sign of the level-2 flux. This expresses that sign; it does not select it.

## S2: are tilings absolute events? (reference: Mukherjee and Hance, arXiv:2510.26562)

In the gauged model the Gauss law writes every bit into the fluxes of its links, so the matter is a standing record of the geometry: the friend of the scenario. On K4 (64 physical states), exactly:

* **The conjugate of a bit touches a neighbour.** A product of pair moves anticommutes with `Z_p` iff it has an odd number of moves at `p`; the simplest, `Y_pq`, also anticommutes with `Z_q` and commutes with the other bits. There is no gauge-invariant operator conjugate to one bit alone on a closed surface (v13, S1).
* **With a pair move the inequality is violated as for a qubit.** `A_0 = Z_p`, `A_1 = Y_pq`, `B = (A_0 +- A_1) / sqrt 2`, preparations that do not signal in time: `S = 2 sqrt 2`.
* **With tilings only it is not.** Observables that are functions of the tiling commute, and each configuration contributes exactly 2 in absolute value; `|S| <= 2` (20,000 random choices reach 1.0).
* **The record matters.** If the bit is copied into an outside memory that is kept, the conjugate observable is dephased and `S = sqrt 2`; if the copy is undone, `S = 2 sqrt 2` again.

So the absoluteness of the tiling holds for observers who see tilings, and fails by the standard margin for one who can apply a pair move. This is the algebra of one logical qubit `(Z_p, Y_pq)` inside the register and adds no dynamics; its use is to say which of the reference's assumptions the model is positioned to test (absoluteness, through who has access to pair moves), and that the Gauss law does not by itself make geometry classical.

## S3: echo and Krylov growth (reference: Wolfson, arXiv:2511.03843)

The reference attributes irreversibility to inaccessibility: the reversed state exists but cannot be selected after a critical time that grows only as the logarithm of the resolution, and it predicts a sigmoid echo. Two models with 4096 states each were tested exactly: **GEO**, the 12 bits of the icosahedral register (`Gamma = g = J = 1`), and **GAUGE**, the gauged octahedron in the flux basis (`Gamma = 1`, `g = 0.5`, `J = 1`, `K = 0.4`, `kappa = 0.3`).

| | GEO (bits only) | GAUGE (gauged links) |
|---|---|---|
| levels in the fully symmetric sector | 82 | 144 |
| spacing ratio `<r>` (Poisson 0.386, random-matrix 0.531) | 0.470 +- 0.032 | **0.546 +- 0.027** |
| Lanczos `b_n` of a local operator, `n` = 1 to 12 | 2.0, 1.9, 2.3, 4.2, 4.4, 5.6, 6.0, 7.1, 7.4, 8.6, 8.6, 10.1 | 2.3, 2.9, 4.7, 8.0, 9.7, 10.7, 12.5, 13.4, 14.0, 14.4, 15.5, 16.5 |
| initial slope of `b_n` | 0.71 (still rising at `n` = 20) | 1.21 (to `n` = 13, then flat near `||H||` = 17.2) |
| echo half-life at `eps` = 0.1, 0.2, 0.5, 1 | not reached, 25.7, 7.5, 3.5 | 21.1, 7.5, 2.0, 0.85 |
| half-life law `t_half ~ eps^-p` | `p` = 1.24 (3 points) | **`p` = 1.40** (4 points, rms 0.05 in the logarithm) |
| half-life law `t_half ~ ln(1/eps)` | relative rms 0.45 | relative rms 1.67 |

* **The gauged model is chaotic by the usual test, the bit register is in between (Numeric).** In the sector invariant under all 48 symmetries of the octahedron the spacing ratio is at the random-matrix value; for the 12 bits (120 symmetries, 82 levels) it lies between the two limits, and its echo has revivals (at `eps = 1` it falls below one half and returns to 0.8), so no decay law is quoted for it beyond the half-lives.
* **Krylov growth.** The Lanczos coefficients of a link's flux grow about linearly, slope 1.21, until they saturate near the norm of the Hamiltonian after 13 steps: the operator space of 12 links is exhausted quickly. For a static Hamiltonian `b_n(-L) = b_n(L)` identically (checked), so the reference's equality of forward and backward growth holds here trivially and distinguishes nothing.
* **The echo of the gauged model is fitted best by a broad sigmoid, and its time scale is a power of the error, not a logarithm.** Reversing with one pair-move coupling off by `eps`, the echo is better fitted by the reference's sigmoid than by a Gaussian or an exponential for `eps <= 0.5` (rms 0.003 to 0.018 against 0.03 to 0.08; the sigmoid has two parameters, the others one), and by a Gaussian at `eps = 1`. The fitted sigmoid is broad, not a threshold: its width exceeds its centre for `eps <= 0.2` (centre 8.6, width 26.6 at `eps = 0.1`) and is equal to it at `eps = 0.5`. The half-life falls as `eps^-1.40`, between the perturbative `eps^-1` and the golden-rule `eps^-2`; a logarithmic law is excluded on this range.

**Reading.** The model shows the ordinary sensitivity of a small chaotic system to an imperfect reversal, with no threshold that is independent of the error. The logarithmic critical time of the reference belongs to a semiclassical regime with a Lyapunov exponent and a resolution scale; 4096 states have neither (the Krylov sequence ends after about 13 steps). So S3 gives **no operational arrow** on registers of this size: a **Negative** for the reference's mechanism here, not for the reference. What could change it is size (the registers of v13 on larger triangulations, where exact echoes are out of reach and a Krylov or tensor-network method would be needed).

## S5: the trace of the substitution (`t14_trace.py`, 4 checks)

The Spectre patch of level `k` is built by the substitution of Smith et al. and its tiles are visited in the order in which the construction emits them (`forEachTile`, depth first). Joining the tiles in that order gives a curve: the trace of `spectre_tiles_blender.py`. A step of the trace is the pose of the next tile seen from the frame of the current one (rotation in units of 30 degrees, displacement); the backward trace is the same curve read from its other end, whose steps are the inverses in reverse order. All statements are about patches of level 2 to 5 (71, 559, 4401, 34649 tiles, the pair of the Mystic counted as two), with edge lengths `a = b`.

* **The order of visit is a Definition.** It is the order of the children in the construction, which Smith et al. do not single out. What is exact is what follows from it.
* **The trace is nested (Exact per level).** The word of level `k` is a prefix of the word of level `k + 1`, where it occurs 7 times, once for each child that is a full supertile, and never in the backward word. Each level extends the previous one without changing it.
* **No step of the trace is the inverse of a step of the trace (Exact per level).** With the hierarchy labels dropped (rotation and displacement only) the alphabet has 8, 12, 16, 20 steps at levels 2 to 5 and none of their inverses is in it: the Jensen-Shannon divergence between forward and backward words is 1 bit for single steps, pairs and triples. A reader given one step, without labels, knows the direction of travel. With the rotation alone (7 values, 5 of them closed under inverse) the divergence is 0.632, 0.982, 1.000 bits for 1, 2, 3 steps, stable from level 3 on.
* **This depends on the order of the children (Numeric).** For 300 random orders of the 8 children (the same order in every supertile, level 3) the single-step divergence ranges from 0.43 to 1 bit, median 0.76; for pairs of steps the minimum is 0.77 and the median 1. Only 1 order in 300 reaches 1 bit on single steps. So complete directedness on single steps belongs to the order of the construction; some directedness is present for every order tried.
* **The trace turns one way round every supertile of a height, and the other way at the next height (Exact per level).** The polygon through the centres of the children has the same sign of area for all supertiles of one height (8, 63, 496 of them) and the opposite sign one height up: the substitution reflects at every level.
* **Steps come in a hierarchy of lengths (Exact per level).** The median step is 24.5 (edge 10); about 10% of steps are longer than three medians; each level adds 4 new steps and the longest grows by 3.26, 2.90, 2.84 per level (112.7, 367.7, 1068.3, 3030.7), towards the inflation factor `sqrt(4 + sqrt(15))` = 2.806. A long step marks the end of a supertile: the trace carries the clock of the hierarchy in its jumps.
* **The lifted curve (Definition, Numeric).** With the height rule of the Blender code (up when the rotation changes by more than 90 degrees, down otherwise, plus a small term in the rotation) the planar trace has 14, 152, 1381 crossings at levels 2 to 4 and the lifted curve has writhe -4, 16, -175. The rule depends on the direction in which the curve is built: built from the other end the writhe is 4, -26, 211, which is not what reversing a fixed curve gives (the writhe of a fixed curve does not change on reversal). So the lift is itself a directed construction.

**Reading.** The substitution is invertible on infinite tilings (unique composition), so nothing here is an arrow of the tiling as a shape. What is directed is the computation: the trace is a record from which its direction and the level reached can be read off locally, and each level contains the previous one as a prefix. That is the arrow of a proof or of a growing record, not yet a dynamical one. **Hypotheses** tested in S6 to S8: (a) composing a finite patch loses the tiles of a boundary collar while substituting loses nothing, which would give a count of bits lost per level going one way only; (b) the trace as a quantum walk or as the order of the gates of v13 (a pair move per step), where the question is whether the echo of S3 differs between the forward and the backward order; (c) whether the closed lifted curve is a knot that differs from its reverse, which no writhe can show.

![trace](fig_trace.png)

*S5. (a) The trace at level 3, coloured by position. (b) The next tile seen from the current tile, for the trace (blue) and for the trace read backward (orange): no step is shared.*

## S6: what composing loses (`t14_collar.py`, 3 checks)

Discs are cut out of the level-5 patch (34649 tiles), one centred on every tile whose disc stays inside the patch (10045 to 22797 positions). A tile is in the disc when its centroid is; the disc's patch `P` is described in the frame of the central tile, without labels. Composing `j` times keeps the supertiles of height `j` that lie wholly in the disc, `C_j`, and drops the rest. All of these are **Definitions**.

* **Substituting adds nothing (Exact per level).** All supertiles of one height are one arrangement of tiles, or two counting the one without the Mystic (3905, 496, 63, 8 supertiles at heights 1 to 4). A supertile determines its tiles.
* **Composing is determined by the patch (Exact in the sample).** No patch occurred with two different sets of complete supertiles, at any radius and height: `H(C_j | P) = 0`.
* **Composing drops a collar (Counted).** Share of the disc's tiles dropped at the first composition: 0.615, 0.453, 0.317, 0.215, 0.152 for radius 100, 150, 220, 320, 470 (edge 10; 39 to 847 tiles per disc), close to `70 / radius`. At the second: 1, 1, 0.94, 0.73, 0.56. At the third everything is dropped at these radii.
* **In bits the loss is small until the supertile outgrows the disc (Numeric).** A disc holds few bits, because the tiling is rigid: `H(P)` = 6.54, 7.73, 8.83, 9.90, 10.81 bits (112 to 2211 different patches), about `2 log2(radius)`. The first composition loses `H(P | C_1)` = 1.80, 1.14, 0.77, 0.41, 0.29 bits; the second 2.33 and 1.30 bits at radius 320 and 470; once no supertile fits, all of `H(P)` is lost. The entropies are plug-in estimates over the positions; at radius 470 there are 2211 classes for 10045 positions, so the small values there are biased low.
* **After the collar is dropped the next composition can be ambiguous (Counted).** At radius 220 two discs with the same complete height-1 supertiles have different complete height-2 supertiles (`H(C_2 | C_1)` = 0.02 bits; zero at the other radii). Composing twice needs tiles that composing once threw away.

![collar](fig_collar.png)

*S6. (a) A disc of radius 320: tiles by the number of compositions they survive. (b) Share of tiles dropped. (c) Bits lost.*

**Reading.** The asymmetry is real and exact in kind: substitution is a function on patches, composition on a finite region is a function that forgets. In amount it is modest. The tile count grows by `lambda^2` = 7.87 per level, 2.98 bits of position per level, and a window of fixed size holds about `2 log2(radius)` bits whatever the level; composing erases them at the level where the supertile reaches the size of the window, not gradually. This is coarse-graining of a window, which loses information for any tiling; what is particular here is that the fine-graining direction loses none.

## S7: the trace as an order of gates (`t14_gates.py`, 4 checks)

One Majorana mode on every tile of the patch, coupled to the tiles sharing an edge with it (the free model of v13 level 2 moved from the sphere to the plane: a **Definition**; the pair moves of v13 live on a triangulated sphere and the trace on the plane, so the gauged model was not used). A gate rotates two modes by `theta`. The circuit follows a curve by a causal rule: when the curve arrives at a tile, the tile is coupled to each neighbour already visited, earliest first. `U_f` follows the trace, `U_b` the trace read from its other end.

* **`U_b` is the inverse of `U_f`, for every graph and every order (Exact).** Two gates that share a tile are applied in opposite orders by the two circuits, and gates that share no tile commute. Checked to 1e-15 on the trace (71, 559, 4401 tiles) and on shuffled orders. I expected the causal rule to differ from its reverse; it does not. So the spectrum, the echo and the spread are identical for the two directions, and the comparison of echoes planned from S3 has nothing to compare: a **Negative**.
* **Transport is one-way within a period (Numeric).** At `theta = 0.5`, 0.60 to 0.66 of the weight moved from tile to tile is not returned by the same circuit (the kernel `U_ji^2` against its transpose). This holds for shuffled orders too (0.65): it is a property of any sequential circuit.
* **The drift in the tile's frame differs between the directions (Numeric).** The mean displacement after one period, seen from the starting tile's own frame, is 0.164, 0.109, 0.079 rms steps forward and 0.125, 0.053, 0.023 backward at levels 2, 3, 4; their difference is 0.057, 0.067, 0.070 rms steps and does not fall with size. For shuffled orders the difference falls with size (median 0.034 at 71 tiles, 0.013 at 559). For other orders of the children it is the same as for the trace (median 0.068, 5 to 95%: 0.018 to 0.122). So a tile can tell which way a hierarchical order runs, by about 7% of a step; the order of the construction is not special among hierarchical orders.
* **The order does not choose a flux (Negative, closes S4 by this route).** Orienting every edge from the earlier tile to the later one gives each vertex where three tiles meet a sign (the three tiles in order go round it counterclockwise or clockwise); reading the curve backward changes every sign. The mean sign is +0.15, +0.01, -0.08, +0.11 at levels 2 to 5 (66, 678, 6020, 50296 vertices) and ranges from -0.36 to +0.20 over 300 orders of the children at level 3. No uniform flux, and no stable sign.

![gates](fig_gates.png)

*S7. Weight of a mode after one period of the circuit (a) and of its inverse (b), level 3, `theta = 0.5`. (c) Difference of the forward and backward drifts.*

## S8: the lifted trace as a knot (`t14_knot.py`, 4 checks, needs `snappy`)

The lifted trace is closed by a straight segment from its last point to its first (a **Definition**), its planar diagram is read off the crossings, and SnapPy simplifies and identifies it. The diagram code is checked on a trefoil, a figure-eight knot and an unknot given as curves, and the test for reversal on the knot 8_17, which differs from its reverse.

* **With the height rule of the Blender code the curve is unknotted (Exact per level).** Levels 1 to 4 (0, 16, 160, 1407 crossings): every diagram simplifies to no crossings, built from either end. The reason is visible in the height: it rises 221 times and falls 337 times at level 3 and ends 13 below where it started, so the curve is close to a descending spiral. "Almost knotted" is the right description.
* **The alternating lift is knotted, and the same as its reverse (Exact per level).** Taking the crossings alternately over and under needs no rule and is unique up to mirror image. Level 2: a sum of 4 trefoils. Level 3: 35 prime summands: 30 trefoils, one 5_1, two 8_15, two 9_18. Every summand is the same as its reverse (torus knots; SnapPy's symmetry group for 8_15 and 9_18), so the knot is. None is the same as its mirror image, and the hands are unequal: 4 trefoils of one hand at level 2; 26 of one and 4 of the other at level 3. Level 4 was split later (S16): there the knot is not the same as its reverse.

![knot](fig_knot.png)

*S8. (a) The lifted trace at level 2. (b) The height along the trace at level 3. (c) Prime summands of the alternating lift at level 3.*

**Reading.** At levels 2 and 3 a **Negative** for a topological arrow: no knot there differs from its reverse. What the alternating knot does record is a hand, and the number of small loops the trace makes, which grows with the level. Superseded at level 4 by S16.

## Where S5 to S8 leave the arrow

The record is directed (S5); composing a finite region forgets and substituting does not (S6); a circuit that follows the record is reversed exactly by following it backward (S7); the knot of the record is the same as its reverse at levels 2 and 3 (S8) and differs from it at level 4 (S16). So the arrow found is that of a record that grows and can be read only one way, with a matching loss when a finite region is coarse-grained. No dynamics here distinguishes the directions by anything stronger than a 7% drift in the tile's frame, which any hierarchical order gives.

## S9: a vector on the overlap of two levels (`t14_overlap.py`, 4 checks, needs `shapely` and the `spectre` repository)

Proposed in `OVERLAP_DIRECTIONS.md`. Level `k` of the patch is drawn on level `k + 1` with no offset (`OVERLAP.md` and `spectre_overlap.py` of the `spectre` repository). The two levels have opposite hands; a fragment is a piece of an old tile cut by a new one. The overlap splits into a paired part `S_k`, mirror-symmetric in `x = 0`, and an unpaired part `U_k`. For a fragment `F` of old tile `a` and new tile `b` let `d(F) = c(b) - c(a)` (centroids) and `D(X)` the sum of `area(F) d(F)` over the fragments of `X` (a **Definition**; tile edge 1).

* **`D(S_k)` has no component along the axis (Exact per level).** The mirror sends a paired fragment with displacement `(dx, dy)` to one with `(dx, -dy)`; checked as an equality of multisets at steps 1 to 3 and as `D_y(S_k) = 0` at steps 1 to 4. Under the offsets of `spectre_overlap_offset.py` the along-axis part is zero when the glide is zero (shift across the axis, rotations by 30 and 17 degrees) and not otherwise (-0.24, -5.01, -4.47 for glides 0.2, 1.3, 0.51 at step 2).
* **`D` is a boundary term, for any set of fragments (Exact per level).** The sum of `area(F) c(F)` is one integral whichever level it is grouped by, so `D = sum_b area(b n X)(c(b) - c(b n X)) - sum_a area(a n X)(c(a) - c(a n X))`, and a tile lying wholly inside `X` contributes nothing (identity checked to 1e-11). At step 4, 332 of 3094 old tiles and 847 of 3357 new tiles in the overlap are cut by its edge. This was not in the proposal and it decides the reading.
* **`D(U_k)` is not zero, and per unit area it falls (Counted).**

| step | `D(S_k)` | `D(U_k)` | `abs D(S_k)` / area | `abs D(U_k)` / area | direction of `D(U_k)` | direction from centroid of `P_k` to centroid of `P_(k+1)` |
|---|---|---|---|---|---|---|
| 1 | (-15.6, 0) | (15.4, -10.3) | 0.403 | 0.737 | -33.9 | -29.9 |
| 2 | (-18.8, 0) | (26.6, -32.6) | 0.207 | 0.136 | -50.8 | -62.2 |
| 3 | (-119.8, 0) | (96.7, -65.4) | 0.102 | 0.053 | -34.1 | -34.8 |
| 4 | (-106.5, 0) | (174.8, -136.3) | 0.018 | 0.012 | -38.0 | -59.9 |

  `abs D(U_k)` grows by 2.27, 2.77, 1.90 per step, against 12.3, 7.1, 8.3 for the area of `U_k` and 4.6, 3.9, 4.1 for the number of cut tiles: slower than the edge of the overlap, as a sum of vectors with cancelling directions would.
* **Its direction is that of the growth of the patch (Counted).** Between -34 and -51 degrees at the four steps; the direction from the centroid of the older level to that of the newer one is between -30 and -62, within 4, 11, 1, 22 degrees of it.

![overlap](fig_overlap.png)

*S9. (a) Displacements of the 140 largest fragments at step 2 (old tile to new tile). (b) `abs D` per unit area. (c) Direction of `D(U_k)` and of the shift of the patch.*

**Reading.** The stage passes as it was written (zero along the axis on the paired part, non-zero with a roughly stable direction on the unpaired part), and the expected weakness holds in full: `D` is carried by the tiles on the edge of the overlap, it vanishes per unit area, and it points to where the newer level is. It restates which level is larger. A **Negative** for H14.5 as an intensive, local quantity. What survives is the exact statement about the mirror: the along-axis part of `D(S)` is a clean detector of the glide, which is the one parameter of the placement that matters (`OVERLAP.md` §4).

## S11: the overlap in a window (`t14_discs.py`, 3 checks)

Proposed in `OVERLAP_DIRECTIONS.md`, after S9 showed that its vector is not local. The discs of S6 are run on two levels at once: a disc of radius `r` centred on a tile `c` of the older level, with `A` the old tiles in it seen from `c` (the patch of S6), `B` the new tiles in it seen from the new tile nearest the centre, `J` both together seen from `c` (the overlap in the disc), and the *pose*, the nearest new tile seen from `c`. Positions: the old tiles whose disc stays inside both levels (1522 to 501 at step 4, 19035 to 11615 at step 5, which uses the level-6 patch of 272791 tiles). All **Definitions**; edge 10 as in S6.

* **The overlap in a disc is not a function of the older level's patch (Counted).** The stop condition is not met, at any radius.
* **Every disc of the overlap occurred once (Counted).** At both steps and every radius the number of different `J` equals the number of positions (19035 of 19035 at radius 30, step 5). So the planned entropies are not estimates of anything intrinsic: `H(J)` is `log2` of the number of positions and `H(J | A) = log2(positions) - H(A)`. On random subsets of the positions it rises by one bit per doubling (radius 30, step 5: 8.14, 9.14, 10.14, 11.14 bits for 2379, 4759, 9518, 19035 positions).

| step 5, radius | positions | old tiles per disc | classes of `A` | `H(A)` | classes of `J` | `H(J given A)` | different poses |
|---|---|---|---|---|---|---|---|
| 30 | 19035 | 2.5 | 10 | 3.07 | 19035 | 11.14 | 18852 |
| 60 | 17226 | 12.6 | 45 | 5.19 | 17226 | 8.89 | 17112 |
| 100 | 15335 | 39.3 | 112 | 6.54 | 15335 | 7.37 | 15268 |
| 150 | 13632 | 85.9 | 264 | 7.73 | 13632 | 6.00 | 13598 |
| 220 | 11615 | 184.3 | 522 | 8.82 | 11615 | 4.68 | 11597 |

* **The pose of one new tile on one old tile already does this (Counted).** 18852 different poses in 19035 positions at step 5 (99.0%), 1506 in 1522 at step 4 (98.9%): twelve times the positions, twelve times the poses. The number of ways a new tile lies on an old one shows no sign of being finite. `H(A)` here agrees with S6 (3.07, 5.19, 6.54, 7.73, 8.82 against 6.54, 7.73, 8.83 at radius 100, 150, 220 there).
* **Bits that neither level holds alone exist where they can be measured (Numeric).** At radius 30, where `B` has few classes (180), `H(J | A, B)` = 4.73 bits at step 5 and also grows with the sample (2.09, 2.90, 3.80, 4.73). At larger radii `B` is itself nearly unique (9861 classes in 13632 positions at radius 150, because its disc is centred on an old tile), and `H(J | A, B)` = 0 there is saturation, not a result.
* **On the paired part the pose gives the distance to the mirror axis (Counted).** 97 to 100% of the poses that occur on the paired part occur at a single distance from `x = 0` (98.1 to 99.5% at step 5).
* **Every local picture of one step occurs at the next (Exact per level).** The keys are taken in the old tile's own frame, so a picture and its mirror image have the same key. All 122 poses of step 3 are among the 1506 of step 4, all 1506 of step 4 among the 18852 of step 5; the same for whole discs (123 of 123, 1522 of 1522 at radius 30; 1157 of 1157 at radius 60). This is `R(O_k)` contained in `O_(k+1)` of `OVERLAP.md`, read without a frame.

![discs](fig_discs.png)

*S11. (a) Step 5: `H(A)` and `H(J | A)` add up to `log2` of the number of positions at every radius. (b) `H(J | A)` on random subsets of the positions. (c) Different poses against positions sampled.*

**Reading.** Compare S6: a disc of one level holds about `2 log2(radius)` bits whatever the size of the patch, because the tiling has finitely many patches of a given size. A disc of the overlap holds `log2` of the number of positions whatever its radius: it is an address. Two rigid tilings of opposite hands laid on each other make a pattern that, as far as counted, never repeats, and in which a window as small as one tile on one tile says where it is. That is local and it is not intensive, so it is not the quantity S9 lacked either. For the arrow: a window cannot tell the step, because every picture of step k is there at step k+1; a picture that is new at step k+1 gives a lower bound on the step. This is again the arrow of a record that grows (S5), now readable in a window. Whether the poses repeat in larger patches is settled by S14: they do not.

## S14: why the overlap does not repeat (`t14_lift.py`, 3 checks)

Proposed in `OVERLAP_DIRECTIONS.md`; S11 made it the question to settle. Every vertex of the patch (edge 1) is an element `x = p + q w + z (r + s w)` of `Z[zeta_12]` (`lift4d.py`), with Galois conjugate `x*` (`zeta -> zeta^5`). The lift is done here by splitting each coordinate into its rational and its `sqrt 3` part; it is checked to be unique and to reproduce the coordinates.

* **Each level lies near a plane in the lift, and the plane has a slope (Numeric, levels 2 to 6).** `x* = c' conj(x) + const + u`, with no term in `x` (its coefficient is 0.002 at level 3 and below 0.0004 from level 4 on) and `u` bounded while the patch grows by 2.8 per level:

| level | tiles | radius | `c'` | `abs(x*)` max | `abs(u)` max | `abs(u)` rms |
|---|---|---|---|---|---|---|
| 3 | 559 | 88 | 0.1648 - 0.4851 i | 44 | 3.723 | 1.820 |
| 4 | 4401 | 263 | 0.1639 + 0.4902 i | 136 | 3.766 | 1.828 |
| 5 | 34649 | 748 | 0.1637 - 0.4909 i | 386 | 3.787 | 1.829 |
| 6 | 272791 | 2114 | 0.1637 + 0.4911 i | 1094 | 3.788 | 1.830 |

  This is the statement of `lift4d.py` that the conjugate is not the internal space, with the slope made explicit: the internal coordinate is `u`. `abs(c')^2` is 0.26252, 0.26717, 0.26784, 0.26793 at levels 3 to 6; `2 - sqrt 3` = 0.26795. That it tends to this value is an observation, not derived.
* **The mirror does not preserve the plane (Numeric; the reason is exact).** `c'` is replaced by its complex conjugate at each level. The mirror `x -> -conj(x)` commutes with the conjugation of the ring, so it sends the plane of slope `c'` to the plane of slope `conj(c')`, and these differ because `c'` is not real. Two consecutive levels lie near two different planes that meet in a point.
* **So the pose of a new tile on an old tile drifts in proportion to the distance from that point (Numeric).** Let `d` be the lifted difference of the first vertices of the new and the old tile. Its physical part is bounded (at most 5.4); its conjugate is `d* = b conj(x) + const + bounded`:

| step | positions | radius | `b` fitted | `b` predicted, `conj(c') - c'` | R2 | residual max | different `d` | same level: different `d` |
|---|---|---|---|---|---|---|---|---|
| 3 | 123 | 71 | 0.9568 i | 0.9753 i | 0.949 | 6.75 | 123 | 40 |
| 4 | 1522 | 245 | -0.9806 i | -0.9811 i | 0.9973 | 6.83 | 1522 | 48 |
| 5 | 19035 | 731 | 0.9819 i | 0.9820 i | 0.9997 | 7.49 | 19035 | 48 |

  `abs(d*)` reaches 716 at step 5, against 6.24 for two neighbouring tiles of one level. The integer vector `d` is different at every position (19035 of 19035); for two tiles of one level it takes 48 values. S11 counted 18852 different poses from rounded coordinates; in the lift none coincide.
* **One pose gives the position (Numeric).** Inverting the fit, the position of an old tile is read off the pose of the new tile lying on it with an error of 3.5 edges rms and 7.6 at most, in a patch of radius 731. The point where the two levels are in register is at (0.0, -2.2), within two or three edges of the origin of the construction at each step.

![lift](fig_lift.png)

*S14. (a) The internal coordinate `u` of the 34649 tiles of level 5. (b) `abs(d*)` of the pose against the distance from the register point, step 5. (c) Different lifted poses: a new tile on an old tile, and two tiles of one level.*

**Reading.** The answer to "do the shapes repeat" is no, and for a reason: a level is a set of lattice points near a plane, the next level is near the mirror image of that plane, and the mirror image is a different plane because the slope is not real, which is the chirality of the tiling written in the lift. The number of ways a new tile lies on an old one grows with the area. So the overlap has no patch frequencies, and it is not a model set with window `W n R*(W)`; that alternative of the proposal is a **Negative**. What it has is a linear ruler: the misfit between the levels grows by 0.98 per tile edge away from one point near the origin, the same in every direction. This explains the address of S11 and the unbounded class counts of `OVERLAP.md`. For the arrow it adds a centre and no direction: the ruler measures distance from where the construction started, and it reads the same at every step.

## S16: the knots of the trace, level by level (`t14_census.py`, 5 checks, needs `snappy`)

Written up in `TRACE_KNOTS.md`, with the plan that follows from it (stages K1 to K6). The alternating knot of the closed trace is split into prime summands on its crossing sequence, which reaches level 4.

* **The height rule of the Blender code gives the unknot for thresholds 15 to 135 degrees at levels 2 to 4 (Counted).** A height that does not drift (the rotation of the tile, or its cosine) knots at level 4.
* **Prime summands (Exact per level; SnapPy).** 4, 35, 249 at levels 2, 3, 4: trefoils (4, 30, 222) and, from level 3, 5_1, 8_15, 9_18; at level 4 also 5_2, 6_2, K11a244 and five knots of 16, 26, 72, 95, 96 crossings.
* **Hands alternate (Counted).** Trefoils of the two hands: 4 and 0, 4 and 26, 161 and 61.
* **At level 4 the knot differs from its reverse (Numeric).** The summands of 16, 26, 72, 95 and 96 crossings have no symmetry, K11a244 has two and none that reverses it; the copies of one kind are the same oriented knot. Four of the six kinds do not touch the closing segment. They lie along the long steps of the trace.

![census](fig_knot_census.png)

* **Level 5, other orders, and mirror against reverse (`t14_census_controls.py`; `TRACE_KNOTS.md` section 7a).** Level 5: 1843 prime summands, 1666 of them trefoils; the level-4 summands that avoid the closing segment recur (6, 15, 8 and 3 copies). Of 44 other orders of the children at level 3, every one gives a knot that differs from its reverse, with 192 to 1294 crossings against the trace's 160 and largest summands of 20 to 497 crossings against 9: the order of the construction is the least knotted. In 32 copies at levels 4 and 5 a summand without symmetry recurs as itself or as its mirror image, never as its reverse.

**Reading.** A topological invariant that separates the two directions of the record exists from level 4. A large knot without symmetry is the generic case, and the controls confirm it: every other order tried differs from its reverse a level earlier. It separates the directions and names neither. What the construction's order has that the others lack is simplicity.

## Not done

S10, S12, S13 and S15 of `OVERLAP_DIRECTIONS.md`, a derivation of the slope `c'` (S14), S4 beyond the route tried in S7 (a flux fixed by the tiling and not by an order), stages K1 to K6 of `TRACE_KNOTS.md` (the knot census at level 5, controls, mirror against reverse, the two-level link, a step that is not reversible), a circuit of the gauged pair moves on a register that carries a trace (the sphere registers of v13 have no substitution), and larger registers for S3. The references were read from their arXiv abstract pages and from machine summaries of the HTML of two of them, not in full; the statements about them in `PLAN.md` should be checked against the papers before they are quoted.
