# toymodel_v17: beyond Chair44 (the tesseract above it, the Spectre beside it)

Notes and ideas: `BEYOND_CHAIR44.md`. Labels: **Exact**, **Argument**, **Negative**, **Definition**, **Hypothesis**. Needs `chair44_core.py` and `lift4d.py` from the repo root (found by path). Everything here is about the bare seven-cube chair and its hierarchy; the decoration that makes Chair44 an einstein is not used. Nothing here is a result about gravity.

For D. Kamenetsky, on Problem 9.1 of arXiv:2610.00916: `KAMENETSKY.md` in the repo root (S12, S14, S16, S17 in one note).

Paper: `beyond_chair44.tex` in the repo root (build: `latexmk -pdf -outdir=build beyond_chair44.tex`; it reads the figures of this folder).

This folder starts where `../toymodel_v16` asked for new ideas. It does not change the engine. It asks two questions: what does Chair44 look like from four dimensions, and what does it share with the 2D Spectre.

## S1: the chair substitution exists in every dimension (`beyond_chair44.py`, `patch`)

![The chair substitution in two dimensions, levels 1 to 3](figures/rule_2d.png)

**Definition.** The d-chair is the block {0,1}^d minus one corner cell. The doubled chair is 2^d − 1 blocks; one chair goes in the middle with a cell in each block, and each block is then a chair with its notch to the middle: 2^d children.

- **Exact:** for d = 3 the rule gives the same cell sets as `chair44_core.sigma_depth` at depths 1, 2, 3.
- **Exact:** for d = 2, 3, 4 the patch tiles the scaled chair and the notch vectors sum to 2^n (1, …, 1). The 4D chair is 15 tesseracts with 16 children.
- **Exact:** every chair centre has one 2-adic valuation in all its coordinates (d = 3 and 4).

The figure shows d = 2, where the rule is Golomb's tromino dissection. The rule in every dimension is classical (Golomb; Goodman-Strauss); D. Kamenetsky's arXiv:2610.00916 states it as C_N = [0,2]^N minus (1,2]^N with 2^N children, and S12 takes up that paper. The orange part is the copy of the previous level that sits in the middle.

## S2: a layer of the 4D hierarchy is chairs and cubes (`layers`)

![Share of chairs and cubes in each layer, 3D and 4D hierarchies](figures/layers.png)

A d-chair has two layers along an axis: a (d−1)-chair and a full block.

- **Exact:** the layers of the 4D hierarchy are tilings of 3-space by chairs and 2x2x2 cubes, in the same pattern in which the layers of Chair44 are L-trominoes and 2x2 squares (upper panel, as in `chair44_slice.py`).
- **Negative, Exact:** no layer is free of cubes. The best layers hold 8 chairs to 1 cube (dotted line), and the two outer layers hold cubes only. Chair44 is not a slice of its 4D relative.
- **Exact:** reading the last axis as time, tiles whose notch points forward outnumber the others by 2^n out of 16^n (2052 to 2044 at level 3).

Each bar is one layer of the level-3 patch; counts are in `BEYOND_CHAIR44.md` Section 2.

## S3: the trit is all decoration; in 4D it would be a trit and an axis (`count_block_tilings`)

- **Exact:** bare chairs tile the 4x4x4 block minus its 8 corner cells (the superchair cube of v16 S6) in **1** way. The 4D block minus 16 corner cells (240 cells, 16 chairs) also in **1** way. In 2D the count is 3.
- **Exact:** the rotations that fix a bare d-chair are the even permutations of the axes, A_d: order 1, 3, 12. The 3D trit is A_3. A_4 = V_4 ⋊ Z_3 is a trit together with a choice of one of four axes.
- **Hypothesis (H3):** a register on 4-cubes carries the 3D director plus a local choice of the time axis. Sharpened in S8.

No figure: the content is two counts and a group.

## S4: the chair is a concave corner of a cube staircase (`figures_v17.py`, `fig_corner`)

![A cube and a chair seen along the diagonal, and the three kinds of corner of a flat staircase](figures/chair_corner.png)

- **Negative, Exact:** the seven cubes of the engine's `[1,7]` step are not a chair. In a tesseract's boundary no vertex lies in more than four cubes; the chair's seven share one.
- **Exact:** on the flat staircase seen along (1,1,1), a surface vertex has 1, 4 or 7 of its 8 cubes solid. The 7 is the chair, the 1 is the cube that fills its notch. In 4D the numbers are 1, 5, 11, 15 of 16.
- **Exact (standard):** a cube and a chair differ by one flip of three lozenges (orange).
- **Argument:** one dimension up the flip is the engine's 4:4 move (`SNEW[4] = 6`). The moves 1:7, 2:6, 3:5 are the ones that leave flat staircases. **Hypothesis (H4):** the flat sector of the engine is a staircase gas. Tested in S7: the engine makes almost no 4:4 moves.

## S5: the Spectre is drawn on two cube staircases (`spectre_report`)

![Part of a Spectre patch with every vertex marked by its kind of corner](figures/spectre_staircases.png)

The lift of `lift4d.py` is a red hexagonal lattice plus a green one. Each is a cube lattice seen along its diagonal. Lift every edge to a unit edge of the red or the green cube lattice.

- **Exact:** every tile outline closes in Z^3 x Z^3 (34 649 tiles), and the two heights of every vertex stay in {−1, 0, 1}. Every edge joins height 0 to ±1 in its own colour.
- **Exact:** of 214 662 vertices exactly half are saddles of both staircases (dots). The others are a convex or a concave corner of exactly one (filled triangles: red lattice; open: green). No vertex is a corner of both. Every tile has seven saddles and seven corners.
- **Exact:** a tile's corners, counted as convex minus concave for (red, green), take four values (the four tints). A turn of the tile by 30 degrees turns the pair by 90 degrees; the patch is neutral up to one tile.
- **Argument (Negative):** no local rule relates a chair tiling to a Spectre tiling. The inflation factors 2 and λ have no common power, and the spectra are of different kinds.
- **Hypothesis (H5):** the Spectre's bit (the six points of `SPECTRE_HAT_FLOW.md`) swaps convex and concave in one colour: it opens or fills a notch. Tested in S6: false as stated, and replaced there.

The first three bullets are probably the Hat family's kite grid in another language; this was not checked against the literature.

## S6: the Spectre's straight vertex is a saddle between a chair and a cube (H5; `flat_vertex_report`)

![One Spectre tile; its straight vertex, the six lattice points around it](figures/flat_vertex.png)

The Spectre has 14 vertices and one of them is straight: two edges in a row with the same direction. This is the "14th vertex" P₈ of `SPECTRE_HAT_FLOW.md`, where the flow puts its bit.

- **Exact:** every tile has exactly one straight vertex (34 649 tiles). It is a saddle of both staircases. Its two edges have one colour, and its two neighbours are a concave corner and a convex corner of that colour: the outline runs straight from a chair, through a saddle, to a single cube (red for 30 744 tiles, green for the 3905 tiles turned by 30 degrees).
- **Exact:** the six lattice points around the straight vertex alternate convex, concave. Two of them are the neighbours on the outline; the other four are not vertices of the tiling. These six directions are the six points of `SPECTRE_HAT_FLOW.md` at `k = √3 a/2`, the one curvature at which `toymodel_v5` E5.2 found them to be a cube seen along its diagonal.
- **Exact:** choosing every second point of the six (the "120 degree choice" of `toymodel_v5` E5.3) picks the three convex or the three concave ones. So the choice v5 found to be the chair's own axis is, here, the choice between cube and chair.
- **Negative (H5 as stated):** the bit does not change any height. The lattice positions do not move when the bit flips; the heights of all six points are fixed by the lattice. H5 said the bit "swaps convex and concave"; what holds is that the bit sits on the one saddle where the outline passes from one to the other.

**Reading (Definition).** A bump or a dent at the straight vertex leans the outline towards three of the six points. v5 reached the cube and the chair at this vertex from the tile's curvature; this section reaches them from the lattice. The two agree on where they are and on which triple is the chair's.

- **Hypothesis (H5′), tested: true and empty.** In a tiling the bump-dent pairing of `SPECTRE_HAT_FLOW.md` joins two tiles that share their straight vertex. **Exact** (`flat_pair_senses`): in all 82 flat pairs of the level-3 patch one tile runs through the shared saddle from concave to convex and its partner from convex to concave. But two tiles that share both straight edges walk them in opposite directions, so this had to hold. Each of the six kinds of straight vertex of `tm2_lattice.py` E5 also splits evenly between the two senses. The lattice does not say which partner is the bump. S6 stands as a description of where the bit sits; it gives the flow no new rule.

## S7: the engine's histories are made of 1:7 moves only; no staircase flips (H4; `t17_moves.py`)

![Share of moves by type at three values of k2s, and one slice profile each](figures/moves.png)

A move of type m is one 4-cube whose eight boundary cubes are split m : 8 − m between the slice before and the slice after. S4 identified the 4:4 move with the flip of a cube staircase and proposed that the flat part of a history is made of them (H4). `t17_moves.py` runs the v16 engine unchanged (thin layers, 40 slices, 1000 four-cubes, k2t = 0.5, δ = −1.5, μ0 = 4, po = 5), with the move types of every step printed at every measurement.

| k2s | runs x measurements | moves | 1 and 7 | 2 and 6 | 3 and 5 | 4 | occupied slices (range) | largest slice | k4 |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 2 x 60 | 22 908 | 22 808 | 74 | 12 | 14 | 7.6 (5 to 11) | 180 | 6.70 |
| 0.5 | 1 x 30 | 4184 | 4152 | 32 | 0 | 0 | 12.0 (8 to 17) | 127 | 4.80 |
| 0 | 1 x 30 | 962 | 906 | 54 | 0 | 2 | 18.2 (14 to 25) | 80 | 3.06 |

- **Numeric:** at the working point (k2s = 1) 99.6% of all moves are of type 1 or 7, in the lump as in the stalk. Type 4 is 14 moves in 22 908. **H4 is dead by its own kill condition**: the lump is not locally a staircase.
- **Numeric:** this is not the move term of the action. That term favours a [1,7] pair over a [4,4] pair by exp(6 k2s). At k2s = 0 it is absent, and types 1 and 7 are still 94% (one run, exploratory). Whether the cause is the slice action or the acceptance of the other types (the manifold checks) is not known.
- **Argument:** a move of type 1 puts a cube inside a cube, with six cubes around it. Slices built from the 8-cube sphere by such moves alone are stacked, tree-like spheres. v16 S13 saw this for the spatial ensemble at large k0 ("essentially only 1 <-> 7 moves … stacked, tree-like 3-spheres"). It holds in the thin 3+1 histories too, and it is a local cause for the low slice dimensions of v16 S36.
- **Numeric (exploratory, one run each):** as k2s falls the stalk empties (5 move pairs in 620 stalk steps at k2s = 0, against one pair in nearly every step at k2s = 1) and the lump spreads over more slices (18 against 8). This is the stalk fugacity of `../toymodel_v16/SAMPLING_IDEAS.md` Section 1: a [1,7] pair costs 2 k4 − 18 k2s = −4.6, +0.6, +6.1 at the three values. The runs are short (9000 measured sweeps) and nothing here says the wider lump is equilibrated or has the right shape.

**What this does and does not say.** v16 S36 measured these slices (spectral dimension 1.3 to 1.8, distances 10 to 20% longer than on a round sphere) and concluded that they are of the kind CDT's own slices are, so they are not by themselves the obstacle. This section does not overturn that. It names how the slices are built: by nesting only. The open question it adds is one step before the potential term: **why are the moves of type 2 to 6 not there, and does it matter?**

- **Hypothesis (H4′):** a fugacity for the other move types, or a term that rewards vertices of degree 4 in a slice (where a 4:4 move can act), moves the slices from stacked towards three-dimensional. *First step, no new physics:* count proposals and rejections by type and by reason in `causal.c`. If the other types are rejected by the manifold checks, the lever is the move set; if by the action, the lever is a coupling. Done in S9: it is the regularity rule. *Kill:* slice dimensions (v16 S36) do not rise when the share of 4:4 moves does.

## S8: what a register on 4-cubes can and cannot do (H3, by symmetry)

No computation; this sharpens H3 before a day is spent on it.

- **Argument (Negative):** the trit that survives in 4D as A_4 / V_4 is a pairing of the four axes into two planes. Every axis is in exactly one pair, so no law on a face can ask whether the pairing is "perpendicular" to that face. A law in the pairing alone is an isotropic three-state Potts model. By symmetry it cannot tell time from space.
- **Argument:** the factor that can is the choice of one axis in four. In a foliated history it is frozen to the time axis, and what remains on each cube is v16's director, an axis of space. Extend v16's law literally ("a face costs when the two directors are equal and perpendicular to it") to the timelike faces between a cube and its copy in the next slice: the director is always perpendicular to time, so **the cost is paid whenever a cube keeps its director from one slice to the next.**
- **Hypothesis (H3′):** in a thin history, where most cubes of a slice continue unchanged into the next, this is a term in the action proportional to the number of continued cubes with unchanged director. Summing over directors gives each continued cube a factor (2 + exp(−β)) / 3 per step relative to free directors, and nothing for cubes created or destroyed by a move. That is a coupling between consecutive slices that the register supplies by itself, and it has the sign of a cost for standing still. *Test:* add it to the two-slice transfer matrix of v16 S34 (`t16_tm2.py`) as a shift of the cost per continued cube and see what it does to the kinetic and potential terms there. *Kill:* it only renormalises k4 and δ.

## S9: the other moves are stopped by the regularity rule, not by the action (H4′; `t17_reject.py`)

![Where pair-insertion proposals of each type end, at k2s = 1 and k2s = 0](figures/reject.png)

S7 asked why moves of type 2 to 6 are missing. `t17_reject.py` runs the engine with counters in the pair insertion (`po_insert`): each proposal is counted at the first check it fails, or as accepted. Same parameters as S7, 19 000 sweeps, one run for each k2s, about 534 000 proposals of each type.

| type m (k2s = 1) | no match | not regular | order | reach the accept step | accepted |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 98.1% | 10 289 | 10 263 |
| 2 | 0 | 95.0% | 5.0% | 373 | 372 |
| 3 | 9.1% | 90.9% | 0.0% | 59 | 59 |
| 4 | 12.9% | 87.1% | 0.0% | 31 | 31 |
| 5, 6 | 99.99% | | | 0 | 0 |
| 7 | 23.9% | 72.6% | 3.4% | 20 | 19 |

- **Numeric:** the action is not the filter. At k2s = 1 every type that reaches the accept step is accepted at least 95% of the time. Types 2, 3 and 4 find their cubes in the slice nine times in ten and are then refused because a new cube would share two squares with one neighbour: the regularity rule of v16 S13 (`regular_at`). At k2s = 0 the picture is the same for types 3 and 4 (right panel).
- **Numeric:** types 5 and 6 never find their cubes. They need five or six cubes of one tesseract's boundary, which only a move of type 3 or 2 leaves behind.
- **Numeric:** type 1 always matches and is always regular. At k2s = 1 it is stopped 98% of the time by the thin-layer rule that the moves of one step be independent.
- **Reading.** A move of type 1 leaves cubes around which the moves of types 2 to 4 are not regular. So the histories, which start from the 8-cube slice and grow by type 1, stay stacked. This is a trap of the start and the rule together. It does not show that the weights prefer stacked slices.

## S10: staircase three-spheres are regular and allow every move (`t17_staircase.py`)

The opposite of a stacked slice is one that is a staircase everywhere (S4). A closed example: the boundary of the pile of tesseracts whose centres satisfy |c1| + |c2| + |c3| + |c4| ≤ R. It has sixteen staircase faces, one per orthant.

| R | tesseracts | boundary cubes | vertex degrees (degree: count) | moves by type, from adding or removing one tesseract | of these regular |
|---|---|---|---|---|---|
| 2 | 16 | 64 | 4: 16, 6: 32, 8: 32 | 1: 64, 4: 16 | all |
| 3 | 80 | 256 | 4: 64, 6: 96, 8: 80, 12: 48 | 1: 64, 2: 96, 4: 64 | all |
| 4 | 240 | 640 | 4: 160, 6: 224, 8: 128, 12: 176 | 1: 64, 2: 192, 3: 64, 4: 160 | all |
| 5 | 560 | 1280 | 4: 336, 6: 416, 8: 176, 12: 416 | | |

- **Exact:** each boundary is a manifold (every square on two cubes) and regular (every cube has six different neighbours). The cube counts are 64 times 1, 4, 10, 20.
- **Exact:** every move that one lattice tesseract performs on it, of every type present, leaves a regular manifold. At R = 4: 160 moves of type 4, 192 of type 2, 64 of type 3, none refused. Compare S9, where the same rule refuses about nine in ten.

So there are two kinds of slice: stacked ones, where the engine lives and the regularity rule shuts out the flips, and staircase ones, where the rule shuts out nothing. The engine has never been started in the second.

- **Hypothesis (H4″):** started from staircase slices (every slice the R = 4 boundary, 640 cubes, empty steps), the engine at the same couplings keeps a finite share of 4:4 moves, and its slices have higher Hausdorff and spectral dimension (v16 S36) than the stacked ones. *What it needs:* a start-configuration loader for `causal.c`; `t17_staircase.py` already produces the cubes with consistent vertex labels. *Kill:* the slices go stacked within the thermalisation (the share of types 1 and 7 returns to about 99%), or they stay staircase and the dimensions do not rise.
- This is H2 and H4 of `BEYOND_CHAIR44.md` in the form the engine can test: the staircase is not what the engine does by itself, but it may be something the engine can hold.

## S11: started from staircase or block slices, the engine keeps rounder slices for 10 000 sweeps, but no flips (H4″; `t17_start.py`)

*Qualified by S13: with more seeds and longer runs the difference is a slow relaxation, not two sectors.*

![Mean distance in a slice against its size for three starts, and the standing moves by type](figures/starts.png)

`t17_start.py` adds a loader to a copy of the engine: `CAUSAL_START=file` puts the cubes of the file into every slice, with empty steps, exactly as the engine's own start does with the 8-cube sphere. The full consistency check of `causal.c` passes on a staircase start. Three runs at the working couplings (thin layers, k2s = 1, k2t = 0.5, δ = −1.5, μ0 = 4, po = 5), 8 slices, target volume 8 times the start slice, 2000 sweeps of thermalisation and 8000 measured, one seed each:

| start | k4 | standing moves: 1 and 7 | 2 and 6 | 3 and 5 | 4 | mean distance r at about 197 / 232 cubes |
|---|---|---|---|---|---|---|
| 8-cube sphere (the engine's own) | 6.82 | 99.2% | 0.7% | 0 | 0.04% | 5.41 / 5.64 |
| staircase sphere, 256 cubes (S10, R = 3) | 6.89 | 97.4% | 2.4% | 0.1% | 0.03% | 4.66 / 4.96 |
| boundary of a 3⁴ block, 216 cubes | 7.03 | 91.9% | 6.4% | 1.7% | 0.04% | 4.74 / 5.04 |
| round sphere of v16 S36, for reference | | | | | | 4.58 at 196, 5.22 at 281 |

- **Numeric, H4″ first part: dead.** A staircase start does not give a gas of flips. After the thermalisation the moves standing in the steps are of type 1 and 7 again (97%); type 4 is 4 moves in 13 984. The regularity rule refuses type 4 here as it does in S9 (243 458 refusals against 221 accepted insertions).
- **Numeric, and new: the slices remember their start.** After 10 000 sweeps the slices of the staircase and block runs have distances on the round-sphere line, and the slices of the engine's own start are 14 to 17% longer at the same size (left panel). Same couplings, same volume per slice, same updates. The three runs also settle at different k4.
- **Reading.** On this time scale the engine has at least two sectors: stacked slices, which it builds from the 8-cube start, and slices with a rounder core, which it keeps if it is given one. Which of them is the equilibrium at these couplings is not known. Type-1 moves nest cubes on a core without destroying it, so the core may simply be slow to dissolve; or the stacked sector may be the one that is out of equilibrium, since it can only be left through moves the regularity rule refuses.
- **Limits.** One seed for each start, 8 slices, 10 000 sweeps, about 2000 four-cubes. Whether the original cubes of the core survive was not tracked. Spectral dimension was not measured.

**Why this matters for v16.** Its equilibration tests compare starts that are all grown from the 8-cube sphere (flat against spike, S27; the hysteresis of S38). Those can agree with each other and still all sit in the stacked sector. The scaling of the blob with volume (S31 to S33) and the missing N^{1/3} term (S35) were measured there.

- **Hypothesis (H8):** the blob phase measured in v16 is the stacked sector, and at the same couplings a history started from round slices has a different effective transfer matrix, with a larger N^{1/3} term (a slice whose distances are those of a round sphere is the geometry that term comes from). *Test:* repeat v16 S34's two-slice measurement (`t16_tm2.py`) with `CAUSAL_START` set to a staircase or block slice, at the couplings of S35. *Kill:* the same kinetic and potential coefficients within errors, or the two sectors merge when the runs are ten times longer.

## S12: Kamenetsky's 4D chair problem: an independent check, and what symmetry allows (`t17_frames.py`)

D. Kamenetsky, *Towards Strongly Aperiodic Monotiles in Higher Dimensions* (arXiv:2610.00916, 30 September 2026; code at github.com/dimkadimon/Monotile-RN) puts H1 of `BEYOND_CHAIR44.md` on a firm footing. The marked tile is the chair C_N with a frame in the hyperoctahedral group. A *frame assignment* gives each child of the supertile a coordinate permutation π_v. The matching rule is the set of contacts of the hierarchy, closed under coarsening. A finite certificate then implies a unique hierarchy. For N = 3 the certificate passes and reproduces Chair44's counts; among the 3⁷ = 2187 homochiral assignments exactly three close, one orbit under the cyclic permutations of the axes. For N = 4 the canonical assignment, three symmetric families (7712 assignments) and a suspension of the 3D solution all fail, and whether any of the 12¹⁵ assignments closes is his Problem 9.1. If one does, the symmetry group of the tilings has order at most 192.

`t17_frames.py` implements his definitions again from the paper (his code was read, not used).

- **Exact (independent check):** for his N = 3 assignment the hierarchical language has 30 poses, the closure goes 30 → 44 and stops, and the admissible supertile poses are exactly the 44 doubled. For the N = 4 canonical assignment: 46 poses, then 158, then 3354, then offset poses appear. All as in the paper.

**Where it meets this folder.**

- S1's rule is his Section 5 (classical). S3's "12 orientations of a decoration on a bare 4D chair" is his "12 proper rotations per outer child". H1 is his Problem 9.1 and Conjecture 9.2.
- **Exact:** his N = 3 assignment is fixed by one axis permutation only, the swap of axes 0 and 2. Its orbit under all six has three members, and all three close (30 → 44). Passing from one to the next turns every outer child by a three-cycle about its own axis: the child at 000 not at all, the three children with |v| = 1 one way, the three with |v| = 2 the other way.
- **Hypothesis (H9):** these three are the three states of v16's trit (v16 S5: "the same 8 chairs … differ only in how each chair is turned about its own three-fold axis", one orbit of the 120 degree rotation). *Caveat:* v16's superchair is the 4x4x4 block minus its 8 corner cells, his supertile is the doubled chair; both hold 8 chairs and 56 cells but they are different clusters. *Test:* express v16's three fillings (`t16_trits.py`) as frames of his kind and compare. *Why it matters:* his certificate says a tiling uses one assignment throughout, while v16 found the trits free from superchair to superchair on complexes with holes. If H9 holds, the register is exactly the freedom his rule removes, and the holes are what gives it back.

**What symmetry allows in four dimensions (new here).**

- **Exact:** no homochiral N = 4 assignment is invariant under a three-cycle of the axes. The child at v = 0001 is fixed by the three-cycle of the other axes and needs an odd permutation that commutes with it; a three-cycle in S_4 commutes only with its own powers, which are even. So the symmetry group Γ of any homochiral assignment is a 2-group: a subgroup of D_4.
- In the language of S3: of A_4 = V_4 ⋊ Z_3 the Z_3, which is the trit's own rotation in 3D, can never be a symmetry in 4D. The three closed 3D solutions are permuted by it; a 4D solution, if there is one, has no such partner structure. This fits the paper's finding that the suspension of the 3D solution fails, and it speaks against H3 in its first form (a 4D register that is "a trit and an axis").
- The 2-subgroups of S_4 up to conjugacy, and the size of the family each leaves:

  | Γ | assignments | status |
  |---|---|---|
  | D_4 | 32 | fails (paper) |
  | Z_2 x Z_2 not normal, ⟨(03), (12)⟩ | 768 | fails (paper) |
  | Z_4 | 6912 | fails (paper) |
  | **Z_2 x Z_2 normal (Klein group)** | 9216 | **fails (here, S14)** |
  | Z_2, a transposition (the symmetry type of the 3D solution) | 1 327 104 | **72 pass C1, the rest fail (S16)** |
  | Z_2, a double transposition | 47 775 744 | open |
  | trivial | 12¹⁵ | open |

- **Exact (exhaustive over the family; corrected in S14):** all 9216 assignments invariant under the normal Klein group fail: an admissible supertile at an odd offset appears at the third step of the closure. The first-step numbers that follow do not show failure by themselves (the certified N = 3 assignment also has new poses at its first step, 30 → 44, and then closes); they were what this section first reported as the failure. The smallest number of admissible supertile poses is 158 (12 assignments), then 234 (72) and 286 (540); the other 8592 exceed the cap of 300 that the paper uses for N = 3. The family was run up to relabelling of the axes (1552 classes). 158 is the paper's minimum for its families too.
- So every symmetric family whose group has more than two elements is now closed off. What remains has at most one non-trivial symmetry. For the transposition family see S14: the whole closure in C takes about 5 s per class, and there are 663 936 classes.

## S13: more seeds and runs eight times longer: the staircase memory is real at 10 000 sweeps and fading at 80 000 (`t17_sectors.py`, `results_sectors.json`)

S11 rested on one seed for each start and 10 000 sweeps. `t17_sectors.py` repeats the three starts on two more seeds at the same length, and once each with 72 000 sweeps before the 8000 measured ones. Same engine copy, couplings and sizes as S11. The table gives the mean distance between the cubes of a slice divided by that of a round three-sphere of the same number of cubes (4.58 at 196 cubes, scaled as the cube root), read at 200 cubes.

| start | 10 000 sweeps, seeds 7, 11, 12 | 80 000 sweeps, seed 7 | types 1 and 7 at 10 000 / 80 000 | k4 at 10 000 / 80 000 |
|---|---|---|---|---|
| 8-cube sphere (the engine's own) | 1.178, 1.134, 1.090 | 1.145 | 99.2 to 99.4% / 99.5% | 6.82 to 6.84 / 6.76 |
| staircase sphere, 256 cubes | 1.013, 1.015, 1.017 | 1.056 | 95.9 to 97.4% / 99.5% | 6.85 to 6.89 / 6.84 |
| boundary of a 3⁴ block, 216 cubes | 1.037, 1.030, 1.101 | 1.034 | 88.7 to 96.2% / 95.2% | 6.94 to 7.03 / 7.00 |

- **Numeric (three seeds): the staircase start's memory at 10 000 sweeps is real.** Its three seeds agree to 0.002 (1.013 to 1.017); the engine's own start gives 1.09 to 1.18. The gap is larger than the spread.
- **Numeric (one seed): it fades.** After 80 000 sweeps the staircase run is at 1.056 (1.04 to 1.06 at 170 to 230 cubes), about a third of the way to the lower edge of the engine's own band, and its moves are 99.5% of types 1 and 7, as in the engine's own start. The engine's own start at 80 000 sweeps is inside its band at 10 000.
- **Numeric: the block start is not uniform.** Two seeds stay near 1.03 and keep 8 to 11% of moves of other types; the third is at 1.10 after 10 000 sweeps with 96% of types 1 and 7. The long run (seed 7) is still at 1.034 with 4.8% of other types and k4 = 7.00.
- **Reading.** S11's "two sectors that do not mix" is too strong. What the data show is slow relaxation: a round core dissolves into stacked slices on a scale of 10^5 sweeps for the staircase start, sooner or later for the block start depending on the seed. The stacked slices look like the equilibrium at these couplings, and round slices like a long transient. H8's kill condition ("the two sectors merge when the runs are ten times longer") is half met: one more factor of three to ten in length should decide it.
- **What survives for v16.** A relaxation time of 10^5 sweeps at 2000 four-cubes is a second slow variable beside the profile (v16 S38, S41), and it is one the v16 tests could not see, because all their starts were stacked. It is also a tool: a history started round stays round long enough (10^4 sweeps) to measure the two-slice kernel there, which is the test of H8 in its weaker form: does a round slice have the N^{1/3} term while it lasts?
- **Limits.** One seed at 80 000 sweeps. The reference is one measured point scaled by the cube root. Whether the original cubes of the core survive is still not tracked.

Run: `python3 t17_sectors.py run long` (about 2.5 hours on two cores), `python3 t17_sectors.py run short` (about 35 minutes), `python3 t17_sectors.py table`.

## S14: the whole closure in C: what "fails" means, and four families settled (`t17_frames.c`, `t17_frames_c.py`, `results_frames_c.json`)

**Why.** S12 judged the Klein-group family by the first step of the closure ("each has new admissible supertile poses", and more than 300 poses for most). That is not a failure: the certified N = 3 assignment has 14 new poses at its first step and closes at the second. What fails an assignment is an admissible supertile at an odd offset. This is rigorous at whatever step it appears, because Σ(P) grows with P and every P along the closure lies inside the closed set, if there is one. `t17_frames.py` needs about a second for the first step of one N = 4 assignment and far longer for the third, so the closure was written again in C.

`t17_frames.c` follows `t17_frames.py` function by function. Each step after the first begins with a search over the odd candidates only. `t17_frames_c.py` enumerates a family up to conjugation by the normaliser of its group, feeds the classes to the C program and tabulates.

- **Exact (C against Python):** the certified N = 3 assignment and its two conjugates: closed, 30 → 44, |Σ| = 44 twice. The canonical N = 4 assignment: |P| = 46, 158, 3354 and |Σ| = 158, 3354, 43 326, then offset (1 s in C, 38 s in Python). The first-step numbers of five Klein-group classes agree with `t17_frames.proxy`.
- **Exact (N = 3, all assignments):** of the 729 homochiral assignments with π_0 = id, 726 fail by an offset pose and exactly 3 close, the three of S12. This is the paper's Theorem B for these assignments, with a rigorous failure for every other one.
- **Exact (H9, first half):** the eight child poses of `chair44_core.CHILDREN` (Tsiokos' data) are, as a frame assignment, one of the three closed ones: the conjugate of the paper's by the cyclic permutation (x, y, z) → (z, x, y). So Chair44 as this repo has always used it is one state of the three; whether the three fillings of v16's block are the three assignments is still to be checked (the block is a different cluster).

**N = 4, the whole closure (Exact for the families scanned in full).**

| family (symmetry group) | classes | assignments | result |
|---|---|---|---|
| D_4 | 32 | 32 | all fail: offset at step 3 |
| Z_2 x Z_2 not normal | 400 | 768 | all fail: offset at step 3 |
| Z_2 x Z_2 normal (Klein) | 1552 | 9216 | all fail: offset at step 3 |
| Z_4 | 3472 | 6912 | sample of 200 classes (398 assignments): all fail at step 3 |
| Z_2, a transposition | 663 936 | 1 327 104 | sample of 200 classes (400 assignments): all fail at step 3. **In full in S16: 36 classes close** |

- The counts of assignments (32, 768, 6912, 9216, 1 327 104) are those of the paper and of S12. The first two rows confirm the paper's failures independently, with the offset pose as the criterion.
- **The pattern (Numeric).** In every assignment evaluated, of every family, no offset pose is admissible under P0 or under the second P, and one is under the third. |P| typically goes 54 → 286 → 6674 or about 110 → 1566 → about 39 870. The value 1566 recurs across families (it is the second |P| in 182 of the 200 transposition classes), which suggests that the second step already admits every relative pose that the geometry allows; this was not checked.
- **Cost.** About 5 s per class on this machine (two cores, shared with engine runs), nearly all of it in the third step. The transposition family is then about 38 days of one core, not the day that S12 hoped for. It splits trivially over cores. A cheaper rigorous test would have to find the offset pose without building the third P.

**What this changes.** The Klein-group row of S12's table stands, now with a proof for each assignment. The statement in S12 and in the first version of `beyond_chair44.tex` that the family "fails at the first step" was wrong as a reason and is corrected in both. The sample says nothing certain about the 663 736 transposition classes not drawn; it does say that a solution there, if it exists, is rare. (S16 ran them all: 36 classes close.)

Run: `python3 t17_frames_c.py --tests` (36 s); `python3 t17_frames_c.py scan V4` (about 75 minutes here), `scan D4`, `scan K2`; `python3 t17_frames_c.py sample T 200 1`, `sample Z4 200 1`; `python3 t17_frames_c.py table`.

## S15: the two-slice kernel of round slices: the window is too short to measure the potential term (`t17_tm2round.py`, `results_tm2round.json`)

H8 in its weaker form (S13): while a slice is round, does the effective action of two slices have the N^(1/3) term that v16 S34 and S39 found weak or absent on the engine's own slices? The term shows as k4c(N4) = λ − c N4^(−2/3). Test: T = 2, both slices loaded with the same staircase or block sphere, the model proper (no term by hand), k4 = 6.9, 1000 sweeps discarded and 8000 measured, four seeds for each of five sizes; next to each, one run from the engine's own start at the same volume (20 000 + 30 000 sweeps).

| start | cubes | N4 | k4c, round start (4 seeds) | k4c, own start | difference | Var(n−m)/(n+m) round / own | distance / round sphere, round / own |
|---|---|---|---|---|---|---|---|
| staircase R = 2 | 64 | 156 | 6.974 ± 0.036 | 6.862 ± 0.016 | +0.112 ± 0.039 | 2.62 / 3.75 | 1.02 / 1.03 |
| block 3⁴ | 216 | 527 | 7.004 ± 0.019 | 6.902 ± 0.007 | +0.102 ± 0.020 | 3.12 / 3.71 | 1.02 / 1.13 |
| staircase R = 3 | 256 | 625 | 6.961 ± 0.014 | 6.911 ± 0.006 | +0.050 ± 0.015 | 3.62 / 3.66 | 0.99 / 1.28 |
| block 4⁴ | 512 | 1249 | 6.968 ± 0.009 | 6.910 ± 0.003 | +0.058 ± 0.009 | 3.49 / 3.91 | 0.96 / 1.24 |
| staircase R = 4 | 640 | 1562 | 6.969 ± 0.011 | 6.895 ± 0.004 | +0.074 ± 0.012 | 3.42 / 3.91 | 0.94 / 1.23 |

- **Numeric: the slices are round for the whole window.** Their distances are 0.94 to 1.02 of the round-sphere reference; the engine's own slices at the same volumes are at 1.13 to 1.28 (1.03 at 64 cubes, where there is little room to differ).
- **Negative: the potential term cannot be read off.** The fit gives c = +0.7 ± 1.2 for the round starts and c = −0.75 ± 0.50 for the engine's own (v16 S34: −0.76 ± 0.05 on the same system). An error of 1.2 decides nothing; v16 needed ± 0.15. The seeds scatter by 0.01 to 0.04 in k4c, and 8000 sweeps is all the window allows.
- **Numeric: and k4c is not stationary inside the window.** By quarters of the measured sweeps, pooled over seeds, it falls: 7.006, 6.971, 6.955, 6.943 for the largest start, and by 0.04 to 0.09 for every start. So the excess of 0.05 to 0.11 over the engine's own slices is not the derivative of a free energy; it is a state still taking up volume. A fresh round surface offers a type-1 move in every cube, and the run is filling them.
- **Numeric: the kinetic term is a little smaller.** Var(n − m)/(n + m) is 3.4 to 3.6 on the three larger round starts against 3.7 to 3.9, about a tenth less (Γ near 14 against 15.3).
- **Reading.** H8's weaker form is not killed and not supported: this test cannot do it. The slices keep their distances for 10^4 sweeps while their volume balance is already relaxing, so "round while it lasts" is not a state with a well-defined k4c. A measurement that could work compares the distribution of n − m and of n at fixed total volume directly between the two kinds of slice, or holds the core fixed and lets only the nested cubes fluctuate; neither is built.

Run: `python3 t17_tm2round.py run` (about 50 minutes on two cores), `python3 t17_tm2round.py table`, `python3 t17_tm2round.py --tests`.

## S16: the transposition family in full, and 72 coarsening-closed assignments in four dimensions (`t17_frames.c` witnesses, `t17_frames_c.py scan T`, `t17_closed4.py`, `results_closed4.json`)

**A faster rigorous failure.** S14 needed the third set of poses (about 40 000) to find the offset supertile, 5 s a class. But membership in the sets of the closure can be decided pose by pose: r is in P_{k+1} iff it is in P_k or the supertile pose 2r is admissible under P_k. So an offset pose that failed one assignment (a witness) can be tested on the next without building any set. `t17_frames.c` keeps a list of witnesses, tries them first, and runs the full search only when none is admissible. A failure by a witness is as rigorous as one by the full search. On the 729 N = 3 assignments the two give the same result line by line (11 witnesses fail the 726). In four dimensions one pose fails most classes; the whole scan below needed 56.

**The transposition family, exhausted (Exact).** All 663 936 classes (1 327 104 assignments with π_0000 = id, invariant under the transposition of axes 0 and 1), 95 minutes on two cores:

| result | classes | assignments |
|---|---|---|
| fail: an offset supertile is admissible at the third step | 663 900 | 1 327 032 |
| **closed: the closure stops, no offset pose, Σ(P\*) = 2 P\*** | **36** | **72** |

**The 36 classes.** Nine children are the same in all of them (child v: π_v as a permutation of the axes): 0000: 0123, 0001: 0132, 0010: 1023, 0100: 3201, 0110: 0231, 1000: 2310, 1010: 2130, 1101: 1023, 1110: 0132. The others are free: 0011 and 1100 each take 0123 or 1032; the pair (0101, 1001) takes (0312, 3102), (1203, 2013) or (3021, 1320); the pair (0111, 1011) takes (2031, 1230), (2103, 0213) or (2310, 3201). 2 × 2 × 3 × 3 = 36. For each, |P0| = 84 or 88 and the closure stops after one or two steps with |P\*| between 215 and 288.

**Checks (Exact).**
- All 36 are homochiral and invariant under the transposition (`t17_closed4.py --tests`).
- The Python closure of `t17_frames.py`, written before the C and not used by it, gives the same result on two of them: closed, |P| = 88, 220, 228 with |Σ| = 220, 228, 228, and 88, 222, 238 with 222, 238, 238.
- Σ(P\*) by exhaustion, for all 36: every signed permutation and every translation that brings the two supertiles within a cube of each other, tested directly, with no use of the candidate search. In each case the admissible supertile poses are exactly the |P\*| aligned ones whose halves are P\*, and none is offset. The same check gives 44 for the certified N = 3 assignment.
- The definitions these programs implement reproduce the paper's published numbers for N = 3 and for the canonical N = 4 assignment (S12, S14).

**What this is, and what it is not.** Problem 9.1 of arXiv:2610.00916 asks first whether a homochiral frame assignment with π_0 = id is coarsening-closed (the paper's condition C1), and then whether its conditions C2 (tightness) and C3 (enclosures) also hold; all three together give a marked strongly aperiodic monotile of R⁴. **By our implementation of the paper's definitions, 72 assignments satisfy C1.** C2 and C3 were not checked; we have not implemented them. The paper's own code was not run on these assignments. Until both are done this is a candidate answer to the first half of the problem and no more. (Both are done in S17: C2 and C3 hold for all 36 classes.)

**The closed set is large (Numeric).** Around the first class, with one child at a time taken through its 12 permutations, 50 of 168 assignments close: 3 options for each child with |v| = 1 or 3 (5 for child 0001), 4 for each child with |v| = 2. The options of a child with |v| = 3 differ by the three-cycle of the three axes on which v is 1; those of a child with |v| = 2 by the Klein group. The product of these options has 44 789 760 members, and of 3000 drawn at random 1393 close (|P\*| from 125 to 735). So there are of the order of 2 × 10^7 coarsening-closed assignments in this one neighbourhood, almost none of them symmetric. This fits two earlier facts: the families with larger symmetry groups have none (the Klein and D_4 families fail entirely), and a search from random starts ends on the plateau the paper reports (the closed set is a tiny structured part of all assignments).
- **Caution (Inferred).** That C1 is satisfied so often makes it likely that C1 is the weak condition in four dimensions and that C2 and C3 carry the weight. In three dimensions exactly 3 of 729 assignments pass C1 and they are one orbit; here a child can be turned on its own without losing C1. Whether any of the closed assignments passes C2 and C3 is the question now.
- **For the register (Hypothesis).** The freedom found is one three-cycle for each child with |v| = 1 or 3 and one Klein element for each child with |v| = 2, child by child. In three dimensions the same turn, applied to all children at once, permutes the three solutions and is the trit (S12). If the four-dimensional closed assignments pass C2 and C3, the four-dimensional register is not "a trit and an axis" (dead, S12) but a choice per child inside one supertile. This is a guess until C2 and C3 are known.

Run: `python3 t17_frames_c.py scan T` (95 minutes on two cores; it writes `work/witness_N4.txt`); `python3 t17_closed4.py --tests` (10 s), `python3 t17_closed4.py check` (15 minutes), `python3 t17_closed4.py map` (1 minute).

## S17: the whole certificate for the 36 classes: C1, C2 and C3 hold (`t17_c3.c`, `t17_cert4.py`, `t17_kamenetsky_check.py`, `results_cert4.json`)

S16 left conditions C2 and C3 of arXiv:2610.00916 unchecked and the paper's code unrun. Both are done here. The clone used is https://github.com/dimkadimon/Monotile-RN at commit b174f72; its `cert6.py` is the certificate (closure, tightness, enclosure analysis).

**C1 and C2 by the author's own functions (Exact).** `cert6.closure` and `cert6.tightness_H`, run unchanged on each of the 36 classes: every one is closed with Σ = 2P\*, with the same sizes as S16 (first class: 88, 220, 228), and every one is tight (first class: |F\*| = 1484 facet triples, 80 496 touching poses, |P_F\*| = 228 = |P\*|). 75 s a class.

**C3 needs C.** C3 runs over the complete enclosures of a tile. In three dimensions there are 33. In four the first class has 156 131, and `cert6.py`'s search for them did not finish in half an hour. `t17_c3.c` is a port of `cert6.py` (compat, enclosed, propagate, live, _dfs, enclosures_given, claim1), with two changes that do not alter a verdict:
- the enclosures are found by an exact-cover search that branches on the panel with the fewest candidates (the same set: two tiles that cover one panel overlap, so each enclosure is found once in any order);
- the liveness of an enclosure is tested only where the verdict depends on it. `cert6.py` asks first whether an enclosure is live and then checks (U) and (Pr) on the live ones. An enclosure that satisfies (U) and (Pr) as it stands passes whether it is live or dead, so `t17_c3` checks them first and runs a liveness search only to excuse a violation. With "strict" it follows `cert6.py`'s order.

**Which liveness (a trap we fell into).** `cert6.py` has two. By default an extension must also give every enclosed tile a compatible supertile ("propagation"); with `noprop` liveness is plain extendability under the rule. The repository's own command for the paper's Theorem A uses `noprop`. The default presupposes part of what is to be shown: a control in which the rule is the union of the closed sets of two different N = 3 solutions (so that patches of the second hierarchy are legal and have no supertile of the first) passes C3 with propagation, with 1855 of 2112 enclosures called dead, and fails it without: 847 failures of (U) and 112 of (Pr). Our first run of the 36 classes used propagation. Everything below is with plain extendability, which is now the default of `t17_c3` (`T17_C3_PROP=1` gives the other).

**The result (Exact, by `t17_c3`, plain extendability).** All 36 classes, 7 889 250 enclosures in all (111 196 to 426 531 a class):

| | enclosures |
|---|---|
| exactly one compatible supertile, all its children present (type A) | 36 (one a class) |
| exactly one compatible supertile; every enclosure of the central child brings the missing children (1 839 600 joint patches), or the central child has no enclosure at all | 7 726 320 |
| a violation of (U) or (Pr) as it stands, and the enclosure proved not extendable by an exhausted search | 162 894 |
| (U) fails on an enclosure not proved dead | **0** |
| (Pr) fails | **0** |
| searches cut off at the node limit (2 000 000) | **0** |

**The port against the original (Exact).**
- N = 3, the certified assignment, all 33 enclosures in `cert6.py`'s order and with `noprop`: 18 dead, 1 type A, 14 type B, 14 joint patches live, no failure; identical to `cert6.claim1`. The C2 numbers are identical too (135, 2388, 44).
- N = 4, first class, **every enclosure, with `cert6.py`'s own functions**:
  - all 4804 enclosures that violate (U) or (Pr) as they stand are dead by `cert6.HCert.live` with `use_prop=False`, none cut off (7 minutes);
  - all 151 327 others get the same line from `cert6.HCert.compat` and `cert6.HCert.enclosures_given` as from `t17_c3` (one type A; type B with the same number of joint patches, all complete);
  - 40 enclosures (the first 10 and 30 of the violating ones) through `cert6.claim1`'s whole loop and `t17_c3 strict`: identical lines.
- The list of enclosures is the one thing the original could not supply. `cert6.py`'s own search, stopped after 240 s, had found 9555 enclosures, all of them in `t17_c3`'s list of 156 131; a second exact-cover search, in Python, also finds 156 131.
- The C2 numbers of `t17_c3` for the first class are those of `cert6.py` (1484, 80 496, 228).

**So C1, C2 and C3 hold for all 36 classes, 72 assignments, and for the first class C3 is confirmed enclosure by enclosure with the author's functions.** By Proposition 7.1 and Problem 9.1 of arXiv:2610.00916, as we read them, each is then a frame marking of the four-dimensional chair C_4 = [0,2]⁴ \ (1,2]⁴ whose lattice-registered tilings are all uniquely hierarchical: a marked strongly aperiodic monotile of R⁴, of the same kind and under the same hypothesis (lattice registration) as the paper's three-dimensional Theorem A.

**What stands between this and a theorem.**
1. The list of enclosures and the order of the tests are ours. For the first class everything else was done with the author's functions; for the other 35 classes C3 rests on the port.
2. The theorem that turns C1 to C3 into aperiodicity is the paper's. We have read its statement, not checked its proof, and we rely on Problem 9.1 for the claim that it applies in four dimensions with the certificate as coded. Which liveness the proof needs is the author's to say; we used the stricter test (plain extendability), the one behind Theorem A.
3. Lattice registration is a hypothesis of the theorem in every dimension.
4. Nobody else has looked at this yet.

**Where this leaves the earlier sections.** S12's obstruction stands (no three-fold symmetry) and so do the families that fail. S16's caution, that C1 looked weak because so many nearby assignments pass it, is answered for the 36 classes: C2 and C3 hold as well.

**And beyond the 36 (Exact for the sample).** 60 coarsening-closed assignments drawn at random from the product of S16, none of them invariant under the transposition: all 60 pass C1, C2 and C3 (7 719 384 enclosures, no failure, no search cut off; `t17_cert4.py sample`). So the certified markings are not confined to the symmetric family; if the sample is typical there are millions of them in this neighbourhood. How they are related to each other (the same tilings with the marks renamed, or different ones) is not known.

Run: `python3 t17_cert4.py --tests` (25 s); `python3 t17_cert4.py classes` (25 minutes on two cores); with a clone of the author's repository, `python3 t17_kamenetsky_check.py CLONE n3`, `c1c2` (45 minutes), `c3 40` (6 minutes), `dead` (7 minutes), `pass 151327` (12 minutes). The control: `echo "012 021 210 120 102 012 201" | T17_C3_UNION="012 102 021 201 210 120 012" work/t17_c3 3 0 100000 20000 | tail -1` (3 minutes; add `T17_C3_PROP=1` to see it pass wrongly).

## S18: after S17: the enclosure list in the author's own order, three more classes enclosure by enclosure, the double-transposition family sampled (`t17_c3.c`, `t17_kamenetsky_check.py`, `t17_frames_c.py random`)

S17 left two things of ours under its result for the first class: the list of enclosures and the order of the tests. This section removes most of the first and widens the comparison.

- **Exact: the enclosure list does not depend on the order of the search.** `t17_c3` can now search in `cert6.py`'s own order (`T17_C3_ORDER_FIRST=1`: the first uncovered panel, no look-ahead). For the first class that is 78 040 470 nodes against 303 863, 5 s in C, and it finds the same 156 131 enclosures: the fingerprint of the set (a hash of each enclosure's sorted tiles, summed and xor-ed) is identical. For N = 3 both orders give the 33. `cert6.HCert.enclosures_given` itself, in Python, was stopped after 105 minutes of processor time without returning (`t17_kamenetsky_check.py CLONE list`); the 9555 enclosures it had found after four minutes in S17 are in the list.
- **Exact: three more classes, every enclosure, with the author's functions** (`t17_kamenetsky_check.py CLONE dead k` and `pass 100000000 k`, liveness without propagation):

  | class | enclosures | violating as they stand: dead by `HCert.live` | the others: same line from `HCert.compat` and `enclosures_given` |
  |---|---|---|---|
  | 0 (S17) | 156 131 | 4804 of 4804 | 151 327 of 151 327 |
  | 1 | 111 196 | none | 111 196 of 111 196 |
  | 5 | 266 306 | 8194 of 8194 | 258 112 of 258 112 |
  | 18 | 331 761 | 10 208 of 10 208 | 321 553 of 321 553 |

  No search was cut off. That is 865 394 enclosures of the 7.9 million, about 25 minutes a class. The other 32 classes can be done the same way (about 13 hours on two cores); nothing suggests they would differ.
- **Numeric: the double-transposition family, sampled.** 60 000 assignments drawn at random from the 47 775 744 invariant under (0 1)(2 3): all fail by an offset supertile (22 minutes). In the transposition family the closed ones are 72 in 1 327 104, so the same density would have given about three; the sample does not exclude closed members there.
- **Argument: every certified marking forces the same unmarked tilings.** The cells of the children do not depend on the frame assignment (the bare chair is symmetric under all permutations of the axes), so the level-n patch is the same set of bare chairs for every assignment. If a marking is certified, its tilings are exactly the hierarchical ones, so with the marks erased they are the tilings of the bare hierarchy of S1, whichever certified marking was used. The many certified assignments of S17 are then many matching rules for one family of tilings. Whether two of them are locally derivable from each other is not known: a tile's frame is a product of the frames of all its ancestors.

Run: `echo "$(python3 -c 'import t17_closed4 as K; print(K.classes()[0])')" | T17_C3_ORDER_FIRST=1 work/t17_c3 4 0 0`; `python3 t17_frames_c.py random D2 60000 1`.

## Next

1. An independent check of S17: the author's review (`KAMENETSKY.md` was sent to him on 26 December 2026), or C3 by a second program that shares no code with `t17_c3.c`. The other 32 classes enclosure by enclosure with the author's functions (S18) are 13 hours of computing.
2. The closed set: which of the roughly 2 x 10^7 coarsening-closed assignments of S16 pass C2 and C3 (a sample is in `results_cert4.json` when `t17_cert4.py sample` has been run)? Is there a canonical one? What is the automorphism bound and the pose statistics (the analogue of 2388 -> 44 -> 33 -> 15 -> 1)?
3. The double-transposition family (47 775 744 assignments), about a day on two cores with witnesses; it needs the enumeration streamed.
4. The engine: one staircase and one block run of 3 x 10^5 sweeps with the core tracked (S13); a measurement of the potential term on round slices that does not use k4c (S15).
5. H9, second half; H3′ (S8). And a new one: the four-dimensional marked chair as the tile of a four-dimensional register.

Details of the earlier items: `BEYOND_CHAIR44.md` Section 6.

## Reproduce

    python3 beyond_chair44.py      # exact checks of S1 to S6, about 20 s (S6's last check needs ../toymodel_v2 and ../../models)
    python3 t17_staircase.py       # S10, exact, about 15 s; writes results_staircase.json
    python3 t17_frames.py          # S12: checks and small families, about 40 s; writes results_frames.json
    python3 t17_frames.py family V4 0 1552   # S12: the Klein-group family, about 25 minutes of one core; then 'collect'
    python3 t17_moves.py run       # S7, k2s = 1: two engine runs, about 7 minutes (needs gcc and ../toymodel_v16)
    python3 t17_moves.py scan      # S7, k2s = 0.5 and 0: about 3 minutes
    python3 t17_moves.py table     # prints the tables, writes results_moves.json
    python3 t17_reject.py run      # S9: two engine runs, about 4 minutes; writes results_reject.json
    python3 t17_start.py run       # S11: three engine runs, about 11 minutes on two cores; writes results_start.json
    python3 t17_sectors.py --tests # S13: checks of the table code; 'run long', 'run short', 'table' as in S13
    python3 t17_frames_c.py --tests   # S14, S16: the C closure against the Python, all 729 N = 3 assignments, witnesses; 40 s (needs cc)
    python3 t17_closed4.py --tests    # S16: the 36 closed N = 4 classes again; 10 s
    python3 t17_cert4.py --tests      # S17: C1, C2, C3 in C for N = 3 and for the first N = 4 class; 25 s
    python3 t17_tm2round.py --tests   # S15: checks of the table code
    python3 figures_v17.py         # writes figures/*.png, about 40 s (needs matplotlib)

The engine runs and the family scan write to `work/`, which is not part of the repo; the `results_*.json` files hold the tables and what the figures draw.

## Sources added in S12

- D. Kamenetsky, *Towards Strongly Aperiodic Monotiles in Higher Dimensions*, arXiv:2610.00916 (2026); code github.com/dimkadimon/Monotile-RN (MIT).
