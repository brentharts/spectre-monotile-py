# toymodel_v17: beyond Chair44 (the tesseract above it, the Spectre beside it)

Notes and ideas: `BEYOND_CHAIR44.md`. Labels: **Exact**, **Argument**, **Negative**, **Definition**, **Hypothesis**. Needs `chair44_core.py` and `lift4d.py` from the repo root (found by path). Everything here is about the bare seven-cube chair and its hierarchy; the decoration that makes Chair44 an einstein is not used. Nothing here is a result about gravity.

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
  | **Z_2 x Z_2 normal (Klein group)** | 9216 | **fails (here)** |
  | Z_2, a transposition (the symmetry type of the 3D solution) | 1 327 104 | open |
  | Z_2, a double transposition | 47 775 744 | open |
  | trivial | 12¹⁵ | open |

- **Numeric (exhaustive over the family):** all 9216 assignments invariant under the normal Klein group fail at the first step of the closure: each has new admissible supertile poses. The smallest number of admissible supertile poses is 158 (12 assignments), then 234 (72) and 286 (540); the other 8592 exceed the cap of 300 that the paper uses for N = 3. The family was run up to relabelling of the axes (1552 classes). 158 is the paper's minimum for its families too.
- So every symmetric family whose group has more than two elements is now closed off. What remains has at most one non-trivial symmetry. For the transposition family, at about one second per assignment in this pure Python, the scan is two weeks of one core; it splits trivially over cores, and the reduction by relabelling used here applies again.

## Next

1. Longer runs of the three starts of S11, several seeds, with the spectral dimension on: do the sectors merge? Mostly CPU time: `python3 t17_start.py run` with a larger `meas`.
2. H8: the two-slice transfer matrix from a round start (S11).
3. H9: v16's three fillings as frames of the paper's kind (S12); minutes to an hour.
4. The transposition-invariant family in 4D (S12), if a machine is free for it. A compiled version of `sigma` would bring it within reach of a day.
5. H3′ in the two-slice transfer matrix (S8).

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
    python3 figures_v17.py         # writes figures/*.png, about 40 s (needs matplotlib)

The engine runs and the family scan write to `work/`, which is not part of the repo; the `results_*.json` files hold the tables and what the figures draw.

## Sources added in S12

- D. Kamenetsky, *Towards Strongly Aperiodic Monotiles in Higher Dimensions*, arXiv:2610.00916 (2026); code github.com/dimkadimon/Monotile-RN (MIT).
