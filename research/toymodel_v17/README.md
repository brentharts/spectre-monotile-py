# toymodel_v17: beyond Chair44 (the tesseract above it, the Spectre beside it)

Notes and ideas: `BEYOND_CHAIR44.md`. Labels: **Exact**, **Argument**, **Negative**, **Definition**, **Hypothesis**. Needs `chair44_core.py` and `lift4d.py` from the repo root (found by path). Everything here is about the bare seven-cube chair and its hierarchy; the decoration that makes Chair44 an einstein is not used. Nothing here is a result about gravity.

This folder starts where `../toymodel_v16` asked for new ideas. It does not change the engine. It asks two questions: what does Chair44 look like from four dimensions, and what does it share with the 2D Spectre.

## S1: the chair substitution exists in every dimension (`beyond_chair44.py`, `patch`)

![The chair substitution in two dimensions, levels 1 to 3](figures/rule_2d.png)

**Definition.** The d-chair is the block {0,1}^d minus one corner cell. The doubled chair is 2^d − 1 blocks; one chair goes in the middle with a cell in each block, and each block is then a chair with its notch to the middle: 2^d children.

- **Exact:** for d = 3 the rule gives the same cell sets as `chair44_core.sigma_depth` at depths 1, 2, 3.
- **Exact:** for d = 2, 3, 4 the patch tiles the scaled chair and the notch vectors sum to 2^n (1, …, 1). The 4D chair is 15 tesseracts with 16 children.
- **Exact:** every chair centre has one 2-adic valuation in all its coordinates (d = 3 and 4).

The figure shows d = 2, where the rule is Golomb's tromino dissection. The orange part is the copy of the previous level that sits in the middle.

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

- **Hypothesis (H5′):** in a tiling the bump-dent pairing of `SPECTRE_HAT_FLOW.md` (two tiles that share their straight vertex open as a bump and a dent) is the statement that the shared saddle is filled from one side: one tile sees the cube, its partner the chair. *Test:* for the 88 of 406 seams of the level-2 patch that break when all tiles open alike, check that the two tiles at the seam run through the saddle in opposite senses (concave to convex against convex to concave). *Kill:* same sense at a broken seam.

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

**What this changes.** The 3+1 track has been asking why the blob does not scale like a four-sphere. A history that never flips, and only nests cubes in cubes, has no way to make a slice that is three-dimensional. The question for the engine is then one step earlier than the potential term: **why are the moves of type 2 to 6 not there, and what brings them in?**

- **Hypothesis (H4′):** a fugacity for the other move types, or a term that rewards vertices of degree 4 in a slice (where a 4:4 move can act), moves the slices from stacked towards three-dimensional. *First step, no new physics:* count proposals and rejections by type and by reason in `causal.c`. If the other types are rejected by the manifold checks, the lever is the move set; if by the action, the lever is a coupling. *Kill:* slice dimensions (v16 S36) do not rise when the share of 4:4 moves does.

## S8: what a register on 4-cubes can and cannot do (H3, by symmetry)

No computation; this sharpens H3 before a day is spent on it.

- **Argument (Negative):** the trit that survives in 4D as A_4 / V_4 is a pairing of the four axes into two planes. Every axis is in exactly one pair, so no law on a face can ask whether the pairing is "perpendicular" to that face. A law in the pairing alone is an isotropic three-state Potts model. By symmetry it cannot tell time from space.
- **Argument:** the factor that can is the choice of one axis in four. In a foliated history it is frozen to the time axis, and what remains on each cube is v16's director, an axis of space. Extend v16's law literally ("a face costs when the two directors are equal and perpendicular to it") to the timelike faces between a cube and its copy in the next slice: the director is always perpendicular to time, so **the cost is paid whenever a cube keeps its director from one slice to the next.**
- **Hypothesis (H3′):** in a thin history, where most cubes of a slice continue unchanged into the next, this is a term in the action proportional to the number of continued cubes with unchanged director. Summing over directors gives each continued cube a factor (2 + exp(−β)) / 3 per step relative to free directors, and nothing for cubes created or destroyed by a move. That is a coupling between consecutive slices that the register supplies by itself, and it has the sign of a cost for standing still. *Test:* add it to the two-slice transfer matrix of v16 S34 (`t16_tm2.py`) as a shift of the cost per continued cube and see what it does to the kinetic and potential terms there. *Kill:* it only renormalises k4 and δ.

## Next

1. Count proposals and rejections by move type and by reason in `causal.c` (S7). This decides whether H4′ is about the move set or about a coupling.
2. H5′ on the 88 broken seams (S6); minutes.
3. H3′ in the two-slice transfer matrix (S8); it reuses `t16_tm2.py`.

Details of the earlier items: `BEYOND_CHAIR44.md` Section 6.

## Reproduce

    python3 beyond_chair44.py      # all exact checks, about 20 s
    python3 t17_moves.py run       # S7, k2s = 1: two engine runs, about 7 minutes (needs gcc and ../toymodel_v16)
    python3 t17_moves.py scan      # S7, k2s = 0.5 and 0: about 3 minutes
    python3 t17_moves.py table     # prints the tables, writes results_moves.json
    python3 figures_v17.py         # writes figures/*.png, about 40 s (needs matplotlib)

The engine runs write to `work/`, which is not part of the repo; `results_moves.json` holds the tables and the profiles drawn.
