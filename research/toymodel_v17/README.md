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
- **Hypothesis (H3):** a register on 4-cubes carries the 3D director plus a local choice of the time axis. Test by transfer matrix on a small 4D torus; see the note.

No figure: the content is two counts and a group.

## S4: the chair is a concave corner of a cube staircase (`figures_v17.py`, `fig_corner`)

![A cube and a chair seen along the diagonal, and the three kinds of corner of a flat staircase](figures/chair_corner.png)

- **Negative, Exact:** the seven cubes of the engine's `[1,7]` step are not a chair. In a tesseract's boundary no vertex lies in more than four cubes; the chair's seven share one.
- **Exact:** on the flat staircase seen along (1,1,1), a surface vertex has 1, 4 or 7 of its 8 cubes solid. The 7 is the chair, the 1 is the cube that fills its notch. In 4D the numbers are 1, 5, 11, 15 of 16.
- **Exact (standard):** a cube and a chair differ by one flip of three lozenges (orange).
- **Argument:** one dimension up the flip is the engine's 4:4 move (`SNEW[4] = 6`). The moves 1:7, 2:6, 3:5 are the ones that leave flat staircases. **Hypothesis (H4):** the flat sector of the engine is a staircase gas.

## S5: the Spectre is drawn on two cube staircases (`spectre_report`)

![Part of a Spectre patch with every vertex marked by its kind of corner](figures/spectre_staircases.png)

The lift of `lift4d.py` is a red hexagonal lattice plus a green one. Each is a cube lattice seen along its diagonal. Lift every edge to a unit edge of the red or the green cube lattice.

- **Exact:** every tile outline closes in Z^3 x Z^3 (34 649 tiles), and the two heights of every vertex stay in {−1, 0, 1}. Every edge joins height 0 to ±1 in its own colour.
- **Exact:** of 214 662 vertices exactly half are saddles of both staircases (dots). The others are a convex or a concave corner of exactly one (filled triangles: red lattice; open: green). No vertex is a corner of both. Every tile has seven saddles and seven corners.
- **Exact:** a tile's corners, counted as convex minus concave for (red, green), take four values (the four tints). A turn of the tile by 30 degrees turns the pair by 90 degrees; the patch is neutral up to one tile.
- **Argument (Negative):** no local rule relates a chair tiling to a Spectre tiling. The inflation factors 2 and λ have no common power, and the spectra are of different kinds.
- **Hypothesis (H5):** the Spectre's bit (the six points of `SPECTRE_HAT_FLOW.md`) swaps convex and concave in one colour: it opens or fills a notch. This is the cheapest test in the folder.

The first three bullets are probably the Hat family's kite grid in another language; this was not checked against the literature.

## Next

In order of cost: H5 (minutes); move types inside the lump, for H4 (one run of the instrumented v16 engine); the A_4 law on a small 4D torus, for H3 (a day). Details and kill conditions: `BEYOND_CHAIR44.md` Section 6.

## Reproduce

    python3 beyond_chair44.py      # all checks, about 15 s
    python3 figures_v17.py         # writes figures/*.png, about 30 s (needs matplotlib)
