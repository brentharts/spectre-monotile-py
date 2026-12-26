# Beyond Chair44: the tesseract above it and the Spectre beside it (suggestions, not results)

Started 2026-12-25. Short version with figures: `README.md` in this folder. A place to collect ideas that leave the 3D tile: what Chair44 looks like from four dimensions, and what it shares with the 2D Spectre. Labels as in the rest of the repo: **Exact** (checked by `beyond_chair44.py`, integer arithmetic), **Argument**, **Negative**, **Definition**, **Hypothesis**. Everything marked Hypothesis is a suggestion to test, with a way to kill it.

Throughout, "chair" means the bare seven-cube shape (`chair44_core.CHAIR_CELLS`). Chair44 is that shape plus Tsiokos' decoration, and it is the decoration that makes it an einstein. The bare shape tiles space periodically. So every statement below is about the hierarchy and the lattice, not about aperiodicity.

## 0. What was checked, in one table

| # | statement | label |
|---|---|---|
| 1 | The Chair44 substitution is the d = 3 case of one rule that exists in every dimension; the rule reproduces `chair44_core` cell for cell at depths 1, 2, 3 | Exact |
| 2 | A 4D chair (15 tesseracts) has 16 children; its hierarchy tiles; the notch vectors sum to 2^n (1,1,1,1) | Exact (levels 1 to 3) |
| 3 | A 3D layer of the 4D hierarchy is a tiling by chairs **and 2x2x2 cubes**; no layer is free of cubes | Exact (level 3) |
| 4 | The 4^d block minus its 2^d corner cells is tiled by bare chairs in 3, 1, 1 ways for d = 2, 3, 4 | Exact |
| 5 | The seven cubes of the engine's 1:7 move and the seven cubes of the chair are different complexes | Negative, Exact |
| 6 | Every Spectre edge lifts to a unit edge of one of two cube lattices, every tile outline closes there, and the lifted tiling stays inside three layers of each | Exact (34 649 tiles) |
| 7 | Half of all Spectre vertices are "saddles" of both cube lattices; the others are a convex or a concave corner of exactly one | Exact (214 662 vertices) |
| 8 | No local rule turns a chair tiling into a Spectre tiling or back | Argument |

## 1. Chair44 is one rung of a ladder

**Definition.** The *d-chair* is the block {0,1}^d minus one corner cell: 2^d − 1 cells. d = 2 is the L-tromino, d = 3 the chair, d = 4 a tile of 15 tesseracts.

**The rule (Golomb's, for the tromino).** The d-chair scaled by 2 is 2^d − 1 blocks of side 2. Put one chair in the middle, with one cell in each block and its notch towards the missing block. Each block now lacks one cell, so each is a chair, with its notch pointing to the middle. That is 1 + (2^d − 1) = 2^d children.

- **Exact:** for d = 3 this rule gives the same sets of cells as `chair44_core.sigma_depth` at depths 1, 2 and 3. So Tsiokos' eight child poses are this rule, as cell sets. (The decoration, and so the turning of each child about its own three-fold axis, is extra data the rule does not see.)
- **Exact:** for d = 2, 3, 4 the level-n patch is a tiling of the scaled chair, and the notch vectors sum to 2^n (1, …, 1). The reason is one line: the middle child contributes (1, …, 1), and the corner children contribute minus the sum of all sign vectors but one, which is again (1, …, 1).
- **Exact:** every chair centre has the same 2-adic valuation in all of its coordinates (d = 3 level 4, d = 4 level 3). This is `chair44_diffraction`'s recursion read coordinate by coordinate, and it holds in 4D for the same reason.
- **Argument:** the closed form for the Bragg amplitudes in `chair44_diffraction.py` should carry over with 8 replaced by 2^d and 7 by 2^d − 1. Not checked.

So nothing about the *hierarchy* of Chair44 is special to three dimensions. What is special, and open in 4D, is the decoration.

- **Hypothesis H1 (a 4D einstein of chair type).** There is a decoration of the 4D chair whose matching rules force the 16-child hierarchy. Goodman-Strauss's theorem says matching rules exist for substitution tilings of this kind, with several decorated tiles; whether one tile is enough is exactly the question Tsiokos answered for d = 3. This is a question for him, not something this repo can settle by search: the bare 4D chair already has 16 x 81 placements in a 4^4 block.

## 2. Slicing the 4D hierarchy: chairs, cubes and a direction of time

A d-chair has two layers along any axis: one is a (d−1)-chair, the other a full (d−1)-block. So:

- **Exact:** a layer x4 = const of the 4D hierarchy is a tiling of 3-space by chairs and 2x2x2 cubes, as `chair44_slice` found 2x2 squares and L-trominoes in the layers of Chair44. Level 3, (chairs, cubes) per layer:

  | layer | 0 | 1, 2 | 3, 4 | 5, 6 | 7 | 8 | 9, 10 | 11, 12 | 13, 14 | 15 |
  |---|---|---|---|---|---|---|---|---|---|---|
  | chairs | 0 | 512 | 64 | 512 | 8 | 8 | 448 | 56 | 448 | 0 |
  | cubes | 512 | 64 | 456 | 64 | 505 | 441 | 56 | 399 | 56 | 448 |

- **Negative, Exact:** no layer is the 3D chair hierarchy. The best layers have 8 chairs to 1 cube (in 3D: 4 L-trominoes to 1 square). So Chair44 is **not** a slice of its 4D relative. It is the *other* thing: the notch side of each single tile.

**A reading (Definition).** Call x4 time. Each 4D chair spans two time layers and is a chair in one, a full cube in the other. If its notch points forward, the event is "a cube loses a corner"; backward, "a notch is filled". The 4D hierarchy is then a fixed history in which every tile is one such event.

- **Exact:** forward events minus backward events = 2^n, out of 16^n tiles (2052 against 2044 at level 3). The history has an arrow, and the arrow's weight per tile vanishes as 8^−n.

- **Hypothesis H2 (a flat reference history).** The 4D hierarchy, coarse-grained to the cube lattice of side 4 (Section 3), is an exactly known flat history with every local count available in closed form. It could serve the 3+1 track as a control with no free parameter: what do the engine's observables (profile, `slice_action`, the hinge histogram of 4B) read on a history that is flat by construction? *Kill:* if the coarse-grained object is not a history the engine can represent (Section 3 says what would have to be true).

## 3. The register one dimension up

`toymodel_v16` S6 found that the eight chairs that change together fill a 4x4x4 block minus its eight corner cells, in three ways that share the same cell sets and differ in how each chair is turned.

- **Exact:** bare chairs tile that block in exactly **1** way. So all three states of the trit live in the decoration, which agrees with S5 ("the same 8 chairs … they differ only in how each chair is turned about its own three-fold axis").
- **Exact:** the 4D analogue, the 4^4 block minus its 16 corner cells (240 cells, 16 four-dimensional chairs), is also tiled in exactly **1** way. In 2D the 4x4 square minus its corners has 3 tromino tilings, so d = 2 is the odd one out: there the cells themselves can move.
- (240 is also the number of roots of E8. `TILE_E8_BRIDGE.md` shows how to treat such a count: as a coincidence until a structure matches. None is claimed here.)

With the cells fixed, the only freedom is the orientation of the decoration, and its size is group theory:

- **Exact:** the rotations of d-space that map a bare d-chair to itself are the even permutations of the axes: the group A_d, of order 1, 3, 12 for d = 2, 3, 4. An asymmetric decoration therefore sits on a bare chair in 1, 3 or 12 ways. The 3D trit is A_3 = Z_3.
- **Exact:** A_4 = V_4 ⋊ Z_3. The four cosets of A_3 in A_4 are labelled by where the fourth axis goes. So an element of A_4 is **a trit together with a choice of one of four axes**. The quotient A_4 / V_4 is again Z_3, and V_4 consists of the three ways to split four axes into two pairs.
- **Negative, Exact:** A_4 is not the Spectre's Z_12 (twelve orientations). A_4 has no element of order 6. The count agrees and the group does not.

- **Hypothesis H3 (the 4D register is a director plus a time axis).** If H1 holds and the sixteen chairs of a block turn together, the state on a 4-cube is an element of A_4 or a quotient of it. Restricted to a spatial layer it gives back the trit; the extra factor says which of the four axes that tile treats as its own "fourth". In a foliated history that factor is frozen to one value everywhere. Unfreezing it is a local, discrete version of relaxing the foliation.
  - *Cheap test that does not need H1.* Take S6's law ("a face costs 1 when the two directors are equal and perpendicular to it") and write its obvious A_4 version on a small 4D torus of 4-cubes. Sum the states by transfer matrix, as `t16_regge.py` R3 does. Ask one question: does the induced free energy distinguish layers along the frozen axis from layers across it? If it does not, the extra factor is decoration and H3 is dead. If it does, there is a term in the action that knows about time and was not put in by hand, which is what BOOK_INSIGHTS 4A to 4C were looking for from the outside.
  - Note the trivial case first: a free state per 4-cube only shifts k4 by ln 12 per move. Any effect has to come from the law on shared faces.

## 4. Where the tesseract really touches the chair

- **Negative, Exact:** the engine's stalk step is a `[1,7]` pair (SAMPLING_IDEAS Section 1): one cube of a tesseract's boundary is traded for the other seven. Those seven are not a chair. In the tesseract's boundary no vertex lies in more than four cubes; in the chair all seven cubes share a vertex.

The seven-of-eight does appear, in the right place, if one looks at vertices instead of boundaries.

- **Definition.** A *staircase* in Z^d is the surface of the solid made of all cells whose lower corner has coordinate sum below a threshold. It is the flat surface seen along (1, …, 1).
- **Exact:** around a surface vertex of the 3D staircase, 1, 4 or 7 of the 8 cubes are solid: a convex corner, a saddle, a concave corner. **The concave corner is the chair**, and the convex corner is the single cube that fills its notch. In 4D the numbers are 1, 5, 11, 15 of 16; the 15 is the 4D chair.
- **Exact (standard):** seen along (1,1,1), a 2x2x2 cube and a chair have the same hexagonal outline and the same lozenges outside the central hexagon; they differ by the turn of the three central lozenges. Filling or opening a notch is the elementary lozenge flip.
- **Argument:** one dimension up, adding a tesseract to a staircase trades the four cubes at one of its vertices for the four at the opposite vertex. That is the engine's 4:4 move: `SNEW[4] = 6` is the number of squares shared among four cubes at a vertex (a 4-set that contains two opposite cubes would give 5). So **the 4:4 move is the 3D flip of a staircase, and the moves 1:7, 2:6, 3:5 are exactly the ones that leave the staircases.**

- **Hypothesis H4 (the flat sector is a staircase gas).** Histories built from 4:4 moves alone are growth sequences of 3D staircases in Z^4 (solid partitions, rhombohedral tilings with rhombic-dodecahedron flips). This sector is flat, and its slices are three-dimensional by construction. Two uses:
  1. *Diagnostic, no engine change.* Histogram the move types inside the lump against the stalk. Section 1 of SAMPLING_IDEAS has it for the stalk (`[1,7]`). If the lump's interior is mostly 4:4, the lump is locally a staircase and its curvature sits in the few other moves. If it is not, S36's low slice dimension has a local cause that can be named.
  2. *Control.* Run the engine with only 4:4 moves from a staircase start. The answer is known in advance (flat, extent set by the box), so it tests the measurement code, in the same way H2 does from the tiling side.
  - *Kill:* if 4:4 moves are a negligible fraction everywhere, the staircase picture is not the engine's flat sector and this section is only geometry.

## 5. The Spectre beside the chair

`lift4d.py` lifts the Spectre to Z[ζ12] = Z^4. `TILE_E8_BRIDGE.md` notes that the right metric on that Z^4 is not the cubic one: it is a red hexagonal lattice plus a green one, A2 + A2. A hexagonal lattice is a cube lattice seen along (1,1,1). So the cubic lattice that belongs to the Spectre is not the tesseract's Z^4 but **two cube lattices, Z^3 x Z^3**, each seen along its diagonal and turned 30 degrees against the other.

- **Negative, Exact:** in the basis of `lift4d` four of the twelve edge directions (120, 150 degrees and their opposites) are not unit vectors of Z^4 but differences of two. The Spectre is not a path on tesseract edges in that basis.

Lift each edge instead to a unit edge of the red or the green cube lattice (0, 120, 240 degrees are +e1, +e2, +e3; the opposite directions are the negatives).

- **Exact:** every tile outline closes in Z^3 x Z^3 (all 34 649 tiles of the level-5 patch; no winding along either diagonal). So the whole tiling lifts to one surface in Z^6, and every vertex gets two integer heights (H_red, H_green), the coordinate sums.
- **Exact:** the heights never leave {−1, 0, 1}. Every red edge joins red height 0 to red height ±1, and the same for green. So the red edges are edges of one rhombille tiling, the shadow of a flat staircase of red cubes, and the green edges of another. **The Spectre is drawn on two flat cube staircases.**
- **Exact:** the vertices split as

  | (H_red, H_green) | (0, 0) | (±1, 0) | (0, ±1) |
  |---|---|---|---|
  | vertices of 214 662 | 107 331 | 29 269 each | 24 397 and 24 396 |

  Exactly half are saddles of both staircases. No vertex is a corner of both. Each tile has seven saddles and seven corners.
- **Exact:** with Section 4's dictionary (height +1 convex, −1 concave, so "single cube" and "chair"), a tile's corners come in four patterns, (convex − concave) for (red, green) = (−2, +1), (+2, −1), (+1, +2), (−1, −2), with 15 372, 15 372, 1953 and 1952 tiles. A turn of the tile by 30 degrees turns this pair by 90 degrees. So the pair is the tile's orientation mod 4, and the whole patch is neutral up to one tile.

How much of this is new: probably little of the first three bullets. The Hat family comes from the kite grid, whose vertices are of three kinds, and the three heights are likely those kinds seen twice. I have not checked this against Baake, Gähler, Mazáč and Sadun. What the staircase language adds is a common vocabulary with the chair: **a concave corner of a cube staircase is a chair, and the Spectre's vertices are saddles, chairs and single cubes of two staircases.**

- **Hypothesis H5 (the Spectre's bit is a notch).** The moves this repo and `qwla` already study on the Spectre side (the six points the bit moves in `SPECTRE_HAT_FLOW.md`, the flips of `SPECTRE_PHASON_FLIPS.md`) act on the corner vertices and exchange convex with concave in one colour. In the chair's language that is filling or opening a notch. *Test, minutes:* tabulate (H_red, H_green) at the six points before and after. *Kill:* the moved points are saddles, or the heights do not change.
- **Hypothesis H6 (Hat = one staircase).** At the Hat end of the family the projection has a kernel of rank 2 and one hexagonal lattice remains (`TILE_E8_BRIDGE.md` Section 5). In this language one of the two cube lattices is switched off. The Spectre-to-Hat flow would then be a rotation in Z^3 x Z^3 that tilts the view until one staircase is seen edge on. This is a restatement to check, not a new claim.

### What cannot be true

- **Argument (Negative):** there is no local rule in either direction between a chair tiling (or any of its planar layers) and a Spectre tiling. The chair's inflation factor is 2 and the Spectre's λ satisfies λ² = 4 + √15, a unit; 2 is not a unit, so no power of one is a power of the other. The spectra say the same: the chair's Bragg peaks sit at dyadic rationals, a module that is not finitely generated, while the Spectre's sit on a lattice of rank 4 (Baake, Gähler, Mazáč, Sadun: pure point spectrum, a 4:2 cut-and-project scheme).
- So any link between the two is weaker than "the same tiling in disguise". The candidates are the two found above: the same *local* vocabulary (corners of cube staircases), and the same *kind* of global description.

- **Hypothesis H7 (one scheme, two internal spaces).** Limit-periodic sets like the 2D chair tiling are cut-and-project sets with a 2-adic internal space (Baake, Moody, Schlottmann 1998). By the equal-valuation fact of Section 1 the Chair44 centres should be one with internal space Z_2^3. The Spectre has internal space R^2. A scheme with internal space R^2 x Z_2^k would contain both as shadows. I do not know a tiling of that kind and have no test for it yet; it is the most speculative item here.

## 5b. Status after the first tests (2026-12-25, README S6 to S8)

- **H5: false as stated, replaced.** The bit changes no height. What holds (Exact): each tile has one straight vertex; it is a saddle of both staircases; the outline runs through it from a concave corner to a convex one; the six lattice points around it alternate, and they are the six points of the flow at k = √3 a/2. New form H5′ in README S6.
- **H4: dead.** In the v16 engine at the working point 99.6% of moves are of type 1 or 7, and 14 of 22 908 are 4:4 (Numeric). The histories nest cubes in cubes; they do not flip staircases. This holds at k2s = 0 as well, so the move term of the action is not the cause. New question H4′ in README S7: why the other moves are absent.
- **H3: narrowed by symmetry.** The trit part of A_4 cannot tell time from space. The axis part, frozen by the foliation, turns v16's own law into a cost for a cube that keeps its director from one slice to the next (H3′, README S8).
- **H5′: true and empty** (README S6). Partners of a flat pair run through the shared saddle in opposite senses, as they must; the lattice does not pick the bump.
- **H4′: answered** (README S9). Types 2 to 4 are refused about nine times in ten by the regularity rule of v16 S13, after a type-1 move; the action accepts nearly everything that reaches it. Staircase three-spheres are regular and allow every move (README S10, Exact). New form H4″: start the engine there.
- **H4″: half dead, and a new finding** (README S11). Started from staircase slices the engine still makes no flips. But its slices stay on the round-sphere line for 10 000 sweeps, while the slices of the engine's own start are 14 to 17% longer at the same size. The engine has sectors that do not mix on this time scale. New hypothesis H8: v16's blob was measured in the stacked sector.
- **H1 is Kamenetsky's Problem 9.1** (arXiv:2610.00916; README S12). His frame-assignment formalism is the right statement of it; his N = 3 and canonical N = 4 numbers are reproduced here independently. New here: no homochiral 4D assignment has a three-fold symmetry, so the trit's rotation cannot survive in 4D and H3's "trit and axis" reading loses its support; the last symmetric family with more than one non-trivial symmetry (the normal Klein group, 9216 assignments) fails like the others.
- **H8: half killed** (README S13). With three seeds the staircase memory at 10 000 sweeps is real (1.013 to 1.017 of the round-sphere distance against 1.09 to 1.18), but at 80 000 sweeps the staircase run is at 1.056 and its moves are 99.5% of types 1 and 7. Slow relaxation, not two sectors.
- **The Klein-group family: the reason corrected, the result kept** (README S14). New poses at the first step are not a failure. With the whole closure in C, all 9216 assignments fail by an offset supertile at the third step; so do all of D_4 and of the Klein group that is not normal, and 200 sampled classes each of Z_4 and of the transposition family.
- **H9: first half true** (README S14). Tsiokos' child poses in `chair44_core.py` are one of the three closed N = 3 assignments.
- **Problem 9.1, first half: a candidate answer** (README S16). The transposition family run in full: 663 900 classes fail, 36 classes (72 assignments) are coarsening-closed, confirmed by the Python closure and by exhaustion over all supertile poses. Conditions C2 and C3 of the paper are not checked, and the paper's code was not run. Around them about 2 x 10^7 assignments close, so C1 is probably the weak condition in four dimensions.
- **Problem 9.1, in full: a certificate by our port** (README S17). The author's own code confirms C1 and gives C2 (tightness) for all 36 classes. C3, over 7.9 million enclosures, holds by a C port of the author's `cert6.py`, with liveness as plain extendability (the author's `noprop`); for the first class every enclosure was checked again with the author's own functions. This is a marked aperiodic monotile of R⁴ if the list of enclosures and the paper's theorem are right; it needs an independent check.
- **H8, weaker form: not testable through k4c** (README S15). Round slices keep their distances for 10^4 sweeps but their volume balance is already relaxing; c = +0.7 +- 1.2.
- H2, H6, H7: untouched.

## 6. Suggested order (as first written; the current list is in README, Next)

1. Keep `beyond_chair44.py` among the repo's tests (15 s). It fixes items 1 to 7 of the table.
2. H5: heights at the six points the bit moves. Minutes, and it decides whether Section 5 says anything about the flow.
3. H4, diagnostic part: move types inside the lump. One run of the instrumented engine that already produced the `[1,7]` finding.
4. H3, the A_4 law on a small 4D torus by transfer matrix. A day. This is the only item that could give the action a term of its own.
5. H2 and H4 controls, if the 3+1 track needs a history whose answer is known.
6. H1 and H7 are questions to ask (Tsiokos; the aperiodic-order literature), not to compute.

Not proposed: reading anything into 240 or into 12 = |A_4| = |Z_12|; looking for the chair inside the tesseract's boundary (Section 4 closes that); a 3D slice of a 4D tiling as a route to Chair44 (Section 2 closes that).

## Reproduce

    cd research/toymodel_v17
    python3 beyond_chair44.py      # the checks, 15 s
    python3 figures_v17.py         # the figures of README.md

## Sources

- D. Kamenetsky, *Towards Strongly Aperiodic Monotiles in Higher Dimensions*, arXiv:2610.00916 (the N-dimensional chair, frame assignments, the open 4D problem). Read after Sections 1 to 6 were written; Section 1's rule is his Section 5.
- I. Tsiokos, Chair44: arXiv:2609.19214, arXiv:2609.23783, and `chair44_core.py` for the child poses.
- S. W. Golomb, the tromino dissection of the deficient board (the rule of Section 1 for d = 2).
- C. Goodman-Strauss, *Matching rules and substitution tilings*, Ann. Math. 147 (1998).
- M. Baake, R. V. Moody, M. Schlottmann, *Limit-(quasi)periodic point sets as quasicrystals with p-adic internal spaces*, J. Phys. A 31 (1998). Cited from memory for the 2D chair; the 3D statement in H7 is not in it.
- M. Baake, F. Gähler, J. Mazáč, L. Sadun, *On the long-range order of the Spectre tilings*, arXiv:2411.15503.
- This repo (paths from the root): `lift4d.py`, `chair44_slice.py`, `chair44_diffraction.py`, `TILE_E8_BRIDGE.md`, `research/toymodel_v16/README.md` S5, S6, `research/toymodel_v16/SAMPLING_IDEAS.md` Section 1.
