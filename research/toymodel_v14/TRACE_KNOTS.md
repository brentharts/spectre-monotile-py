# toymodel_v14: the knots of the trace (S8 and S16)

Status: computed. Scripts `t14_knot.py` (S8) and `t14_census.py` (S16, 5 checks), figures `t14_knot_figures.py`, results `results_knot.json` and `results_census.json`. Both need the `snappy` package and the `spectre` repository (`SPECTRE_DIR`). Labels as in `PLAN.md`: **Exact**, **Numeric**, **Counted**, **Definition**, **Hypothesis**, **Negative**. Nothing here is a derivation of gravity or of an arrow of time.

**Later (section 7a).** Level 5 is done, other orders of the children were tried, and consecutive levels were compared: the knot of the trace is the least knotted of 45 orders, and its summands recur as mirror images and never as reverses.

**What changed since S8.** S8 reported that the knot of the trace is the same as its reverse, at levels 2 and 3, and could not split level 4. That holds at levels 2 and 3 and fails at level 4: there the knot has prime summands with no symmetry at all, and it differs from its reverse. Section 5 says what that is worth and what it is not.

## 1. The curve

* The **trace** is the order in which the substitution emits the tiles of the level-`k` Spectre patch (S5). The curve joins the placement points of the tiles in that order (71, 559, 4401 points at levels 2, 3, 4; edge 10).
* It is **closed** by a straight segment from the last point to the first. A **Definition**; section 5 says which results do not use it.
* A planar closed curve becomes a knot once each crossing is told which strand is on top. Two ways are used:
  * the **height rule** of `spectre_tiles_blender.py`: the height goes up by 0.1 when the rotation of the tile changes by more than 90 degrees from the previous tile and down by 0.1 otherwise, plus 0.001 times the rotation;
  * the **alternating lift**: going round the curve, the crossings are passed over, under, over, under. Every closed planar curve allows this, and there are only two ways, mirror images of each other. Here the first passage goes over.

## 2. The height rule gives the unknot

**Exact per level (levels 1 to 4; 0, 16, 160, 1407 crossings).** Every diagram simplifies to no crossings, whichever end the rule is started from. The height is close to a descending ramp: at level 3 it goes up 221 times and down 337 times and ends 12 below its start, so most of the curve lies over what came before it.

Does a rule of this kind tie a knot at all? (`t14_census.py`, the same closed curve, levels 2 to 4; **Counted**.)

| rule | level 2 | level 3 | level 4 |
|---|---|---|---|
| Blender rule, threshold 15, 45, 75, 90, 105, 135 degrees | unknot | unknot | unknot |
| Blender rule, threshold 165 | unknot | knotted (9 crossings left) | unknot |
| Blender rule without the term in the rotation | unknot | unknot | unknot |
| height = rotation of the tile | unknot | unknot | knotted (55 crossings left) |
| height = cosine of the rotation | unknot | unknot | knotted (64 crossings left) |

So "almost knotted" is accurate for the rule as written, and a height that does not drift (the last two rows) does knot at level 4. The thresholds 75, 90 and 105 give the same heights: no change of rotation between consecutive tiles falls between them.

![diagram](fig_knot_diagram.png)

*The closed trace at level 2 as a knot diagram. (a) Crossings from the height rule: the unknot. (b) Crossings alternately over and under: four trefoils (circled), and four crossings that untwist.*

## 3. The alternating lift is a sum of prime knots

**Method.** Going once round the curve, write down the crossing met at each passage. A stretch of that sequence in which every crossing that occurs, occurs twice, is a part of the curve that crosses only itself: a summand. Taking out the smallest such stretches until none is left gives the prime summands; for a reduced alternating diagram every summand shows up in this way (Menasco's theorem, quoted from memory, to be checked). This is checked against spherogram's own splitting at levels 2 and 3, where both run. Each summand is then identified with SnapPy.

**Exact per level (Counted; identification by SnapPy).**

| prime summand | crossings | level 2 | level 3 | level 4 | same as its reverse | same as its mirror image |
|---|---|---|---|---|---|---|
| trefoil 3_1 | 3 | 4 | 30 | 222 | yes | no |
| 5_1 | 5 | | 1 | 2 | yes | no |
| 5_2 | 5 | | | 1 | yes | no |
| 6_2 | 6 | | | 2 | yes | no |
| 8_15 | 8 | | 2 | 6 | yes | no |
| 9_18 | 9 | | 2 | 8 | yes | no |
| K11a244 | 11 | | | 1 | **no** (2 symmetries) | no |
| volume 30.0066 | 16 | | | 2 | **no** (no symmetry) | no |
| volume 44.4362 | 26 | | | 1 | **no** (no symmetry) | no |
| volume 146.5501 | 72 | | | 2 | **no** (no symmetry) | no |
| volume 204.7710 | 95 | | | 1 | **no** (no symmetry) | no |
| volume 214.0696 | 96 | | | 1 | **no** (no symmetry) | no |
| all prime summands | | 4 | 35 | 249 | | |
| crossings (of which untwist) | | 16 (4) | 160 (31) | 1407 (190) | | |

The knots beyond the tables are named by their crossing number and hyperbolic volume. The number of summands grows by 8.8 and 7.1 per level; the number of tiles grows by 7.87.

![census](fig_knot_census.png)

*(a) The crossings of the level-3 trace by the summand they belong to. (b) The count of each prime summand by level.*

## 4. Hands

No summand is the same as its mirror image, and the two hands are unequal (**Counted**; the sign is that of the crossings of the summand, with the first passage over):

| level | trefoils, positive | trefoils, negative | others |
|---|---|---|---|
| 2 | 4 | 0 | |
| 3 | 4 | 26 | 5_1 positive; 8_15, 9_18 negative |
| 4 | 161 | 61 | 5_1, 6_2, 8_15, 9_18 positive; 5_2 negative |

The majority changes side at each level, as the sense of the trace round the supertiles does (S5): the substitution reflects at every step. Which side is called positive is the convention of section 1; that the sides are unequal, and alternate, is not.

## 5. The reverse

**Levels 2 and 3 (Exact per level).** Every summand is the same as its reverse (torus knots; 8_15 and 9_18 have 4 symmetries each), so the knot is.

**Level 4 (Numeric: SnapPy's symmetry groups).** Six kinds of summand, 8 summands in all, differ from their reverse. Five kinds have a complement with no symmetry at all, so they differ from their reverse, from their mirror image and from the reverse of their mirror image. Where a kind occurs twice (16 and 72 crossings) the two copies are the same oriented knot, not each other's reverse. Prime decomposition of oriented knots is unique, so a sum is the same as its reverse only if every summand that differs from its reverse occurs as often as its reverse does. Here none does: **the knot of the level-4 trace differs from its reverse.**

How this was checked:

* the reading of SnapPy's output is tested on 8_17 (differs from its reverse, equals its mirror image), 9_32 (no symmetry: the four versions are told apart), 5_2 and the figure-eight knot (`t14_census.py`, `t14_knot.py`);
* the symmetry group of each large summand was computed from three different triangulations, with the same answer, and SnapPy reports the group as complete;
* the 11-, 16-, 72- and 96-crossing summands do not touch the closing segment, so they belong to the open trace. The 26- and 95-crossing ones do touch it.

![reverse](fig_knot_reverse.png)

*(a) Level 4: the crossings of the summands that differ from their reverse. They lie along the long steps of the trace, where it jumps from one supertile to the next. (b) One of the 16-crossing summands.*

**What it is worth.**

* It is the first quantity in v14 that is a topological invariant and is different for the two directions of the record. S5 found a directed step language, S6 a loss on composing, S7 an exact reversal, and S8 (levels 2, 3) no difference.
* It is expected, not surprising, for a complicated curve: a large knot taken at random has no symmetry. The surprise is the other way round, that levels 2 and 3 have only symmetric summands. So "differs from its reverse" at level 4 says that the trace has become complicated enough, not that it carries a designed arrow.
* It tells the two directions apart and does not name one. No invariant used here assigns a sign to "forward"; the knot and its reverse are simply different knots.
* It depends on the alternating lift (a **Definition**, canonical up to mirror image) and, for two of the summands, on the closing segment. It does not depend on the height rule, which gives the unknot.
* Since settled (section 7a): it holds at level 5; and it holds for every other order of the children tried, already at level 3, so it is not special to the trace. What is special is that the trace is the least knotted.

## 6. Where this leaves the arrow

The record is directed (S5). Coarse-graining a finite region forgets, and substituting does not (S6). A circuit that follows the record is undone exactly by following it backward (S7). The knot of the record is the same as its reverse at levels 2 and 3, and from level 4 it is not (S16). So there is now a second place, besides the step language, where the direction of the record can be read, and it is a topological one. It is still the arrow of a record that grows: nothing here evolves in time, and the dynamics tried so far (S3, S7) are reversible.

## 7. How to continue

Each stage is a **Hypothesis** with a test that can fail. Ordered by cost; K1 and K2 decide whether the level-4 result is structure or only complexity.

| stage | content | measure | progress means | stop if |
|---|---|---|---|---|
| K1 | **The census at level 5 and its growth law.** The trace of level `k` is a prefix of level `k + 1` and occurs 7 times in it (S5) | counts of each prime summand at level 5 (run `t14_census.py --level5` without a time limit); do the level-4 summands that avoid the closing segment recur; share of crossings in summands that differ from their reverse (0, 0, 0.29 at levels 2, 3, 4) | a linear recurrence for the counts, as for the tiles, and a limiting share | the large summands of level 4 are absorbed into larger ones at level 5 and nothing recurs: then the census has no law, only growth |
| K2 | **Controls.** Is the level-4 result special to the trace? | the same census for the 300 orders of the children of S5, and for the open trace with other closures (closing far outside the patch) | a property that the construction's order has and most hierarchical orders lack (as full single-step directedness was, 1 in 300) | every hierarchical order gives summands without symmetry at level 4: then it is complexity, and the statement to keep is the one about levels 2 and 3 |
| K3 | **Mirror and reverse together.** Consecutive levels have opposite hands. A summand without symmetry has four distinct versions: itself, reverse, mirror, mirror-reverse (`relation()` tells them apart, checked on 9_32) | for each summand without symmetry that occurs at levels 4 and 5 (and 5 and 6): which of the four versions the later one is | always "mirror" or always "mirror-reverse": a fixed relation between the reflection of the substitution and the direction of the record | both occur, or no summand recurs (then K1 has already stopped it) |
| K4 | **The two-level link** (S10 of `OVERLAP_DIRECTIONS.md`, now with the method of S16). The traces of levels `k` and `k + 1` in one frame, crossings alternating (a link diagram also allows it) | linking number; split into prime pieces; SnapPy's symmetry group of the pieces: is there a symmetry that reverses one component only | a link that changes when one level is reversed and the other is not: a direction of one level relative to the next | the linking number is 0 and the link splits into the two knots of S16 |
| K5 | **A step that is not reversible.** S3 and S7 are unitary, and S7 is reversed exactly. Substitution adds tiles: on the Majorana model of S7 it is an isometry from the modes of level `k` to those of level `k + 1`, and composing is its adjoint followed by discarding the collar (S6) | the entropy produced by one compose-then-substitute cycle on the ground state of the level-`k` model, per tile, for levels 2 to 4; the same with the order of the children changed | an entropy per tile and per level that does not vanish and does not depend on the order: a rate | it vanishes per tile (a boundary term, as S9's vector was) or depends on a choice of the embedding |
| K6 | **Bilayer** (S12 of `OVERLAP_DIRECTIONS.md`), unchanged | as proposed there | as proposed there | as proposed there |

Suggested order: K1 and K2 first (hours of computing, no new code beyond a loop), then K3, which is the one that could turn "different" into "related by a rule". K5 is the only route here to dynamics and the one most likely to end as a boundary term.

## 7a. K1, K2 and K3, done

(`t14_census_controls.py`, results in `results_census_controls.json`; the level-5 column of `fig_knot_census.png`.)

**K1. Level 5 (Exact for the count; Numeric for the symmetry groups).** 34649 tiles, 11426 crossings, 1843 prime summands: 1666 trefoils (613 positive, 1053 negative), one figure-eight knot, 13 of 5_1, 8 of 5_2, 14 of 6_2, 39 of 8_15, 57 of 9_18, and 45 larger ones. The summands of level 4 that avoid the closing segment recur: K11a244 6 times (1 at level 4), the 16-crossing knot of volume 30.0066 15 times (2), the 72-crossing knot 8 times (2), the 96-crossing knot 3 times (1). The two that touch the closing segment at level 4 (26 and 95 crossings) do not recur. New at level 5: knots of 16, 29, 37, 75, 93, 116, 239 crossings with no symmetry, and two of 895 and 920 crossings whose symmetry groups did not finish. Prime summands by level: 4, 35, 249, 1843 (ratios 8.8, 7.1, 7.4; trefoils 7.5, 7.4, 7.5; tiles 7.87); neither count obeys the recurrence `a(k+1) = 8 a(k) - a(k-1)` of the tiles. The knot differs from its reverse; 0.19 of the crossings are in summands known to differ from their reverse and 0.16 more in the two undecided ones.

**K2. Other orders of the children (Counted; 44 orders at level 3).** The run stopped inside SnapPy on the 45th of 60 orders; 44 are reported.

| | trace | 44 other orders: min, median, max |
|---|---|---|
| crossings | 160 | 192, 465, 1294 |
| prime summands | 35 | 6, 38, 57 |
| largest summand (crossings) | 9 | 20, 112, 497 |
| knot the same as its reverse | yes | 0 of 44 |

  For 26 of the 44 the curve passes through a point twice and every point was moved by at most 0.01 (edge 10) to make the crossings definite; which way such a point resolves is then arbitrary, so the individual rows depend on that choice and the totals should be read as orders of magnitude.

  So the answer to "is the level-4 result special to the trace" is the reverse of what K2 allowed for. Differing from its reverse is the generic case and is reached by every other order tried already at level 3. What is special to the order of the construction is how little it is knotted: the fewest crossings of the 45, small summands only, and the only knot equal to its reverse at level 3. This fits S5 (the only order fully directed on single steps, 1 in 300), v15 S10 (among the simplest to compute) and v15 S2b (few roots).

**K3. Mirror, never reverse (Numeric; `relation()` checked on 9_32).** Each summand without symmetry that occurs at levels 4 and 5, compared with its first copy at level 4:

| summand | copies at level 4 | copies at level 5 |
|---|---|---|
| K11a244 | 1 same | 3 same, 3 mirror |
| 16 crossings, volume 30.0066 | 2 same | 4 same, 11 mirror |
| 72 crossings | 2 same | 8 mirror |
| 96 crossings | 1 same | 3 mirror |

  Never the reverse, and never the reverse of the mirror image, in 32 copies. The reflection of the substitution acts on the summands as a mirror alone: the direction of travel along the record is the same in every copy, at both levels. The "progress" condition of K3 holds. It is the knot-level form of S5's nesting (the word of level `k` occurs forward 7 times in level `k + 1` and never backward), and it says that the hand and the direction of the record are independent: one alternates with the level, the other never changes.

**K4. The two-level link is not defined (Exact).** The curve of level `k`, reflected and moved rigidly, is the beginning of the curve of level `k + 1` to 1e-13 (levels 2, 3, 4; 71, 559, 4401 points). The two curves therefore coincide along the whole of the shorter one and do not form a link diagram; lifting one level above the other gives a split link. What can be said about one level inside the next is K1 and K3: its summands recur, as mirror images.

## 8. Not claimed

That the level-4 result holds at higher levels. That it is special to the order of the construction. That a knot differing from its reverse is an arrow of time: it is a property of a curve. That the alternating lift is the only natural one. The identification of knots and symmetry groups is SnapPy's (numerical hyperbolic structures, canonical triangulations); it has not been certified with interval arithmetic.
