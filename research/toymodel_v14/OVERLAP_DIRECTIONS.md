# toymodel_v14: the overlap of consecutive levels, and where it could go (proposal, revision 0)

Status: **proposal**. S9 has been run (`t14_overlap.py`, `README.md` §S9): passes as written, a **Negative** as an arrow. S11 has been run (`t14_discs.py`, `README.md` §S11): every window of the overlap occurred once, so it is an address and its entropy measures the sample, not the radius. S14 has been run (`t14_lift.py`, `README.md` §S14): the overlap does not repeat, because the mirror tilts the plane of the lift; the misfit grows by 0.98 per tile edge from one point. S10, S12, S13 and S15 have not been computed. The facts it starts from are computed in
the `spectre` repository and are quoted with their labels there; everything under "Proposed stages" is a **Hypothesis** with a
test that can fail. Labels as in `PLAN.md`: **Exact**, **Numeric**, **Definition**, **Hypothesis**, **Negative**; **Counted** and
**Derived** are the labels of the `spectre` repository. Nothing here is a derivation of gravity or of an arrow of time.

## 0. Source files (in [brentharts/spectre](https://github.com/brentharts/spectre))

| file | content |
|---|---|
| [`OVERLAP.md`](https://github.com/brentharts/spectre/blob/master/OVERLAP.md) | the notes: fragments, paired and unpaired parts, nesting, offsets |
| [`spectre_overlap.py`](https://github.com/brentharts/spectre/blob/master/spectre_overlap.py) | fragments of level k on level k+1, congruence classes, checks, figures (`make overlap`) |
| [`spectre_overlap_offset.py`](https://github.com/brentharts/spectre/blob/master/spectre_overlap_offset.py) | the same with the older level moved by a rigid motion (`make overlap-offset`) |
| [`overlap_figs/overlap_by_k.json`](https://github.com/brentharts/spectre/blob/master/overlap_figs/overlap_by_k.json), [`overlap_offset.json`](https://github.com/brentharts/spectre/blob/master/overlap_figs/overlap_offset.json) | the tables |

![level 1 on level 2](https://raw.githubusercontent.com/brentharts/spectre/master/overlap_figs/overlap_1_2.png)

Both scripts import the `spectre` module of that repository; here they would be found through `SPECTRE_DIR`, as `t14_trace.py` does.

## 1. What is established there

Drawing the level-k patch `P_k` and the level-(k+1) patch in one frame with no offset (the picture of `make blender`):

1. **Opposite hands (Counted, levels 1 to 5).** Every tile of level k is the base tile moved by an isometry of determinant `(-1)^k`.
   So every overlap is a left-handed tile cut by a right-handed one. This is the same reflection that S5 sees as the trace
   turning one way round the supertiles of one height and the other way at the next.
2. **Paired and unpaired (Derived, Counted k = 1 to 4).** The first child of `P_(k+1)` is `R(P_k)`, `R: x -> -x`. The overlap
   `O_k = P_k n P_(k+1)` splits into a paired part `S_k = P_k n R(P_k)`, mirror-symmetric in the line `x = 0`, and an unpaired
   part `U_k`, cut by the other seven children. About half of the area of the older level is unpaired at steps 2, 3, 4
   (0.53, 0.48, 0.50).
3. **Nesting with a mirror (Derived, Counted k = 1 to 3).** `R(O_k)` is contained in `O_(k+1)`, and `O_k` and `R(O_k)` both lie
   in `S_(k+1)`. Every unpaired fragment has its mirror partner one step later; no paired fragment becomes unpaired. Also
   `P_k` is a sub-patch of `P_(k+2)`.
4. **The shapes do not repeat (Counted, not proved).** 16827 fragments at step 4 in 12472 classes under proper motions; the
   shortest fragment edge is 0.196, 0.026, 0.014, 0.005 of a tile edge at steps 1 to 4.
5. **Offsets (Derived, Counted).** With the older level moved by `m`, the pairing holds exactly when `g = R o m^-1` is a pure
   reflection (glide 0): every shift across the axis and every rotation about the origin keeps it, any shift along the axis
   removes it completely (paired fraction 1.000 or at most 0.0003 over 3721 shifts at step 1).

`OVERLAP.md` §3 reads 2 and 3 as an order on the sequence of overlaps ("paired" is absorbing, "unpaired" is the frontier) and
says what that is not: it is the order of inclusion that inflation already has, and the limit has nothing unpaired.

## 2. How this sits next to S5 to S8

| v14 stage | what it found | what the overlap adds or repeats |
|---|---|---|
| S5 trace | the word of level k is a prefix of the word of level k+1 and occurs 7 times | the same nesting in a fixed frame: the 7 full children, the first of which is the mirror image of `P_k` in `x = 0`. S5 is frame-free (relative poses); the overlap is what the frame adds |
| S5 trace | sense of the trace alternates with height | fact 1 above. Not new |
| S6 collar | composing a disc drops a collar, share about `70 / radius`; substituting loses nothing | the unpaired part is also a frontier effect, but its share does not fall with the level (about 0.5). The two frontiers are different objects: the collar is relative to a window, the unpaired part to the patch |
| S7 gates | the backward circuit is exactly the inverse; no flux from the order | the overlap has no order of visit at all. If it gives a sign, it is not the sign S7 excluded |
| S8 knot | unknot, or an invertible sum of small knots | two levels give two curves. A link of two curves has invariants a single curve does not (S10 below) |

## 3. Proposed stages

Each is a **Hypothesis** until run. Order is by cost, cheapest first.

| stage | content | measure | progress means | stop if |
|---|---|---|---|---|
| S9 | **A vector that only the frontier carries.** For a fragment cut from old tile `a` and new tile `b`, let `d = c(b) - c(a)` (centroids). Under the mirror `g` a paired fragment goes to a paired fragment with `d -> (d_x, -d_y)`: the component along the axis cancels in pairs (two lines of algebra, not yet checked on the data) | `D_k = sum of area * d` over `S_k` and over `U_k`, per step, and under the offsets of fact 5 | the along-axis component of `D` is zero on `S_k` and not on `U_k`, with a sign or direction that is stable over k | `D` on `U_k` has no stable direction over k = 1 to 4, or depends on the order of the children the way S7's flux sign did |
| S10 | **The two-level link.** Lift the trace of level k and of level k+1 (the Blender height rule, and the alternating lift of S8) in one frame and close both | linking number and, with SnapPy, the link type; the same with one component reversed | a link whose type changes when *one* component is reversed (the linking number changes sign, so this needs a link invariant beyond it, or a nonzero linking number with a stable sign over k) | linking number 0 at all levels, or a sign that flips with the lift rule. Note `spectre/research/ribbon_linking.py` already found no arrow in a linking number of a ribbon |
| S11 | **Paired and unpaired in a window.** Run the discs of S6 on the overlap instead of on one level | unpaired share and `H(fragment classes)` in discs of radius 100 to 470; conditional entropy of the overlap given the older level alone | bits in the overlap that neither level holds alone (the relative placement), and their growth with radius | the overlap in a disc is a function of the older level's patch in that disc (then it carries nothing new locally) |
| S12 | **A bilayer.** One Majorana mode per tile of each level (S7's model on two layers), coupled within a layer by shared edges and between layers by fragment area. The mirror `g` exchanges the layers on the paired part | spectrum by `g`-parity on `S_k`; weight of the `g`-odd part of low modes on `U_k`; the same under a shift along the axis (pairing lost) | modes localised on the unpaired frontier, and a `K`-odd quantity whose sign is fixed by which layer is the older | the interlayer coupling is `K`-even for every choice of sign rule (then S4 is a **Negative** by a second route) |
| S13 | **Fidelity under a shift.** Fact 5 is all-or-nothing piece by piece. A softer measure may not be | area of the symmetric difference between the paired region and its `g`-image, as a function of the glide `dy`, at steps 1 to 3 | a decay length in `dy`, and how it scales with the level (compare the echo half-life law of S3, `eps^-1.40`) | the soft measure also jumps (then the pairing is a symmetry with no nearby approximate version) |
| S14 | **Does the overlap have frequencies?** Fact 4 suggests no finite local complexity | class counts and the size distribution of fragments after rescaling by the inflation factor, steps 1 to 5; the lift of fragment corners with `lift4d.py` | a limiting distribution, or a description of the paired part as a model set with window `W n R*(W)` | the distribution keeps changing through step 5 and the lifted corners leave `Z[zeta_12]` (they should not for 30-degree placements; this is the check) |
| S15 | **Along the Hat to Spectre flow.** `buildSpectreTiles(k, a, b)` takes the two edge lengths. Repeat facts 1 to 4 on Tile(a, b) | paired and unpaired share and class count against `a / (a + b)` | a value of the flow parameter where the unpaired share or the class count changes character (compare `SPECTRE_HAT_FLOW.md`, `ARROW_OF_TIME.md` §3.4: early ticks frozen, late ticks plastic) | the shares are flat in `a / (a + b)` |

## 4. Connections that are analogies only

Kept apart from the stages because no test is proposed yet.

* **The level index as a sheet (S1a).** In S1a the covering map `iota` sends every hat tiling to a tiling of the other hand and
  none to itself. Here `R` sends level k onto a child of level k+1, of the other hand, and never onto level k. The level
  parity plays the part of the sheet of an orientation double cover, and the overlap is both sheets drawn on the base.
  Whether a register on a surface (v13) can carry two levels at once is open; v13's registers have no substitution.
* **Frozen and plastic (`ARROW_OF_TIME.md` §3.4).** "Once paired, always paired" resembles the frozen early ticks, and the
  unpaired frontier the plastic late ones. In the flow model the freezing is an amplitude; here it is an inclusion. S15 is
  the nearest test.
* **A moire of two hands.** The overlap is a tiling laid on its own mirror image. In layered materials the relative twist and
  shift are the control parameters; fact 5 says which of the three matter here (only the glide). S12 and S13 make this concrete.
* **Absoluteness (S2).** An observer who sees one level sees commuting data. The overlap is a function of two levels and
  their placement; S11 asks how many bits the placement is worth.

## 5. Hypotheses kept apart

* H14.5. The unpaired part carries a direction that the paired part cannot (S9). Expected weakness: it may only restate
  which level is larger.
  **Result:** it does only that. `D` is a boundary term of the overlap, vanishes per unit area and points to where the
  patch grows (`README.md` §S9).
* H14.6. Two levels together have a link invariant that separates relative directions (S10). Reversing both components is
  time reversal and leaves every link invariant unchanged, so at best this separates the direction of one level relative
  to the other.
* H14.7. A `K`-odd quantity fixed by the tiling exists on the bilayer (S12). This is S4 asked again with the older/newer
  distinction in place of an order of visit.
* H14.8. No arrow follows from any of this (H14.4 extended). The limit of the overlaps is exactly mirror-symmetric; whatever
  S9 to S13 find lives on the frontier of a finite step.

## 6. Not claimed

That step k is a time. That the pairing survives when each level is moved by its own motion (only the no-offset nesting is
established). That the overlap has finite local complexity or does not (counted to step 4 only). That any of the stages
will pass: S10 and S12 in particular have a clear route to a **Negative**.
