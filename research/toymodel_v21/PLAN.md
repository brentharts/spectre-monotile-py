# toymodel_v21: bonds that are relations and not lengths (plan, revision 0)

Status: S0 to S4 done (`t21_graph.py`, `t21_flat.py`, `t21_price.py`, `t21_source.py`, `README.md`). S0 to S3 did not meet their kill conditions. S4 met its kill condition: energy lowers the price of a five-sided face near it (`t21_trap.py`) and of a seven-sided face as much (`t21_seven.py`), so it is a source of odd faces and not of curvature of one sign. The part with a sign, measured on one graph (`t21_torus.py`), met its kill condition too: the charge of the excitation chooses between five and seven sides, not its energy. S5 is not started, and has nothing left to show for this matter. What followed is in `PLAN_F.md` (F0, F1): without a charge the sign is right and the law is still missing. Outcomes in Section 9. Decisions D1 to D5 (Section 7) were taken at their defaults (28 December).

## 0. Why v21

v20 ended at one wall, found from several sides (v20 PLAN 5t, 5zb, 5zc, 5zd; `quantgrav_lapse.tex`, Results 11 to 16).

- The matter supplies a source: the first-law value, with the temperature v / (2 pi x), local to the rows and the depth of the energy.
- It supplies no answer on a fixed lattice: what two sides of a cut share does not change, at rest or after energy has crossed.
- A lapse is the one variable the matter protects, because a uniform lapse is a unit of time. On a plane a lapse with a Laplace law is spread along a cut where the source is local.
- The variable that does answer row by row is the scale of the bonds that lie along the cut. The matter gives it a mass (chi(0) = 0.164, destabilizing), because on a lattice a uniform stretch of one direction changes the Hamiltonian. In the continuum it is a change of coordinates.

So the wall is that the lattice has lengths. v21 removes them. The Hamiltonian of the matter depends only on which sites are joined, every bond is the same bond, and the variable of the geometry is the graph. This is also where the first paper started: space as the pattern of what has agreed with what.

The aim stays: one ontology, and a path to Einstein's equations. v21 is in two space dimensions, where the target is small and exact: in 2+1 dimensions the Einstein equations say that the curvature of space is the energy density, point by point, and there is no force at a distance.

## 1. What changes, in one table

| | v20 (S7) | v21 |
|---|---|---|
| geometry | a number on each bond (lapse, scales a, b) | the graph: which sites are joined |
| a change of geometry | a small change of a number | a re-joining of four sites (a flip) |
| a uniform stretch | changes H: a mass | does not exist as a small change; a relabelling of sites changes nothing, exactly |
| curvature | second differences of the bond scales | a face with other than six sides |
| area of a cut | free bits across it | the number of bonds cut (and, for the formed state of the first paper, half of it in bits) |

## 2. The model (Definitions)

- **Graph.** A finite graph in which every site has three neighbours, drawn on a torus with no crossings. The honeycomb is the flat case: every face has six sides.
- **Matter.** One fermion level on each site, H = - sum over joined pairs of (c+_i c_j + c+_j c_i), half filled. No number is attached to a bond. On the honeycomb this has two cones and no gap, the critical state that v20 needed (an area law and a first law that reaches, v20 Results 11 and 12).
- **Relabelling.** Two graphs that differ by the names of their sites have the same H up to those names. Every quantity below is a property of the graph alone. This is the model's form of invariance under a change of coordinates, and it is exact.
- **Flip.** Two joined sites i, j with their other neighbours: the bond is turned so that one neighbour of i becomes a neighbour of j and one of j a neighbour of i. Every site keeps three neighbours. Two faces gain a side and two lose one. A flip is the smallest change of geometry.
- **Curvature of a face.** (6 - n) pi / 3 for a face of n sides. The sum over faces is fixed by the surface (zero on a torus), so curvature is made in pairs and moved.
- **Cut.** A division of the sites into two sets. Its count is the number of bonds between them. Distance from the cut is the least number of bonds to it.
- **First-law value.** As in v20: (2 pi / v) times the sum of the local energies weighted by their distance from the cut, v the speed at the cones in units of one bond.

## 3. The questions, in the order of the wall

1. **Is the mass gone?** In v20 a uniform b cost 0.164 lambda^2 b^2 per site. What replaces a uniform stretch here is a torus with more rows and fewer columns at the same number of sites. Locally it is the same graph, so the energy per site should differ only by terms that vanish with the size.
2. **Is the count on a cut moved by curvature as a first-law value would need?** A five-sided face at distance x from a cut removes a wedge. The count of the cut beyond it should fall in proportion to x. That is the kinematics the continuum calls focusing, and here it is counting.
3. **What does the matter charge for curvature?** The energy of a pair of faces with five and seven sides, against their separation. If it grows in proportion to the separation, curvature is confined and the geometry cannot move: a mass by another name. If it grows as a logarithm or stays bounded, it can.
4. **Is energy a source for curvature, of the right sign and at its own place?** The energy of the matter with a packet present, on graphs that differ by a flip at varying distance from the packet. The source is right if a flip that makes positive curvature is cheaper where the energy is, by an amount proportional to the energy there and falling away from it.
5. **Is there a law?** With flips free to happen (at a temperature, or in a superposition), does the mean curvature at a place follow the energy at that place with one constant? If it does, question 2 turns it into a change of the count on any cut equal to that constant times the first-law value, row by row, with no lapse and no Laplace equation.

## 4. Stages, each with its kill condition (set here, before any run)

- **S0. Definitions and the flat case.** The graph, the flip, faces and their curvature, cuts and counts; relabelling checked on random relabellings. The honeycomb's cones and speed. v20's tests of the plane repeated on the honeycomb: area law of half a torus, the share of the first-law value against distance. *Kill:* v21 stops at S0 if the honeycomb state has no area law, or if its free bits do not answer to distant energy at the first-law value for wide packets (v20 Result 11 not reproduced).
- **S1. No mass.** Ground energy per site of tori of about equal size and different shape, and of tori cut and re-joined with a shift. *Kill:* bonds as relations do not escape the mass if the energy per site differs between shapes by an amount that does not fall with the size.
- **S2. Curvature moves the count.** Graphs with one pair of faces of five and seven sides far apart. The count of cuts at distance x beyond the five-sided face, against the same cuts on the honeycomb. Exact counting, no matter. *Kill:* the kinematics fails if the change of the count is not proportional to x, or depends on how the cut is drawn by more than a bounded amount.
- **S3. The price of curvature.** Ground energy of the matter on graphs with a five and seven pair at separation d, with a pair of such pairs, and with the smallest defect that a single flip makes. *Kill:* the geometry cannot move if the price of a pair grows in proportion to d.
- **S4. The source.** A packet at the cones (v20 `t20_plane.py`), and flips at distance r from it. The difference in energy that the packet makes to each flip, against r and against the packet's energy. *Kill:* energy is not a source for curvature if that difference has no fixed sign, or is not proportional to the energy, or does not fall with r.
- **S5. A law.** Only if S3 and S4 pass. Flips accepted by their energy at a temperature (classical graph, quantum matter), with and without a packet held in place. The mean curvature near the packet against the packet's energy. *Kill:* there is no law if the response is not linear in the energy, or its constant depends on the size of the system or on the temperature in a way that does not settle.
- **S6. The formed state of the first paper.** The graph state on the same graphs: its free bits across a cut are half the count, exactly. A flip as an event: which of the three kinds it is (fix, replace, known), and what it does to the free bits of each side. Then the Spectre meeting graph, whose sites do not all have the same number of neighbours.

S1 and S2 are cheap and exact. S3 and S4 decide whether there is anything to build on. S5 is the stage that could give a law; it is also the first that needs more than a ground state on a fixed graph.

## 5. What would count as progress

1. A change of geometry that is free when it is uniform, for a reason (S1), as the lapse was in v20.
2. The change of a cut's count equal to a weighted sum of curvature, as counting (S2).
3. A price for curvature that lets it move (S3).
4. Energy as its source, local and of the focusing sign (S4).
5. One constant between curvature and energy (S5). With 2, that is the Einstein equation of two space dimensions on a graph, and the first-law value row by row as a change of a count.

Any of 3, 4, 5 failing is a result to report as such, as in v20.

## 6. Known risks, before starting

- **Odd faces.** A face of five or seven sides makes the graph no longer divisible into two sublattices. On the honeycomb that division is what puts the cones at zero energy. Odd faces may shift levels to zero or open gaps of their own, and their price (S3) may be dominated by that and not by curvature. A control: defects made only of faces with four and eight sides, which keep the two sublattices.
- **Curvature comes in steps of pi / 3.** A small energy cannot make a small cone. S5 has to be about means (a temperature or a superposition), or about pairs of five and seven close together, whose effect at a distance is small. If the only law available is one for means, that is a weaker statement than a field equation and will be said so.
- **Half filling on a general graph.** With odd faces the spectrum is not symmetric and the filled levels have to be chosen by number. Degenerate levels at the filling make the ground state ambiguous; sizes and shapes will be chosen to avoid them, and where they cannot be, the case is reported and not averaged away.
- **What a cut is.** v20's cuts were straight lines of a lattice. On a graph with defects a cut is a set of sites. S2 needs a family of cuts that is defined by the graph alone (for instance the sites within a given number of bonds of a line of sites) and has to show that the result does not depend on the choice.
- **Time.** Everything here is static, as v20's link was. A lapse (the rate of events, v20 Result 9) is not replaced by the graph; it stays beside it. In 2+1 dimensions that is the right count of variables only because the static equations there have no lapse to solve for.
- **Sizes.** The matter is free fermions: one diagonalisation of the adjacency matrix for each graph, a few thousand sites in seconds (as in v20's plane). S5 needs many graphs; a local update of the energy after a flip (a change of rank two) will be needed and must be checked against full diagonalisation.

## 7. Decisions for the author

- **D1. Matter.** Free fermions on the graph, H = - adjacency (default: it has energy, cones and the first law). The stabilizer graph state is used in S6 only, since stabilizer states are blind to energy (v20 Result 2).
- **D2. Graphs.** Three neighbours for every site, on a torus (default). The Spectre meeting graph is left to S6.
- **D3. The graph is classical** (default), as v20's link was: energies of fixed graphs are compared, and in S5 graphs are sampled. A superposition of graphs is a later question.
- **D4. Where v21 lives.** `research/toymodel_v21/`, modules `t21_*.py`, one results file each, tests with `--tests-only`, as before. No paper until S4 is decided; `quantgrav_lapse.tex` is not edited by v21 except to cite a result if one comes.
- **D5. Order.** S0, S1, S2 in one step (they are short and exact), then S3, then S4, stopping after each for the outcome.

## 8. Sources (by name only; none opened for this plan)

Three-dimensional gravity with point masses as cones (Deser, Jackiw and 't Hooft). Regge calculus; dynamical triangulations. Faces of five and seven sides in graphene (Stone and Wales) and the levels they bind. The induced action of conformal matter in two dimensions (Polyakov; Liouville). Jacobson (1995) for the argument v20 followed. To be read and checked before anything is quoted in a paper.

## 9. Outcomes

- **S0.** The honeycomb with H = - adjacency has cones of speed sqrt(3) along a row, an area law of 0.58 to 0.59 bits for each bond cut, and free bits that answer to distant energy at the first-law value (0.84 to 0.87 at eps = 1e-6 for wide packets, one to 1 per cent as eps falls). The flat case reproduces v20 Result 11 with no number on any bond.
- **S1.** The spread of the energy per site over shapes and shifted re-joinings of the torus falls from 1.4e-3 (576 sites) to 2.1e-4 (2304). No mass.
- **S2.** Exact: the count of a ball is 6 r, less one for every face by which the ball's edge lies beyond a five-sided face. Curvature lowers the count of a cut by its distance beyond it. Done on icosahedral graphs, not on a torus with a pair as planned (a far pair of five and seven needs many flips); seven-sided faces are not covered.

What S1 and S2 give together: the geometric half of the target. If curvature were the energy with one constant, the count of every cut would change by that constant times the first-law value, as counting. The half that is not done is whether the matter makes it so: S3 (the price of curvature), S4 (energy as its source).

A change to the plan for S3. The pairs of S3 were to be faces of five and seven at separation d on a torus. What flips make directly is a pair of pairs (5, 7, 7, 5), and one flip more moves a 5-7 pair one step (a glide). So S3 will measure (a) the price of the smallest defect, (b) the price of two 5-7 pairs against their separation along the glide, on tori, and (c) the price of the twelve five-sided faces on icosahedral graphs against their separation n. The control with faces of four and eight sides stays.

- **S3.** The price of curvature is a fixed price for each defect. One flip costs 0.19 to 0.21; two 5-7 pairs moved 17 bonds apart cost 0.188 against 0.208 together. Twelve five-sided faces cost 0.65 to 0.73 at the largest sizes, falling with their separation. No growth with distance: curvature is not confined. Not done: the control with faces of four and eight sides (two nearby flips do not make one); isolated seven-sided faces.

What S3 leaves open is the point of S4. A price that is the same everywhere is a cosmological term: it sets how much curvature there is, not where. A law needs the price of curvature at a place to depend on the energy of the matter at that place. S4 as planned: a packet at the cones on a torus, a flip at distance r from it, and the difference the packet makes to the price of the flip. Two additions from S3: use the closed-shell sizes, where the level at half filling is not shared, and measure both orientations of the flip, since a flip makes a pair of pairs and not a single curvature.

- **S4.** Two measurements, since a flip has no curvature of one sign. (1) Flips with the state held fixed: the excitation changes the price of a flip only near itself, and the sum over all flips is -4 times its energy, an identity (each bond is removed by four flips). So energy makes the graph easier to change where it is. It does not say which way: the change of the price follows the curvature-weighted energy with correlation 0.34 to 0.41 and the wrong sign. (2) An isolated five-sided face with a particle or a hole in a trap: lower levels near the face by 4 to 7 per cent for a trap 3.3 faces wide, for both; particle only at 5.5; neither at 9.5, where the trap is as wide as the spacing of the faces allows. The kill condition (no fixed sign) is met as set.

Where v21 stands. The geometric half is exact and positive: no mass (S1), and the count of a cut falls by curvature times its distance beyond (S2). The matter lets curvature exist and move at a fixed price (S3). The missing half is the law: on these graphs energy is not shown to be a source for curvature of one sign (S4). What S4 does show, that energy makes any change of the graph cheaper where it is, is a statement about how fast the graph changes near energy, not about what it changes into.

Three ways on, for the author to choose.
- **(a) Decide S4 properly.** The same trap measurement on closed graphs several times larger (n = 24 to 36, 11520 to 25920 sites), where a trap can be wide beside a face and narrow beside the spacing of the five-sided faces. This needs levels near half filling only, not the whole spectrum, so it is feasible with a sparse solver. It settles whether the few per cent seen for narrow traps is the beginning of a law or an effect of the lattice.
- **(b) Take the lead of S4(1).** Energy lowers the price of every flip where it is, in proportion to itself. With flips happening at a rate set by their price, the graph changes fastest where the energy is. Combined with S2 this may give a law for means without a sign in the price: a test would sample flips at a temperature around a held excitation and measure the mean count of cuts beyond it.
- **(c) Go to S6.** The graph state of the first paper on these graphs, a flip as an event, and the Spectre meeting graph, leaving the law open.

- **S4 decided (way (a) above, taken 28 December).** `t21_trap.py`, 11520 sites, five-sided faces 24 apart. In a trap 5.4 faces wide a particle and a hole are both cheaper near a five-sided face by the same share of their energy (0.05 at the face, 0.077 two faces away, zero at twelve). The particle's share is the same in a trap of width 9.1. The earlier failures were of the size of the graph: they occur at the same fractions of the distance between five-sided faces (0.38 for the hole, 0.60 for both) at 4500 and at 11520 sites. So energy is a source for positive curvature, with a share of about 0.05 to 0.08, for this matter.

What is now in hand for a law. S2: a five-sided face lowers the count of every cut beyond it by its distance from the cut. S3: such a face has a fixed price, about 0.055. S4: the price is lowered near energy E by about 0.05 to 0.08 of E. So where there is enough energy the price of a five-sided face falls below zero and one is made. The threshold is E of the order of the price over the share, 0.7 to 1.1 in units of the hopping, which is not small: a lattice-scale energy. And curvature comes in whole faces.

What is not in hand. (1) Faces of seven sides: a law needs energy to raise their price, or at least not to lower it; not measured, and they cannot be isolated on these graphs. (2) Proportion: one face for an energy above a threshold is a step and not a proportion; a proportion can only be a mean over many faces or over time. (3) The sign in the price for a pair of pairs, which is what flips make.

Next, for the author to choose. **S5 as planned**, now with numbers to aim at: flips sampled at a temperature on a torus with a held excitation, and the mean curvature near it against its energy, expecting an effect of order (share times energy over temperature). Or first **(1)**: a closed surface with seven-sided faces, which needs a graph of higher genus or a different construction.

- **S4, faces of seven sides (taken 28 December).** `t21_seven.py`. A closed graph of genus 3 with 24 seven-sided faces and no five-sided ones (Klein's map, subdivided; 18144 sites, the faces 18 apart). Their price is fixed, about 0.085. In the two traps inside the window a particle and a hole are both cheaper at a seven-sided face, by 0.08 to 0.10 of their energy. **The kill condition set for this run is met**, and with it that of S4: the lowering found in `t21_trap.py` is not a property of positive curvature but of any odd face.

**Where v21 stands now.** Removing lengths removed the mass (S1). Curvature is exact and local (S2) and has a fixed price for either sign (S3, and here). Matter does not choose the sign: energy makes the graph cheaper to disorder where it is, and that is all at the size 0.05 to 0.10. A part with a sign exists at a third of that size: a seven-sided face is preferred at the centre of the energy (by 0.04) and a five-sided one from two faces out (by 0.01 to 0.03). At the centre that is the opposite of the target (positive curvature where the energy is). It is taken from two different graphs and is not yet a result.

**Ways on, for the author to choose.**
- **(d) Stop v21 here** and write it down as a negative result with three positive parts (no mass; exact counting; a price for curvature). The claim would be: for free fermions at half filling on a 3-regular graph, energy is not a source of curvature of a sign.
- **(e) Measure the part with a sign properly**: one graph with a five-sided and a seven-sided face far apart (a torus with one pair of pairs, glided apart as in `t21_price.py`, large enough for the window), same trap at both. One run of about half an hour. It decides whether result 5 of `t21_seven.py` is real, and so whether S5 could show any profile of curvature around energy at all.
- **(f) Change the matter, not the graph.** The lowering is the same for a particle and a hole and for five and seven sides, which points at the levels near half filling that any odd face brings. A matter without them (a mass term is not available on a graph with odd faces; a filling away from half is) may behave differently. This is a new assumption and would need its own stage.

**S4, the part with a sign (way (e), revised; taken 29 December). Written before any level was computed.**

*Correction to (e).* The glide of `t21_price.py` does not separate a five-sided face from a seven-sided one: at every separation (1 to 17) each five still shares a site with a seven. And no torus has one face of five and one of seven sides and all others of six (Jendrol' and Jucovic; Izmestiev, Kusner, Rote, Springborn and Sullivan, arXiv:1207.3605). So the graph is built directly, with two of each.

*The graph.* A flat torus of triangles (4k by k, re-joined with a shift of k) is cut along a straight slit of 2k edges and a 60-degree lozenge of side k is glued into the slit. The ends of the slit get 360 + 60 degrees (seven triangles), its two midpoints 180 + 120 (five). The dual has 10 k^2 sites, two five-sided and two seven-sided faces, every two of them k apart or more, and a flat face k from all four. A half turn about the middle of the slit exchanges the two fives and the two sevens, so one of each is measured. Sizes: k = 30 (9000 sites) and k = 42 (17640).

*The measurement.* Traps, levels and shares as in `t21_trap.py`, one flat reference for both kinds of face. s5(x), s7(x): the share by which the least level is lower at a centre x faces from the five (the seven). D(x) = s5(x) - s7(x); positive is the sign the target needs (positive curvature where the energy is). For x > 0 three centres are taken (farthest from, nearest to and midway from the other odd faces) and averaged. The window: traps of width at least 5 and at most k/3.

*Resolution.* r(x) = the larger of the half-spread of D over the three centres and the half-spread of the flat reference over three flat faces, as shares.

*What is tested.* From `t21_seven.py`, result 5: the centre, D(0) = -0.03 to -0.04; the ring, the mean of D over x = 4, 6, 8, = +0.01 to +0.03.

*Condition.* The centre (the ring) is real if, in every trap of the window at k = 42, D has the same sign for a particle and for a hole and is at least 2 r in size for both, and the sign is the same at k = 30 in the traps its window shares.

*Kill.* If neither the centre nor the ring is real, the part with a sign has disappeared: energy does not choose the sign of curvature and v21 closes with way (d). A sign that differs between a particle and a hole counts as disappeared, since then it is charge and not energy that chooses. If D is below 2 r but r is above 0.01, the result is "undecided" and is reported so.

*If something is real.* Its net sign is R = D(0) + sum over x of 6 x D(x) (x up to 16, D interpolated between the measured x), the total response of curvature to the energy. The target needs R > 0 for a particle and for a hole. R < 0 for both is a source of the wrong sign.

*Two controls, reported and not used for the decision.* (1) The mean of the two lowest levels in the trap in place of the least one: the cones come in two, so the least level is one of a near pair, and anything that splits the pair lowers the least level whatever its sign. (2) The least level of h + trap over all levels (a particle at the bottom of the band, with no cones): what the shape of the trap on a cone does by itself.

- **S4, the part with a sign: outcome (29 December).** `t21_torus.py`, k = 42, 17640 sites, odd faces 42 apart. **The kill condition is met**, for the centre and for the ring. In the window (widths 5.3 to 11.0) D at the centre is -0.065, -0.031, -0.010, +0.030 for a particle and -0.001, -0.043, -0.070, -0.123 for a hole; on the ring +0.001 to +0.044 and +0.029 to -0.047. The mean of a particle and a hole repeats result 5 of `t21_seven.py` (centre -0.03 to -0.05), so that number was right, but it was the mean of two unequal answers.

  *Not planned, from the same runs.* The drift with the width of the trap is an effect of the size of the graph: at the centre the half-difference of particle and hole is a straight line in width / k and goes to -0.158, -0.128, -0.141 (k = 30, 32, 42), and the part they share to -0.014, -0.017, -0.020. So a larger graph would not rescue a sign at the centre; it would separate the two charges further. On the ring the sizes do not agree and the limit is not known.

**Where v21 ends: way (d).** For free fermions at half filling on a graph with three neighbours for every site, energy is not a source of curvature of one sign. It lowers the price of odd faces near it, by 0.05 to 0.08 of itself on the mean of the two kinds (one exception: a hole on a five-sided face in the widest trap, -0.008); which kind is preferred is set by the charge. Three results stand beside this: no mass (S1), exact counting (S2), a fixed price for curvature (S3). Way (f), other matter, is a new assumption; its plan and outcomes are in `PLAN_F.md`: with charge removed by symmetry (faces of four and eight sides) energy does prefer positive curvature around it, but not in proportion to its density. The results went into `quantgrav_lapse.tex` on 30 December, Section "Bonds that are relations", Results 14 to 17 (Result 18 from `PLAN_F.md`).
