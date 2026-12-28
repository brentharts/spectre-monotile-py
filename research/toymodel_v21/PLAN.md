# toymodel_v21: bonds that are relations and not lengths (plan, revision 0)

Status: plan only. No code yet. Decisions D1 to D5 (Section 7) are open; the defaults there are what the stages assume.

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
