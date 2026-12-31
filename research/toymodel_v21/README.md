# toymodel_v21: bonds that are relations and not lengths

The plan is `PLAN.md`; the plan for other matter is `PLAN_F.md`; the results are in `quantgrav_lapse.tex`, Section "Bonds that are relations" (Results 14 to 18), with the figures `figures/faces.png` and `figures/even.png` from `t21_figures.py`. v20 ended at a lattice with lengths: the variable that would answer the first-law value row by row is given a mass by the matter. Here a bond has no scale: the matter's Hamiltonian is minus the adjacency matrix of a graph in which every site has three neighbours, and the geometry is the graph.

| module | stage | what it shows | tests | results |
|---|---|---|---|---|
| `t21_graph.py` | S0, S1, S2 | the graph, the flip, faces and curvature; a stretch by re-joining has no cost per site; the count of a cut falls by one for every face by which it lies beyond a five-sided face | 3 | `results_graph.json` |
| `t21_flat.py` | S0 | the honeycomb has an area law and free bits that answer to distant energy at the first-law value | 2 | `results_flat.json` |
| `t21_price.py` | S3 | the matter charges a fixed price for each defect, not one that grows with their separation | 2 | `results_price.json` |
| `t21_source.py` | S4 | energy makes any change of the graph cheaper where it is; it does not choose the sign of curvature, except weakly for narrow excitations | 2 | `results_source.json` |
| `t21_trap.py` | S4, decided | on 11520 sites a particle and a hole are both cheaper near a five-sided face, by the same share of their energy | 2 | `results_trap.json` |
| `t21_seven.py` | S4, seven-sided faces | a closed graph of genus 3 with 24 seven-sided faces; energy lowers their price as much as that of five-sided ones | 3 | `results_seven.json` |
| `t21_torus.py` | S4, the part with a sign | five- and seven-sided faces on one torus; the charge of the excitation chooses between them, not its energy | 4 | `results_torus.json` |
| `t21_cone.py` | F0 | the same trap on the ideal cone, solved without a lattice: no preference by charge; for four and eight sides none at the face and positive around it | 4 | `results_cone.json` |
| `t21_even.py` | F1, F4 | faces of four and eight sides, where a particle and a hole are the same: energy prefers positive curvature around it, but not where it is | 5 | `results_even.json` |

## S0: definitions and the flat case

| | statement | label |
|---|---|---|
| 1 | Honeycomb of 12 by 8 on a torus: 96 sites, 144 bonds, 48 six-sided faces. A relabelling changes the levels by 7e-15. A flip leaves faces of 5, 5, 7, 7 sides; turned back it gives the same graph. | Exact numerics |
| 2 | Speed at the cones along a row: sqrt(3). Area law: 0.581 bits for each bond cut (to 0.12 bits over 8 to 48 rows; the steps rise toward 0.59). | Numeric |
| 3 | Reach (64 by 48, eps = 1e-6): wide packets 0.835, 0.843, 0.870 of the first-law value at D = 4, 8, 16; packets of width one 0.688, 0.422, 0.222. Small perturbations: 0.870, 0.972, 1.009 for eps = 1e-4, 1e-6, 1e-8 (at 1e-10 the value is rounding and is no longer quoted). | Numeric |

**Kill condition (PLAN).** v21 stops if the honeycomb has no area law or its free bits do not answer at the first-law value. Not met.

## S1: no mass

**Kill condition (PLAN).** The energy per site differs between shapes of the torus by an amount that does not fall with the size.

Five shapes from 1 : 4 to 4 : 1 and two shifted re-joinings: the spread of the energy per site is 1.44e-3 at 576 sites and 2.08e-4 at 2304 (means -0.786930 and -0.787254). Not met: a stretch made by re-joining costs nothing per site. In v20 a uniform scale on the bonds of one direction cost 0.164 lambda^2 per site.

## S2: curvature moves the count

**Kill condition (PLAN).** The change of the count is not proportional to the distance of the cut beyond the five-sided face, or depends on how the cut is drawn by more than a bounded amount.

On the graph of an icosahedron divided 24 times (11520 sites, twelve five-sided faces 24 faces apart), the count of the ball of radius r is 6 r about a flat face, 5 r about a five-sided face, and 6 r - (r - x) for r > x about a face x faces from a five-sided one (x = 1, 2, 3, 4, 6, 8, two places each, no exception). Not met. The count of a cut is lowered by curvature times the distance of the cut beyond it, the same weighting as the first-law value.

Plan note: S2 was planned on a torus with a pair of faces of five and seven sides far apart. Such a pair cannot be made by a few flips, and the icosahedral graphs give isolated five-sided faces exactly, so they were used. Faces of seven sides are not covered.

## S3: the price of curvature

**Kill condition (PLAN).** The geometry cannot move if the price of a pair of defects grows in proportion to their separation.

| | statement | label |
|---|---|---|
| 1 | One flip on a torus (faces 5, 7, 7, 5) costs 0.19 (576 sites) to 0.21 (1296 sites). Moved apart by further flips, the two 5-7 pairs cost 0.208, 0.221, 0.204, 0.210, 0.206, 0.199, 0.199, 0.196, 0.188 at separations 1, 3, ..., 17 (1296 sites): no growth. | Numeric |
| 2 | Twelve five-sided faces on a closed graph of 20 n^2 sites cost 1.233, 0.681, 0.964, 0.943, 0.674, 0.826, 0.776, 0.646, 0.731 for n = 2, 3, 4, 5, 6, 8, 10, 12, 14, against the honeycomb's -0.787299 a site: bounded and falling, on two branches (n a multiple of 3, and not). | Numeric |
| 3 | The control with faces of four and eight sides (done later, `t21_even.py`; two nearby flips make no defect with even faces only, so the graph is built directly): two of each, k apart, cost 0.766, 0.770, 0.769 together for k = 30, 32, 42: no growth. | Numeric |

Not met. Curvature has a fixed price for each defect and is not confined. Whether the price depends on where the energy is, is S4.

## S4: is energy a source for curvature?

**Kill condition (PLAN).** Energy is not a source for curvature if the difference that an excitation makes to the price of a change of the graph has no fixed sign, or is not proportional to the energy, or does not fall with the distance.

| | statement | label |
|---|---|---|
| 1 | Flips with the state held fixed (torus of 1600 sites): the change of the price is local (0.077, 0.029, 0.0055, 0.0012, 0.0004 in shells of one width), and summed over all flips it is -4.00 times the energy of a pair. Any change of the graph is cheaper where the energy is. | Exact numerics |
| 2 | It does not choose the sign of curvature: 45 to 48 per cent of nearby flips are made dearer by a pair; the correlation with the curvature-weighted energy is 0.34 and 0.41, with the slope that makes positive curvature dearer. | Negative |
| 3 | An isolated five-sided face (closed graph of 4500 sites), particle and hole in a trap. Narrowest trap (width 3.3 faces): both levels are lower near the face by 4 to 7 per cent, gone six faces away. Middle trap (5.5): the particle 5 to 7 per cent, the hole -2 to +2. Widest (9.5, two thirds of the spacing of the faces): both higher at the face, by 5 and 10 per cent. | Numeric |

Met in the form set for flips: no fixed sign. For the isolated face this graph was too small to decide, and the measurement was repeated on a larger one.

### S4 decided (`t21_trap.py`)

**Condition (set before the run).** Energy is a source for positive curvature if, for traps at least 5 faces wide and at most a third of the distance between five-sided faces, a particle and a hole are both lower at the five-sided face, by shares that agree within a factor of 1.5, and the effect falls away with the distance.

Closed graph of 11520 sites, five-sided faces 24 apart; shares of the level measured from the edge of its own band.

| | statement | label |
|---|---|---|
| 1 | Trap of width 5.4: particle lower by 0.052, 0.068, 0.077, 0.070, 0.045, 0.020, 0.000 at 0, 1, 2, 4, 6, 8, 12 faces from the five-sided face; hole by 0.049, 0.067, 0.076, 0.070, 0.048, 0.026, 0.006. | Numeric |
| 2 | The share does not depend on the trap: particle 0.052 and 0.056 at the face, 0.077 and 0.078 two faces away, at widths 5.4 and 9.1. | Numeric |
| 3 | The failures move with the size of the graph: the hole loses the effect at 0.38 of the distance between five-sided faces and both at 0.60, at 4500 and at 11520 sites alike. | Numeric |
| 4 | In a trap three faces wide particle and hole differ by a factor of two. | Numeric |

Satisfied. Energy of either sign of charge lowers the price of a five-sided face near it by a share of itself, 0.05 to 0.08, over about two widths.

### S4, faces of seven sides (`t21_seven.py`)

**Condition (set before the run).** Same traps and window. Energy is a source of curvature with a sign if a particle and a hole are both dearer at a seven-sided face than at a flat one. Kill: both are cheaper there, as at a five-sided face.

The graph: the regular map of genus 3 (56 triangles, seven at each of 24 corners), each triangle divided n times, and the graph of the triangles: 56 n² sites, 24 seven-sided faces n apart, no five-sided ones.

| | statement | label |
|---|---|---|
| 1 | Faces − bonds + sites = −4 for every n; 7r faces at distance r from a seven-sided face against 6r from a flat one. | Exact |
| 2 | Price of a seven-sided face: 0.098, 0.091, 0.069, 0.089, 0.088, 0.076, 0.086, 0.085 for n = 1, 2, 3, 4, 5, 6, 8, 10. | Numeric |
| 3 | 18144 sites, traps of width 5.1 and 5.8: a particle is cheaper at the seven-sided face by 0.103 and 0.085 of its energy, a hole by 0.076 and 0.083; falling to under 0.01 at ten faces. | Numeric |
| 4 | The failure in wide traps is at 0.57 of the distance between seven-sided faces at 8064 and at 18144 sites. | Numeric |
| 5 | Five against seven at nearly equal width (mean of particle and hole; faces 0, 1, 2, 4, 6, 8 from the odd face): 0.050, 0.068, 0.076, 0.070, 0.046, 0.023 against 0.090, 0.076, 0.064, 0.043, 0.022, 0.008. | Numeric |

**Kill condition met.** Energy lowers the price of any odd face near it. It is a source of odd faces and not of curvature of one sign. The part with a sign (row 5) is a third of the size, and at the centre it prefers the seven-sided face: the opposite of what the target needs.

### S4, the part with a sign (`t21_torus.py`)

**Condition (set before the run; PLAN Section 9).** With D = share at a five-sided face less share at a seven-sided one, the centre (D at 0) or the ring (mean of D at 4, 6, 8 faces) is real if D has one sign for a particle and for a hole in every trap of the window and is at least twice its resolution. Kill: neither is real.

The graph: a flat torus cut along 2k edges with a 60-degree lozenge of side k glued into the cut. 10 k² sites, two five-sided and two seven-sided faces, k apart. (No torus has just one of each.)

| | statement | label |
|---|---|---|
| 1 | k = 42: 17640 sites, odd faces 5, 5, 7, 7, none nearer than 42 to another, a flat face 42 from all. | Exact |
| 2 | Centre, widths 5.3, 7.3, 8.5, 11.0: particle -0.065, -0.031, -0.010, +0.030; hole -0.001, -0.043, -0.070, -0.123 (resolution at most 0.0006). | Numeric |
| 3 | Ring, same widths: particle +0.001, +0.010, +0.020, +0.044; hole +0.029, +0.016, -0.001, -0.047 (resolution at most 0.005). | Numeric |
| 4 | Not planned: at the centre, continued to width / k = 0 at k = 30, 32, 42, the half-difference of particle and hole goes to -0.158, -0.128, -0.141 and their mean to -0.014, -0.017, -0.020. On the ring the sizes do not agree. | Numeric, extrapolated |

**Kill condition met.** Row 5 of the table above was the mean of a particle and a hole that disagree. Charge, not energy, chooses between five and seven sides. v21 closes as a negative result for this matter (PLAN, way (d)).

### F0, F1 and F4: without a charge (`t21_cone.py`, `t21_even.py`)

**Condition (set before the run; PLAN_F Section 3).** With faces of four and eight sides a particle and a hole have the same levels. D is real if it has one sign in every trap of the window at k = 30, 32 and 42 and is at least twice its resolution.

| | statement | label |
|---|---|---|
| 1 | On a tip of n sides the angular momenta are (6/n)(m - n/4). The level in a trap at the tip depends on the least of them alone; the shares are 0.053, 0.070, 0.089, 0.089 for 5, 7, 4, 8 sides, the same for a particle and a hole. | Exact, then Numeric |
| 2 | Around the face D > 0, the sign of the target, by at least 11 times the resolution. k = 42: +0.056, +0.066, +0.067, +0.059; the cone, with no fit: +0.052, +0.064, +0.068, +0.069. At k = 32 up to 1.8 times the cone. | Numeric |
| 3 | At the face the condition is not met; the values go to zero in narrow traps, as on the cone. | Numeric |
| 4 | D is not proportional to the energy at the same place (missed by 20 to 150 times the resolution), and for massless matter it cannot be: the share depends on distance over width only. | Negative |

**The sign is right and the law is missing.** The difference by charge between five and seven sides is made by the lattice at the face; the ideal cone has none.

## Reproduce

    python3 t21_graph.py                      # a minute; writes results_graph.json
    python3 t21_flat.py                       # a minute; writes results_flat.json
    python3 t21_price.py                      # two minutes; writes results_price.json
    python3 t21_source.py                     # five minutes; writes results_source.json
    python3 t21_trap.py                       # eight minutes, 4 GB; writes results_trap.json
    python3 t21_seven.py                      # 27 minutes, 8 GB; writes results_seven.json
    python3 t21_torus.py                      # about two and a half hours on one core, 10 GB; writes results_torus.json
    python3 t21_cone.py                       # half a minute; writes results_cone.json
    OPENBLAS_NUM_THREADS=1 python3 t21_even.py   # about two hours with one thread, 10 GB; writes results_even.json
