# toymodel_v14: time asymmetry on the register

Plan: `PLAN.md`. Uses the modules of `../toymodel_v13` by path. Labels as in v13.

| script | stage | content | checks | result file |
|---|---|---|---|---|
| `t14_orientation.py` | S1 | tilings of a non-orientable surface through its double cover; rim modes of the level-2 model and their direction | 2 | `results_orientation.json` |
| `t14_friend.py` | S2 | the timelike Wigner's-friend inequality on the gauged K4 register | 1 | `results_friend.json` |

## S1: orientation and a one-way flux (reference: Castagnino, Lara, Lombardi, quant-ph/0211162)

The reference makes the arrow of time a global, geometric property that needs orientability, and locates its local expression in a one-way energy flux. The model's analogue is spatial; what was computed:

**(a) The register needs an orientable surface (Exact).** A hat tiling of a non-orientable surface is a tiling of its orientation double cover that the covering map `iota` sends to itself, and `iota` turns each hat into a hat of the other hand. For the 6-vertex projective plane the cover is the icosahedron and `iota` the antipodal map (free on the 92 vertices and 180 triangles of the subdivision). All 8192 tilings of both hands were enumerated (4096 per hand; the hands never mix): `iota` maps every one to a tiling of the other hand and **none to itself**. So the projective plane carries no register. The general statement follows wherever tilings are one-handed, which holds on all eight surfaces of v13.

**(b) The flux shows as a one-way current on a boundary (Numeric).** The uniform flux of the level-2 model presupposes an orientation of the faces. On the icosahedral `(n, 0)` sphere with a cap removed in its flat region, the single-particle Hamiltonian `h = iA` has modes inside the bulk gap (1.73), 90 to 94% of whose weight is on the rim. A real wave packet started on one rim site and projected on these modes travels around the rim in one direction:

| sphere | sites kept | rim sites | modes with `|E| < 1.5` | angular rate, flux + | flux - | speed along the rim |
|---|---|---|---|---|---|---|
| `(8, 0)`, cap of depth 3 | 605 | 24 | 7 | -0.4910 | +0.4911 | 1.88 sites per unit time |
| `(12, 0)`, depth 4 | 1381 | 30 | 7 | -0.4028 | +0.4025 | 1.92 |
| `(16, 0)`, depth 5 | 2471 | 36 | 9 | -0.3297 | +0.3297 | 1.89 |

The speed is the same at the three sizes, and reversing the flux (`A -> -A`, which is complex conjugation `K`) reverses the direction. That the direction reverses is automatic, since `-h` generates the reversed evolution; the content is that the motion is one-way at all. So the model has a local `K`-odd flux, on boundaries such as a seam, and its direction is the sign of the level-2 flux. This expresses that sign; it does not select it.

## S2: are tilings absolute events? (reference: Mukherjee and Hance, arXiv:2510.26562)

In the gauged model the Gauss law writes every bit into the fluxes of its links, so the matter is a standing record of the geometry: the friend of the scenario. On K4 (64 physical states), exactly:

* **The conjugate of a bit touches a neighbour.** A product of pair moves anticommutes with `Z_p` iff it has an odd number of moves at `p`; the simplest, `Y_pq`, also anticommutes with `Z_q` and commutes with the other bits. There is no gauge-invariant operator conjugate to one bit alone on a closed surface (v13, S1).
* **With a pair move the inequality is violated as for a qubit.** `A_0 = Z_p`, `A_1 = Y_pq`, `B = (A_0 +- A_1) / sqrt 2`, preparations that do not signal in time: `S = 2 sqrt 2`.
* **With tilings only it is not.** Observables that are functions of the tiling commute, and each configuration contributes exactly 2 in absolute value; `|S| <= 2` (20,000 random choices reach 1.0).
* **The record matters.** If the bit is copied into an outside memory that is kept, the conjugate observable is dephased and `S = sqrt 2`; if the copy is undone, `S = 2 sqrt 2` again.

So the absoluteness of the tiling holds for observers who see tilings, and fails by the standard margin for one who can apply a pair move. This is the algebra of one logical qubit `(Z_p, Y_pq)` inside the register and adds no dynamics; its use is to say which of the reference's assumptions the model is positioned to test (absoluteness, through who has access to pair moves), and that the Gauss law does not by itself make geometry classical.

## Not done

S3 (echo and Krylov growth, after Wolfson, arXiv:2511.03843) and S4 (whether anything in the tiling fixes the sign of the flux). The references were read from their arXiv abstract pages and from machine summaries of the HTML of two of them, not in full; the statements about them in `PLAN.md` should be checked against the papers before they are quoted.
