# toymodel_v14: time asymmetry on the register

Plan: `PLAN.md`. Uses the modules of `../toymodel_v13` by path. Labels as in v13.

| script | stage | content | checks | result file |
|---|---|---|---|---|
| `t14_orientation.py` | S1 | tilings of a non-orientable surface through its double cover; rim modes of the level-2 model and their direction | 2 | `results_orientation.json` |
| `t14_echo.py` | S3 | level statistics, Krylov growth and the Loschmidt echo on the 12-bit register and on the gauged octahedron | 3 | `results_echo.json` |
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

## S3: echo and Krylov growth (reference: Wolfson, arXiv:2511.03843)

The reference attributes irreversibility to inaccessibility: the reversed state exists but cannot be selected after a critical time that grows only as the logarithm of the resolution, and it predicts a sigmoid echo. Two models with 4096 states each were tested exactly: **GEO**, the 12 bits of the icosahedral register (`Gamma = g = J = 1`), and **GAUGE**, the gauged octahedron in the flux basis (`Gamma = 1`, `g = 0.5`, `J = 1`, `K = 0.4`, `kappa = 0.3`).

| | GEO (bits only) | GAUGE (gauged links) |
|---|---|---|
| levels in the fully symmetric sector | 82 | 144 |
| spacing ratio `<r>` (Poisson 0.386, random-matrix 0.531) | 0.470 +- 0.032 | **0.546 +- 0.027** |
| Lanczos `b_n` of a local operator, `n` = 1 to 12 | 2.0, 1.9, 2.3, 4.2, 4.4, 5.6, 6.0, 7.1, 7.4, 8.6, 8.6, 10.1 | 2.3, 2.9, 4.7, 8.0, 9.7, 10.7, 12.5, 13.4, 14.0, 14.4, 15.5, 16.5 |
| initial slope of `b_n` | 0.71 (still rising at `n` = 20) | 1.21 (to `n` = 13, then flat near `||H||` = 17.2) |
| echo half-life at `eps` = 0.1, 0.2, 0.5, 1 | not reached, 25.7, 7.5, 3.5 | 21.1, 7.5, 2.0, 0.85 |
| half-life law `t_half ~ eps^-p` | `p` = 1.24 (3 points) | **`p` = 1.40** (4 points, rms 0.05 in the logarithm) |
| half-life law `t_half ~ ln(1/eps)` | relative rms 0.45 | relative rms 1.67 |

* **The gauged model is chaotic by the usual test, the bit register is in between (Numeric).** In the sector invariant under all 48 symmetries of the octahedron the spacing ratio is at the random-matrix value; for the 12 bits (120 symmetries, 82 levels) it lies between the two limits, and its echo has revivals (at `eps = 1` it falls below one half and returns to 0.8), so no decay law is quoted for it beyond the half-lives.
* **Krylov growth.** The Lanczos coefficients of a link's flux grow about linearly, slope 1.21, until they saturate near the norm of the Hamiltonian after 13 steps: the operator space of 12 links is exhausted quickly. For a static Hamiltonian `b_n(-L) = b_n(L)` identically (checked), so the reference's equality of forward and backward growth holds here trivially and distinguishes nothing.
* **The echo of the gauged model is fitted best by a broad sigmoid, and its time scale is a power of the error, not a logarithm.** Reversing with one pair-move coupling off by `eps`, the echo is better fitted by the reference's sigmoid than by a Gaussian or an exponential for `eps <= 0.5` (rms 0.003 to 0.018 against 0.03 to 0.08; the sigmoid has two parameters, the others one), and by a Gaussian at `eps = 1`. The fitted sigmoid is broad, not a threshold: its width exceeds its centre for `eps <= 0.2` (centre 8.6, width 26.6 at `eps = 0.1`) and is equal to it at `eps = 0.5`. The half-life falls as `eps^-1.40`, between the perturbative `eps^-1` and the golden-rule `eps^-2`; a logarithmic law is excluded on this range.

**Reading.** The model shows the ordinary sensitivity of a small chaotic system to an imperfect reversal, with no threshold that is independent of the error. The logarithmic critical time of the reference belongs to a semiclassical regime with a Lyapunov exponent and a resolution scale; 4096 states have neither (the Krylov sequence ends after about 13 steps). So S3 gives **no operational arrow** on registers of this size: a **Negative** for the reference's mechanism here, not for the reference. What could change it is size (the registers of v13 on larger triangulations, where exact echoes are out of reach and a Krylov or tensor-network method would be needed).

## Not done

S4 (whether anything in the tiling fixes the sign of the flux), and larger registers for S3. The references were read from their arXiv abstract pages and from machine summaries of the HTML of two of them, not in full; the statements about them in `PLAN.md` should be checked against the papers before they are quoted.
