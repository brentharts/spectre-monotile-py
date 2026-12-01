# Structural Gaps and Pathways toward Boundary Bounds on Entanglement on Monotile Surfaces

**Companion Note to:** *Gauging the Monotile: Cone-Point Registers, a Gauss Law, and Boundary Bounds on Entanglement* (`quantgravbits_arealaw.tex`; Hartshorn & Romanov, 2026), earlier titled *Mirror and Time-Reversal Chirality: Curvature Bits and Boundary Entanglement on Monotile Surfaces*

**Revised November 29, 2026**, after the exact checks of [`toymodel_v13`](toymodel_v13/README.md) (51 tests). Section 1a says what changed; the pathway sections are marked *checked*, *corrected* or *conditional*.

**Revised December 1, 2026**, after [`toymodel_v14`](toymodel_v14/README.md) (31 tests) and the overlap notes of the `spectre` repository ([`OVERLAP.md`](https://github.com/brentharts/spectre/blob/master/OVERLAP.md)). Section 1b says what they add. No pathway changes status; the three `.tex` notes carry a dated status paragraph each, and the manuscript has a new Appendix G.

---

## 1. Executive Summary

The discrete quantum-geometry framework built on the Hat and Spectre aperiodic monotiles successfully derives kinematic state spaces, elementary flip operators, dipolar matter couplings, and distinct spatial versus time-reversal chiralities directly from tiling combinatorics [1, 2]. However, evaluating the model against the structural requirements of a complete theory of quantum gravity reveals six foundational gaps—most notably the absence of dynamical curvature, fixed external coupling scales, and volume-law entanglement scaling in the classical and matter sectors.

This document catalogues those open structural deficits and lays out three routes toward a boundary bound on entanglement ($S(A) \le c\,|\partial A|$) from existing results in the framework. None of the three is a derived area law: one has been checked on small graphs, two are conditional arguments.
1. **The Low-Level Skein / Majorana Scaling Route** (extending Result 13 via the Harper–Samuelson puncture tower [3]).
2. **The Edge-Slot Gauss-Law Gauge Route** (promoting the classical edge occupancy $n_e$ to a local $\mathbb{Z}_2$ or $SU(2)_k$ gauge constraint).
3. **The Boundary-Anchored Phason Ribbon Route** (connecting planar phason defects to Chandrasekaran's null-cone corner modes [4]).

---

## 1a. Status after the checks (November 29, 2026)

| Item | Status | What the computation says |
|---|---|---|
| Pathway 2, Gauss law: state count | **corrected** | `2^|E|` physical states (`2^30` on the icosahedron), not `2^(|E|+1)` |
| Pathway 2: gauge-invariant move | **corrected** | a single ring flip cannot be dressed on a closed surface; the move is the pair hopping `X_p tau^z_pq X_q`; the dipole term must use `tau^x tau^x` |
| Pathway 2: geometry-matter entanglement | **checked** | equals the Shannon entropy of the tiling distribution in every physical state (kinematic) |
| Pathway 2: boundary bound | **corrected** | for a region *with its bits*, `S <= |dR| ln 2` and `(|dR| - 1) ln 2` per charge sector, in ground states on K4 and the octahedron; false for random physical states and for the links alone |
| Pathway 1: no zero modes from odd degrees | **corrected** | `det A = (perfect matchings)^2` (Kasteleyn); odd degrees are not the criterion |
| Pathway 1: gap independent of `N` | **checked numerically** | on icosahedral, octahedral and tetrahedral families up to 4002 sites the gap converges to 1.52 to 1.73 and the entropy of balls is 0.073 nats per cut edge with a volume term below 0.0003 per site |
| Pathway 1: the quadratic model as the skein Hamiltonian of a general `G` | **conditional** | derived only for the icosahedron |
| Pair rule on a general register | **checked** | a pair on the edge `pq` iff both bits are 0, in every tiling of eight surfaces |
| Couplings on a general register | **defined and computed** | with exact geodesics of the flat kite metric (a definition; v12 used the round sphere) every register is frustrated, `f` = 0.22 to 0.36; the icosahedron gives 0.363, as v12 |
| Pathway 3: ribbons | **conditional** | nothing computed; no Hilbert space of ribbon states is defined |
| Gap 2.1: no family of substrates | **partly closed** | the (3, 0) subdivision of any triangulated surface, with its vertices open, carries exactly `2^V` hat tilings (eight surfaces, genus 0 to 2); the holes do not move |
| New | **checked** | hats tile around cone points of 480 and 540 degrees with both hands; never around a tile centre with an odd number of kites; no hole-free tiling of square-and-hexagon spheres (`T <= 37`) |
| New | **checked** | a cone point replaced by a gap absorbs flux and makes single ring flips gauge-invariant; in the puncture model it leaves an unpaired Majorana |

---

## 1b. Status after `toymodel_v14` (December 1, 2026)

v14 asked the question of gap 2.3: is there anything that distinguishes a direction of time? Labels as in v14: **Exact**, **Numeric**, **Counted**, **Negative**, **Definition**.

| Item | Status | What the computation says |
|---|---|---|
| Gap 2.3: an arrow of time | **Negative**, with one positive residue | what is directed is a record that grows (the order of the substitution, S5; the nesting of overlaps); no dynamics distinguishes the directions (S7: the backward circuit is exactly the inverse; S8: every knot found equals its reverse; S3: no threshold in the echo) |
| The register and orientation (S1) | **Exact** | on the 6-vertex projective plane none of the 8192 hat tilings of both hands is invariant under the antipodal map: the register exists only on orientable surfaces |
| Pathway 1: surfaces with a rim (S1) | **Numeric** | 7 to 9 modes inside the bulk gap on the rim of a cap, with a one-way current whose direction is the sign of the flux; the uniform-gap hypothesis is about closed surfaces |
| Pathway 1: the sign of the flux (S7) | **Negative** | the order of the substitution gives the tile graph no stable sign (+0.15, +0.01, -0.08, +0.11 at levels 2 to 5) |
| Pathway 2: tilings as records (S2) | **Exact on K4** | the conjugate of a bit is the pair move and touches a neighbour; with it the timelike Wigner's-friend correlator reaches 2 sqrt 2, with tilings alone at most 2 |
| Pathway 2: the gauged octahedron (S3) | **Numeric** | random-matrix level statistics (0.546 +- 0.027); echo half-life falls as eps^-1.40 |
| Pathway 3: a counted perimeter effect (S6) | **Counted** | composing a disc into supertiles drops a collar whose share is close to 7 / radius (tile edges); a count of tiles, not an entropy of a state |
| New: two levels have opposite hands (`OVERLAP.md`) | **Exact per level** | the substitution mirrors at every step; the overlap of level k and level k+1 splits into a mirror-symmetric paired part and an unpaired part (about half of the older level), and `R(O_k)` is contained in `O_(k+1)` |
| New: a vector on the overlap (S9) | **Negative** | zero along the axis on the paired part (Exact), but a boundary term that falls per unit area and points to where the patch grows |
| New: a window of the overlap is an address (S11) | **Counted** | every disc of the overlap occurs once (19035 of 19035); plug-in entropies measure the number of positions, one bit per doubling of the sample |
| New: the reason (S14) | **Numeric**; exact for the mirror | each level lies within 3.79 of a plane `x* = c' conj(x)` in the lift to `Z[zeta_12]`, `c'` = 0.1637 -+ 0.4911 i; the mirror conjugates `c'`; the pose of a new tile on an old one drifts by 0.98 per tile edge (R2 0.9997) and gives the position to 7.6 edges |
| Pathway 3: what this changes | **conditional, with one more assumption** | two levels differ by a uniform phason *strain*, not a step, and it does not resolve into ribbons; the bound needs a restriction on the admissible phason field. The protocol must count distinct configurations before estimating an entropy from samples |

Open after v14: a derivation of `c'` (is `abs(c')^2` equal to `2 - sqrt 3` = 0.26795? it is 0.26793 at level 6); stages S10, S12, S13, S15 of [`toymodel_v14/OVERLAP_DIRECTIONS.md`](toymodel_v14/OVERLAP_DIRECTIONS.md).

---

## 2. Diagnostic: What the Current Theory Is Missing

While Appendix A of the manuscript identifies specific open technical problems (closing the composition-radius proof in Result 2, deriving coupling scales, and finding closed substrates with movable cone points), stepping back to view the model as a candidate theory of quantum gravity highlights six broader structural requirements that remain unfulfilled:

### 2.1 Dynamical Curvature and Scalable Topology (The Substrate Gap)
* **Pinned Cone Points:** On the Goldberg sphere $GP(3,0)$, the 12 cone points of deficit $60^\circ$ are rigidly fixed by the underlying hexagonal/pentagonal kite grid. Ring flips ($X_p$) alter vertex valences and edge counts locally, but they never transport curvature defects across the surface.
* **Lack of a Continuum / Thermodynamic Limit:** Exhaustive search confirms that $GP(3,0)$ is the *only* odd-$T$ Goldberg sphere ($T \le 39$) admitting a hat tiling, and self-folded Spectre patches stall at 15 tiles (with at most 3 pair qubits) due to boundary angle mismatches ($270^\circ$ vs. $\le 90^\circ$).
* **Update (partly closed):** a systematic family now exists for the hat. For any closed oriented triangulated surface $G$, cutting each triangle into nine and leaving the tiles at the vertices of $G$ open gives exactly $2^{|V(G)|}$ one-handed hat tilings with vertex count $7|F(G)| - \sum_{\langle pq\rangle}\sigma_p\sigma_q$ (eight surfaces tested, up to 14 bits, genus 0 to 2, holes of 3 to 10 kites). So the number of cone points is no longer limited to 12. The pair rule and the dipole couplings are now also defined and computed on these registers (status table). What remains open is the *movable* part: the holes are fixed.

### 2.2 Endogenous Coupling Scales
* Rigid-hat elasticity successfully determines the geometry bias $g$ and the chiral four-bit coupling $\lambda$ up to an overall elastic modulus $K$ (with $\lambda / g_{\text{el}} = 1.5 \times 10^{-6}$).
* However, the modulus $K$ itself, the ring-flip amplitude $\Gamma$, the dipolar matter coupling $\kappa$, and the skein deformation level $k$ remain free parameters chosen by hand rather than emerging from tiling frequencies, window geometry, or inflation ratios ($\lambda^2 = 4 + \sqrt{15}$).

### 2.3 Lorentzian Structure and an Intrinsic Arrow of Time
* Both the planar phason step ($z \mapsto z + \delta e$, which is symmetric under $\delta e \mapsto -\delta e$) and the closed-surface Hamiltonian $H_{\text{joint}}$ (which is strictly real in the tiling basis) are time-reversal invariant.
* Consequently, the model is purely Euclidean/kinematic. Time-reversal symmetry breaking enters only externally when quantizing the puncture space at finite skein level $k$, where choosing the braiding convention fixes the uniform face flux $\Phi = \pm i$ [5, 6].
* **Update (December 1):** tested in `toymodel_v14` and still open. The substitution has an order that can be read only one way (each level's step word is a prefix of the next, and the overlaps of consecutive levels are nested), and composing a finite region forgets while substituting does not; but no dynamics tried distinguishes the two directions, and the tiling gives no rule for the sign of $\Phi$. The overlap of a level with the next adds a centre (the misfit grows with distance from the origin of the construction), not a direction. See Section 1b.

### 2.4 Classical and Semiclassical Gravitational Dynamics
* The framework does not yet recover the Einstein field equations or a Newtonian $1/r$ gravitational potential in any macroscopic limit.
* Moreover, the ground state of the gauge-invariant icosahedral Hamiltonian does not peak around a smooth classical polyhedral geometry: its overlap with the coherent intertwiner of a regular dodecahedron is $6.5 \times 10^{-5}$, orders of magnitude below the $1/132$ overlap expected of a maximally mixed or random singlet state.

### 2.5 Geometric–Matter Backreaction (The Entanglement Deficit)
* In the coupled Hamiltonian $H_{\text{joint}}$, the matter sector acts back on the geometry purely as a classical energetic bias favoring the all-0 tiling (which maximizes available pair slots, $n_e = 1$).
* **Update:** with the vertex Gauss law of Pathway 2 this deficit is removed by construction (the entanglement equals the Shannon entropy of the tiling distribution), which is a property of the constraint, not a dynamical result.
* DMRG calculations (Result 9) show that as the dipole coupling $\kappa$ increases, the entanglement entropy between the geometry register $\sigma$ and the matter register $\tau$ actually *decreases* (falling from $0.023$ bits at $\kappa=0.3$ to $0.001$ bits at $\kappa=4$). In modern semiclassical gravity (e.g., entanglement equilibrium and modular first-law derivations [7]), quantum entanglement across subregions is precisely what sources spacetime curvature.

### 2.6 Technical Proof Gaps in the Planar Sector
* In **Result 2**, the proof that no finite phason cluster exists in the planar Spectre hull $\Omega$ rests on two unproved analytical steps: (i) extracting the exact composition radius $r \le 10$ from the hierarchical proof of Smith et al. [1] for arbitrary non-substitution tilings, and (ii) lifting the unique-filling hole theorem from base tiles (336 classes at radius $17.1$) to arbitrary supertile levels.

---

## 3. Three Pathways to an Entanglement Area Law

To bridge the gap between discrete tiling combinatorics and semiclassical gravitational thermodynamics, the entanglement entropy $S(R)$ of a spatial subregion $R$ must scale with the size of its boundary $|\partial R|$ rather than its bulk volume $|R|$. Below are three mechanisms latent within the equations, with their status after the checks.

---

### Pathway 1: Exploiting Low-Level Skein Quantization ($k = 2$) and the Puncture Tower (*conditional*)

#### Mathematical Mechanism
In **Result 13**, fitting the ground-state entanglement entropy across all 2,047 bipartitions of the 12 cone points on the icosahedron yields:
$$S(R) \approx \alpha_k |\partial R| + \beta_k |R| + \gamma_k$$
In the classical $SU(2)$ Heisenberg limit ($k \to \infty$), high connectivity ($z=5$) and long-range singlet correlations produce a dominant volume term ($\beta_\infty \approx 0.216$ against $\alpha_\infty \approx 0.113$). However, as the skein deformation parameter $A = i e^{i\pi/(2k+4)}$ is tuned down to **$k = 2$** ($d_2 = 2\cos(\pi/4) = \sqrt{2}$), the volume coefficient collapses by nearly an order of magnitude while the boundary term remains robust:
$$\alpha_2 \approx 0.068 \text{ nats per cut edge}, \qquad \beta_2 \approx 0.025 \text{ nats per cone point} \quad (R^2 = 0.995).$$

This suppression occurs because at $k = 2$, the Temperley–Lieb generators $\Gamma_{pq} = \frac{2}{\sqrt{2}} e_{pq} - 1$ satisfy a Clifford algebra, mapping the geometric vertex-count Hamiltonian to a **gapped free Majorana fermion system** on the icosahedron with uniform face flux $\Phi = \pm i$ and single-particle excitation gap $\Delta E = \sqrt{5}$ (Result 12; cf. Kitaev [8]):
$$H_2 = -\frac{15}{2} - \frac{i}{2} \sum_{\langle pq \rangle} s_{pq} \gamma_p \gamma_q.$$
Because the ground state is Gaussian with short-range correlations ($\langle i \gamma_p \gamma_q \rangle = s_{pq}/\sqrt{5}$ strictly on nearest-neighbor edges and zero otherwise), the bulk topological fusion multiplicity is quenched, leaving only boundary-edge fermion correlations across $\partial R$.

#### Scaling Up (conditional)
To turn this finite-size suppression on $GP(3,0)$ into a boundary bound as $|R| \to \infty$ one would:
1. **Fix $k$ Small and Finite:** Hold the skein level fixed at $k = 2$ (or small $k \ge 2$) as the number of punctures $N$ grows. In the anyonic entanglement decomposition (Eq. 21 of the manuscript [9]),
   $$S(R) = \sum_c p_c \ln d_c + \sum_c p_c \left[ -\ln p_c + S(\rho_c) \right],$$
   fixing $k$ caps the maximum quantum dimension $d_c$ of any total charge sector $c$ inside $R$, preventing bulk fusion degeneracy from growing extensively with $|R|$.
2. **Extend via the Harper–Samuelson Induction Tower:** Use the Temperley–Lieb induction/restriction algebra ($\text{Res}\,\text{Ind} - \text{Ind}\,\text{Res} = P_0$ [3]) to generate a sequence of planar or higher-genus triangulations with $N \to \infty$ cone points. The registers of the status table give such a family as tilings. Three things are then assumed and untested: that the level-2 skein Hamiltonian on a general triangulation is the quadratic Majorana model with uniform flux (shown only on the icosahedron), that its gap stays bounded below as $N$ grows (the absence of zero modes, which holds iff the triangulation has a perfect matching, does not imply it), and that the graph does not grow too fast. Under these, exponential clustering gives $S(R) = \mathcal{O}(|\partial R|)$; Hastings' area-law theorem itself is one-dimensional and does not apply directly.

---

### Pathway 2: Imposing a Vertex Gauss Law on Edge Pair Qubits (*checked on small graphs, with corrections*)

#### Mathematical Mechanism
In Section 7, the matter sector (pair qubits $\tau_e$ interacting via $W_{AB} \sim r^{-3}$) exhibits volume-law relative entropy because $\tau_e$ lives independently on every active edge ($n_e = 1$) without a local gauge constraint. Meanwhile, on the closed sphere (Section 4), a pair qubit exists on edge $e = \langle pq \rangle$ if and only if both adjacent cone points are in the unflipped state:
$$n_e = (1 - \sigma_p)(1 - \sigma_q).$$

#### Converting Bulk Matter Qubits into Edge Modes
Rather than treating $n_e$ as a passive classical switch, promote the pair qubits $\tau_e$ to **$\mathbb{Z}_2$ (or $SU(2)_k$) gauge link variables** coupled to the cone-point geometry bits $\sigma_p$ via a local Gauss-law projector $G_p = 1$ at every cone point $p$:
$$G_p = (-1)^{1 - \sigma_p} \prod_{e \ni p} \tau_e^x = +1.$$
1. **Physical Interpretation:** A cone point in the excited/unflipped state ($\sigma_p = 0$) carries a unit $\mathbb{Z}_2$ curvature charge that must be screened by the parity of incident pair-qubit flux lines $\tau_e^x$ meeting at $p$.
2. **Boundary Factorization:** Consider a bipartition of the graph into a region $R$ and its complement $\bar{R}$, separated by a cut $\partial R$ consisting of $|\partial R|$ boundary edges. Under the local Gauss law $\prod_{p \in R} G_p = 1$, the total matter flux piercing $\partial R$ is locked to the total geometric charge inside $R$:
   $$\prod_{e \in \partial R} \tau_e^x = (-1)^{\sum_{p \in R} (1 - \sigma_p)}.$$
3. **Resulting Entropy Bound (corrected):** The edge-mode mechanism of lattice gauge theory [10] suggests a bound by the cut. Exact ground states on $K_4$ and the octahedron (54 coupling sets each, every $R$) give, for a region taken *with its cone-point bits*,
   $$S_Q(R) \le (|\partial R| - 1) \ln 2 \ \text{per charge sector}, \qquad S(R) \le |\partial R| \ln 2.$$
   This is not a consequence of the Gauss law alone (a random physical state of the octahedron exceeds $|\partial R| \ln 2$ by 0.57), and it fails for the links alone with the bits traced out (by up to $\ln 2$ in 44 of 54 octahedron ground states). The physical space has $2^{|E|}$ states; the gauge-invariant geometric move is $X_p \tau^z_{pq} X_q$, not a dressed single flip; the dipole term must be $\tau^x\tau^x$.

---

### Pathway 3: Boundary-Anchored Phason Ribbons and Null-Cone Corner Modes (*conditional; nothing computed for ribbon states*)

*Added December 1:* the argument below assumes that a phason deformation of a disc resolves into finitely many ribbons crossing its boundary. The relative phason coordinate of two consecutive substitution levels is a computed counterexample to that as a general statement: it is a uniform strain of 0.98 per tile edge and has no sparse set of defect lines (Section 1b). The bound needs the admissible deformations restricted, for instance to bounded steps.

#### Mathematical Mechanism
In the planar Spectre tiling (Section 3), a global phason step $z \mapsto z + \delta e$ generates infinitely many open ribbons crossing the plane at a density of $\sim 0.017 R$ ribbons through a disc of radius $R$. Along an active ribbon, bump-and-dent pairs are created and destroyed at a constant rate ($0.24$ per unit length), which produces a volume law if global phason fluctuations are integrated over the bulk.

However, **Result 3** gives a local balance (measured on 25 ribbons, not a conservation law of a Hamiltonian):
* Along the interior of any active ribbon, pair creation and pair destruction cancel locally, netting to **within $\pm 2$ of zero** over the ribbon's length.
* A ribbon only changes the net pair count where its tiles sit on the lower edge of the fractal window ($z_y < 0$, Result 4) or where the ribbon terminates.

#### Connection to Chandrasekaran's Capped Causal Diamond
In Section 7, you highlight Chandrasekaran's null-cone quantization [4], where restricting gravitational degrees of freedom to a finite causal diamond $\mathcal{D}$ reduces the physical phase space to radiative modes along null generators dressed by **corner and edge modes on $\partial \mathcal{D}$**. The same subregion restriction can be tried for planar phason flips, by analogy:
1. **Subregion Hilbert Space $\mathcal{H}_A$:** Consider a finite spatial disc $A \subset \mathbb{R}^2$ of radius $R$ and perimeter $|\partial A| = 2\pi R$. By **Result 2**, no finite closed phason cluster exists in the Spectre hull $\Omega$; therefore, any non-trivial phason deformation supported on $A$ must consist of **boundary-anchored ribbons** whose endpoints terminate on $\partial A$.
2. **Bulk Screening / Topological Charge at Endpoints:** Because pair creation and destruction cancel along the interior of each ribbon (Result 3), the bulk qubits inside $A$ undergo a local unitary rearrangement along the ribbon's word $w \in \{s, l, r\}^*$, while the uncompensated pair-creation/destruction dipole charge resides solely at the **piercing points** where the ribbon intersects $\partial A$.
3. **Perimeter Scaling of Piercing Modes:** Since ribbons have a finite transverse spacing (yielding $\sim 0.017 R \propto |\partial A|$ distinct ribbons crossing a disc of radius $R$ at fixed step $\delta$), the number of independent ribbon endpoints anchoring on $\partial A$ scales linearly with the boundary length $|\partial A|$. *If* a Hilbert space of ribbon states is defined in which ribbon interiors act unitarily and each piercing point carries finitely many states, tracing out the exterior gives the counting bound
   $$S(A) \le c \, |\partial A| ,$$
   with $c$ depending on the step $\delta$ (the ribbon count grows with it). The ribbons measured so far are classical configurations; the logarithmic term of the first version is a conjecture.

---

## 4. Concrete Next Steps for Implementation

The following calculations were recommended; their status is given with each.

1. **Exact Diagonalization on Scaled $k=2$ Majorana Graphs:** Construct the Hamiltonian $H_2 = -\frac{i}{2}\sum_{\langle pq \rangle} s_{pq} \gamma_p \gamma_q$ with uniform $\Phi = \pm i$ face flux on higher-genus kite triangulations or Harper–Samuelson inductively grown puncture graphs ($N = 12, 24, 48, \dots$) to test whether $\beta_2 \to 0$ and whether the gap stays open. **Done** for spheres with 4, 6 and 12 cone points up to $N = 4002$ (`toymodel_v13/t13_majorana_gap.py`): the gap stays open and $\beta_2 \to 0$ with $\alpha_2 \approx 0.073$. Not done: higher genus, cone points of negative curvature.
2. **Gauged $H_{\text{joint}}$ on $GP(3,0)$:** Modify Eq. (6) on $GP(3,0)$ by replacing the passive projector $n_e$ with the $\mathbb{Z}_2$ Gauss-law constraint $G_p = (-1)^{1-\sigma_p} \prod_{e \ni p} \tau_e^x = +1$, and re-run the DMRG entanglement calculation (Result 9). **Done exactly on $K_4$ and the octahedron** (`toymodel_v13/t13_entropy.py`), with the corrections of Pathway 2; **not done** on the icosahedron ($2^{30}$ physical states).
3. **Disc-Restricted Ribbon Counting:** Using your existing planar Spectre code (`spectre-monotile-py`), compute the mutual information $I(A : \bar{A})$ for a superposition of phason steps restricted to ribbons intersecting a circular boundary $\partial A$ of varying radius $R \in [20, 100]$, to test linear scaling with $R$. **Not done**; it first needs a definition of the quantum state (an ensemble of classical tilings has a Shannon entropy, not an entanglement entropy). **Added December 1:** it also needs more samples than there are distinct disc configurations at the largest radius; `toymodel_v14/t14_discs.py` shows what happens otherwise (the entropy equals the logarithm of the sample size).
4. **New:** quantum ground states of the joint and gauged models on registers other than the icosahedron (all their terms are now defined); a closed surface on which hats cover a cone point of negative curvature.
5. **New (December 1):** derive the slope `c'` of the lift from the inflation matrix (`lift4d_matrix.py`); the two-level link (S10), the two-layer Majorana model (S12), a soft fidelity under shifts (S13) and the overlap along the Hat-to-Spectre family (S15), all in `toymodel_v14/OVERLAP_DIRECTIONS.md`.

---

## References

1. **Smith, D., Myers, J. S., Kaplan, C. S., & Goodman-Strauss, C.** (2023). *A chiral aperiodic monotile*. arXiv:2305.17743.
2. **Smith, D., Myers, J. S., Kaplan, C. S., & Goodman-Strauss, C.** (2024). *An aperiodic monotile*. Combinatorial Theory, 4(1), #6. arXiv:2303.10798.
3. **Harper, M., & Samuelson, P.** (2025). *The Temperley-Lieb tower and the Weyl algebra*. Journal of the London Mathematical Society, 111(5), e70174.
4. **Chandrasekaran, V.** (2026). *An algebraic quantization of gravity from the null cone*. arXiv:2611.34924v1.
5. **Kauffman, L. H.** (1987). *State models and the Jones polynomial*. Topology, 26(3), 395–407.
6. **Turaev, V. G.** (1991). *Skein quantization of Poisson algebras of loops on surfaces*. Annales Scientifiques de l'École Normale Supérieure, 24(6), 635–704.
7. **Dorau, E., & Much, A.** (2026). *From quantum relative entropy to the semiclassical Einstein equations*. Physical Review Letters, 136, 091602. arXiv:2510.24491.
8. **Kitaev, A.** (2006). *Anyons in an exactly solved model and beyond*. Annals of Physics, 321(1), 2–111.
9. **Verlinde, E.** (1988). *Fusion rules and modular transformations in 2D conformal field theory*. Nuclear Physics B, 300, 360–376.
10. **Donnelly, W.** (2012). *Decomposition of entanglement entropy in lattice gauge theory*. Physical Review D, 85(8), 085004.
