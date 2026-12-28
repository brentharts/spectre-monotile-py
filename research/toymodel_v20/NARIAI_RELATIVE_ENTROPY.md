# toymodel_v20 and the Nariai relative-entropy paper

A reading note. Source read: `nariai_relative_entropy_v15.tex` and `README.md` of
https://github.com/brentharts/NariaiRelativeEntropy at commit `c16d38d`. Only the abstract, Sections 4 (relative entropy,
area variation, the Jackiw–Teitelboim check, what fixes 1/4), 6 and 7 were read; the Python checks of that repository were
not run here. This note does not edit that paper.

## What that paper does, in the terms used here

It carries the modular derivation of the Einstein equations (Jacobson's argument in the form of Dorau and Much) from a
Rindler wedge to the Nariai spacetime, where the horizon is a compact sphere and every quantity is finite. Its chain:

1. The modular Hamiltonian of the wedge is the boost energy: the stress tensor on the horizon weighted by the affine
   distance from the bifurcation surface (the modular weight).
2. For a coherent excitation, and more generally for any excitation made by a unitary of the wedge algebra, the relative
   entropy to the vacuum equals the change of that modular Hamiltonian, exactly, with no entropy difference.
3. The s-wave sector of the geometry is linearized Jackiw–Teitelboim gravity. On the horizon its equation is the linearized
   Raychaudhuri equation: the second derivative of the area (the dilaton) along the horizon is the stress tensor times
   8 pi G. The modular weight is the Green kernel of that second derivative, so with retarded data the change of area has
   magnitude 4 G times the relative entropy.
4. Stated limits: this is the direction "Einstein equations imply the area law"; the coefficient 1/4 defines Newton's
   constant and is not derived; the sign of the change of area depends on boundary conditions (retarded or teleological);
   for mixed states or excitations entangled across the horizon the relation fails by an entropy difference.

## The same chain on the lattice (S7 of toymodel_v20)

| Nariai paper | toymodel_v20 | where |
|---|---|---|
| modular weight (-U) on the horizon | K = c sum_x x h_x: local energy weighted by the distance from the cut; T(x) = 1/(c x) | `t20_heat.py`, checked to 6e-7; c h = 2 K'(1/h) to 1e-5 |
| the Killing normalization fixes the temperature | c -> 2 pi / v at the critical point, v the speed of the excitations | `t20_heat.py`, `t20_critical.py` |
| S_rel = change of K for wedge-local unitaries, exactly | the same for a unitary acting inside the region, at any strength | `t20_relative.py` |
| linearized Raychaudhuri / dilaton equation, modular weight as Green kernel | second difference of S_rel in the position of the cut = c x (energy at the cut) | `t20_relative.py` |
| retarded or teleological data | the region that holds the energy sees it, the other region sees nothing | `t20_relative.py` |
| fails by an entropy difference for mixed states | measured: the change of the free bits against the first-law value, by distance, gapped and critical | `t20_cut.py`, `t20_critical.py` |
| 1/4 defines G | nothing on the lattice fixes the factor between S_rel and an area | no-go, same reason |
| finite area of the compact horizon | finite chain; in two dimensions an area law with half a bit per meeting pair cut (graph state) | `t20_area.py` |

## What the lattice adds

1. **Two candidates for "area", and they separate.** The paper's Discussion says the only entropy it uses is relational,
   because on a type III algebra there is no von Neumann entropy of a region. On a lattice there is one: the free bits
   across the cut, which S6 found to be counted on the boundary. In a gapped state the free bits do not change when
   energy is added at a distance (`t20_cut.py`), while the relative entropy does, and it is what obeys the field equation
   (`t20_relative.py`). So the step "the geometry responds with a change of area of magnitude 4 G S_rel" cannot be read on
   a gapped lattice as "a count at the boundary changes".
2. **Where the two meet.** At the critical point, for small mixed perturbations as large as they are far, the change of
   the free bits reaches the first-law value at every distance (`t20_critical.py`). There S_rel is the small remainder.
   For unitary excitations it is the other way round at every coupling: the free bits do not change at all and S_rel is
   everything. The continuum statement lives in the second regime.
3. **A finite pure system has a restriction with no continuum counterpart.** A region of n sites facing m < n sites has
   n - m exactly pure modes, and a unitary that reaches them has infinite relative entropy (`t20_relative.py`). The
   lattice statements hold for a region no larger than what it faces, and become exact as the chain grows: on 72
   sites S_rel equals the first-law value to 1e-16 at distance 2 and 2.8e-4 at distance 12.
4. **Stabilizer states have no modular weight.** The reduced state is flat, K is a constant, and neither quantity
   responds to energy (`t20_heat.py`). Everything before S7 in v20 is in that world.

## A back-reaction on the lattice (`t20_backreaction.py`)

The question at the end of this note, tried in the smallest form: a classical static link variable on every bond,
elastic and massless. If it multiplies the whole local energy (a lapse), the matter can give it no mass (a uniform lapse
changes no state), and its value at a cut equals (lam / K c) times the relative entropy of the region, to 4e-6 at distances
5 to 70. If it scales only the agreement term, the matter gives it a mass and it does not. The coefficient lam / (K c) is
free, as 1/4 G is in the paper; the vacuum energy has to be removed by a counterterm; the retarded data are chosen.

The same constant then appears twice more (`t20_fall.py`): two excitations attract with (g / 2) E_1 E_2, g = lam^2 / K,
and a slow packet falls toward energy with its rest energy as its weight. This is the lattice counterpart, in one
dimension and at first order, of the paper's check that one Newton constant governs the horizon and infinity.

## What the paper has that the lattice does not

A geometry that responds (the dilaton equation is derived from the Einstein–Hilbert action, not from the state); the
Wald-entropy and Deser–Tekin checks that one Newton constant governs horizon and infinity; the instability and its
window. None of these has a lattice counterpart in v20.

## A question this raises for both

If the area is the count of free bits (v20, S6), then energy at a distance changes it only in a scale-free state. If the
area is whatever S_rel is a quarter of the change of (the modular derivations), then on a lattice it is not a count of
anything at the boundary. A lattice model in which the two agree would need the excitation to change the entanglement
across the cut by its relative entropy; for a unitary inside the region that is impossible, since it changes no
entanglement across the cut at all. So the agreement, if it exists, has to come from the back-reaction, that is from a
dynamics of the links themselves, which v20 does not have.
