# toymodel_v19: the field gets a state of its own

Plan: `PLAN.md` (revision 1). Labels as in v2 to v18: **Exact**, **Numeric**, **Negative**, **Definition**, **Argument**, **Hypothesis**. Every module runs its own checks with `--tests-only` and imports `research/toymodel_v18`.

| module | stage | what it does | tests | results |
|---|---|---|---|---|
| `t19_walls.py` | S0 | the walls of v18 as tests: the baseline for v19 | 4 | `results_walls.json` |
| `t19_field.py` | S1 | the record as the source of a wave equation; the kernel that follows; one diamond and the strip | 5 | `results_field.json` |
| `t19_traj.py` | S2 | one diamond and its field on trajectories: S1's formula, the front, the energy ledger | 4 | `results_traj.json` |
| `t19_moving.py` | S3 | a moving body and the field: no friction below the field's speed, a rest frame, no third law | 4 | `results_moving.json` |

## S0: the walls of v18 as tests (`t19_walls.py`)

Recomputed from v18's rate equations in seconds: the rigid delay (0.153 per diamond at d = 0.4; 1.284 with no delay), W2 (over a band of ratio 10 no kernel reaches p = 0.42; on the strip a spread is no colder than a sharp delay), W3 (a delay growing by 0.4 per site leaves the strip at 1.126; the local rule at 0.504). W1 and W4 need v18's trajectories: `--full` runs v18's own tests for them (8 minutes).

## S1: the kernel, derived (`t19_field.py`)

The record of site j is the source of a classical field on the triangular lattice, φ″ = −c²Lφ + (c²G/4) Σ_j q_j Y′_j, and the matter feels the field. In frequency the record of j acts on k through V_jk(w) = −(G/8) F_|j−k|(w/c), with F_k(x) = q_0 (L − (x + i0)²)⁻¹ q_k. This replaces the chosen delays of v18.

- **Exact numerics.** The static limit is v18's kernel: F_k(0) = 0.56401, −0.24396, −0.03023, −0.00531. With c → ∞ this is Rule D with v18's sourced field.
- **Correction to the plan.** A mass for the field is a cut at long range, 1/(L + m²/c²). v18's smearing is a cut at short range, 1/(L(1 + ℓ²L)²). The field is massless and ℓ stays a size of the body.
- **Numeric: one diamond.** p(w) = 2 Im φ/(1 + |φ|²):

| w/c | 0.2 | 0.4 | 0.7 | 1.0 | 1.5 | 2.0 | 2.5 | 2.9 | 3.3 |
|---|---|---|---|---|---|---|---|---|---|
| p | 0.001 | 0.002 | 0.007 | 0.023 | 0.088 | 0.195 | 0.264 | 0.187 | 0.017 |

  The largest is 0.264 at w = 2.5c, just below the top of the lattice's band, and p is never negative. For w well below c the field answers at once and in phase.
- **Negative: the strip is hot for every speed.**

| c | 0.3 | 0.5 | 0.8 | 1 | 1.3 | 2 | 3 | 5 | 20 |
|---|---|---|---|---|---|---|---|---|---|
| steady energy per diamond | 1.222 | 1.061 | 1.094 | 1.096 | 1.099 | 1.168 | 1.233 | 1.278 | 1.287 |

  With no delay at all: 1.288. v18's rigid delay: 0.153. A stronger measurement gives 0.904 at best; the local rule 0.979 at best.
- **Numeric: a larger body.** With a smearing length ℓ = 0, 0.5, 1, 2, 4 the largest p for one diamond is 0.273, 0.424, 0.573, 0.707, 0.790, always near w = 2.3 to 2.5 c; the strip's least energy is 1.050, 0.999, 0.973, 0.940, 0.839.
- **Numeric: the cut.** F is computed on a torus with a small damping η. η = 0.05 and 0.02 on a torus of 512 against 0.01 on 1024 change the strip's energies by up to 0.09 and 0.025.

**Reading.** The kernel that a field equation gives is signed and causal, and it is the wrong kernel for friction: nearly instantaneous and reactive, because the body is small against the wavelength and its field is a static field that follows it. v18's cooling used a delay with nothing to carry it. W2 and W3 are not escaped by a wave equation. What a field with a state still offers is momentum and causality (S2, S3), and a place for energy to go, which S1 says is small.

## S2: the field on trajectories (`t19_traj.py`)

One state vector for the diamond and one field configuration for each history. The field is damped at 2ηc, which stands for the field leaving and is S1's iη, so S1's formula on the same torus is the prediction (g = 1, G = 0.4, η = 0.08, torus of 32, 150 histories).

- **Numeric.** S1's formula with the field carried along: ⟨X⟩ = 0.220, 0.261, 0.068 at c = 0.69, 0.8, 2.0 against 0.261, 0.327, 0.049. The first two fall short by 16% and 20%, as a rule of this strength did in v18.
- **Numeric (R3).** The diamond is flipped in one of two histories with the same noise. The bulk of the change in the field arrives at the wave speed c√(3/2): a tenth of its later size at t = 6.1, 12.0, 16.3 for r = 6, 10, 14 (r over the speed: 6.1, 10.2, 14.3). Ahead of it there are tails: at a quarter of r/c the change is 3e-6, 1e-9, 4e-13 of its later size. A front, not an exact zero.
- **Exact and Numeric (R4).** The record drives the field with white noise at a power P = c⁴G/(λM₀) per diamond, whatever the diamond does: 0.160, 0.290, 11.35 at the three speeds, and the damping takes out 0.155, 0.290, 11.37. The energy held by the field is 1.40, 2.27, 35.6. The energy in the region is stationary (D5); what leaves is the noise of the record, and it grows as c⁴.

**Reading.** The field with a state has a front and meets R4 in the sense of D5. The price is the radiated power, fixed by G, c and the strength of the measurement and independent of the matter's state: the diffusion of the field that goes with the decoherence of the matter.

## S3: a body that moves (`t19_moving.py`)

v18's Result 24 named its own way out: a field with a state that carries the momentum. A free body of mass m on a ring, a field of speed c on the same ring, the rule of S1 mode by mode. A kick of momentum ±q changes the body's energy by w = ±qv + q²/2m and the field answers with f(w) = 1/(1 − (w/cq)²). Rates only.

- **Argument, Exact numerics.** A body in uniform motion below the field's speed does not radiate: Im f = 0. So there is no friction at all, and the body heats without bound as under Rule D.
- **Numeric.** The noise that the field carries back is stronger by γ⁴ for a moving body, so the diffusion depends on the frame at second order: D(v)/D(0) = (1 + γ⁴)/2 = 1.010, 1.043, 1.209, 1.721 at v/c = 0.1, 0.2, 0.4, 0.6 (heavy body, to 0.001).
- **Negative.** The mean momentum drifts forward at A = (2vγ⁶/(mc²λ)) Σ q²C_q: first order in v, and proportional to 1/m (measured ratio 20.3 for masses 5 and 100, against 20). A master equation moves the mean at 1.02 of it.
- **Argument.** Momentum is not kept. The field's force on the body and the body's signal in the field's source obey the third law; the noise of the record is in the source and comes from no body.
- **Exact numerics.** c → ∞ is Rule D: no dependence on v, no drift.

**Reading.** Negative for Q7 with this field. The trade-off of Result 24 stands: unbounded heating, a rest frame at first order in the drift, an acceleration that depends on the mass. The defect and the missing third law have one origin: the field is sourced by a record, not by the matter. A field sourced by the matter keeps momentum, and is then quantum (the other side of D1) or sourced by a mean, which signals (v18 Result 6(iii)).

## Where v19 stands

| question | answer so far |
|---|---|
| does a field with its own equation supply v18's delay | no: the strip is hot for every speed (S1) |
| is the smearing length the range of the field | no: a mass cuts long range, ℓ cuts short range (S1) |
| causality | a front at the wave speed, with tails ahead that fall fast with distance (S2) |
| energy | stationary in a region; the record's noise is radiated at c⁴G/(λM₀) per diamond (S2) |
| momentum, the trade-off of Result 24 | stands: no friction below the field's speed, a first-order drift that goes as 1/m, no third law for the record's noise (S3) |
| the gate toward a metric theory (PLAN Section 8) | not passed by the classical field sourced by a record |

## Reproduce

    python3 t19_walls.py                      # seconds; writes results_walls.json  (--full: 8 minutes more)
    python3 t19_field.py                      # 2 minutes; writes results_field.json
    python3 t19_traj.py                       # 6 minutes; writes results_traj.json
    python3 t19_moving.py                     # seconds; writes results_moving.json
