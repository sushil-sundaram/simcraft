# P3.3 Load cases, limits and heat in topology optimisation

Built on the go-ahead "Yes, build P3.3" of 2026-12-23. The choices below were made while building and have
not been reviewed one by one.

## Why
"Stiffest at 20 % of the material" is the wrong question for a robot part. The question is "how light can it
be and still survive every situation it meets". That needs loads that do not act together, limits, and heat.

## What
- **Load cases.** A load can carry a `case` name. Same name: act together. No name: in every case. Supports
  are shared. `load_cases` changes a case's weight or gives it a uniform part temperature.
- **Limits** (`limits`): stress or safety factor, movement of faces, first natural frequency, temperature.
  With limits the goal is the lightest shape; a `volume_fraction` beside them is an error.
- **Heat.** Steady Thermal: best heat path at a volume fraction, or lightest under a temperature. Thermal
  Stress: conduction and stress solved together in each iteration.
- **Judged on what is exported.** The solid elements are solved as a mesh of their own with the ordinary
  solvers. Those values are reported, and in a batch run each limit is a check.

## How
- Without limits, temperatures or heat the old optimiser runs unchanged (weighted sum of the cases).
- Otherwise: method of moving asymptotes (`src/mma.rs`), density filter, and a projection that sharpens in
  steps. Stress uses a p-norm (P = 8) with relaxation; the three lowest modes are constrained together so
  that they may swap; sensitivities are adjoint and tested against finite differences (`src/limits.rs`).
- A smooth estimate and the finished shape differ. After converging, the cut between solid and empty is
  searched for the lightest shape that passes, the estimates are corrected by what was found, and the
  optimiser continues, at most three times. The lightest passing shape is kept, else the least bad one.
- One matrix now serves many right-hand sides, so the direct solver was made parallel. All analyses use it.

## Approaches
1. **MMA with adjoint gradients** (chosen): handles any mix of limits.
2. Optimality criteria plus a search over the volume fraction: simple, but a stiffest shape is not a
   low-stress one, and it cannot trade limits against each other.
3. Level set: smooth edges, but a new mesh description throughout. Smoothing belongs to P3.5.

## Not included
Buckling, fatigue, plasticity, contacts and bolt pretension with limits, radiation, cooling of new inner
surfaces, manufacturing limits (P3.4), smooth output (P3.5).
