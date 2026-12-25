# P4.5 Loads from motion: build plan

Spec: `docs/superpowers/specs/2026-12-25-phase-4-design.md`, P4.5.

1. `src/motion.rs`: read forces over time (CSV, JSON), solve once per load component, add the stresses up for each moment.
2. Rainflow (ASTM E1049) along the longest way the stress takes at each point; the amplitude of a cycle is the von Mises stress
   of the difference between its ends, its mean the hydrostatic part, so uniaxial stress gives the textbook result.
   Printed layers: the same with pull and shear between layers.
3. Worst moment solved directly as a check; the motion's fastest change against the first natural frequency.
4. Tool `motion_fatigue`, window SOLVE > OVER TIME > Motion, case files, guide, example.
5. robot-studio: a worker that writes the file from the MuJoCo model (its own branch there).

Found on the way: plastics without S-N data were given a metal's estimate (Su + 345 MPa), which made them last for ever.
