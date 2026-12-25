# P4.4 Joint designer: build plan

Spec: `docs/superpowers/specs/2026-12-25-phase-4-design.md`, P4.4.

1. `src/joint.rs`: gears for the torque (lightest per ratio); motor sections solved once and scaled in length and turns (exact in
   2D); bought brushless and stepper motors by datasheet; best trade-offs of mass, temperature and efficiency.
2. Each offered design is solved again finely with its cycle and corrected (current, turns, length) until it holds.
3. `joint_housing`: rooms for motor, gears and bearing, loads, motor heat, and the arguments for the shape optimiser.
4. Window: OPTIMIZE > MACHINE PARTS > Joint. Guide, example, roadmap.

Checked: scaled sections equal direct solves within 0.1 %; an offer's motor solved alone gives the same temperature and the
torque; a stepper's torque and heat against hand calculation with robot-studio's sound-turner motor; the housing solves and its
optimised shape keeps the limits.

Left out: the torque for speeding up masses (the stages must contain it), two-stage gears, designed steppers, shafts and screws.
