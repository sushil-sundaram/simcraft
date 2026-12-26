# P4.9 More motors: build plan

Spec: `docs/superpowers/specs/2026-12-25-phase-4-design.md`, P4.9.

1. `src/motor/spec.rs`, `mesh.rs`: pockets for one flat magnet or a V per pole, with bridges and ribs.
2. `src/motor/run.rs`: search for the current angle of most torque; inductances along both axes.
3. Check: Oak Ridge's tests of the 2004 Prius motor, torque within 10 % (set before the first run).
4. Flat motors: each ring, unrolled, is a round motor with many copies of the slots and poles, so the solver stays the same.
   Double motors are solved as one half; ideal iron stands for the plane between the halves.
5. `src/motor/sparse2d.rs`: in a straight strip the fine air-gap layer lies along an axis; try both cuts, keep the shorter.
6. Check: Corey's built motor. Same voltage as the author's flat slices within 3 % (set before the first run), and the distance
   to the measured voltage stated. Mirimani & Vahedi's 3D solution, 5 % voltage and 10 % pull: **missed** (22 and 18 %).
7. Tool fields, window form, unrolled picture, examples, bench cases, guide.
