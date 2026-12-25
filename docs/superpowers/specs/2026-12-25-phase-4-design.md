# Phase 4: from single parts to whole joints, checked against real tests

**Status:** approved 2026-12-25.

**Why:** SimCraft solves one part at a time, with loads typed in by hand and material numbers from datasheets. Phase 4
designs a whole robot joint, takes loads from the robot's real motion, and learns from measurements how far to trust itself.

## The parts, in build order

Sizes: S = about one session, M = 2–3, L = 4–6. "RS" = part of the work is in robot-studio.

| # | Part | Size | Builds on |
|---|---|---|---|
| P4.0 | Small fixes: lost thin links, faster tests | S | – |
| P4.1 | Test and correct: measurements improve predictions | L | P3.9 layer strength, `surrogate.rs` |
| P4.2 | Motor warm-up over time | M | P3.11 `motor/heat.rs` |
| P4.3 | Gears and bearings | M | – |
| P4.4 | Joint designer: motor, gears and housing together | L | P4.2, P4.3, shape optimiser |
| P4.5 | Loads from real motion, fatigue over the whole cycle | L, RS | `fatigue.rs`, P3.9 |
| P4.6 | Whole-robot check in one command | M, RS | P4.5, `simcraft run` |
| P4.7 | Print warping and a pre-corrected shape | L | P4.1 for real numbers |
| P4.8 | Circuit boards: bending with heat, copper traces in the radio solver | L | `kicad.rs`, `broadband.rs` |
| P4.9 | More motor types: buried magnets, then flat (axial-flux) | L | P3.8 |
| P4.10 | Drop and impact | L or more | `mesh.rs`; new solver |
| P4.11 | Downloads and a public accuracy page | M | all |
| P4.12 | "How unusual is this part?" score from JEPA | S, RS | P4.1 and enough tested parts |

P4.1 comes early because printing and breaking test bars takes you real time, which can run while the rest is built.

## What each part does

### P4.0 Small fixes
- "Stiffest shape" must not cut off a lightly loaded end. After solving, every loaded face must still connect to a
  support through solid material; if not, the link is kept and the shape solved again. Test: the known part that breaks today.
- The broadband, eddy-current and lattice tests run in less time with the same checks and tolerances.

### P4.1 Test and correct
- **Test kit:** ready STL files and a one-page guide: bars printed flat, on edge and upright, bent until they break with a
  hanging scale (no test machine needed), plus a motor warm-up log.
- **`record_test`** stores a measurement with its case, unit, uncertainty, date, printer and filament in a plain file.
- **`fit_to_tests`** first adjusts uncertain inputs (stiffness, strength along and between layers, cooling) inside
  sensible limits, then fits a small Gaussian process to the error that remains (from 8 tests up).
- **Held-back check:** a correction is accepted only if it predicts tests it has not seen better than plain SimCraft does.
- An accepted fit becomes a **new** material, such as "PETG (tested)". Built-in ones never change.
- Results then show an expected range, and a warning when a part is unlike anything tested.
- **`suggest_test`** names the next test that would teach the most.
- Checked with made-up measurements whose true answer is known, including noisy and too few ones.

### P4.2 Motor warm-up
- Time to reach the winding limit at a current, highest temperature in a repeated work cycle, and torque it can hold for
  good. Uses the present steady solve plus the heat stored in copper, iron, magnets and housing.
- Checked: exact single-mass warm-up; a full 2D heat solve over time within 5 %; end state equal to P3.11.

### P4.3 Gears and bearings
- Straight-toothed gear pairs and one-stage planetary gears: tooth bending, surface pressure, efficiency, size, mass.
  Bearing life from the load rating you enter. Bought gearboxes (harmonic, cycloidal) by datasheet numbers.
- Checked: published worked examples, and tooth stress against SimCraft's own 3D solve within 10 %.
- Plastic gears are marked approximate until tested.

### P4.4 Joint designer
- **In:** torque and speed over a work cycle, voltage, largest size and mass, gear types allowed.
- **Motor:** designed by SimCraft, or bought, from datasheet numbers, steppers included.
- **Out:** the best trade-offs of mass, temperature and efficiency. For the chosen one: a housing case with keep-out spaces
  for motor, gears and bearings, solved for load and motor heat by the shape optimiser.
- Every offered design is solved again at fine quality before it is shown.
- **`sound-turner`** (bought stepper) is the bought-motor test case; `joint_motor.yaml` is the designed one.

### P4.5 Loads from motion
- SimCraft reads forces and moments over time at named faces, finds the worst moments, and counts stress cycles
  (rainflow) for fatigue, printed layers judged along and between.
- robot-studio writes that file from its MuJoCo model.
- Warns when the motion is fast enough to shake the part, because the method assumes it is not.
- Checked: the published rainflow example; superposed stresses equal to direct solves.

### P4.6 Whole-robot check
- One command re-solves only the parts whose inputs changed, then lists every part by margin, the failures first.
  It reports; it does not block robot-studio's gate until you make it blocking.

### P4.7 Print warping
- Builds the part up layer by layer as it cools, shows how it bends off the bed, and writes a shape bent the other way.
- Checked: exact two-layer strip. Marked approximate until P4.1 has a measured print.

### P4.8 Circuit boards
- Bending of a board from uneven copper, checked against layered-plate theory within 5 %.
- Imported traces in the broadband solver, checked against the known impedance of a trace over a ground plane within 5 %.

### P4.9 More motor types
- Buried magnets (flat and V), with the current angle that gives the most torque. Then flat motors, as several 2D slices
  at different radii; effects at the inner and outer edges are left out and said so. Each checked against a published motor.

### P4.10 Drop and impact
- A short, step-by-step solver for a part hitting a hard floor: peak stress, permanent bending, force on the floor.
  No cracking or breaking apart.
- Checked: a stress wave in a bar, energy kept within 2 %, a published impact test.

### P4.11 Downloads
- Linux, Windows and macOS builds made by GitHub, and a page of accuracy results from `simcraft bench`. Windows and macOS
  are labelled "not tried by hand". **Publishing a release needs its own yes.**

### P4.12 JEPA score
- Compares a part with the tested ones using robot-studio's existing model. Kept only if it predicts SimCraft's errors
  better than P4.1's simple measure on held-back tests. It needs about 15 different tested parts, so it may wait.

## Ways considered
1. **Chosen: corrections from your own tests, small models.** Works with tens of tests and can be explained.
2. A JEPA model that learns the physics error directly: needs thousands of measured parts, and trained on simulations
   alone it would learn SimCraft's mistakes.
3. New physics first (drop, warping): more to show, but no better trust in the numbers.

## Not included
The browser version, brushed and induction motors, helical gears, gears of several stages, cracks that grow, falls of the whole robot with
all its joints, and any purchase.

## How it is built
- One branch and pull request per part. Tests first and seen failing, full suite, strict lint, quick benchmarks.
- Each part works in the window, from MCP and in `simcraft run`, and is in the user guide.
- Each part gets its own short build plan. You are asked again only if something here has to change.
- A part that misses its accuracy target is reported with the real number, not merged with a looser target.
- robot-studio work is done on its own branch and leaves other sessions' edits alone.

## What only you can do
- Print and break 10–20 bars, and log one motor's temperature (after P4.1; only P4.12 waits for it, and P4.7 stays "approximate" until then).
- Say yes to each merge, to the public release, and to any download of published test data.
