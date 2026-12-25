# P4.3 Gears and bearings: build plan

Goal: gears and bearings of a robot joint by numbers, quick enough to compare thousands (P4.4 needs that).
Spec: `docs/superpowers/specs/2026-12-25-phase-4-design.md`, P4.3.

1. `src/gears.rs`: tooth outline cut by a standard rack, pairs with profile shift, planetary stage, bought gearbox, bearing.
2. Tools `design_gears`, `bearing_life`; quantities by name for `simcraft run`, also without a model.
3. Window: OPTIMIZE > MACHINE PARTS > Gears. Guide and roadmap.

Checked against: textbook contact pressure (Shigley, examples 14-3 and 14-4, within 1 %); JTEKT bearing examples (within 1 %);
root stress against a separate fine 2D solve on 11 gears (within 8 %; six were solved after the formula was settled) and
SimCraft's 3D solve on two (within 7 %; target 10 %).

Found on the way:
- The standard's root stress leaves out that the load presses the tooth together; shifted teeth came out up to 12 % high.
  SimCraft subtracts that part.
- The textbook's chart value for a 17-tooth pinion lies 15 % above SimCraft's number, the 2D solve 3 % above it.
- Fitted cells could be sound at their corners and inside out within; the solver then blamed the supports. The mesher now
  checks the points where stiffness is integrated.

Left out: helical and bevel gears, heat and wear of plastic gears, teeth of the ring beyond a straight-rack estimate.
