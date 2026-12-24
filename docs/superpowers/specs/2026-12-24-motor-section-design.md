# P3.8 Motor section: torque and cogging of brushless motors

**Status:** approved 2026-12-24.

**Why:** a robot's joints depend on their motors. SimCraft has 3D magnet and coil fields, but no torque, no steel
saturation, and a cube mesh that is too coarse for a 1 mm air gap. This adds a 2D solver for the motor's cross-section,
fast enough to optimise a design. It is for motors you design; for bought motors the datasheet is the better source.

## Goals
- Describe a round three-phase motor with surface magnets by about 20 numbers, rotor inside or outside.
- Report cogging, torque and ripple at a current, torque constant, back-EMF, inductance, copper loss and iron loss.
- Work in the window, from MCP, in `simcraft run` with checks, and in the three study tools.
- Show how far the numbers can be trusted, against formulas and a measured motor.

## Not included
Flat (axial-flux) motors, magnets buried in the rotor, steppers, induction motors, skew, unequal teeth, effects at the
ends of the stack, heat, eddy currents in magnets and wires, loss in the rotor iron, driver switching, and whether the
magnets lose strength for good. STEP import or export of the motor's shape is not included either.

## Approaches
1. **Chosen: own 2D solver** with curved triangles. Fast and accurate for round motors.
2. Improve the 3D solver (edge elements, a sliding mesh): any shape, but a much larger job and slow per rotor angle.
3. Call FEMM or Elmer: proven, but neither is installed here and every user would have to install and update one.

## The motor (`set_motor`, all lengths in mm)

| Group | Fields |
|---|---|
| Layout | `rotor` (`inner` / `outer`), `slots`, `poles`, `length`, `stacking_factor` (0.95) |
| Gap | `bore_diameter` (stator surface at the gap), `air_gap` |
| Magnets | `magnet_thickness`, `magnet_arc` (share of a pole, up to 1), `magnetization` (`parallel` / `radial`), `remanence`, `recoil_permeability` (1.05), `magnet_temperature` (20 °C), `remanence_temp_coeff` (−0.11 %/K) |
| Iron | `stator_yoke_diameter` and `rotor_yoke_diameter` (the iron's edges away from the gap), `yoke_thickness`, `tooth_width`, `slot_opening`, `tip_height`, `tip_angle`, `steel` |
| Winding | `turns_per_coil`, `coil_span` (1 = around one tooth), `layers` (1 / 2), `parallel_paths`, `slot_fill`, `winding_temperature` |
| Running | `current` (peak A per phase), `advance_angle` (0 = most torque per amp for these motors), `speed_rpm` |
| Solve | `steps` (rotor positions, 24), `mesh_quality` (`coarse` / `normal` / `fine`) |

- Phase connection is star. The winding layout is worked out from slots and poles; one that cannot be balanced over
  three phases is refused, with the nearest slot counts that can.
- Impossible shapes (teeth that overlap, tips wider than the slot pitch, a yoke that leaves no slot) are refused with the
  field to change. In a study that is a failed design, not a wrong number.
- **For studies:** each numeric field is a study target `motor.<field>`.

## Solving
- **Field:** one unknown (the out-of-plane vector potential) on six-node triangles whose edges follow the arcs.
- **Steel:** a B–H curve per material, solved by Newton steps. Materials gain `bh_curve` and iron-loss numbers. The
  built-in M19 gets a published curve with its source named. A steel without a curve stays linear, with a warning.
- **Turning:** the middle of the air gap is a ring of equal divisions, and the rotor turns by whole divisions. The mesh is
  never rebuilt or interpolated between positions, because that noise can hide cogging.
- **Repeating sectors** are solved once (a 12-slot, 10-pole motor needs half the section).
- **Torque** comes from the stress in that ring, averaged over its thickness.
- **Three runs:** magnets only over one cogging period; magnets only over half an electrical period (flux and EMF);
  with current over half an electrical period (torque and iron loss).

## Results
- Average torque, ripple (peak to peak, % of average), cogging (peak to peak), torque constant (N·m per peak A), speed
  constant (rpm per V, line to line), back-EMF waveform and its first harmonic, self and mutual inductance.
- Phase resistance with an estimate for the wire outside the stack, copper loss, stator iron loss, efficiency from these
  losses only, highest flux density in teeth and yoke, lowest flux density in the magnets, mass of the active parts.
- Curves over rotor angle: cogging, torque, flux linkage, EMF. A flux-density picture of the section at any position.
- **Cross-checks reported with every solve:** torque from the ring against torque from EMF × current, and average cogging,
  which must be close to zero. A large difference is a warning in the result.

## In the app
- `Motor` is a new analysis. Its section is a picture of its own, not a 3D body, so it is kept beside the 3D model
  and shown in a **Motor** drawer tab: form on the left, section and curves on the right.
- `solve`, `get_results`, `render_image`, `make_report`, project files, undo, and `simcraft run` with
  `quantity:` checks all work with it. 3D-only tools refuse with a clear message.
- Example: `examples/joint_motor.yaml` (most torque with cogging and copper-loss limits).

## How it is checked
1. **Exact:** a round magnet in a uniform field: torque within 0.1 %.
2. **Exact:** the gap field of a motor without slots, inner and outer rotor (Zhu & Howe 1993): within 1 %.
3. **Exact:** flux in a saturated iron ring from its B–H curve: within 0.5 %.
4. **Energy:** with linear steel, average torque × speed equals average EMF × current: within 0.5 %.
5. **Measured motor:** machine A of Ishak, Zhu & Howe (2005): 12 slots, 10 poles, 57 mm bore, 1 mm gap, 50 mm long.
   Magnet strength (1.2 T) and turns (132 per phase) come from the authors' second paper on these motors.

   | Quantity | Published | Accepted |
   |---|---|---|
   | EMF first harmonic at 400 rpm | 14.53 V measured (read from Fig. 12) | ± 5 % |
   | EMF first harmonic, ideal steel | 15.39 V (formula) | ± 1 % |
   | Torque, two phases at 10 A, highest | about 6.3 N·m computed, 6.1 measured (read from a graph) | 5.8–6.6 N·m |
   | Cogging, peak | about 0.115 N·m computed, 0.09 measured (read from a graph) | 0.07–0.15 N·m |
   | Self inductance | 3.3 mH computed, 2.91 measured | 2.8–3.6 mH |

   The papers do not give the steel or the magnets' recoil permeability. These are stated assumptions, chosen before
   the comparison and not adjusted to fit it.

   **Corrected after the first result (approved 2026-12-24).** The first run missed two ranges: EMF 14.58 V (14.62 to
   16.16 accepted) and self inductance 2.55 mH. Two mistakes in the comparison were found. The 15.39 V is a formula
   for ideal steel, not a measurement; it is now compared with ideal steel, and the measured curve is used for real
   steel. The tooth tips had been assumed 1 mm high with a 20° slope, but Fig. 1(a) of the first paper is to scale and
   shows about 2.6 mm with a flat back. The other ranges are unchanged.
6. **Mesh:** `normal` against `fine`: average torque within 1 %, cogging within 10 %.

**Speed target:** under 30 s for a `normal` solve on this computer. To be measured; if it is missed, I will say so.

## Known limits
- Torque is somewhat high for short, wide motors, because flux leaking at the stack ends is ignored.
- Cogging depends strongly on tooth tips and build tolerances. Expect tens of percent between a real motor and any
  calculation; the measured motor above differs by about 25 % from its authors' own calculation.
- Iron loss is an estimate. Cutting and pressing the steel can raise it a lot.

## Sources
- D. Ishak, Z. Q. Zhu, D. Howe, IEEE Trans. Industry Applications 41(2), 584–590, 2005, doi 10.1109/TIA.2005.844380
- D. Ishak, Z. Q. Zhu, D. Howe, IEEE Trans. Magnetics 41(9), 2462–2469, 2005, doi 10.1109/TMAG.2005.854337
- Z. Q. Zhu, D. Howe et al., Instantaneous magnetic field distribution in brushless PM DC motors, part I, 1993
