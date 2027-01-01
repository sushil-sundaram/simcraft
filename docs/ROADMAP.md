# SimCraft Roadmap

How the remaining Ansys-style capabilities should be built in this codebase. Each section was
researched in parallel by short-lived Haiku sub-agents reading the actual source, then checked and
combined by the lead model; corrections made during review are marked **Review note**.

Order is by value for effort. Efforts assume one developer.

## Status (2026-11-23)

| Step | State |
|---|---|
| §0 Bridge security | ✅ done — token auth, 4 MB line limit |
| §1 Per-body heat sources, HTML reports, Python access | ✅ done |
| §2 Response spectrum, harmonic, random vibration, fatigue | ✅ done — validated in `tests/vibration.rs` |
| §3 GPU FDTD + microwave heating | ✅ done — PEC/absorbing boundaries, TE10 ports, loss tangent, GPU, near-to-far-field transform (pattern, directivity/gain, radiated power, field at 3 m / 10 m vs FCC / CISPR 32 class B); validated in `tests/fdtd.rs` (short dipole D = 1.52). Still open: Debye dispersion, turntable, ground-plane EMI sites, S-parameters, sub-cell traces |
| §4 Electronics cooling (CHT + turbulence) | ✅ done — conjugate heat transfer, Boussinesq buoyancy, LVEL, moving walls, multigrid pressure, implicit SIMPLE (default, 21× faster than projection on a 92k-cell electronics box) with projection fallback for unsteady flows; validated in `tests/cfd.rs` (Ghia, de Vahl Davis, Dean). Still open: radiation, transient CFD, k-ε |
| §5 KiCad PCB import | ✅ done — outline/cut-outs, stack-up, tracks/arcs/pads/zones/vias rasterised, orthotropic homogenised conductivity, component boxes with power, per-net DC solve (`pcb_dc`: resistance, IR drop, current density, IPC-2221 rise, via currents); validated in `tests/kicad.rs`. Still open: AC / skin effect, warpage, 3D models |
| §6 Accurate curved surfaces | ✅ done for structural, thermal, modal and vibration — conservative voxels + pillow layer on curved/off-grid patches, nodes projected onto the true surfaces with tangential smoothing, general hex8 with Taylor-corrected incompatible modes, consistent face loads; fitted conduction elements, true face areas and consistent nodal volumes (mass, heat capacity); validated in `tests/fitting.rs` (structural and thermal patch tests, Kirsch 1.7 %, Lamé 1.7 %, pipe-wall conduction 0.1 %, rod frequency 0.8 %). Still open: buckling, plasticity, EM fields, CFD |
| Tier 3: large models | ✅ done — matrix-free geometric-multigrid CG for static structural / thermal stress (element colouring, octant Galerkin coarsening, Chebyshev smoothing), aggregation multigrid for steady thermal; element limit 400 k → 2 M for those analyses; 1.07 M DOF in 3 s (Jacobi-PCG 60 s CPU / 10 s GPU). Still open: modal / transient / nonlinear on multigrid, GPU multigrid |
| §7 Surrogates | ✅ done — Gaussian-process response surfaces (ARD kernel, marginal likelihood, closed-form LOO/Q²), what-if sliders and `predict_surrogate`, Bayesian optimisation (EI × probability of feasibility) with every proposal verified by a real solve; validated in `tests/surrogate.rs`. Still open: field-level surrogates |


## Phase 2 — industrial parity (plan, 2026-11-24)

Phase 1 (§0–§7 and Tier 1–3) is done. Phase 2 closes the gaps that keep SimCraft from replacing
Ansys / COMSOL / Icepak / HFSS for everyday product work: real CAD, assemblies, radiation, broadband
EMC, transient and turbulent flow, large deformation. Items are built one at a time, each in its own
branch and PR.

**Every item ships with:** (1) validation tests against closed forms or published benchmarks in
`tests/`, with the numbers in the README table; (2) a GUI entry that follows the existing UX rules
(analysis settings in SOLVE ▸ SETTINGS, loads in SETUP, computations that need inputs as a dialog
launched from the ribbon, contextual groups only when they apply); (3) an MCP tool or `set_analysis`
field with a schema description; (4) user-guide text and, when it is a new workflow, a tutorial;
(5) a robustness check (cancellable, no panics on bad input, warnings for out-of-range use).

Sizes: **S** ≈ one session, **M** ≈ 2–3, **L** ≈ 4–6, **XL** > 6.

| # | Item | Size | Why first / depends on | State |
|---|---|---|---|---|
| P2.0 | Benchmark suite (`simcraft bench`): 24 reference cases, mesh sweeps, HTML report, other-solver column, CI gate | S–M | measures every later item against references and Ansys | done |
| P2.0b | Fix the fitting defects the benchmark found (see below) | S–M | wrong peak stresses at some element sizes; must come before more physics | done |
| P2.1 | Thermal radiation + temperature-dependent properties | M | biggest missing physics for electronics cooling; self-contained | done |
| P2.2 | Path plots, cylindrical results, mesh-convergence assistant | S–M | cheap, raises trust in every result | done |
| P2.3 | STEP import (spike first) | M–L | unlocks real CAD parts and assemblies | done |
| P2.4 | Contact, bolt pretension, springs, remote points | L | assemblies; best after P2.3 | done |
| P2.5 | Local mesh refinement (octree) + adaptive error control | XL | real parts with small features; touches every FE solver | done |
| P2.6 | Broadband FDTD: lumped ports, S-parameters, emissions spectrum, ground plane | M–L | completes the EMC story started in Tier 3 | done |
| P2.7 | Fans, grilles / porous media, compact package models, PCB Joule heat | M | Icepak parity for boards and enclosures | done |
| P2.8 | Transient CFD + k-ω SST turbulence | L | unsteady flows, better separated-flow accuracy | done |
| P2.9 | Large deformation + hyperelastic materials | L | seals, snap fits, rubber, soft robotics | done |
| P2.10 | Eddy currents and induction heating | L | nodal A,v–A (edge elements not needed) | done |
| P2.11 | Shell elements for sheet bodies | L | depends on P2.3 (STEP sheet bodies) | done |

## Phase 3 — generative design for robot-studio (2026-12-23)

Turns "find the stiffest shape" into checked, buildable outcomes that a script can ask for. In build order:

| # | Item | State |
|---|---|---|
| P3.1 | Batch runs without the GUI: `simcraft run`, face selectors, checks, exit codes, input fingerprints, seed, memory estimate (`tests/batch.rs`; design in `docs/superpowers/specs/2026-12-23-batch-run-design.md`) | done |
| P3.2 | Design space: keep and keep-out bodies with clearance, solid layers behind faces, starting shape, symmetry, `examples/gen_design.yaml` (`tests/design_space.rs`; design in `docs/superpowers/specs/2026-12-23-design-space-design.md`). robot-studio does not write the case from its contract yet | done |
| P3.3 | Several weighted load cases; lightest shape within stress, displacement, first-mode and temperature limits, judged on the finished shape; heat paths and thermal stress; `examples/gen_limits.yaml` (`tests/topology_limits.rs`; design in `docs/superpowers/specs/2026-12-23-load-cases-limits-design.md`). New inner surfaces are not cooled | done |
| P3.4 | Manufacturing limits: smallest and largest member, print overhang, powder escape, milling directions and tool size, extrusion, flat sheet; each measured on the finished shape; `examples/gen_printed.yaml` (`tests/topology_making.rs`; design in `docs/superpowers/specs/2026-12-23-manufacturing-limits-design.md`). Bent sheet is not covered; lattice infill is P3.5b | done |
| P3.5 | STEP solid of the result for FreeCAD and other CAD (`step: true`): outlines of lines and arcs for extruded, sheet and one-direction milled shapes, a smoothed closed solid for the others, original faces exact; the written file is read back and solved again (`tests/topology_step.rs`; design in `docs/superpowers/specs/2026-12-24-step-export-design.md`). Smooth curved patches for free-form shapes are not covered | done |
| P3.5b | Solid skin with a graded gyroid lattice inside for printed parts that keep their outer shape: stiffest at a weight or lightest within limits, peak stress in the walls, openings for powder, one closed STL; `lattice`, `examples/gen_lattice.yaml` (`tests/lattice.rs`, checked against finely meshed walls; design in `docs/superpowers/specs/2026-12-24-lattice-infill-design.md`). Wall buckling is not covered; walls count with the strength between layers | done |
| P3.6 | Optimise a FreeCAD part's own parameters: `link_cad` ties a STEP part to its build script or FreeCAD document, studies rebuild it for each design in a copy and loads stay on their faces; `examples/tuned_bracket.yaml` (`tests/cad_link.rs`; design in `docs/superpowers/specs/2026-12-24-freecad-loop-design.md`). Values are not written back into the source; sheet bodies are not covered | done |
| P3.7 | Many outcomes: every mix of material and process solved and checked, best trade-offs (Pareto set) of mass, cost, time and movement, rough cost and machine time with your own rates; `explore_outcomes`, `examples/gen_outcomes.yaml` (`tests/outcomes.rs`; design in `docs/superpowers/specs/2026-12-24-many-outcomes-design.md`) | done |
| P3.8 | Motor as a 2D section: torque, ripple, cogging, back-EMF, inductance and losses of surface-magnet motors with saturating steel, checked against a measured motor; `set_motor`, Motor tab, studies over `motor.<field>`, `examples/joint_motor.yaml` (`tests/motor.rs`; design in `docs/superpowers/specs/2026-12-24-motor-section-design.md`). Stack ends, heat, magnet loss, buried magnets and axial flux are not covered | done |
| P3.9 | Printed parts judged by layer direction: separate strengths along layers, between them and in shear between them, a build direction per body, used by every solver's safety factor and by shape optimisation (from the fdm direction); `compare_build_directions` finds the strongest way up from one solve (`tests/layers.rs`). Stiffness stays the same all ways; fatigue, plasticity, sheet bodies and lattice walls keep the weakest strength | done |
| P3.10 | Buckling in shape optimisation: `buckling_factor` per load case with exact gradients (stress, heat, own weight, lattices), judged on the finished shape and its STEP file by a buckling analysis (`tests/topology_buckling.rs`). The buckling analysis now finds a compressed part beside strongly pulled ones, and factorises once. The optimiser steers missed limits on a log scale and steps back when a step goes wrong: about 20 % lighter parts in half the time over ten test parts | done |
| P3.11 | Motor heat and magnets: steady winding, hot-spot, magnet and surface temperatures from the losses (heat conduction in the stator section, fitted to resistance and remanence), warnings when insulation gets too hot or magnets would lose magnetisation, *Demagnetisation reserve* (`tests/motor.rs`, `heat`). Warming up over time and rotor cooling are left out | done |
| P3.12 | Smaller fixes: the stiffest-shape optimiser lets removed material weigh nothing (shapes under their own weight sag several times less; `tests/design_space.rs`), motor solves take a third of the processor time (block factorisation), clippy warnings fail CI | done |

## Phase 4 — whole joints, checked against real tests (approved 2026-12-25)

The plan is in `docs/superpowers/specs/2026-12-25-phase-4-design.md`: test and correct, motor warm-up, gears, joint designer,
loads from motion, whole-robot check, print warping, boards, more motors, drop tests, downloads.

| # | Item | State |
|---|---|---|
| P4.0 | The stiffest shape keeps a link to a load that is hardly worth its weight (`tests/design_space.rs`); the broadband EM tests take 50 s instead of several minutes with the same results. The eddy-current tests are as slow as before: a looser inner solve gained nothing | done |
| P4.8a | Board emissions: the tracks, zones, pads and vias of a KiCad board are conductors in Broadband EM, on a grid with thin cells through the board and growing cells in the air; broadband runs on the GPU (`tests/board_em.rs`) | done |
| P4.1 | Real tests correct the material: a test kit to print, a list of measurements, factors on stiffness, strengths and cooling that must beat plain SimCraft on tests held back, a learned effect of the shape, the 90 % range in results, and what to test next; `make_test_kit`, `record_test`, `fit_to_tests`, `suggest_test` (`tests/tested.rs`) | done |
| P4.2 | Motor warm-up over time: heat stored in copper, iron, magnets and housing in the stator's section, time to the winding's limit, continuous current and torque, and the peaks of a repeated work cycle; `set_motor` with `housing_mass` and `cycle` (`tests/warm_up.rs`) | done |
| P4.3 | Gears and bearings by numbers: straight-toothed pairs and planetary stages (root stress by the ISO 6336 method less the load's compression, contact pressure, efficiency, size, mass, STL), bought gearboxes by datasheet, bearing life by ISO 281; `design_gears`, `bearing_life`. Root stress within 8 % of a fine 2D solve on 11 gears and 7 % of SimCraft's 3D solve. Fitted meshes no longer keep cells that are inside out within (`tests/gears.rs`) | done |
| P4.4 | Joint designer: motor (designed, or bought brushless and stepper motors by datasheet), gears and size for a repeated work cycle, as trade-offs of mass, winding temperature and efficiency; each designed motor is solved again finely with its cycle; `joint_housing` builds the housing for the shape optimiser; `design_joint` (`tests/joint.rs`, `examples/joint.yaml`) | done |
| P4.5 | Loads from motion: forces and moments over time at faces (CSV or JSON), stresses added up from one solve per component, worst moments, rainflow cycles with Miner's rule at every point, printed layers judged along and between, warning when the motion shakes the part; `motion_fatigue` (`tests/motion.rs`, `examples/swinging_arm.yaml`) | done |
| P4.7 | Print warping: the part built up layer by layer, held by the bed, cooled and let go; corner lift, shrinkage, pull of the bed, the shape bent the other way as STL, a factor from a measured lift; `print_warp` (`tests/warp.rs`, `examples/print_warping.yaml`). Exact strips within 2–3 %; not yet compared with a print | done |
| P4.8 | Board bending: a layered plate on the imported board's outline with the real copper share of each layer, for even heat, a warmer side or a thermal solution; bow and twist by IPC-TM-650; `board_bending` (`tests/board_bending.rs`: one-sided copper within 1 % of theory, half-covered within 5 % of a 3D solve). Imported traces in the broadband solver came with P4.8a | done |
| P4.9 | More motors: magnets buried flat or in a V, the current angle of most torque, flat (axial-flux) motors as rings; `set_motor` (`tests/motor.rs`, `examples/buried_magnet_motor.yaml`, `examples/flat_motor.yaml`). Prius torque within 8.2 % with magnets fitted to its voltage; a built flat motor's voltage 8 % high, a second one 22 % above a 3D solution | done |
| P4.10 | Drop test: a part hits a hard floor, stepped through time; yielding, permanent bending, force on the floor, further corners, flights jumped over; `drop_test` (`tests/drop.rs`, `examples/drop_test.yaml`). Rods shot at a wall: length within 3.7 %, foot within 1 % at 275 m/s and 9 % narrow at 373 m/s. No cracking | done |
| P4.11 | Downloads: GitHub builds SimCraft for Linux, Windows and macOS (`.github/workflows/downloads.yml`), a version tag makes a draft release; accuracy page `docs/ACCURACY.md` from `simcraft bench`. Windows and macOS not tried by hand; nothing is released yet | done |

## Phase 5: how a board works

| # | Item | State |
|---|---|---|
| P5.1 | Power check of a whole board: every rail with all its loads and the shared ground, voltage, current and heat as maps on the copper, weak spots marked; currents and feeding parts estimated from the board, each with its origin; `pcb_rails`, `pcb_power`, `pcb_power_map` (`tests/power.rs`) | done |
| P5.2 | Signal check of a whole board: impedance of every track and pair and crosstalk between neighbours from a fast cross-section solver, no ports; targets from net classes and names, edges and swings estimated; `pcb_signals`, `pcb_signals_map` (`tests/signals.rs`) | done |
| P5.3 | Supply noise check of a whole board: impedance over frequency at every chip from its capacitors, the copper over its ground and what feeds it; capacitor losses, currents and feeds estimated, each with its origin; weak spots with the capacitor that mends them; `pcb_supply`, `pcb_supply_map` (`tests/supply.rs`) | done |
| P5.4 | Emissions check of a whole board: field at 3 m of every signal from 30 MHz to 1 GHz against FCC and CISPR 32, by its track, the board, cables that the board drives, the space between planes that vias drive and signals that leave on cables; rates, edges and cables estimated, each with its origin; `pcb_emissions`, `pcb_emissions_map` (`tests/emissions.rs`) | done |
| P5.5 | Eye diagrams of a whole board: every fast signal followed from its chip to the far end, with skin, roughness and dielectric losses, vias with open ends, pads, parts, branches, skew, crosstalk and jitter; the eye of the worst pattern against what the receiver needs, and what closes it; rates, drivers and receivers estimated; `pcb_eyes`, `pcb_eyes_map` (`tests/eyes.rs`) | done |
| P5.6 | All checks of a whole board with one button: power, supply noise, signals, emissions and eyes in one list, worst first by how far each is past its limit, guesses last; each opens in its check; `pcb_check`, `pcb_check_map` (`tests/checkup.rs`) | done |

Later: high-permeability magnetostatics, component 3D models, benchmark results published with each release.

See also the **Platform, Security, UX & Architecture track** below (`P2.S`, `P2.A1`, `P2.A2`, `P2.U`, `P2.W`; checklist in `todo.md`) — `P2.S` and `P2.A1` are prerequisites before `P2.3` (STEP) and `P2.5` (octree).

### P2.0 Benchmark suite (S–M) — done

`src/bench.rs`, `simcraft bench`: 24 cases (structural incl. NAFEMS LE1, thermal incl. NAFEMS T4,
fluids, electromagnetics, electronics) driven through the tool API at 1–3 mesh sizes each; JSON +
HTML report with error-vs-unknowns plots and observed convergence order; `--compare` adds another
solver's results from a `--template` file; `--quick` (19 cases, one size) runs in CI as an accuracy
gate and uploads the report. Every Phase 2 item adds its cases here.

### P2.0b Fitting defects found by the first full benchmark run (S–M) — done

Fixed in `mesh.rs` / `geometry.rs`: (a) grid lines within 0.45 h of an axis-aligned flat face (box
faces, cylinder caps, flat STL faces) snap onto it, so flat faces are meshed exactly and only curved
or oblique surfaces get a pillow layer; (b) fitting is decided per face, not per surface; (c) flat
surfaces only take voxel faces facing the same way; (d) the pillow inward step only adds missing
thickness; (e) STL node inside-tests count surface nodes as inside (the top layer of STL parts was
being dropped); (f) bodies the conservative voxelisation would drop keep centre-inside voxels with a
warning. Results: Lamé within 1.8–3.7 % at every size from 0.7 to 2 mm (was +79 to +132 % at
1.25 / 1.5 / 1.75 mm); NAFEMS LE1 0.5–1.2 % at 50 / 35 / 25 mm (was 33–73 %; plain voxels 14 %);
all 27 benchmark metrics pass with no convergence anomalies. Original findings:

1. **Curved fitted surface meeting an off-grid flat face.** When a part's thickness is not a whole
   number of cells, the flat top/bottom get a fitted layer too, and where it meets a fitted curved
   side the elements distort: Lamé bore hoop stress is +79 % at h = 1.5 and 1.25 mm (t = 4 mm) but
   within 1.5 % for t = 4.5 or 3 mm at the same h, and within 1.7 % at h = 1 or 2 mm. NAFEMS LE1
   (imported STL, 100 mm thick) fails the same way: σyy(D) 62 MPa vs 92.7 (plain voxels: 80), with
   ~17 % of the outer face's quads tilted out of plane and the fitted outer face carrying 18 % too
   little load. Fix in `mesh.rs::fit_boundary` (edge nodes shared by two pillow layers, quality
   relaxation at convex edges) and/or align the voxel lattice to planar faces.
2. **Thin parts vanish with fitting.** A 2 mm plate at h = 1.5 mm gives an empty mesh (conservative
   voxels need whole cells inside). Fall back to centre-inside voxels for bodies the conservative
   voxelisation would drop, with a warning.

Done when `simcraft bench` passes LE1 and shows no convergence anomalies.

### P2.1 Thermal radiation + temperature-dependent properties (M) — done

`radiation.rs` (radiation to ambient in secant form; enclosure radiation: patches ≤ 1 500, BVH ray
casting from every patch against all boundary faces, reciprocity, LU-factorised grey radiosity),
`Load::Radiation` (`add_radiation`, SETUP ▸ THERMAL ▸ Radiation), material `conductivity_table` /
`specific_heat_table`, Picard iterations in steady and transient thermal (also thermal stress and
microwave heating), radiation to ambient in conjugate heat transfer. Validated in
`tests/radiation.rs` and three bench cases: radiating cube 0.02 %, black plates 0.10 %, grey plates
0.23 %, k(T) slab exact, c(T) 0.05 %, radiative cooling 0.4 %, CHT energy balance exact. Still open:
surface-to-surface radiation across the CHT fluid, spectral / specular surfaces. Original plan:

- **Radiation to ambient**: new `Load::Radiation { faces, emissivity, ambient }`,
  q = εσ(T⁴ − T∞⁴), linearised per iteration (h_r = εσ(T²+T∞²)(T+T∞)) in steady and transient
  thermal, thermal-stress and CHT (solid faces only).
- **Surface-to-surface**: an "enclosure radiation" option on selected faces. Boundary quads are
  agglomerated into ≤ ~5 000 patches; view factors by ray casting against a BVH of the surface
  (hemisphere sampling, reciprocity enforced, rows normalised); radiosity system solved per
  iteration; blocking by the parts is automatic.
- **k(T), c(T)**: materials gain optional tables `[[T, k], …]` (and c, and for electronics
  materials sensible defaults); steady solves iterate (Picard, then Newton if slow); transient
  updates per step. Library entries for FR-4, aluminium, copper, air (k and μ for CFD too).
- **Validate**: grey parallel plates and concentric cylinders (analytic exchange); view factor of
  coaxial squares and perpendicular rectangles (Howell catalogue); radiating fin efficiency; slab with
  k = k₀(1+βT) (Kirchhoff transform); energy balance in a sealed box with natural convection +
  radiation.
- **Files**: `model.rs`, `material.rs`, `fem.rs`, `dynamics.rs`, new `radiation.rs`, `cfd.rs`
  (energy equation), GUI load form and material editor.
- **Risks**: view-factor cost (patching + BVH keep it O(N log N)); non-linear convergence at high
  emissivity (relaxation, fall back to Newton).

### P2.2 Results you can trust (S–M) — done

Trilinear hex-mesh point locator and straight-line path sampling (`Mesh::locate_points` / `sample_path` / `sample_path_tensor`, `Results::path_plot`, CSV export, void-gap handling across holes, viewport line overlay, `RESULTS ▸ TOOLS ▸ Path`, `Charts & Path Plot` window, MCP `plot_path`), cylindrical stress tensor rotation (`CylindricalAxis`, `hoop_stress` / `radial_stress` / `axial_stress` in `RESULTS ▸ STRESS`, contextual `CYLINDRICAL AXIS` group, `set_display` / `probe` / `plot_path`), and general 3-grid Richardson extrapolation (`richardson_extrapolate`, `mesh_convergence`, `OPTIMIZE ▸ Convergence`, `apply_design` element-size adoption + undo, MCP `mesh_convergence`). Validated in `tests/results_p2_2.rs` and `src/bench.rs` (`lame_path` 0.63 % hoop / 2.38 % radial along 45° diagonal, `cantilever_conv` Richardson-extrapolated deflection 0.38 % from Timoshenko theory from 3 coarse meshes, plus hole gaps, custom axis orientation, invalid inputs, workspace-jailed CSV, and cancellation). Original plan:

- **Path plots**: pick two points (or a probe line) → any result along it in the chart window, CSV
  export; MCP `plot_path`.
- **Cylindrical results**: radial / hoop / axial stress about a chosen axis (pressure vessels, shafts).
- **Mesh-convergence assistant**: solve at h, h/1.4, h/2, Richardson-extrapolate the chosen
  responses, report the discretisation error and the size needed for a target accuracy; OPTIMIZE ▸
  Convergence.
- **Validate**: Lamé hoop stress along the wall vs closed form; extrapolated cantilever deflection
  within 0.5 % of theory from three coarse meshes.

### P2.3 STEP import (M–L, spike first) — done

- **Pure-Rust implementation (`src/step.rs`, `monstertruck-io` 0.4.3 + `monstertruck-meshing` 0.4.3)**:
  keeps SimCraft a single zero-C++-dependency binary while reading ISO 10303-21 AP203/AP214/AP242 solids
  and multi-part assemblies (`PRODUCT`, `NEXT_ASSEMBLY_USAGE_OCCURRENCE`, `ITEM_DEFINED_TRANSFORMATION`,
  `SHAPE_REPRESENTATION_RELATIONSHIP`).
- **Units, orientation, and exact surface fitting**: detects STEP `SI_UNIT` / `CONVERSION_BASED_UNIT`
  (mm, m, cm, in, µm) into millimetres, preserves assembly placements and part names as distinct bodies,
  orients B-rep faces strictly outward via ray-crossing parity, tessellates into BVH-accelerated
  `StlData`, and retains exact analytic (`Plane`, `Cylinder`, `Sphere`, `Cone`, `Torus`) and parametric
  surfaces for `fit_boundary` projection (`import_step` MCP tool, File & Geometry ribbon, `edit_body`,
  `transform_body`, `.simcraft` project round-trips, `SIMCRAFT_WORKSPACE` + DoS/size/entity caps).
- **Validated (`tests/step.rs`, `src/bench.rs` `step_kirsch`)**: plate-with-hole volume `< 0.1%`,
  boundary-fitted hole radius `< 1e-13 mm`, Kt matching CSG & Howland/Kirsch theory, metre/inch unit
  conversion, 3-part bonded AP214 assembly, elementary analytic surfaces, sandbox/malformed-input safety,
  and cancellation.

### P2.4 Assemblies: contact, pretension, connections (L) — done (`tests/p2_4.rs`, `src/bench.rs`)

- **Done:** Pairwise body contact interfaces (`ContactKind::Bonded`, `NoSeparation`, `Frictionless`, `Frictional` with `friction` μ and `offset_mm`) with split interface nodes, per-owner B-rep boundary fitting, and an Augmented-Lagrange + active-set solver with cached LDLᵀ factorizations (`src/fem.rs`, `src/mesh.rs`, `src/model.rs`, `src/sparse.rs`). Outputs `Field::ContactPressure` contours and contact force/status quantities, with thermal/field continuity ties across zero-gap interfaces.
- **Done:** Two-step `BoltPretension` across internal cut sections (`force_n` N or `adjustment_mm` mm): Step 1 solves preload shortening against supports and contacts; Step 2 locks adjustment under external loads and reports Step 1/Step 2 bolt forces, locked adjustment, and preload loss.
- **Done:** Structural connections (`Load::Spring` face-to-ground and face-to-face with preload, `Load::RemoteForce` RBE3 distributing force & moment, `Load::RemoteDisplacement` distributing/rigid pilot DOFs, and `Load::PointMass` for Gravity/Modal/Vibration/Transient), GUI ribbon/forms/overlays/browser controls, and MCP tools (`add_contact`, `remove_contact`, `clear_contacts`, `add_bolt_pretension`, `add_spring`, `add_remote_force`, `add_remote_displacement`, `add_point_mass`).
- **Validated (`tests/p2_4.rs`, `bench --quick`):** Stacked blocks (separation vs no-separation under prying and compression); Coulomb sliding at $F = \mu N$ ($\mu = 0, 0.25, 0.5$) plus static sticking; Hertz fitted cylinder-on-flat peak pressure within 10%; bolted joint VDI 2230 stiffness factor + positive preload loss; RBE3 remote moment vs Euler–Bernoulli theory (`remote_moment`), eccentric load, springs, and point-mass modal/gravity response.

### P2.5 Local mesh refinement (XL)

- **Octree voxels** with 2:1 balance for the FE solvers (structural, thermal, modal, fields); CFD
  and FDTD stay on uniform grids. Refinement from user sizing per body / face, automatic feature size
  (thin walls, small holes, curvature) and an **adaptive loop** driven by a Zienkiewicz–Zhu error
  estimate.
- **Hanging nodes** are eliminated by linear constraints during assembly; boundary fitting runs per
  leaf; the geometric multigrid coarsens the octree (leaf merging) instead of the uniform lattice.
- **Validate**: patch tests with hanging nodes (exact); Kirsch plate with refinement at the hole:
  same Kt with ≥ 5× fewer elements; adaptive loop shows the expected energy-norm convergence rate.
- **Risks**: the largest refactor of the plan (mesh, assembly, multigrid, fitting, rendering,
  probes); done behind a mesh option until every solver passes its tests on octree meshes.
- **Done**: octree mesher with user / feature / adaptive zones; hanging nodes condensed (`CᵀKC`) inside
  the linear solver so every FE analysis gets them; per-element sizes in assembly, loads and
  recovery; ZZ estimate + Dörfler marking loop. Patch tests exact (structural, thermal,
  electrostatic); Kirsch Kt with 7.4× fewer elements; adaptive energy-norm rate ≫ uniform
  (`tests/octree.rs`, bench `kirsch_octree`, `kirsch_adaptive`). Not done: multigrid on the octree
  (octree models use direct / PCG), octree with contact pairs or bolt pretension.

### P2.6 Broadband FDTD and EMC (M–L)

- Gaussian-modulated pulse excitation; DFTs at many frequencies on monitor surfaces only (ports and
  the far-field box) to keep memory bounded.
- **Lumped ports** (50 Ω, any impedance) with voltage / current integration → S11 / S21, input
  impedance, VSWR, resonances; the existing waveguide ports gain S-parameters too.
- **Emissions spectrum**: field at 3 m / 10 m vs frequency with FCC / CISPR limit lines;
  **ground plane** (image theory) and an antenna-height scan for a test-site estimate.
- **Validate**: half-wave dipole Zin ≈ 73 + j42 Ω at resonance; microstrip Z₀ vs Hammerstad–Jensen;
  patch-antenna resonance vs the cavity model; S11 of a matched waveguide < −25 dB.
- **Done**: `broadband_em` analysis (Gaussian-modulated pulse, port DFTs at every frequency, field DFTs
  on the far-field shell at ≤ 21 frequencies and on the full grid at the band centre); lumped ports
  (`add_lumped_port`: resistive Norton source on a line of edges, V from the edge sum, I from the H
  loop) → S-matrix columns, Zin, VSWR, resonance, −10 dB bandwidth; emissions at 3 / 10 m vs FCC /
  CISPR limits in free space or over a ground plane (image theory, 1–4 m height scan, turntable).
  Validated: 145 mm dipole Rin 70.6 Ω at resonance, D 2.2 dBi, radiated = delivered within 1.6 %;
  microstrip Z₀ within 4 % and εeff within 5 % of Hammerstad–Jensen; patch resonance within 5 % of the
  cavity model; ground-plane gain 3.5–5 dB (≤ 6 dB by image theory). **Not done**: S-parameters of the
  waveguide (RF Port) feeds and the matched-waveguide S11 check; broadband runs are CPU-only (since P4.8a also on the GPU).

### P2.7 Electronics-cooling components (M)

- **Fans**: fan curve (Δp vs flow) on an inlet or an internal fan face; operating point reported.
- **Grilles and porous media**: perforated plates (loss coefficient from open area) and porous
  bodies (Darcy–Forchheimer) for filters and simplified heat sinks.
- **Compact package models**: two-resistor (JEDEC θJC / θJB) parts instead of a uniform box.
- **PCB Joule heat**: `pcb_dc` copper loss mapped onto the board as a heat source in thermal / CHT.
- **Validate**: operating point = fan curve ∩ system curve; perforated-plate Δp vs Idelchik; 2R model
  junction temperature vs the hand calculation.
- **Done**: intake fans (velocity inlet whose flow is set by an outer secant iteration on fan curve −
  system pressure) and internal fans (thin body with a pressure-rise body force, same iteration);
  grilles (ζ from open area, Idelchik) and porous bodies (Darcy–Forchheimer, implicit sink with a
  deferred correction to the face velocity); opening backflow at pressure outlets (½ρu² entry
  loss); JEDEC 2R packages in the FE thermal (isothermal faces, junction eliminated exactly) and CHT
  (junction cells, θ shares per face) solvers; PCB copper loss from `pcb_dc` mapped onto the board.
  Validated: fan points within 0.1 %, grille Δp 3 %, Darcy Δp 0.7 %, 2R Tj exact, copper loss =
  I²R with full energy balance (`tests/cooling.rs`).

### P2.8 Transient CFD + k-ω SST (L)

- Implicit transient SIMPLE/PISO with a time step and time-averaged and instantaneous results;
  transient conjugate heat transfer; k-ω SST with wall functions next to LVEL.
- **Validate**: cylinder at Re 100 (Strouhal 0.164, Cd 1.33); backward-facing step reattachment
  length (Driver & Seegmiller); turbulent channel friction closer to Dean than LVEL; heat-up of a
  block in a duct vs a lumped model.
- **Done**: implicit transient SIMPLE (BDF2, BDF2-consistent Rhie–Chow, inner iterations per step)
  with instantaneous frames (velocity, pressure, temperature), time-averaged fields, force history
  and shedding frequency; transient CHT (ρcV/Δt in every cell); k-ω SST (Menter 2003) with wall
  functions (Spalding shear, blended wall ω, wall-function production); bounded second-order
  momentum advection (van Leer deferred correction on upwind + full diffusion — the hybrid scheme's
  dropped diffusion had made the wake too lively). Validated: cylinder St 0.163 / Cd 1.54 at D/h 10 and
  St 0.167 / Cd 1.34 at D/h 20 (reference 0.164 / 1.33); BFS x_r/H 5.36 at H/h 20 (−14 %, 4.62 at 10: needs fine shear layers);
  channel friction SST −10 % vs LVEL +14 %; block heat-up within 0.7 % of the lumped model
  (`tests/transient_cfd.rs`, bench `cylinder_re100`, `bfs_driver`, `dean_channel_sst`, `block_heat_up`).

### P2.9 Large deformation + hyperelasticity (L)

- Total-Lagrangian Newton solver with load stepping and line search; follower pressure; Neo-Hooke
  and Mooney–Rivlin materials from test data.
- **Validate**: large-deflection cantilever (Bisshopp–Drucker), uniaxial / biaxial rubber tests vs
  the closed forms, post-buckling of a column (arc length later).
- **Done** (`src/hyper.rs`, `tests/large_deflection.rs`): `large_deflection` switch on static
  structural; Total-Lagrangian hex8 with 9 Taylor-corrected incompatible modes (Simo–Armero enhanced
  gradient, condensed per element); neo-Hooke / Mooney–Rivlin / Yeoh in the deviatoric invariants
  with κ from ν, analytic tangent; other materials neo-Hookean from E, ν; follower pressure with its
  (symmetrised) load stiffness; load increments with automatic cut-back, secant predictor, full
  Newton steps guarded by a Crisfield line search, CG preconditioned by an earlier factorisation of
  the tangent; least-squares fit of the constants to uniaxial / equibiaxial test data; rubber and
  silicone library materials; load-level frames at true scale, max stretch and chamber volume.
  Validated: Bisshopp–Drucker cantilever tip deflections at PL²/EI = 1, 3, 10 within 0.5 %;
  elastica column at P = 1.15 P_cr (60° tip rotation) 0.7 % lateral, 1.8 % shortening; Mooney–Rivlin
  homogeneous uniaxial / compression / equibiaxial exact to 0.01 %; plane-strain neo-Hookean tube
  inflated by follower pressure to λ = 1.44, 0.03 %; small-load limit = linear solver. Soft-robotics
  check: a pneumatic Ecoflex finger with a strain-limiting layer bends towards the layer. **Not done**:
  arc-length continuation, viscoelasticity, large-sliding contact, plasticity with large deflection;
  reduced-order models and co-simulation for controls (next).

### P2.10 Eddy currents and induction heating (L)

- Frequency-domain A–φ formulation on edge (Nédélec) elements; Joule loss into transient thermal for
  induction heating; coil impedance.
- **Validate**: skin depth and loss in a conducting slab; induction heating of a billet vs the
  analytic power; coil inductance vs the magnetostatic solver.
- **Done** (`src/eddy.rs`, `src/vector_mg.rs`, `tests/eddy_current.rs`): `eddy_current` and
  `induction_heating` analyses. Nodal A,v–A formulation (Bíró–Preis): Coulomb-gauged vector
  potential everywhere (the magnetostatic operator) plus a modified scalar potential on solid
  conductors only, so induced currents stay divergence-free inside them — this keeps the existing
  voxel / octree mesh, hanging-node condensation and interface ties instead of adding Nédélec edge
  elements. Complex symmetric system solved by flexible GMRES, right-preconditioned with the real
  SPD matrix K + ωM (spectrum on the segment 1…j: 7–25 iterations in the validation cases), applied by a
  direct factor when small or by a new block-generic geometric multigrid CG (trilinear lattice
  transfers, Galerkin coarse operators, Chebyshev smoothing) — 100× fewer inner iterations than
  Jacobi-PCG. Coils are stranded; Symmetry faces become flux-normal planes (A·n = 0), walls stay
  flux-parallel. Results: loss density and per-body loss, |J|, |B|, skin depth per material, coil
  A_L / AC resistance / power factor; induction heating feeds the loss into transient thermal.
  Validated on 2-D slices of an infinite solenoid: round bar vs the Bessel solution 1.9 % (R/δ =
  2.5) and 0.8 % (R/δ = 5) with the |J| profile within 5 %; 4 × 24 mm slab vs the exact Fourier
  series 2.5 %; coil A_L vs the magnetostatic energy 0.7 % and Wheeler's formula 4 %;
  induction-heating mean temperature rise vs E/(ρcV) 0.4 %. Not yet: B–H saturation, voltage-driven
  coils / circuits, σ(T) coupling during heating, faster solves for very large models.

### P2.11 Shells (L) — done

- `src/shell.rs`: MITC4 (Dvorkin–Bathe) degenerated-continuum quads with nodal directors, 6 global
  dofs per node (rotations on pseudo-nodes after the mesh nodes in `StructuralCouplings`), 2×2×2
  Gauss, transverse shear tied at the edge mid-points, small drilling penalty, lumped mass with
  rotary inertia. Shell nodes and quads are appended to `Mesh::nodes` / `Mesh::faces` (owner
  `SHELL_ELEM`), so rendering, picking, selection, pressure, probes, paths and VTK work unchanged.
- Sheet bodies: `Shape::Plate`, `Shape::CylShell` (GEOMETRY ▸ SHEET, `add_plate`,
  `add_cylinder_shell`) and open STEP surfaces (`StepData::sheet`, thickness on the body; triangles
  refined to the element size, three quads each, orientation made consistent, boundary loops split
  at corners into `edge0..`). Solids are meshed without the sheets and the sheets added after.
- Edges and corners are selectors (`.edgeN`, `.cornerN`): clamped (fixed), simply supported
  (displacement), symmetry planes, edge / point forces; gravity on the shell mass; sheets sharing an
  edge are joined; shell nodes on or in a solid are tied to it (translations to the trilinear field,
  rotations to ½ curl u, penalty), which bonds edges to faces and carries moments.
- Results: top / bottom surface stresses (worse one on the contour, both peaks listed).
- **Validated** (`tests/shells.rs`, bench `shell_plate`, `scordelis_lo`, `pinched_cylinder`):
  simply supported plate vs Navier 0.15 % (stress 0.11 %), clamped plate 0.4 %, plate frequency
  0.3 %, Scordelis–Lo 0.6 %, pinched cylinder 0.03 %, STEP L-bracket vs plates 0.06 %, strip bonded
  into a block 1.4 %. Not yet: shells in buckling / thermal stress / large deflection / plasticity /
  contact, layered composites, offsets, triangular shell elements (STEP surfaces use split quads).

## Platform, Security, UX & Architecture (audit, 2026-11-26)

Full line-by-line checklists live in `todo.md`. Two deployment targets were audited:
- **Native laptop/desktop app (current target):** Pure-Rust native RAM/CPU + hybrid iGPU/dGPU
  power design (`main.rs::prefer_integrated_gpu`, on-demand Vulkan dGPU in `gpu.rs`) + `Core::call`
  are strong foundations, needing a hardware iGPU viewport (`P2.A2`), background meshing (`P2.A1`),
  and cross-platform `f32`/`f64` GPU adapter splitting.
- **Browser web app (laptop/desktop):** Compiling `eframe`/`egui` + CPU `render.rs` + `SHADER_F64`
  `gpu.rs` directly to WASM is **not** viable long-term (browser WebGPU lacks `f64`, WASM hits 4 GB
  before 2M–12M cells, CPU rasterization drains battery). `Core::call` instead enables a clean
  split (`P2.W`): Web DOM + Three.js/WebGL2 frontend over a Rust compute backend (or Tauri).

| # | Item | Size | Why / depends on | State |
|---|---|---|---|---|
| P2.S | Security, path sandboxing & parser DoS hardening | S–M | blocks untrusted `.simcraft`/`.stl`/`.kicad_pcb`/MCP risk; prerequisite for web/STEP | done |
| P2.A1 | Non-blocking meshing, STL BVH, `f32`/`f64` GPU split, undo & cancel cleanup | M | prevents UI freezes and panic-unwind hazards before `P2.3` (STEP) and `P2.5` (octree) | done |
| P2.A2 | Hardware iGPU 3D viewport (`eframe::egui_glow`) + modular `src/ui/` & Workbench drawer | M–L | replaces 0.6× CPU `render.rs` drag rasterizer; unlocks smooth animations, perspective & translucent enclosures | done |
| P2.U | CAE UX overhaul (3D glyphs, body pick/hide, unified edit forms, pre-flight, trackpad, Copilot) | M–L | best after `P2.A2` (hardware viewport + docked drawers) | done |
| P2.W | Web / Tauri split architecture (DOM + WebGL2/WebGPU UI + `axum` Rust backend / demo WASM) | L–XL | required for browser laptop/desktop delivery; depends on `P2.S` and `P2.A1` | planned |

### P2.S Security, path sandboxing & parser hardening (S–M) — done

- **Path trust boundaries (`session.rs`)**: Enforce an explicit workspace root (`--workspace` /
  `SIMCRAFT_WORKSPACE`) for MCP/headless file tools (`open_project`, `save_project`, `import_stl`,
  `import_kicad`, `pcb_nets`, `pcb_dc`, `export_vtk`, `make_report`, `topology_optimize`
  `export_path`), restrict extensions, and prompt before `Session::open` loads external
  `Shape::Stl` / `Shape::Pcb` paths embedded inside untrusted `.simcraft` files.
- **IPC & temp-file hardening (`bridge.rs`, `mcp.rs`, `pysimcraft`)**: Replace `/dev/urandom` + FNV
  fallback in `random_token()` with `getrandom`; enforce `0o600` on existing token files and drop
  the shared `temp_dir()` token fallback; cap concurrent bridge threads, add auth/read timeouts and
  client line-length limits (or migrate to `0o600` Unix domain sockets / named pipes); replace
  predictable `simcraft-handoff-{pid}.simcraft` in `mcp::launch_gui` with `NamedTempFile`.
- **Parser, mesh & study bounds (`geometry.rs`, `kicad.rs`, `mesh.rs`, `study.rs`)**:
  - Reject `!is_finite()` (`NaN`/`Inf`) in `Shape::validate()`, `mesh::build_mesh_ex` (`h`), and all
    tool inputs; use `checked_mul` for `dims[0] * dims[1] * dims[2]` and binary STL `n * 50`.
  - Cap STL / `.kicad_pcb` file sizes; bound S-expression nesting depth + iterative `Drop` on `Sx`
    to prevent stack overflow; clamp KiCad 5 arc subdivisions (`kicad.rs:236`) and enforce a
    `MAX_PIXELS` cap on `PcbData::from_text` (`nx * ny`) for extreme aspect ratios.
  - Require `run.responses[0].is_some()` in `study::optimize`'s `feasible` check (`study.rs:460`).
- **Escaping, SSRF & shared-state safety (`bench.rs`, `assistant.rs`, `gpu.rs`, `elastic_mg.rs`)**:
  - Escape `"` and `'` in `bench::esc` and escape all report metadata fields.
  - Move `gpu::MODE`, `LAST_DEVICE`, `FALLBACK` from process-global statics to per-session/solve
    context; allowlist/validate LLM URLs and cap `ureq` response bodies in `assistant.rs`; add
    `debug_assert!` bounds/disjointness checks around `SyncPtr` in `elastic_mg.rs`.
- **Validate**: Regression tests with malformed/extreme-aspect/deeply-nested `.kicad_pcb`, `NaN`/`Inf`
  and huge-dim `.stl`/CSG inputs, path-traversal rejections, and `cargo test --release`.

### P2.A1 Non-blocking engine, STL BVH, GPU adapter split & undo/cancel cleanup (M) — done

- **Off-UI-thread meshing & KiCad inspection (`gui.rs`, `geometry.rs`)**: Move `ensure_mesh()` out
  of `viewport()` (`gui.rs:3796`) and `net_pads()` out of `open_pcb_dc()` (`gui.rs:2325`) onto
  cancellable background jobs so large meshes/CAD never freeze the window; build a triangle BVH in
  `load_stl` so `Shape::Stl::{project, best_patch}` and `x_crossings` run in O(log T) instead of
  O(T).
- **Cross-platform laptop GPU selection (`gpu.rs`, `fdtd.rs`)**: Split `pick_adapter(require_f64)`
  so `f32` `fdtd.rs` uses `wgpu::Backends::PRIMARY` without requiring `SHADER_F64` (unlocking Apple
  Silicon Metal, Windows DX12, and integrated GPUs), reserving `SHADER_F64` for `gpu.rs` PCG (with
  a future mixed-precision `f32` fallback).
- **Undo & cancellation refactor (`session.rs`)**: Replace double `serde_json::to_string(&s.model)`
  undo diffing (`session.rs:517-523`) with explicit mutation/command tracking before `P2.3` (STEP
  B-reps) lands; migrate `check_cancel()` (`session.rs:1761-1765`) from `panic::resume_unwind` to
  cooperative `&AtomicBool` checks returning `Result` so `P2.5` (octree) and `P2.8` (transient CFD)
  can cancel cleanly inside parallel `rayon` loops.
- **Validate**: Non-blocking UI responsiveness during >500k-cell mesh generation; GPU FDTD passes
  on Metal/DX12/non-`f64` adapters; cancellation tests inside parallel loops leave no poisoned state.

### P2.A2 Hardware iGPU 3D viewport & modular UI shell (M–L) — done

- **Hardware 3D viewport (`src/ui/gl_viewport.rs`, `src/ui/viewport.rs`, `src/render.rs`)**:
  Replace CPU RGBA texture uploads (`render::rasterize` + `0.6×` drag downscaling) with a persistent
  `eframe::egui_glow` (`glow`) `PaintCallback` on the integrated GPU (preserving `prefer_integrated_gpu()`),
  retaining `render::rasterize`/`render_png` as headless/fallback. Upload `GpuScene` vertex/index
  buffers once per `(rev, sel, mesh, dark)`, animate deformations strictly via `u_deform_k` uniform,
  render into an MSAA + 24-bit depth FBO, add `perspective` and `translucent_enclosure` display modes
  (exposed in UI + `set_display`/`render_image`), deform section cuts, draw crisp `fwidth` element
  edges, and pick faces via `QuadPicker` BVH (`tests/viewport_p2_a2.rs`).
- **Modularize `gui.rs` (`src/ui/{mod,header,ribbon,browser,properties,viewport,gl_viewport,charts,dialogs,theme}.rs`)**:
  Turn `src/gui.rs` into a thin facade and replace overlapping floating `egui::Window` popups (`Charts & Path`,
  `Studies`, `PCB DC`, `Planner`, `Guide`) with a docked collapsible/resizable **🗂 Workbench** bottom drawer
  (with `↗ Pop out` / `⬇ Dock` per tab).

### P2.U CAE UX overhaul (M–L) — done

- **3D clarity & direct manipulation (`src/ui/overlays.rs`, `src/ui/viewport.rs`, `src/render.rs`)**:
  3D projected load/BC glyphs across all load types (`draw_load_glyphs`), cached perimeter hover
  highlighting + Face/Body selection mode, right-click **Select Behind (Depth Peel)** (`QuadPicker::pick_all`)
  and body visibility menu, per-body hide/ghost (`kind = 3` translucent glass in GL + software
  renderer)/isolate controls, live shape/transform ghost previews with interactive X/Y/Z 3D drag
  handles + face-center snapping, and an interactive **ViewCube** alongside the axis triad.
- **Unified forms & pre-flight diagnostics (`src/ui/properties.rs`, `src/ui/browser.rs`, `src/model.rs`, `src/ui/ribbon.rs`)**:
  Replaced the raw `json_editor` fallback in `item_editor` with shared unit-aware forms + interactive
  face chips for every body shape and all 20 load variants; added live `preflight_check` readiness
  checklists (`✓`/`⚠`/`✗` chips + MCP `preflight` tool); added searchable, collapsible Browser with
  KiCad PCB component grouping, multi-body batch actions, collapsible side panels, and PCB hot-track 3D
  pinpointing (`tests/ux_p2_u.rs`).
- **Laptop trackpad ergonomics & unified AI Copilot (`src/assistant.rs`, `src/ui/charts.rs`, `src/ui/header.rs`)**:
  Added `Space+drag` / two-finger pan (`🖱 Pan`), pinch `zoom_delta()`, keyboard shortcuts (`F`, `1–6`,
  `P`, `H`/`Shift+H`, `Delete`, `Escape`), persistent `UnitSystem` switcher (`mm·N·MPa`, `m·N·Pa`,
  `in·lbf·psi`), and unified `✨ Copilot` (offline quick-fixes, solver issue diagnosis, live-grounded
  Ollama plan with undoable tool execution, and embedded MCP setup).

### P2.W Web / Tauri split architecture (L–XL)

- **Why not WASM-only `egui`**: Browser WebGPU WGSL lacks `f64` (`gpu.rs`), `wasm32` hits < 4 GB
  RAM before 2M–12M cells, `rayon` requires COOP/COEP `SharedArrayBuffer`, and CPU `render.rs`
  drains laptop battery in WASM.
- **Target split**:
  1. **Web Frontend (TypeScript + React/Svelte + Three.js/WebGL2 or WebGPU):** Uses `session::tool_defs()`
     JSON schemas for UI parity, renders client-side binary mesh/field buffers (`Float32Array`) with
     hardware picking, gizmos, and native DOM accessibility/charts.
  2. **Rust Compute Backend (`axum` HTTP + WebSocket + binary frame streaming):** Reuses `Session` /
     `Core::call` (after `P2.S` and `P2.A1`) for full 2M–12M cell solves and native Vulkan `f64` GPU
     acceleration on a server or local companion daemon — or packaged with the exact same Web UI as a
     **Tauri** native laptop app.
  3. **Optional zero-server WASM worker:** Strip `egui`, `render.rs`, `gpu.rs`, `bridge.rs`, and `rfd`
     behind cargo features so small-mesh demos (< ~100k cells) run offline in a WebWorker.

### Not planned (for now)

Explicit dynamics (drop tests), composites lay-ups, multiphase / compressible CFD, motors in 3D
(end effects, buried magnets, axial flux; round surface-magnet motors are P3.8), acoustics, piezoelectrics, battery electrochemistry and distributed (cluster)
solving. Each is large and serves a narrower audience; revisit after P2.8.

## 0. Do first: security of the local bridge (S)

The GUI's MCP bridge (`src/bridge.rs`, `127.0.0.1:47800`) accepts any tool call from any local
process with no authentication, and tools such as `export_vtk`, `save_project` and `import_stl` take
arbitrary file paths. Fix before adding more automation:

- random token in `~/.config/simcraft/token` (mode 0600), required as the first line of a connection
  (the MCP server reads the same file);
- maximum request line length (≈ 1 MB);
- document file paths as a trust boundary.

## 1. Quick wins (S–M)

| Item | Design | Files |
|---|---|---|
| **Per-body / per-element heat sources** | `Load::HeatGeneration` gains an optional `body`; `transient_thermal` accepts an element heat vector like `thermal` already does. Prerequisite for microwave heating, PCB component power and Joule-coupled transients. | `model.rs`, `fem.rs`, `dynamics.rs` |
| **HTML reports** (Dynamic Reporting) | One self-contained HTML file: model, materials, loads table, mesh stats, PNG views from `render_png` as data URIs, results with user-set pass/fail checks, study tables, inline SVG charts. No new dependency; PDF via the browser's print. | new `report.rs`, `session.rs` (`make_report`), GUI button |
| **Python access** (PyAnsys / SAF) | Keep the JSON bridge as the protocol (no HTTP server). `simcraft serve --headless --port N`; `simcraft schema` dumps `tool_defs()`; a stdlib-only `pysimcraft` package with methods generated from the schema. | `main.rs`, `bridge.rs`, `python/` |

## 2. Dynamics on top of modal (S–M each)

All reuse the existing modal solver and validate against single-degree-of-freedom closed forms.

1. **Response spectrum** (S): participation factors Γ = φᵀMr, modal response from a spectrum table,
   SRSS/CQC combination.
2. **Harmonic response, mode superposition** (S–M): modal damping, frequency sweep stored as a
   history; validate |X| = (F/k)/√((1−r²)² + (2ζr)²).
3. **Random vibration / PSD** (M): 1σ and 3σ responses from modal PSD integration; needs per-mode
   stress fields in `Results`.
4. **Fatigue** (M): post-processing only: S-N curves per material, Goodman/Gerber mean-stress
   correction, Miner damage; works on static, harmonic and random results.

*Review note:* modal uses lumped mass; add a consistent-mass option before trusting high modes in
random and spectrum results. Full complex harmonic solves (non-proportional damping), large
deformation and two-body contact are large rewrites and come later.

## 3. Full-wave electromagnetics on the GPU (L, ≈ 8–10 weeks)

**Method:** FDTD (Yee grid) in fp32 WGSL on the existing voxel grid; frequency-domain edge elements
would need complex indefinite solves the codebase doesn't have.

- Grid: ≥ 10 cells per wavelength in the densest material (food εr ≈ 50 at 2.45 GHz → λ ≈ 17 mm →
  h ≈ 1.5 mm); fp32 fields, f64 accumulation of DFT phasors and absorbed power.
- Boundaries: PEC (oven walls), CPML (8–10 cells) on open faces; sources: WR-340 TE10 waveguide port,
  lumped ports, plane wave.
- Steady state: ramped source, run to steady amplitude, running DFT over whole periods.
- Lossy food: Debye model via auxiliary differential equations; FR-4 via loss tangent.
- Coupling: P = ½ωε₀ε''|E|² per element → transient thermal (uses §1 heat sources); re-solve EM when
  ΔT > ~3 K; turntable as an average over several rotated positions.
- EMI: Huygens box + near-to-far-field transform at CISPR frequencies.
- Validation: empty-cavity resonances (TE101), plane wave on a lossy half-space, slab absorption depth,
  WR-340 guide wavelength, 50 Ω microstrip vs Hammerstad.

*Review note:* the sub-agent sized the time step from the slowest medium (food). FDTD stability is
set by the fastest one (air): Δt = h/(c√3) ≈ 2.9 ps at 1.5 mm, ≈ 140 steps per 2.45 GHz period, not
≈ 1100. An oven at 1.5 mm (~5 M cells) should therefore solve in well under a minute on the RTX 3070 Ti.
PCB EMI needs sub-cell trace models on top (largest risk); microwave heating does not.

## 4. Electronics cooling: CFD + heat transfer (M–L)

Order: validation harness (lid-driven cavity vs Ghia, de Vahl Davis natural convection) →
**conjugate heat transfer with Boussinesq buoyancy** (energy equation on the same voxel cells,
harmonic-mean conductance at solid/fluid faces) → **zero-equation turbulence (LVEL)**, which suits a
staircase voxel grid → **geometric multigrid pressure solver** + GPU kernels → linearised **radiation**
BC, then surface-to-surface radiosity → second-order/implicit **transient flow** (validate cylinder at
Re = 100: St ≈ 0.165, Cd ≈ 1.33).

## 5. KiCad PCB import (M, ≈ 6–8 weeks)

Parse `.kicad_pcb` (S-expressions) in pure Rust: board outline, stack-up, filled zones, tracks, vias,
pads, footprints. 35 µm copper can't be voxelised directly, so each copper layer is rasterised to a
per-cell copper fraction and homogenised into **orthotropic** properties (in-plane k = Σkᵢtᵢ/Σtᵢ,
through-plane k = Σtᵢ/Σ(tᵢ/kᵢ), via density adds to k_z), quantised into a few derived materials.
Needs orthotropic conductivity/stiffness/CTE in `material.rs` and `fem.rs`. Components become heat
sources (§1); pads become named faces for current terminals. Warpage from Cu/FR-4 CTE mismatch.
Validate with slab conduction, trace resistance ρL/(wt), IPC-2152 temperature rise and bimetal
curvature. Pairs with the Irona KiCad tools for component power.

## 6. Accurate curved surfaces (L, ≈ 6–8 weeks)

**Boundary node projection**: move the voxel mesh's surface nodes onto the true CAD surface and smooth
the first layer inward. Connectivity, the sparse pattern and the GPU ELLPACK layout are unchanged.
Interior elements remain identical cubes (one cached stiffness), and only the boundary shell uses
general isoparametric hex8 with Taylor-corrected incompatible modes. Check det J > 0 and fall back
per element. Validate with the Kirsch plate (Kt = 3) and Lamé thick sphere/cylinder; target: peak
stress error from ~15 % to < 3 % at the same element size. CFD, topology and field solvers keep the
plain voxel grid.

## 7. Surrogates (SimAI-style) (M)

Gaussian-process response surfaces fitted to study runs (ARD squared-exponential kernel, inputs
normalised to [0,1], hyper-parameters by marginal likelihood, closed-form leave-one-out error).
Used for instant "what-if" sliders and expected-improvement optimisation that verifies each proposal
with a real solve. Always labelled "surrogate, not verified". Field-level surrogates later.

## Recommended sequence

1. Bridge security (§0) and per-element heat sources (§1).
2. HTML reports and Python access (§1).
3. Response spectrum → harmonic → random → fatigue (§2).
4. GPU FDTD + microwave heating (§3), then PCB EMI.
5. Conjugate heat transfer + LVEL + multigrid (§4).
6. KiCad import (§5), which feeds §3 and §4 with real boards.
7. Boundary projection meshing (§6) and surrogates (§7).
