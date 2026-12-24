# Motor Section Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: superpowers:executing-plans. Executed natively in one session.

**Goal:** a 2D motor analysis in SimCraft that gives trustworthy torque, cogging and EMF, usable in studies.

**Architecture:** a new module `src/motor/` holds the whole physics and knows nothing of the 3D model: numbers in, results
out. `Model` gains `motor: Option<MotorSpec>`, `Session` keeps the last `MotorResult` beside `results`, and the existing
entry points (`solve`, `get_results`, studies, batch, report) branch on `AnalysisType::Motor`.

**Tech Stack:** Rust; `spade` 2.15 as a direct dependency (constrained triangulation, already in `Cargo.lock`);
existing `sparse::NodeSparse` (block size 1) and `sparse::Factor`; `rayon` over rotor positions.

**Spec:** `docs/superpowers/specs/2026-12-24-motor-section-design.md`

## Global Constraints
- Lengths in mm at the interface, SI inside `src/motor/`. Current is peak A per phase; torque is for the full `length`.
- Rotor positions are whole divisions of the gap ring. No remeshing or interpolation between positions.
- The same input gives the same output on any number of cores.
- Every long loop checks for cancel. No result with NaN or an unconverged Newton solve is ever returned as a number.
- Accepted ranges in the spec's check table are fixed before the first comparison and are not widened to pass.

## Review Focus
- `magnet_arc` 1 (magnets touch) and 0.3: both mesh, and no sliver triangle spoils the solve.
- A study that changes `slots` or `poles` to a pair that cannot be balanced → that design fails with a reason, the study goes on.
- `current` 0 → torque constant, ripple and efficiency are absent, not NaN or infinite.
- Very high current → Newton converges, or the solve stops with "did not converge"; never a quiet wrong value.
- Old project file without `motor`, and a motor project opened, saved and reopened → both load; undo restores the motor.

### Task 1: The motor's numbers and shape
Files: create `src/motor/{mod,spec,winding}.rs`; test `tests/motor.rs`.
Produces `MotorSpec` (serde, spec's fields and defaults), `MotorSpec::check(&self) -> Result<()>`,
`winding::layout(slots, poles, span, layers) -> Result<Winding>` with `Winding { sides: Vec<[Option<CoilSide>; 2]>, factor: f64 }`
and `winding::sector(slots, poles) -> (repeats, antiperiodic)`.
- [ ] Tests: 12/10 winding factor 0.933 (two layers) and 0.966 (one layer), 9/8 0.945, 12/8 0.866; 12/10 sector (2, true),
  12/8 (4, false); 10/8 refused and the message names possible slot counts; each impossible shape names its field.
- [ ] Implement; tests pass; commit.

### Task 2: Mesh
Files: create `src/motor/mesh.rs`; `Cargo.toml`.
Consumes `MotorSpec`. Produces `MotorMesh { nodes, tris: Vec<[u32; 6]>, region, ring, bc_pairs }` and
`build(&MotorSpec, Quality) -> Result<MotorMesh>`. Arcs are divided first and kept (`keep_constraint_edges`);
the ring's two circles have equal divisions; the ring itself is made by hand, the rest by `spade`.
- [ ] Tests, inner and outer rotor: region areas match the exact areas within 0.1 %; no negative Jacobian; smallest angle
  above 15° outside the ring; sector edges match node by node; ring divisions are a multiple of the cogging steps.
- [ ] Implement; tests pass; commit.

### Task 3: Field solver
Files: create `src/motor/solve.rs`; modify `src/material.rs` (`bh_curve: Vec<[f64; 2]>`, `iron_loss`).
Produces `FieldProblem::new(&MotorMesh, &Materials)`, `.solve(shift: usize, currents: [f64; 3], magnets: bool) -> Result<Field>`,
`Field::torque()`, `Field::linkage() -> [f64; 3]`. Steel uses ν(B²) from a monotone cubic through the curve; Newton with
step halving, stops at a relative residual of 1e-6, at most 40 steps.
- [ ] Tests: spec checks 1 (magnet in uniform field, 0.1 %), 2 (slotless, 1 %, both rotor kinds) and 3 (iron ring, 0.5 %);
  half section equals full section to 1e-6; torque unchanged when the rotor turns by one whole sector.
- [ ] Find a published M19 B–H curve and loss table; record the source beside the numbers.
- [ ] Implement; tests pass; commit.

### Task 4: Runs and results
Files: create `src/motor/run.rs`.
Produces `run(&MotorSpec, &[Material], Progress) -> Result<MotorResult>` with quantities, curves and one field per step;
`MotorResult::summary() -> Value` in the `quantities` / `curves` shape that `study::response` and batch checks read.
- [ ] Tests: spec check 4 (energy, 0.5 %); average cogging under 1 % of its peak; EMF scales with speed, torque with
  length; ripple repeats every 60 electrical degrees; zero current gives no torque constant; cancel stops within a step;
  result equal with 1 and 16 threads.
- [ ] Implement, positions in parallel; tests pass; commit.

### Task 5: Measured motor, mesh and speed (stop here if it fails)
Files: `src/bench.rs`, `tests/motor.rs`.
- [ ] Write down the assumed steel, tooth-tip shape and recoil permeability in the bench case, before the first run.
- [ ] Bench cases for spec checks 2, 5 and 6; time a `normal` solve against the 30 s target.
- [ ] If a value is outside its range: find the cause and report it to the user. No change of assumptions to fit.
- [ ] Commit.

### Task 6: Session, projects, studies, batch
Files: `src/{model,session,study,batch,report,render}.rs`; tests in `tests/{motor,batch,optimize}.rs`.
Produces the tool `set_motor` (all fields optional after the first call), `AnalysisType::Motor` (key `motor`), targets
`motor.<field>`, responses `quantity:<name>`, `render_image` of the section.
- [ ] Tests: `set_motor` → `solve` → `get_results`; undo; project round trip; old project loads; 3D-only tools refuse;
  parameter study and optimise over `motor.slot_opening` and `motor.tooth_width`; unbalanced design fails alone;
  `simcraft run` passes and fails a cogging check, and `--estimate` works.
- [ ] Implement; tests pass; commit.

### Task 7: Window
Files: create `src/ui/motor.rs`; modify `src/ui/{mod,ribbon,charts}.rs`.
- [ ] Drawer tab **Motor**: form with units and live outline, section coloured by flux density with a position slider,
  curves for cogging, torque and EMF. An impossible shape shows its reason beside the form.
- [ ] Drive it on a virtual display: enter the example, solve, turn the slider, run a study, apply a design. Look at the pictures.
- [ ] Commit.

### Task 8: Example, documents, full checks
Files: `examples/joint_motor.yaml`, `README.md`, `docs/{USER_GUIDE,ROADMAP}.md`, `src/help.rs`.
- [ ] Example runs as written in its header; its best design is solved again with `fine`.
- [ ] Guide: when to trust it, known limits, fields; roadmap entry and the "Not planned" note about motors corrected.
- [ ] Full tests, clippy, quick benchmark compared with the previous one.
- [ ] Commit; ask before pushing and opening the pull request.
