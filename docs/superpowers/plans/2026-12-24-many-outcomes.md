# Many outcomes (P3.7) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: superpowers:executing-plans (the user approved building it in this session).

**Goal:** `explore_outcomes` solves every mix of material and process, prices each shape and marks the best trade-offs.

**Architecture:** the shape-making part of `topology_optimize` moves to `topo::make`. `explore.rs` turns mixes into runs and
calls it, `cost.rs` prices shape numbers without a solver, `Study` carries the outcomes to batch, window and report.

**Tech Stack:** Rust, serde_json, sha2, egui.

**Spec:** docs/superpowers/specs/2026-12-24-many-outcomes-design.md

## Global Constraints
- At most 40 outcomes. Defaults: goals mass, cost, displacement (Steady Thermal: temperature instead of displacement);
  strictness [1]; quantity 1; resume true; currency label "INR".
- An outcome equals the same `topology_optimize` run alone. New prices or rates never cause a solve.
- Default rates are guesses and are shown as such, in the result, the report and the guide.
- Existing results stay as they are: quick benchmark and all present tests.

## Review Focus
1. Two names that differ only in case or odd characters would share files → refused before solving.
2. A folder with files that are not ours, or of another project → never reused, only same-named outcome files replaced.
3. Undo after `open_outcome` → materials back as they were.
4. The geometry changed since the run → `open_outcome` refuses instead of showing a wrong shape.
5. Every mix fails → a readable table, exit code 1, no crash in chart or report.

### Task 1: Cost and time
**Files:** create `src/cost.rs`; modify `src/material.rs`, `src/session.rs` (`define_material`), `src/lib.rs`.
**Produces:** `Material.price_per_kg: Option<f64>`; `cost::price(&Material) -> Option<f64>` (own price, else the library's by name);
`ShapeNumbers{volume_mm3, area_mm2, size_mm: [f64;3], outline_mm}`; `ShapeNumbers::of(&Mesh, &[f64], &dyn Fn(usize)->bool, sheet_axis: Option<usize>)`;
`Rates::default()/apply(&Value)`; `estimate(&ShapeNumbers, &Process, &Material, &Rates, quantity) -> Result<Cost{machine_h, setup_h, material_kg, material, machine, fixed, total}>`.
- [ ] Tests in `cost.rs`: one block 100×50×20 mm per process against numbers worked out by hand; rates override; unknown rate refused;
  quantity shares setup and fee; `ShapeNumbers::of` of an L-shaped mesh. See them fail, implement, pass, commit.
- [ ] Materials *PETG (printed)* and *ASA (printed)* with robot-studio's values and 22 / 20 MPa; test the values.

### Task 2: The step itself
**Files:** create `src/explore.rs`; modify `src/topo.rs`, `src/study.rs`, `src/session.rs`; test `tests/outcomes.rs`.
**Produces:** `topo::make(model, mesh, settings, stl, step: Option<&str>, prog) -> Result<Made{tr, triangles, step_path, mass_kg}>`;
`TopoSettings.judge: bool` (solve the finished shape even without limits); `explore::best(&[Option<Vec<f64>>]) -> Vec<Verdict>`;
`study::Outcome`; `Study{outcomes, goals, rates, folder}`; tools `explore_outcomes`, `open_outcome`.
- [ ] Unit test: `best` against brute force on random tables with ties.
- [ ] `tests/outcomes.rs`: same as `topology_optimize` alone; impossible mix fails alone; steel keep body stays steel; resume
  reuses, changed load repeats, changed price does not; stop keeps finished ones; open and undo; name clashes; missing price;
  strictness scales limits; no `process` with a cost goal refused.

### Task 3: Batch, example, report
**Files:** modify `src/batch.rs`, `src/report.rs`; create `examples/gen_outcomes.yaml`; test `tests/outcomes.rs`.
- [ ] `simcraft run`: exit 0 with a valid outcome, 1 without; files listed; body-and-normal faces inside mixes; `--estimate`
  uses the largest member size; result has no times of day or durations.
- [ ] Report: table, chart, picture and limits of each ★, reasons, rates.
- [ ] Example measured: under 10 minutes.

### Task 4: Window
**Files:** modify `src/ui/ribbon.rs`, `src/ui/charts.rs`, `src/ui/mod.rs`; `Form::Outcomes`.
- [ ] Form with mixes (add, copy, remove), strictness, goals, quantity, number of solves; common limits from the Topology form.
- [ ] Studies tab: sortable table, chart of two goals, click opens. Driven on a virtual display, pictures looked at.

### Task 5: Guide, roadmap, full suite, benchmark, self-review
