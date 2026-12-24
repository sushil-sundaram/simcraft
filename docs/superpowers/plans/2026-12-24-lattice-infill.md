# Lattice Infill (P3.5b) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `lattice: {...}` on `topology_optimize`: a solid skin with a graded gyroid inside, as one closed STL.

**Architecture:** `src/lattice.rs` holds settings, property curves, layout, optimiser loop and finishing;
`src/gyroid.rs` turns a layout into triangles. `limits::Physics` and `limits::check` learn a `Law` (how stiffness,
weight, conduction and strength follow the density) so solid-or-empty and lattice share gradients and checks.

**Tech Stack:** Rust, the existing `limits`, `mma`, `design`, `outcome` (outer surface), `step` modules.

**Spec:** `docs/superpowers/specs/2026-12-24-lattice-infill-design.md`

## Global Constraints
- Defaults: `cell_mm` 8, `skin_mm` 1.2, `min_wall_mm` 0.8, `max_density` 0.6, `graded` true, no `openings`.
- Only process `fdm`, `sls` or none; `min_member_mm`, `max_member_mm`, `step: true` refused.
- At most 5 million triangles, estimated before solving. Without `lattice` nothing changes.
- Averaged against finely meshed within 15 %; STL volume within 3 %; original faces within 0.01 mm.

## Curves (ρ = density of the lattice, 0.12 to 0.8, ν = 0.35, relative to solid)
- level t = 1.5461ρ + 0.03116ρ² − 0.11046ρ³ − 0.01011ρ⁵; wall where |g| < t; thinnest wall = 2t/(√3·2π)·cell
- stiffness = ρ(0.21557 + 0.54032ρ − 0.28018ρ² + 0.50488ρ³)
- conductivity = ρ(0.60959 + 0.13667ρ + 0.21921ρ²)
- peak stress = 1.06·√(a²·vm² + c²·(E·trε)²), vm and E·trε as solid material would have at the same strain;
  a = 1.00305 − 0.54188ρ + 2.60821ρ² − 1.51026ρ³, c = 0.82554 − 1.45453ρ + 3.08146ρ² − 0.97081ρ³

## Review Focus
- Part too thin for any lattice → refused with the thickness that is needed.
- Weight share below skin plus thinnest lattice → refused, naming the lowest possible share.
- Gravity, heat, or a frequency limit with a lattice → weight and conduction follow the curves.
- Trapped pockets where skin cuts the gyroid → filled when tiny, otherwise reported for powder.
- A part with a hole or curved face → skin follows it, STL stays closed.

### Task 1: Curves and settings
**Files:** create `src/lattice.rs`; modify `src/lib.rs`, `src/session.rs`, `src/topo.rs` (`TopoSettings.lattice: Option<lattice::Spec>`)
**Produces:** `Spec { cell, skin, min_wall, max_density, graded, openings: Option<Openings { faces, diameter }> }`,
`Spec::range() -> Result<(f64, f64)>`, `level(ρ)`, `stiffness(ρ) -> (v, dv)`, `conduction(ρ)`, `peak(ρ) -> (a², da², c², dc²)`.
- [ ] Unit tests: derivatives match finite differences; density range for 8/0.8 mm is 0.35 ± 0.01; the volume fraction of
  |g| < level(ρ) sampled on 60³ is ρ ± 0.01; stiffness of the resolved cell at two densities within 6 % of the curve.
- [ ] Refusal tests in `tests/lattice.rs`: milling, members, step, unknown keys, wall too thick for the cell.

### Task 2: One law for physics and checks
**Files:** modify `src/limits.rs`
**Produces:** `Law { Simp, Lattice { share: Vec<f64> } }` (share of solid per element; negative: empty),
`Physics::with_law`, `check(.., lattice: Option<&lattice::Finish>)`.
- [ ] Extend the existing gradient tests to a lattice law with stress, movement, frequency, gravity and heat.
- [ ] A lattice of share 1 everywhere gives the ordinary solver's numbers.

### Task 3: Layout, optimiser, finish
**Files:** `src/lattice.rs`, `src/topo.rs`
- [ ] Layout: share = part of an element nearer than `skin` to the outer surface (4³ points); `keep` 1, `void` empty.
- [ ] MMA over filtered densities; mass limit or limits; then the lightest blend towards the lowest or highest density
  that passes the ordinary solvers.
- [ ] Tests: weight share met within 1 %, graded stiffer than even at equal weight, limit met and lighter than solid,
  symmetry, refusals of Review Focus.

### Task 4: Closed shape
**Files:** create `src/gyroid.rs`
- [ ] Field from distance to the outer surface, level from interpolated density, solid boxes of kept elements, drilled
  openings; marching tetrahedra with exact crossings; loose bits dropped, tiny pockets filled; trapped volume.
- [ ] Tests with their own STL reader: every edge shared by two triangles in opposite directions, volume, faces, powder.

### Task 5: Tool, window, pictures, example, guide
**Files:** `src/session.rs`, `src/ui/ribbon.rs`, `src/ui/mod.rs`, `src/ui/charts.rs`, `src/report.rs`, `src/study.rs`,
`src/batch.rs`, `examples/gen_lattice.yaml`, `docs/USER_GUIDE.md`, `docs/ROADMAP.md`, `README.md`
- [ ] Form section, slice picture beside the STL and in the report, batch files, example run in the window.

### Task 6: Proof
- [ ] Finely meshed skinned bar in bending and in tension against the averaged one, both within 15 %.

### Task 7: Everything
- [ ] Full tests, clippy, quick benchmark, self-review of the branch, commit.
