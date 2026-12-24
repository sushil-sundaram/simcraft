# P3.7 Many outcomes: material × process, trade-offs, rough cost and time

Status: written design, waiting for approval.

## Why
A work order should be able to say "generate the hip bracket" and get several checked, buildable parts to choose
from. Today one `topology_optimize` run gives one shape for one process. Comparing PETG printed with aluminium
milled means editing the case and collecting the numbers by hand, and nothing says what a part costs or how long it
takes to make.

## Goals
- One step tries every mix of material and process and lists the outcomes with mass, stiffness, cost and time.
- It marks the best trade-offs, and keeps failed mixes with their reason.
- Every outcome is a full result: its own shape, judged against the limits, with its own files.
- An interrupted run continues where it stopped.

## Not included
Live quotes, lattice infill (P3.5b), automatic choice of print direction, weaker layers as a direction-dependent
strength, trade-offs over the dimensions of a FreeCAD part, assembly cost, and any change to robot-studio.

## Approaches
1. **A full solve for each mix** (chosen by the user on 2026-12-24). The shape fits its process and its limits are
   judged on the finished part. Slow: seconds to several minutes per outcome.
2. Quick estimates on a coarse mesh, then full solves for the best few. Faster, but a coarse mesh can reject a good
   mix, above all one with thin walls.
3. One shape in many materials. Fastest, but a shape made for printing often cannot be milled.

## What it looks like
```yaml
post:
  - op: explore_outcomes
    mixes:
      - {name: petg, material: PETG (printed), manufacturing: {process: fdm, direction: +z, min_member_mm: 6}, limits: {safety_factor: 3}}
      - {name: nylon, material: Nylon PA12, manufacturing: {process: sls, min_member_mm: 6}, limits: {safety_factor: 3}}
      - {name: aluminium, material: Aluminum 6061-T6, manufacturing: {process: milling, directions: [+y, -y], tool_diameter_mm: 6}, limits: {safety_factor: 2}}
    limits: {displacement: [{faces: [Pivot.side], max_mm: 0.5}]}     # for every mix
    strictness: [1, 1.5]
    goals: [mass, cost, displacement]
    quantity: 1
    rates: {fdm: {per_hour: 60}}                                     # only what differs from the defaults
```
```
  outcome        mass    movement  cost     time    limits
★ petg           0.092   0.48 mm   ₹  410   5.1 h   met
★ aluminium      0.071   0.12 mm   ₹2,900   1.9 h   met
  nylon          0.078   0.50 mm   ₹1,900   9.0 h   met        beaten by: …
  petg ×1.5      —       —         —        —       not met: smallest member 4.0 mm, must be 6
```
(The numbers only show the layout.)

## How it behaves
**Mixes.** `manufacturing` is the same object as in `topology_optimize`, and so are the other shared arguments
(`limits`, `load_cases`, `keep_faces`, `mirror`, `repeat`, `iterations`, `step`). A mix's `limits` are laid over the
common ones. The mix's material goes to every *design* body, and to *keep* bodies that have the same material as a
design body. Other bodies, such as a steel insert, stay as they are.

**Strictness** makes one mix into several outcomes. 1.5 multiplies the safety factor and lowest frequency by 1.5 and
divides the highest stress and movement by 1.5. Temperature is not scaled. Without limits, `volume_fraction` may be
a list instead. At most 40 outcomes in one run.

**Movement** is the largest total deformation of the finished shape over all load cases. It stands for stiffness,
because it can be compared between materials and read directly. In a Steady Thermal case there is no movement: the
goal `temperature` (highest temperature) takes its place, also in the default goals.

**Best trade-offs.** An outcome is marked ★ when it meets every limit and no other valid outcome is at least as good
on every goal and better on one. Goals: `mass`, `cost`, `time`, `displacement`. Default: mass, cost, displacement.
Each unmarked valid outcome names one that beats it.

**Failures** belong to one outcome. A mix that cannot be solved or misses a limit is listed with the reason and the
run goes on. In `simcraft run` the case fails if there is no valid outcome; other checks can use the quantities
`Valid outcomes`, `Best trade-offs`, `Lowest mass`, `Lowest cost` and `Shortest time`.

**Files** go to a folder: `<id>-outcomes/` in `simcraft run`, otherwise `folder`, or `<project>-outcomes/` next to the
project, or a new folder in `~/SimCraft`. It holds
`<outcome>.stl`, `<outcome>.step` with `step: true`, `<outcome>.density`,
and `outcomes.json`, which is rewritten after each outcome. With `resume: true` (default) an outcome is reused only if
the SHA-256 of its model, settings, element size and SimCraft version is the same. New prices or rates never cause a
new solve: cost is worked out from the stored shape numbers.

**Opening an outcome.** `open_outcome {name}` sets that mix's material in the model and shows its shape. It is one
undo step.

## Cost and time
Rough numbers for comparing mixes, not quotes. They are worked out from the finished shape: volume `V`, surface `A`,
box around the part, height `H` along the build direction. `quantity` parts share the setup and tooling.

| Process | Machine time per part | Material used |
|---|---|---|
| fdm | `V` / deposit rate + layers × time per layer | `V` × 1.1 |
| sls | `H` × time per mm, times the share of the bed that the part's box takes | `V` × 1.5 (powder that cannot be reused) |
| milling | (stock − `V`) / removal rate for the material + `A` / finishing rate | box + 2 mm on each side |
| extrusion | cut time per part | `V` × 1.05 |
| sheet | outline length × thickness / cutting rate for the material | flat box + 5 mm on each side |

Cost = material mass × price per kg + (machine time + setup time / quantity) × hourly rate + fixed fee / quantity.
Milling counts one setup per tool direction. The fixed fee is the die for an extrusion and an order fee elsewhere, so
an own printer (low rate, no fee) and a service (higher rate, a fee) use the same formula.

- Printed parts count as solid, because that is what was solved. Supports under keep regions are not counted.
- Every rate can be changed in `rates`. The defaults are my guesses in rupees, are written in the result and the report,
  and the guide says to replace them. `currency` is only a label.
- Materials get a `price_per_kg` (also in `define_material`). If cost is a goal and a price is missing, the run stops
  before solving and says which one.
- No `process` in a mix: no cost or time. Such a mix is refused if either is a goal.

**New materials:** *PETG (printed)* and *ASA (printed)*, with the values robot-studio uses, but with the strength
between layers (22 and 20 MPa) in every direction. That is safe and gives slightly heavy parts. PETG-CF needs the user's
datasheet values, through `define_material`.

## In the window and the report
- **OPTIMIZE ▸ Outcomes**: a list of mixes with add, copy and remove, the common limits, strictness, goals and quantity.
  The number of solves is shown before the start.
- **Studies tab**: the table above, sortable, and a chart of two chosen goals with ★ outcomes joined. A click on a row
  opens the outcome. Rows appear as they finish; Stop keeps them.
- **Report**: table, chart, a picture and the limits of each ★ outcome, the reasons of the failed ones, the rates used.

## Parts of the code
- `src/explore.rs`: mixes to settings, the loop, resume, trade-offs. Calls the same function as `topology_optimize`,
  which is first moved out of `session.rs` so that both give the same shape.
- `src/cost.rs`: shape numbers, rates, formulas. No solver in it.
- `Study` gets `outcomes`; kind `outcomes`. Outcomes run one after another, since each solve already uses all cores.

## How it is checked
1. Cost and time of a plain block for each process against numbers worked out by hand.
2. The trade-off marks against a brute-force comparison on random tables, ties included.
3. An outcome is identical to the same `topology_optimize` run alone: same density, same limits.
4. An impossible mix fails alone; a stopped run continues without repeating a solve; a changed load repeats them all;
   a changed price repeats none.
5. Materials: a steel keep body keeps its steel.
6. Through `simcraft run`: exit code 0 with a valid outcome, 1 without. `--estimate` gives the memory of the largest one.
7. `examples/gen_outcomes.yaml` with the three mixes above runs as written, in under 10 minutes on this computer. To be
   measured; if it is missed, I will say so.
8. The window is driven on a virtual display and the pictures looked at.

## My calls, to check while reading
- Movement, not compliance, stands for stiffness.
- Strictness is one number for all limits.
- The weaker between-layer strength is used in every direction.
- Default currency rupees, taken from robot-studio's preferences.
- A run without any valid outcome fails, even when no check is written.
