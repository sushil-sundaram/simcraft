# P3.4 Manufacturing limits in topology optimisation

Built on the go-ahead "Start P3.4" of 2026-12-23. The choices below were made while building and have not
been reviewed one by one.

## Why
A light shape that nobody can print or mill is not an outcome. The process has to be known while the shape is
being found: trimming afterwards costs strength the optimiser counted on.

## What
`manufacturing` on `topology_optimize`: at most one process (`fdm`, `sls`, `milling`, `extrusion`, `sheet`)
and, with any process or none, `min_member_mm` and `max_member_mm`. Works with load cases, limits, heat and
the design space. Every rule appears as a check beside the limits, so a batch run fails on a broken one.

## How (`src/manufacture.rs`)
Each rule exists twice: smooth, inside the optimiser with its gradient, and exact, on the finished shape.

| Rule | Inside the optimiser | On the finished shape |
|---|---|---|
| Overhang | an element is no denser than the densest one that could hold it (Langelaar 2017) | drops what nothing holds, counts what is left |
| Milling | an element is at least as dense as anything between it and the tool, for every direction | fills what a round tool of the given size cannot reach |
| Powder | none | fills enclosed cavities |
| Extrusion, sheet | one density per line of elements | checked |
| Smallest member | the filter has that radius, and physics sees a layout thinned to a 0.6 threshold | drops or thickens thinner members; largest ball that rolls through all material |
| Largest member | no ball of that size is more than 80 % full | largest ball that fits |

- The rules bind what the optimiser removes. Holes of the original part are taken as drilled afterwards.
- Milling empties the way to each keep-out from its nearest open side before starting.
- Overhang angles are those a cubic grid can follow; a request is rounded to the stricter side.
- Exact repairs can leave a load hanging by a corner. So several cuts between solid and empty are solved and
  the one that gives least for its mass is taken, thin spots are tried both dropped and thickened, and
  whether every load reaches a support is a check of its own.
- Without `manufacturing`, nothing changes.

## Approaches
1. **Rules inside the density field** (chosen): one more step between design variables and physics, the same
   optimiser for every mix of goals.
2. Penalise violations in the goal: simple, but needs tuning per part and still leaves violations.
3. Repair afterwards only: exact but blind; it cuts load paths or adds weight.

## Not included
Bent sheet (needs a surface to follow, not a slab), draft angles, tool length and holder, residual stress and
layer strength in prints, automatic choice of build direction. Lattice infill moves to P3.5: it needs the
smooth output geometry.
