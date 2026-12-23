# P3.2 Design space: keep, keep-out, starting shape and symmetry

Approved in conversation on 2026-12-23.

## Why
robot-studio should be able to ask for "the stiffest part that fits here" from the robot's contract, with
nobody clicking faces. Before this, only elements under loads and supports stayed solid, and the only way to
describe empty space was a cut.

## What
Every body has a role:

| Role | Ordinary solve | Topology optimisation |
|---|---|---|
| `design` (default, stored as `solid`) | material | may be removed |
| `keep` | material | always solid |
| `keep_out` (+ `clearance_mm`) | ignored | always empty |
| `start` | ignored | where the optimiser's material starts |

- A keep-out empties every element it touches, grown by the clearance. It never rounds in the part's favour.
- A keep region covers the elements whose centre is inside it (the mesher's own rule).
- A keep region whose element centres fall inside a grown keep-out is an error that names both bodies. Where
  they only share boundary elements, the keep-out wins and the result says how many elements were lost.
- `keep_faces` + `keep_depth_mm`: a solid layer behind faces (bearing seats, mating faces).
- `mirror`: up to one plane per axis; `repeat`: n copies around an axis. One or the other.
- Stops before iterating when a load acts on emptied space, a support is wholly emptied, or a load cannot
  reach a support through the space that is left.
- The result reports mass, connected pieces, each region, and warns when the shape does not connect.
- `gen_design.yaml` is an ordinary `simcraft run` case using these arguments, not a second format.

## Approaches
1. **Roles on bodies** (chosen): visible, movable, undoable and saved like any body; works for all shapes.
2. Region lists on the optimiser command: less code, but invisible in the window and not saved.
3. SimCraft reads `interfaces.yaml`: ties SimCraft to robot-studio's format.

Emptied elements stay in the mesh with next to no stiffness, as removed material already does, so faces,
loads and the density view need no second mesh. Their weight is left out of gravity loads.

## Not included
Swept volumes and rotated boxes (use STEP), stress limits, several load cases, manufacturing limits, smooth
STEP output. The robot-studio side that writes the case from the contract is a separate change there.
