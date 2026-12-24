# P3.5b Solid skin with a graded lattice inside

**Why:** topology optimisation removes material from the outside in. A housing, grip or thick link whose
outside must stay as drawn cannot be made lighter that way today. A printer can make it hollow, with a lattice
inside that carries the load between the skins.

**Asked for with** `lattice: {...}` on `topology_optimize`, or a "Lattice inside" section in its form.

## Approaches
1. **Skin plus lattice** (picked by the user, 2026-12-24): the outer shape stays, the inside becomes a gyroid
   that is denser where the load is high. Needs a thick part. The result is a mesh file, not a CAD solid.
2. Slicer infill: count the inside of an optimised shape as a percentage of infill. Small job, works on thin
   members, layer printing only; strength depends on slicer and pattern.
3. Fill an optimised shape with a modelled lattice. Dropped: on the P3.7 example bracket (members about 6 mm)
   there is no room for a single 6 mm cell inside a 1.2 mm wall.

## Goals
- Outer faces and holes stay where they were drawn.
- Stiffest part of a given weight, or lightest part within limits, as `topology_optimize` does now.
- One closed STL that a slicer takes as it is, for layer printing and powder printing.
- Numbers that hold: the averaged lattice is checked against a finely meshed one.

**It would be a failure if** the picture looked right but the strength was a guess, or powder was trapped inside.

## Settings
| Name | Meaning | Default |
|---|---|---|
| `cell_mm` | size of one gyroid cell | 8 |
| `skin_mm` | thickness of the solid skin | 1.2 |
| `min_wall_mm` | thinnest lattice wall the printer makes; sets the lowest density | 0.8 |
| `max_density` | densest lattice | 0.6 |
| `graded` | `false`: the same density everywhere | true |
| `openings` | faces to drill, and `diameter_mm`, to let powder out | none |

- `volume_fraction` counts the whole part, skin included. A value that skin plus thinnest lattice already exceeds is
  refused, naming the lowest possible one.
- Material behind loads and supports, `keep` bodies and `keep_faces` stay solid. `keep_out` stays empty.
- Works with load cases, limits, heat and symmetry. The process may be `fdm`, `sls` or none; the others, and
  smallest and largest member, are refused with the reason. `step: true` is refused too.
- A region narrower than two cells between its skins gets a warning: averaged numbers are unreliable there.

## Lattice properties
Calculated for one repeating cell on a 48³ grid with Poisson's ratio 0.35 (64³ changes stiffness by 4 %):

| Density | Wall / cell | Stiffness / solid | Conductivity / solid | Peak stress / average, pull |
|---|---|---|---|---|
| 0.19 | 0.062 | 0.060 | 0.12 | 16 |
| 0.29 | 0.094 | 0.103 | 0.19 | 10.5 |
| 0.39 | 0.126 | 0.157 | 0.27 | 7.6 |
| 0.49 | 0.157 | 0.224 | 0.35 | 5.8 |
| 0.59 | 0.191 | 0.312 | 0.45 | 4.5 |

- Stiffness differs by direction by at most about 16 %, so the lattice is treated as equal in all directions.
- Peak stress is the value that 99 % of the wall stays below. All-round pressure also stresses a lattice, unlike
  a solid, so its strength measure gets a pressure term, calculated the same way. For random mixed loads the measure
  is within about 15 % of the calculated peak.
- Smooth curves through these values go into the code, with a test that recomputes points of the table.
- Walls of a gyroid are thinner in some spots than in others. With 0.8 mm at the thinnest spot, an 8 mm cell is about
  35 % dense at least and a 12 mm cell about 23 % (corrected while planning; first given as 31 and 21 %).

## How (`src/lattice.rs`)
1. **Layout.** Each element is skin, lattice, solid or empty. Where an element is thicker than the skin it holds a
   mix of skin and lattice by volume. That puts the skin slightly too far inwards, so stiffness errs low.
2. **Optimiser.** The existing gradients and update, with the lattice curves in place of the solid-or-empty
   penalty and densities held between lowest and highest. Nothing is rounded to solid or empty at the end.
3. **Check.** The finished layout is solved by the ordinary solvers, with one averaged material per percent of
   density. Limits are judged on peak stress in wall and skin. Mass and movement of the fully solid part are
   shown beside it.
4. **Shape.** Wall thickness follows the density smoothly. Skin, lattice, solid regions and openings are one
   distance field, cut into triangles by a method that always gives a closed surface. Points on original faces
   are moved exactly onto them.
5. **Powder.** With `sls`, empty space that no opening reaches is a failed check with its volume. A gyroid has two
   separate channel systems, so openings are placed to reach both.

The view gets the density in colour and a cut through the real lattice; the report gets both pictures.

## Proof
- Averaged against finely meshed: a skinned bar in bending and one in tension, stiffness within 15 %.
- Gradients against finite differences, as for the other goals.
- The STL is closed, its volume is within 3 % of the calculated one, and original faces are within 0.01 mm.
- Weight limit, limits, symmetry, refusals and trapped powder each have a test.
- `examples/gen_lattice.yaml`: a thick robot link, lightest shape within a movement limit.

## Known limits
- Printed walls are taken as strong as the material in every direction; layers are weaker in reality.
- Buckling of thin lattice walls and fatigue are not judged.
- Sharp outer edges may be rounded by up to one sampling step, about 0.5 mm with an 8 mm cell.
- Files are large: roughly 50 to 150 MB for a part of 100 × 60 × 40 mm. The number of triangles is estimated
  before solving, and a run that would exceed 5 million is refused with the cell size that fits.
- For one single load, a solid optimised shape is usually stiffer at the same weight. The guide says so.

## Not included
Strut lattices, slicer infill percentages, lattice mixes in `explore_outcomes`, STEP or 3MF output, removing whole
regions as well as grading them.

## Left to the builder
Function names, the exact form layout, the triangle method, and the placing of openings within a chosen face.
