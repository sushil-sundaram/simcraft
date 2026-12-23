# P3.5 STEP export of an optimised shape

**Why:** the blocky STL cannot be edited or assembled in CAD. FreeCAD needs a closed solid with real faces.

**Asked for with** `step: true` on `topology_optimize` (a checkbox in the window). The STL stays as it was;
the STEP file goes next to it.

## Approaches
1. Boolean operations with a CAD kernel: exact, but no dependable pure-Rust kernel exists.
2. Fit free-form patches everywhere: smooth, but fragile, and holes are no longer cylinders.
3. **Chosen:** start from the voxel boundary, whose topology is known, and move it onto real surfaces.
   Every boundary quad is either on an original surface (plane, cylinder, other) or free.

## Two builders, one boundary representation (`brep.rs`)
- **Layered** (`profile.rs`): few distinct cross-sections along an axis. Outlines become lines with tangent
  arcs within half an element; original lines and circles stay exact. Walls are planes and cylinders.
- **Smooth** (`skin.rs`): free vertices are smoothed inside half an element, the rest is projected onto its
  surfaces, flat spots are thinned out. Original planes become one face each and whole holes true cylinders;
  the free surface is made of triangles.
- Cells that only touch at an edge or corner are joined first, since that is not a solid.
- Each builder checks itself (every edge joins two faces, no crossing) and falls back to a plainer version.

## Check of the written file
Read back with the STEP importer, volume compared, cut into elements and solved again with the same cases and
limits. Results go into the study.

## Not included
Smooth free-form patches, several materials in one file, lattice infill.
