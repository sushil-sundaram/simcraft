# P4.7 Print warping: build plan

Spec: `docs/superpowers/specs/2026-12-25-phase-4-design.md`, P4.7.

1. `src/warp.rs`: add the mesh's layers one by one along the build direction. A new layer is free of stress at the temperature
   where the plastic turns solid, then shrinks onto what is below it. Elastic, held by the bed, then cooled and let go.
2. Checks: two layers against Timoshenko's bimetal strip; many layers against the sum of such steps; one layer only shrinks.
3. The bent-back shape as STL: the part's own surface, moved by minus the warping.
4. Tool `print_warp`, window SOLVE > OVER TIME > Print warping, case files, guide, example.
5. Always marked approximate; a measured corner lift gives a factor for the next runs.
