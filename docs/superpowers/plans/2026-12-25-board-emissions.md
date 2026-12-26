# Board emissions: build plan (P4.8a)

**Goal:** Broadband EM sees the copper of an imported KiCad board, so that a port from a pad to its plane gives the
radiated field of the real layout. Asked for by Irona (`irona sim emi`); half of P4.8 in the
[Phase 4 design](../specs/2026-12-25-phase-4-design.md), moved to the front.

## Decisions

- **A grid of its own.** With a board in the model the fields are solved on graded grid lines, not on the mesh: the element
  size is the cell across the board, every layer of insulation has at least one cell, cells grow by 1.3 outward. The mesh
  only shows the solids and is coarser when the element size is small.
- **Scaled fields.** The solver stores E·l/h and H·l'/h, so the update loops and the GPU shader keep their plain
  differences and only the coefficients know the cell sizes. On cubes nothing changes.
- **Copper is edges.** Each layer lies on a grid plane; an edge is metal when both its ends belong to the same net. Vias are
  edges between the layers. Copper without thickness or loss.
- **Nets stay apart.** Copper is drawn net by net on the nodes. A thin track becomes a path one edge wide; where two nets
  want one node the later one is cut and reported.
- **Ports land on copper.** An end that misses it by up to a cell is moved; one that touches none is reported.
- **GPU.** The steps run in chunks between two field samples, with ports and records in the shader.

## Accuracy targets

| Check | Target |
|---|---|
| Impedance and εeff, wide trace over the bottom plane and thin trace over an inner plane | 5 % of Hammerstad–Jensen |
| Small loop, field at 3 m | 1.5 dB of η π A I / (r λ²) |
| Radiated against delivered power of the loop | 5 % |
| Models without a board | same results as before |

## Left out

Copper loss and thickness, component leads, cables, and part-covered cells at the edge of a track (its width is rounded to
whole cells).
