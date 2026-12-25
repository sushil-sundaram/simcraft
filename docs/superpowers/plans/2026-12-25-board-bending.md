# P4.8 Board bending: build plan

Spec: `docs/superpowers/specs/2026-12-25-phase-4-design.md`, P4.8. (Imported traces in the broadband solver came with P4.8a.)

1. `src/kicad.rs`: keep the height of every copper layer from the stack-up.
2. `src/kicad/bend.rs`: a layered plate on the board's outline. Each cell mixes copper and laminate in every layer by the real
   coverage; stretching, bending and their coupling, for a change of temperature that may differ through the thickness.
3. Checks: one side fully covered against Timoshenko's strip; half covered against SimCraft's 3D thermal stress; within 5 %.
4. Tool `board_bending`, window SOLVE > PCB > Bending, case files, guide. Bow and twist as in IPC-TM-650 2.4.22.
