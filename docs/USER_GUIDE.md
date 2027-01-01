# SimCraft User Guide

SimCraft is a desktop finite-element simulation app for structural, thermal, electromagnetic and
fluid problems. You build a simple 3D model, pick an analysis, apply supports and loads, solve, and
read the results — by hand in the app, or by asking an AI agent (Claude Code, Antigravity, …) to
drive it for you.

**Contents**

1. [Installing and starting](#1-installing-and-starting)
2. [A tour of the window](#2-a-tour-of-the-window)
3. [Your first simulation in 5 minutes](#3-your-first-simulation-in-5-minutes)
4. [Geometry](#4-geometry)
5. [Materials](#5-materials)
6. [Meshing](#6-meshing)
7. [The analyses](#7-the-analyses)
8. [Loads and supports reference](#8-loads-and-supports-reference)
9. [Reading results](#9-reading-results)
10. [Optimization studies](#10-optimization-studies)
11. [CPU and GPU compute](#11-cpu-and-gpu-compute)
12. [The Simulation Planner (local AI)](#12-the-simulation-planner-local-ai)
13. [Driving SimCraft from AI agents (MCP)](#13-driving-simcraft-from-ai-agents-mcp)
14. [Units cheat sheet](#14-units-cheat-sheet)
15. [Accuracy and validation](#15-accuracy-and-validation)
16. [Troubleshooting](#16-troubleshooting)
17. [Limitations](#17-limitations)

---

## 1. Installing and starting

**Ready-made programs** for Linux (x86-64), Windows (x86-64) and macOS (Apple silicon) will be on the
[releases page](https://github.com/sushil-sundaram/simcraft/releases) once the first release is out. Unpack the file and start
`simcraft`. GitHub builds the Windows and macOS programs and runs part of the accuracy checks on them, but **nobody has tried
them by hand**. They are not signed, so the system asks before the first start.

**From source:**

```bash
git clone https://github.com/sushil-sundaram/simcraft
cd simcraft
cargo build --release          # needs a recent Rust toolchain
./target/release/simcraft      # start the app
```

On Linux, add a launcher entry and icon (shows up in your app menu / dock):

```bash
scripts/install-desktop.sh
```

Command-line options:

| Command | What it does |
|---|---|
| `simcraft` | Open the app |
| `simcraft model.simcraft` | Open the app with a project |
| `simcraft mcp [--workspace DIR]` | Run the MCP server for AI agents (see §13) |
| `simcraft serve [--port N] [--workspace DIR]` | Headless server for Python scripts (no window) |
| `simcraft run CASE --out DIR` | Solve a case file without a window, with pass/fail checks (§13) |
| `simcraft schema` | Print every tool with its JSON schema |
| `SIMCRAFT_GPU=discrete simcraft` | Let the window itself render on the discrete GPU (normally it stays on the integrated GPU) |
| `SIMCRAFT_PORT=…` | Change the local port used between the app and the MCP server (default 47800) |
| `SIMCRAFT_WORKSPACE=…` | Confine MCP / headless file tools (`open_project`, `save_project`, `import_stl`, `import_step`, `import_kicad`, `export_vtk`, `make_report`) to this directory |
| `SIMCRAFT_LLM_URL=…` | Address of the local model server for the Planner (default `http://127.0.0.1:11434`) |
| `SIMCRAFT_LOCAL_ONLY_LLM=1` | Restrict `SIMCRAFT_LLM_URL` to loopback hosts (`127.0.0.1`, `localhost`, `::1`) |

---

## 2. A tour of the window

```
┌ SimCraft  File  Examples  Connect AI  ✨ Copilot  🗂 Workbench ──────── ● MCP ready  ☀/🌙 ┐
│ GEOMETRY  MATERIAL  SETUP  MESH  SOLVE  RESULTS          ← ribbon tabs           │
│ [tools for the selected tab, grouped CREATE · MODIFY · READINESS …]              │
├──────────────┬───────────────────────────────────────────────┬──────────────────┤
│ BROWSER      │                 3D VIEWPORT                   │ PROPERTIES       │
│ 🔍 Filter    │  legend · title             [view toolbar]    │ unit-aware forms │
│ Geometry     │                                               │ (Create & Edit), │
│  (👁/👻/🚫)  │  3D glyphs · ghost gizmos                     │ Transform,       │
│ Analysis +   │                                               │ face chips       │
│ Mesh · Sol.  │  axis triad · ViewCube                        │                  │
├──────────────┴───────────────────────────────────────────────┴──────────────────┤
│ status bar: progress, messages, errors                                          │
└──────────────────────────────────────────────────────────────────────────────────┘
```

- **Ribbon** — the workflow from left to right: build geometry, assign material, set up the analysis
  and its loads, mesh, solve, look at results. **SETUP** and **SOLVE** also show a live
  **READINESS** pre-flight checklist (`✓` / `⚠` / `✗`, click any chip to jump to the step or fix it).
- **Browser** (left, collapsible) — everything in the model, with a live search filter, KiCad PCB
  component grouping under the parent board, multi-select batch actions (material assign, hide,
  delete), per-body visibility toggle (`👁` visible / `👻` translucent ghost / `🚫` hidden),
  loads/supports, mesh statistics and solution summary.
- **Properties** (right, collapsible) — unit-aware forms used identically for creating **and**
  editing shapes, materials, transformations, and all 20 load/BC types (with interactive face chips).
- **Viewport** — hardware OpenGL (iGPU) 3D viewport with MSAA and 24-bit depth buffer (falling back
  to the software rasterizer if GLSL 1.40 / ES 3.00 is unavailable). Left-drag to orbit,
  right/middle/`Space`-drag to pan, scroll/pinch to zoom (or toggle **🖱 Pan** in the header for
  two-finger trackpad panning). Toggle **Face / Body** selection mode, **Glyphs** (3D force/pressure/pin/flow/coil vectors),
  **Persp**, and **Glass**; right-click to open the **Select Behind (Depth Peel)** & body visibility menu;
  click faces/corners of the bottom-left **ViewCube** to reorient; and drag 3D X/Y/Z axis handles on
  live ghost previews while creating or editing shapes.
- **Header** — **Connect AI** (MCP setup), **✨ Copilot** (unified offline quick-fixes, local Ollama
  plan & undoable tool actions, plus embedded MCP setup), **🗂 Workbench** (docked bottom drawer for
  Charts & Path, Studies, PCB DC, Copilot, and User Guide; every tab supports **↗ Pop out** / **⬇ Dock**),
  collapsible side-panel toggles (`📦`, `⚙`), **Unit system** (`mm·N·MPa`, `m·N·Pa`, `in·lbf·psi`),
  trackpad pan toggle, MCP status dot, and light/dark theme switch.
- **OPTIMIZE** tab — parameter studies, design optimization, topology optimization and many outcomes (§10).
- **Examples** menu — ready-made models for every kind of analysis; open one and press Solve.
- **Status bar** — progress of the running solve or study with **■ Stop** (the SOLVE tab's Solve
  button also turns into Stop): the job stops at its next progress step and its results are discarded.
  Over MCP: `cancel`.
- **Saving your work** — the header shows **● unsaved** when the model has changes. New, Open,
  examples and closing the window ask *Save / Don't save / Cancel* first. **File ▸ Open recent**
  lists the last 10 projects. While there are unsaved changes SimCraft autosaves every 2 minutes to
  `~/.config/simcraft/autosave.simcraft`; after a crash it offers **File ▸ Recover autosave** on the
  next start.

Model colours before solving: grey = solid, blue = fixed support, purple = displacement, light blue =
compression-only, red = force, orange = pressure, pink = temperature, yellow = heat flux, cyan =
convection, violet = voltage/current, brown = coil, crimson = magnet, green = inlet/outlet, green
highlight = your current selection.

### Keyboard and mouse

| Action | How |
|---|---|
| Orbit / pan / zoom | left drag / right, middle, or Space+drag (or 2-finger pan in **🖱 Pan** mode) / wheel or pinch |
| Select a face or body / multi-select | click / Shift+click (switch Face / Body in toolbar) |
| Select behind / hide / ghost a body | right-click viewport (Depth Peel menu) or click 👁/👻/🚫 in Browser |
| Edit a body or load | click it in the Browser (or Body mode click in 3D) |
| Read a value on the model | RESULTS ▸ 🎯 Probe, then click |
| Undo / redo | Ctrl+Z / Ctrl+Shift+Z or Ctrl+Y |
| Help for what you are doing | F1 (or the ⓘ next to the analysis name) |
| Stop a running solve or study | ■ Stop in the status bar |
| Views & shortcuts | toolbar (`Fit`, `Iso`, `Front`, `Top`, `Right`, `Left`, `Face/Body`, `Glyphs`, `Persp/Ortho`, `Glass`) · **ViewCube** · `F` fit, `1–6` views, `P` persp, `H`/`Shift+H` hide/show all, `Del` delete selected, `Esc` cancel/clear |

The **HELP** tab opens this guide inside the app, with a table of contents and search, and seven
step-by-step **tutorials** (HELP ▸ TUTORIALS: bracket stress, heat sink, vibration and fatigue, KiCad
board thermal and DC drop, optimisation, radiated emissions, AI agents) — they follow the guide in
the contents list.

---

## 3. Your first simulation in 5 minutes

A 120 × 40 × 10 mm aluminium bracket with a hole, fixed at one end, pushed down at the other.

1. **GEOMETRY ▸ Box** — corner `0, 0, 0`, size `120, 40, 10`, name it `Bracket`, **Create**.
2. **GEOMETRY ▸ Hole** — base centre `80, 20, 0`, axis Z, radius `8`, height `10`, **Create**.
3. **MATERIAL** — choose *Aluminum 6061-T6*, **Assign to all bodies**.
4. **SETUP** — the analysis is already *Static Structural*.
   - Click the left end face (`Bracket.xmin`), press **Fixed**, **Apply**.
   - Click the right end face (`Bracket.xmax`), press **Force**, enter `0, 0, -500` N, **Apply**.
5. **MESH** — element size `2` mm, **Generate** (or leave it on Auto).
6. **SOLVE ▸ ⚡ Solve**.
7. **RESULTS** — the von Mises stress appears. Try *Total* deformation, *Safety* factor, the
   deformation scale and **Animate**. The Browser lists the maximum stress, deflection and the
   reaction force at the support (it should equal the 500 N you applied).

Save with **File ▸ Save** (`.simcraft` project file).

---

## 4. Geometry

SimCraft builds parts from simple shapes combined in order (constructive solid geometry):

| Tool | Creates | Faces you can select |
|---|---|---|
| **Box** | rectangular block from a corner and a size | `Name.xmin`, `xmax`, `ymin`, `ymax`, `zmin`, `zmax` |
| **Cylinder** | cylinder along X, Y or Z from its base centre | `Name.side`, `Name.bottom`, `Name.top` |
| **Sphere** | sphere | `Name.surface` |
| **Hole / Pocket** | a cylinder / box that *subtracts* material | the cut surfaces, e.g. `Hole.side` |
| **Plate** (SHEET) | a thin flat sheet meshed with shell elements: corner + edge vectors u, v and a thickness | `Name.face`, edges `Name.edge0` … `edge3`, corners `Name.corner0` … `corner3` |
| **Curved sheet** (SHEET) | a cylindrical sheet (pipe, tank wall, curved panel) meshed with shell elements | `Name.face`, `Name.edge0` … `edge3`, `Name.corner0` … `corner3` (a closed tube: `edge0`, `edge2`) |
| **Import STEP** | a `.step` / `.stp` CAD solid or multi-part assembly (ISO 10303-21 AP203/AP214/AP242); auto-converts length units to mm and preserves exact B-rep surfaces. Open surfaces become sheet bodies (shell elements) | `Name.face0_plane`, `face1_cylinder`, …; sheets also `Name.edge0`, `edge1`, … |
| **Import STL** | a closed STL solid (e.g. exported from SolidCraft, Fusion 360, FreeCAD, KiCad 3D) | smooth regions become `Name.face0`, `face1`, … |
| **Enclosure** | the air / water / oil box around your parts (see below) | `Enclosure.xmin` … `Enclosure.zmax` |

Bodies are applied in the order listed in the Browser: later bodies add to or cut from earlier ones.
Touching bodies merge into one connected part. Each body has its own material.

**STEP CAD tips** — use **File ▸ Import STEP…** or **Geometry ▸ Import STEP** (MCP: `import_step`) for AP203/AP214/AP242 `.step`/`.stp` files. SimCraft automatically detects STEP length units (mm, m, cm, inch, etc.) into millimetres, preserves multi-part assembly placements and part names as separate bodies, and keeps exact B-rep surfaces (`plane`, `cylinder`, `sphere`, `cone`, `torus`, parametric) so **Boundary fitting** snaps mesh nodes directly onto CAD curves and holes. Use `scale` only if an additional scale factor beyond unit conversion is needed, and inspect face names with **list_faces**.

**STL tips** — the mesh must be closed (watertight). Use the `scale` option if your file is in metres
(scale 1000) or inches (25.4). Use **list_faces** (or hover in the viewport) to find the face names.

**Editing what you made** — click a body in the Browser: the Properties panel shows its dimensions,
position, material, add/subtract and name; change any of them and press **Apply** (renaming keeps
the loads on its faces). Below it, **Transform** moves the body, makes a moved **copy**, a linear
**pattern** (e.g. 6 fins every 7 mm) or a **mirror** across a plane (boxes, cylinders, spheres).
Click a support or load to change its values or faces the same way. **Edit ▸ Undo / Redo** (Ctrl+Z,
Ctrl+Shift+Z or Ctrl+Y) steps through every change to the model — geometry, materials, loads and
analysis settings — whether you made it or an AI agent did. MCP: `edit_body`, `edit_load`,
`transform_body`, `undo`, `redo`.

**Face selectors** — wherever a load asks for faces you can use:

- a face name: `Bracket.xmax`, `Hole.side`
- a whole body: `TopPlate` (all of its outer faces)
- the extreme flat faces of the whole model: `bbox.xmin` … `bbox.zmax` (handy for STEP / STL parts)
- `all` — every outer surface of the parts (e.g. convection everywhere)

**Enclosure** — electrostatic, magnetostatic, eddy-current and fluid analyses need the space *around* the parts.
**GEOMETRY ▸ Enclosure** adds a box (default: 50 % of the part size on every side) filled with Air,
Water or Engine Oil. It is ignored by structural and thermal analyses. Its outer faces are where you
put CFD inlets and outlets; magnetic fields are held at zero there, so leave enough room (≥ 1–2 part
sizes) around coils and magnets.

### Sheet bodies (shell elements)

Thin walls — sheet metal, panels, covers, pipe and tank walls — are best modelled as **sheet
bodies**: a surface with a thickness, meshed with four-node **MITC4 shell elements** instead of
voxels. A 1 mm sheet then needs a few elements across its width instead of several through its
thickness, and bending is exact for thin plates (no shear locking). Create one with
**GEOMETRY ▸ SHEET ▸ Plate** or **Curved sheet** (MCP: `add_plate`, `add_cylinder_shell`), or import a
STEP file whose part is an open surface (a surface model or a sheet-metal mid-surface;
`import_step` with `thickness`). Change the thickness in the body's Properties.

- **Plate**: the parallelogram *corner + s·u + t·v* (s, t from 0 to 1). Its normal is u × v; edges are
  `edge0` (t = 0, along u from the corner), `edge1` (s = 1), `edge2` (t = 1) and `edge3` (s = 0);
  corners `corner0` … `corner3` sit at (0, 0), (1, 0), (1, 1), (0, 1).
- **Curved sheet**: mid-surface radius *r* around the X, Y or Z axis from a base centre, *length*
  long, spanning *span* degrees from *start* (360° = a closed tube). Angles are measured from the
  next axis (axis Z → from +X towards +Y; X → from +Y towards +Z; Y → from +Z towards +X).
  `edge0` is the arc at the base, `edge2` the far arc, `edge3` and `edge1` the start and end lines.
- **STEP sheets**: the surface faces keep their B-rep names; the boundary is split at sharp corners
  into `edge0`, `edge1`, … (longest first — check **list_faces**, which gives each edge's centroid).

**Supports and loads on sheets.** Faces, edges and corners are selected like faces:

| On a sheet | Fixed support | Displacement | Symmetry | Force | Pressure |
|---|---|---|---|---|---|
| surface (`.face`) | clamps it | translations | — | spread by area | pushes against the normal |
| edge (`.edgeN`) | **clamped** (translations and rotations) | translations only: x = y = z = 0 is **simply supported** | the edge lies in a symmetry plane normal to x, y or z | spread along the length | — |
| corner (`.cornerN`) | clamped point | point support | — | **point load** | — |

Gravity acts on the sheet mass. Sheets that meet along an edge (two plates sharing a fold line) are
joined rigidly where their nodes coincide — give sheets that share an edge the same element size and
divisible lengths. A mesh refinement on a sheet body (MESH ▸ refinement, or `set_mesh` `refinements`
with its `body`) sets that sheet's element size. A sheet node that lies on or inside a solid is **bonded** to it — translations and
rotations — so a sheet edge welded to a solid face, or a strip embedded in a block, carries forces
and moments into the solid (results list "Shell nodes bonded to solids").

**Results.** Displacement, von Mises, principal stresses and the safety factor show on the sheet
surface. Shell stresses are evaluated on the top (+normal) and bottom surfaces; the contour shows
whichever is higher at each point, and the results list the peak of each ("Max shell von Mises
(top / bottom surface)"). VTK export writes the shells as quads with their thickness.

**Rules of thumb.** Use at least 4 elements across the smallest span (more for curved shells and
point loads); keep the thickness below about 1/5 of the span (thicker parts are solids); sheets work
in Static Structural and Modal analyses.

### Importing a KiCad board

**GEOMETRY ▸ KiCad PCB** (or **File ▸ Import KiCad board…**, MCP `import_kicad`) reads a
`.kicad_pcb` file from KiCad 5 to 10. **Fill all zones (B) and save in KiCad first** — unfilled pours
carry no copper and SimCraft warns about them.

- **The board** becomes one body (default name `Board`): the Edge.Cuts outline including cut-outs
  and rounded corners, extruded over the stack-up thickness, lying in XY from z = 0. Its faces are
  `Board.top`, `Board.bottom` and `Board.edge`.
- **Copper** — tracks, arcs, pads, filled zones and via rings on every copper layer, plus the plated
  via barrels — is rasterised at about 0.1 mm. A 35 µm copper layer is far thinner than any mesh
  cell, so each cell column gets a **homogenised orthotropic** conductivity: along the board
  k∥ = Σkᵢtᵢ / t (copper planes spread heat), through it k⊥ = t / Σ(tᵢ/kᵢ) in parallel with the
  via copper. A ground plane makes k∥ about 25 W/m·K versus 0.3 for bare FR-4; thermal vias raise
  k⊥ several times. Heat capacity is mixed by volume. Values are corrected for the voxelised
  thickness, so use any element size up to **half the board thickness** (0.8 mm for 1.6 mm boards;
  the automatic size does this).
- **Components** — footprints with a courtyard (or fab/pad outline) of at least 4 mm² become boxes
  named by reference (`U1`, `Q3`, `L1`…) of IC mould compound, 1 mm tall by default, on top of
  the board or below it for bottom-side parts. Options: `heights` {"U1": 2.5}, `component_height_mm`,
  `min_component_area_mm2`, `components: false`.
- **Power** — `power` {"U1": 1.5, "Q1": 0.8} (W) adds heat sources at import, or add **Heat
  Generation ▸ Total power** on a component body later.

Then either:
- **Steady/transient thermal**: add **Convection** on `all` (natural air ≈ 5–10 W/m²K, a small fan
  20–50) — fastest, good for comparing layouts and copper pours.
- **Conjugate heat transfer**: add an Air enclosure around the board, an inlet (fan speed and
  temperature) and an outlet, or gravity for natural convection — the airflow is computed.

Results show the board and part temperatures; the report lists the hottest part. **Broadband EM** draws
the copper itself (see *Radiated emissions of a board* below). Structural and the other field analyses
use the laminate's properties (copper is homogenised for heat, and for **Bending** below).

#### Bending of the board (bow and twist)

**SOLVE ▸ PCB ▸ Bending** (MCP and `simcraft run`: `board_bending`) shows how the board bends when it cools or heats up.
Copper and laminate change size by different amounts, so a board with more copper on one side curls.
- Give the temperature where the board is flat (**Flat at**, about where the laminate softens, 150 °C by default) and the one
  now: 20 °C in the room, 85 in use, 245 in reflow. One side can be warmer, or the temperatures come from a thermal solution
  of the same model (**Temperatures from the thermal solution**).
- The board is a layered plate on its outline. Every cell has the real copper share of every layer, at the height that the
  board's stack-up gives. A layer with 50 % copper in fine traces counts as half as stiff and half as strong in its pull.
- **Bow** and **Twist** are in % as in IPC-TM-650 2.4.22 (0.75 % is the usual limit for boards with surface-mount parts),
  **Out of flat** is the highest less the lowest point.
- **The laminate's expansion decides most.** Copper has 17·10⁻⁶ 1/K, laminates 12 to 17 along the board: enter your
  laminate's value with **MATERIAL** (`define_material`, `thermal_expansion`).
- Not covered: the parts' own stiffness and shrinkage, creep of the laminate and yielding of the copper, screws (the board
  lies free), sag by its own weight, and stress left from pressing.

#### All checks of a whole board

**SOLVE ▸ PCB ▸ Check all** answers "is anything wrong with this board?" with one button. It runs the five checks that
the next sections describe, one after the other: power, supply noise, signals, EMI and eyes. The first time it starts by
itself, and there is nothing to enter first. Small boards take some seconds, large ones a few minutes. **Stop** ends it.

All problems then stand in **one list, the worst first**, and numbered on the board:

- **Red: to fix.** Bad enough, and not on a guess alone.
- **Orange: to look at.** Milder, or resting on a guess, such as a current or a clock rate that SimCraft took from a name.
  Those that rest on a guess come last: check the guess before you change the board.
- Within each group they are ordered by how many times a problem is past its own limit: a track that warms by 40 °C
  where 10 °C is allowed stands at 4. For EMI 6 dB over the limit is 2, and for an eye it is what the receiver needs
  against what it gets. This puts problems of different kinds in an order; it does not say that they do equal harm.

Click a problem to see its place. **Open** shows it in the check it comes from, with that check's map and the estimates
behind it. Type over what you know better there, then come back and press **Check everything** again: it uses all that is
typed in all windows, and the project keeps it. The panel on the left says how each check went and what its answers rest on.

A check that cannot run, such as the power check on a board without a supply, says why and does not stop the others.
"Nothing to fix" means that these checks found nothing. What each of them leaves out is in its own section below.

A problem may be red in its own check and orange here: power and crosstalk mark there what is past the limit, also when
a guess is behind it.

MCP: `pcb_check` (`power`, `supply`, `signals`, `emissions` and `eyes` take what the single checks take) and
`pcb_check_map` (a picture of the board with the problems numbered). Tests: `tests/checkup.rs`.

#### Power check of a whole board

**SOLVE ▸ PCB ▸ Power** (the PCB group appears once a board is imported) answers "does every chip get
its voltage, and does the copper stand the current?" for all rails of the board at once, with the ground
that brings the current back.

1. **Check power**. SimCraft has found the rails, what feeds each one (also through a coil, fuse, jumper or
   shunt) and what each part probably draws.
2. Look over the currents. A board file does not hold them, so each is marked with where it comes from:
   - *worked out*: resistors to ground and lit LEDs, from the circuit;
   - *datasheet*: a part SimCraft knows, at heavy use (such as an ESP32 sending Wi-Fi). A part on several
     rails is shared out by its supply pins;
   - *guess*: a usual value for that kind of part, or only from its number of pins. **Can be far off**: type
     over the large ones first;
   - *not known*: what is plugged into a connector, a motor, what a transistor switches. Left out until you
     enter it.

   Point at the mark to see the reason. A regulator's own input current is worked out *from the rail it
   feeds*: a linear one takes in what it gives out, a switching one less, by its **efficiency** (85 % until
   you change it) and the two voltages.
3. Choose another **rail** to see or change its parts and what feeds it. A dot marks the rails that carry
   current.

The map shows, layer by layer, the **voltage lost** on the way (on the ground: how
far it has risen), the **current** density or the **heat**. Point at the copper to read values, drag and
scroll to look closer.

The numbered **weak spots** are parts that lose more than the limit (5 % of the voltage, there and back),
tracks and vias that would warm by 10 °C (orange) or 20 °C (red) after IPC-2221, and parts that the rail's
copper does not reach. Click one to see it on the map. The project keeps the currents you entered.

*Returns to* is needed when the feeding part has no ground pad: the chip behind an inductor, or the
connector behind a fuse.

What it rests on:
- The result is only as good as the currents. The answer says how many are estimates and which are guesses.
- Every rail and the ground are resistor networks made from the board's own copper (tracks, zones, pads,
  vias with 25 µm of plating). One ground carries the return current of all rails. A part's current is
  shared between its pins by pad area.
- The board temperature is an **estimate**: copper loss, what the chips turn into heat (all they draw, or
  `heat_w`) and a regulator's loss spread through copper and laminate and leave through both faces by the
  cooling you give (10 W/m²K is still air). It is the board under a part, not the chip inside it. Connectors
  are taken to pass their power on. For an enclosure or a fan, use conjugate heat transfer.
- Copper resistivity is taken at one temperature for the whole board (`copper_c`).
- Large boards are drawn on a coarser grid, and a warning says when tracks get only a few cells.
- Direct current only: for decoupling capacitors and fast load steps see the supply noise check below.

Against hand calculations (`tests/power.rs`): drops within 0.5 % and the ground's rise within 1.5 % for two
loads on a shared trunk, the warming along a heated track within 4 %, and heat in equal to heat out.

MCP: `pcb_rails` (rails, parts and estimated currents), `pcb_power` (the check; without `rails` it uses those
that the project keeps, or else the estimates) and `pcb_power_map` (a picture of voltage, current or heat on one layer).

#### Signal check of a whole board

**SOLVE ▸ PCB ▸ Signals** answers "does every track have the right impedance, and do neighbours disturb each
other?" for all signals of the board at once. It starts by itself: there are no ports to place and nothing
to enter first.

The map colours the tracks of one layer by **impedance** or by **crosstalk**. Point at a track to read its
values, click it to pick the net. Violet tracks have no ground or supply copper near them. The numbered
**weak spots** say what is wrong and, where it is that simple, what would mend it: a track width, or a
distance to the neighbours.

The list on the left has every net with its impedance and crosstalk. Pick one to see what SimCraft takes for it, and
type over what you know better, then press **Check signals** again:

- **Should have**: the impedance that the net wants. A KiCad net class that names it, such as `90Ohm_diff` or
  `50R`, comes first. Otherwise it is the usual value for what the name says: USB 90 Ω, HDMI and Ethernet 100 Ω,
  PCI Express 85 Ω and so on. Ordinary logic has no target.
- **Edge**: how fast the signal switches. This decides how much crosstalk there is and whether an impedance matters
  at all on a short track. It is in the chip's datasheet (rise time).
- **Swing**: from the supply of the chips on the net.

**Edges, limits and insulation** has the edge of ordinary logic (1 ns), the crosstalk that is still fine (10 % of the
swing), how far an impedance may be off (10 %), and the **insulation under the outer layers**. That last one
decides the impedance more than anything else. KiCad fills in even layers by itself, which no maker builds:
SimCraft warns when a file looks like that. Take the number from your maker's stack-up.

Two tracks are a differential pair when their names say so (`D+`/`D-`, `TX_P`/`TX_N`, `CANH`/`CANL`) and they run
side by side. The impedance of a pair is the one between its tracks.

What it rests on:
- Every track is cut across every 0.5 mm (farther apart on very large boards). The copper in the cut, tracks and
  filled zones on all layers in view, and the insulation with solder mask make a cross-section whose fields are solved.
  Ground and supplies count as quiet copper that carries the way back.
- Crosstalk is the peak at ends that match the track, with all neighbours switching at once in the worst way. An open
  or badly matched end can double it. Above some 20 % the numbers only say "far too much".
- **Not covered**: vias, pads, connectors, bends, crossing tracks, losses and the drivers themselves. The eye diagrams
  below take in most of these for the fast signals.
  For one short structure in full, with S-parameters and radiation, use **Broadband EM**.
- "Fix" is said only for what a net class, a standard or you ask for, and for crosstalk far above the limit. The
  rest is for you to look at.

Against exact results (`tests/signals.rs` and `src/kicad/section.rs`): single tracks within 1.3 %, pairs within 2 % and
crosstalk within 5 %. On KiCad's demo boards that were laid out for 90 and 100 Ω, it finds 88 and 98 Ω.

MCP: `pcb_signals` (the check; `nets`, `rise_ns`, `outer_gap_mm` … replace estimates and are kept in the project) and
`pcb_signals_map` (a picture of one layer).

#### Eye diagrams of a whole board

**SOLVE ▸ PCB ▸ Eyes** answers "does each fast signal still arrive cleanly at the far end?". Lay all bits of a signal over
each other, and an open space is left between the ones and the zeros: the **eye**. The receiver reads in the middle of
it. The higher and wider the eye, the surer it reads. The check starts by itself, and there is nothing to enter first.

SimCraft finds the fast signals (40 Mbit/s and more), follows each one from the chip that drives it to the chip or
connector at its other end, also through capacitors, small resistors and chokes, and draws its eye there:

- **blue**: all bits of a pattern of 127, laid over each other,
- **orange**: what is left for the worst pattern, with the noise of the neighbours and the jitter of the driver,
- **red**: what the receiver needs. The orange line must stay outside of it.

The map colours the tracks by how open their eye is in percent of what is needed: 100 % is just enough. The panel on the
right says **what closes the eye**: how much higher and wider it would be without losses, without vias, with tracks of
the right impedance, without pads, parts and branches, with two tracks of the same length, without neighbours or without
jitter. The numbered **weak spots** are eyes that are too small, and inputs where the voltage goes more than 30 % of its
swing beyond the supply, with what would help.

Pick a signal to see what SimCraft takes for it, and type over what you know better, then press **Check eyes** again:

- **From, to**: the driver, and the part where the eye is looked at.
- **Bits, Edge, Swing**: usual values for what the name says (USB 2: 480 Mbit/s and 0.4 V; PCI Express: 5 Gbit/s), or
  an oscillator's own frequency. Edges and swings typed in the signal check are used here too.
- **Driver, Receiver**: their resistance. Both fit the track on fast links. Ordinary logic has a driver of 30 Ω and
  an open input of 5 pF.
- **Needs**: least height and width. For USB 2, PCI Express at 2.5 Gbit/s and MIPI they are the limits that chip makers
  quote from the standards. For HDMI, USB 3, DisplayPort and memory they are only usual values: take the real ones from
  the datasheet.
- **Jitter**: how much the driver's edges move, a tenth of a bit (half of that for USB 2).

What it rests on:
- Tracks are cut as in the signal check. Losses are those of the skin (with rough copper of 1.5 µm) and of the insulation;
  the board's file or you give the **loss tangent**, else it is 0.02 as for ordinary FR-4.
- A via is a short line between its layers, from the nearest via that takes the current back and the holes in the planes.
  What goes on behind the layer where the track leaves is an open end (stub) that swallows high frequencies.
- Crosstalk is the worst case, all neighbours at once. Tracks of the same bus switch together, so their noise counts only
  for as long as it lasts after an edge.
- **Not covered**: cables, chip packages, equalisers and pre-emphasis, protection diodes that cut off overshoot, and noise
  on the supply. Ethernet is left out, since it uses more than two levels. So is USB at 12 Mbit/s, where such tracks do
  no harm. Signals through filled areas instead of tracks are listed as not followed.
- "Fix" is said only for a signal whose kind or rate is known for sure and whose eye is less than 80 % of what it needs.

Against other results (`src/kicad/channel.rs`, `src/kicad/eyes.rs`, `tests/eyes.rs`): a link with a via's open end, a pad, a
resistor and both chips gives the same voltages as ngspice to four digits, and the losses of the insulation are within 3 %
of the exact ones. For a published pair of vias the impedance is 5 % lower and the delay 7 % longer. It has not been
compared with a measured board yet.

MCP: `pcb_eyes` (the check; `nets`, `rise_ns`, `outer_gap_mm`, `loss_tangent` replace estimates and are kept in the
project) and `pcb_eyes_map` (a picture of one layer, or with `net` the eye of one signal).

#### Supply noise check of a whole board

**SOLVE ▸ PCB ▸ Supply noise** answers "do the capacitors keep each chip's supply steady?". When a chip suddenly draws
more current, its regulator is too slow and too far away: the capacitors next to the chip must deliver it. What
counts is the **impedance** that the chip sees at its pins. The noise is that impedance times the jump of the current. The
check starts by itself, and there is nothing to enter first.

The map colours every chip by its noise in percent of the supply. The curve below it shows the impedance over
frequency, with a red line for what it may be at most. In the grey part on the right the board no longer matters,
because the chip's own package and the capacitors inside it take over. The numbered **weak spots** say how much
noise there is, which capacitor is nearest and, where one more helps, which one at the pins would do.

Click a chip in the list or on the map (click again for its next supply). Its capacitors are then coloured by the
**loop** to them, the inductance of the way there and back: blue is 1 nH, red is 10 nH and more. A capacitor with a long loop
is of no use at high frequencies, whatever its value. On the left you see what SimCraft takes for this chip. Type
over what you know better, then press **Check supply noise** again:

- **Draws**: the chip's current, estimated as in the power check. Currents that you typed there are used here too.
- **Supply**: the voltage, from the net's name. Where the name does not tell, it comes from the regulator's name
  (`AMS1117-3.3`), or is taken as 3.3 V, or 5 V with 5 V logic, and the answer says so.
- **Fed through**: resistance and inductance of what feeds the supply: a regulator (0.1 Ω at 100 kHz), a cable, a
  ferrite or a filter coil.
- **Nearest capacitors**: the capacitance that is *left* under the supply's voltage, the series resistance and the
  inductance. Ceramic capacitors lose much of their value under voltage, small ones most: of 10 µF in 0603, some 3 µF are
  left at 5 V. The real numbers are in the maker's data for the part.

**Limits and insulation** has the noise that is still fine (5 % of the supply), the share of its current that a chip
switches at once (50 %), the frequency up to which the board counts (50 MHz, or less where the chip's leads take over
earlier) and the insulation under the outer layers.

What it rests on:
- The supply's own copper over the nearest ground copper gives the inductance and the resistance between chips,
  capacitors and the feeding part, and the capacitance of the planes. Vias and the way from each capacitor's ground pad to the ground count too.
- The noise is the worst case: a chip that keeps switching at just the frequency where the impedance is highest. Real
  chips mostly stay below.
- Inductance of ceramic capacitors by size: 0.6 nH for 0402 to 1.2 nH for 1206.
- **Not covered**: slits in the ground under a supply, the noise that switching regulators make themselves, the chip's
  package and die, and one supply disturbing another through the shared ground.
- "Fix" is said only when the current is known and the impedance is more than 1.5 times over the limit. The rest is
  for you to look at.

Against theory (`tests/supply.rs`): the loop along a wide supply within 2 % and between two pads on a plane within 4 %,
the resonance of a capacitor and the capacitance of the copper within 1 %, and the peak of two capacitors against each
other within 5 %. It has not been compared with a measured board yet.

MCP: `pcb_supply` (the check; `amps`, `caps`, `rails`, `ripple_percent` … replace estimates and are kept in the
project) and `pcb_supply_map` (a picture of one layer, or with `part` the curve of one chip).

#### Emissions check of a whole board

**SOLVE ▸ PCB ▸ EMI** answers "will this board be too loud in a radio test?". Every signal that switches also makes
radio noise. The tracks themselves are small and radiate little below some 300 MHz. What fails most boards is a **cable**: a track drives a
tiny voltage between the board and the cable, and the two together are a large antenna. The check estimates that for every
signal, from 30 MHz to 1 GHz at 3 m, against the stricter of FCC part 15 and CISPR 32. It starts by itself, and there is
nothing to enter first.

The map colours each track by how near its signal comes to the limit: blue is far below, red is over it. Connectors
with a cable are outlined. The curve below shows the field over frequency with the limit in red: grey bars are all signals
together, blue ones the signal you picked. The numbered **weak spots** say how far a signal is over the limit, at which
frequency, by which way it gets out, and what would help.

On the left you see what SimCraft takes for the board. Orange values are guesses. Type over what you know better, then
press **Check emissions** again:

- **Cables**: which connectors have one, its length, whether it has a shield and a ferrite core. It is guessed from the
  kind of connector: USB and HDMI cables have a shield, a terminal block has bare wires, a pin header has nothing on it. This
  matters more than anything else, so look at it first.
- **Switches**: the frequency of a clock, or the bits per second of data. Crystals and oscillators tell it by their value, also
  through a resistor. For other signals it is guessed from the name (10 MHz for `SCK`, 1 Mbit/s for a plain signal).
- **Steady clock**: a clock puts its noise on a few frequencies, which is louder than data of the same speed.
- **Edge** and **Swing**: time to switch and voltage. Slower edges are often the cheapest cure. What you typed in the signal
  check is used here too.

To say that a net does not switch, enter 0. To say that a grey one does, click its track and enter a number.

How a signal gets out:
- **Its track drives the board against a cable**, or one cable against another. It depends on how much of the track's field
  reaches past the ground under it. Between two ground layers that is almost nothing.
- **Its vias drive the space between two planes**. A signal on an inner layer is not silent: where a via carries it
  through the planes, its current comes back between them, and the edges of the board radiate, most at the resonances of
  the board's size (some hundred MHz). Several ground vias close around the signal's via keep it in. A single one
  may only shift the resonance and can even make it louder. Between a ground and a supply a small capacitor there helps.
  Extra ground vias help only near the places where signals change layers.
- **It leaves on a cable** without a shield, or it couples onto a neighbour that does.
- **Straight from the track**, or **with the board as the antenna**, which counts at high frequencies.

What it rests on:
- The cable lies, and is as long, as is worst at each frequency, and the test site's floor reflects. A real test is mostly
  below the estimate. The antenna formulas are those of the emission calculators of Clemson University (Hubing).
- A source of 30 Ω, 5 pF for each input, and tracks without losses. The two halves of a pair differ by 5 %.
- All connectors' shields are taken as well joined to the board's ground. A bad joint makes them far worse.
- Data is taken as random and as an average reading; a test receiver can read a few dB more.
- The space between planes is computed on a grid of the planes as they are filled, with the ground vias, and the
  capacitors between supply and ground, that are on the board. A layer counts as a plane when ground and supplies fill half
  of it. The chips' own capacitance is left out, and so is what these planes drive into a cable.
  Its resonances are sharp, and they shift by some percent with the laminate and with every via. A clock whose lines
  just miss one on the map can hit it on the real board, so do not count on a small margin there.
- **Not covered**: noise from the supplies and from the chips themselves, slits in the ground under a track, housings and
  filters, and everything above 1 GHz.
- "Fix" is said only for a rate that is known and more than 6 dB over the limit, and never because of a cable
  that is only guessed from an unknown connector. The rest is for you to look at.

Against SimCraft's own broadband field solver (`src/kicad/emissions.rs`), for a track on a board with and without a
cable: within 3.5 dB where the cable resonates, and above it in between. A published case (Shim and Hubing 2005) comes
out 1.7 dB higher. The space between planes comes out within 3.5 dB of the field solver from
400 MHz to 1 GHz, with one or four vias that join the planes too, but for the flanks of a resonance: that lies up to 2.5 % apart.

One measured board has been rebuilt from its figures: five 25 MHz clocks on an inner layer (Texas Instruments SNAA416A,
variant 3). With edges of 1 ns, which is a guess, SimCraft gives 31 dBµV/m at 725 MHz where 39 was measured, and 28 to 34 at the
other lines from 675 MHz up where 23 to 27 were measured. Its loudest line is 49 at 575 MHz, some 10 dB above the
loudest one measured. So expect errors of 10 dB and more: take it as a guide to what matters and not as a test result.

MCP: `pcb_emissions` (the check; `nets`, `cables`, `class` … replace estimates and are kept in the project) and
`pcb_emissions_map` (a picture of one layer, or with `net` the spectrum of one signal).

#### DC current in a net (IR drop, current density, IPC-2221)

**SOLVE ▸ PCB ▸ DC drop** (MCP `pcb_dc`, with
`pcb_nets` to list nets and pads) answers "is this trace wide enough?" for one net of the board: pick
the net, the source and sink pads (`REFERENCE.PAD`, e.g. from `J1.1` to `U3.4`; supply rails are
offered first) and the current (A), then **Calculate**. It runs in the background and shows the
numbers, a table of the tracks with their IPC-2221 rise (orange above 10 °C, red above 20 °C) and
**Copy JSON**. SimCraft rasterises that
net's copper on every layer (tracks, arcs, filled zones, pads, via pads, at ¼ of the narrowest track,
≥ 0.02 mm), connects the layers through the via barrels and plated holes (25 µm plating), holds the two
pads at fixed potentials and solves the sheet-resistance network. It reports:
- **resistance** (mΩ), **voltage drop** (mV) and **Joule power** (W) at the given current — copper
  resistivity at `temperature_c` (default 20 °C, +0.393 %/K);
- the **peak current density** (A/mm²), its layer and position on the board (corners and neck-downs);
- the ten tracks carrying most current, each with its current, current density, **IPC-2221
  temperature rise** and the IPC-2221 width for a 10 °C rise (outer layers k = 0.048, inner 0.024);
- the largest **via current** and where.

A track carrying 2 A over 20 mm of 0.5 mm × 35 µm copper reads within 1 % of ρL/(w·t). The model is
DC only (no skin effect) and each track's IPC rise assumes it is alone; for the board's actual
temperature, add the Joule power as heat generation in a thermal or CHT run.

---

## 5. Materials

The library (SI properties) includes structural steel, stainless steel 304, aluminium 6061-T6 /
7075-T6, titanium Ti-6Al-4V, copper, brass, cast iron, electrical steel (M19), NdFeB N42 magnet,
concrete, ABS, PLA, nylon PA12, PTFE, FR-4, carbon fibre, oak, glass, the rubbers and soft-robotics
silicones Natural Rubber, Ecoflex 00-30, Dragon Skin 30 and Elastosil M4601, and the fluids Air, Water
and Engine Oil.

Each material carries: Young's modulus, Poisson's ratio, density, yield and ultimate strength,
plastic tangent modulus, thermal conductivity, expansion and specific heat, relative permittivity,
electrical conductivity, relative permeability and (for fluids) viscosity. Thermal conductivity and
specific heat can also be tables against temperature (§7, Thermal).

- **MATERIAL** tab: pick a material and **Assign to all bodies**; the panel shows its key values.
- **✏ New / edit material…** opens an editor pre-filled from the selected material: change any
  property (stiffness, strength, density, thermal, electrical, dielectric loss, fatigue) and **Save
  material** — it is added to the library of this project (`define_material` over MCP).
- Steel for motors: `bh_curve` and `iron_loss` (§7, Motors).
- Per body: click the body in the Browser and pick its material in Properties.
- Per body: via the MCP tool `set_material` with `bodies`.
- Custom: `define_material` (start from an existing one with `based_on` and override values).

**Rubber and silicone (hyperelastic) materials.** For large-deflection analyses (§7, Structural) a
material can carry a strain-energy model: **neo-Hookean** (`c10_mpa`), **Mooney–Rivlin** (`c10_mpa`,
`c01_mpa`) or **Yeoh** (`c10_mpa`, `c20_mpa`, `c30_mpa`), with the Poisson ratio setting the
compressibility (0.49 is typical for rubber: the bulk modulus is ≈ 50 × the shear modulus). Young's
modulus then follows from the constants (E = 4 (C10 + C01)(1 + ν)) and is what linear analyses use.
The library silicones carry typical published values — **fit your own test data** for design work:
`define_material` with `uniaxial_data` and/or `biaxial_data` as `[[stretch, nominal stress MPa], …]`
fits the chosen `hyperelastic_model` (default Yeoh) by least squares and reports the fit error. In the
app, **✏ New / edit material…** shows `hyperelastic model` (`neo_hookean`, `mooney_rivlin`, `yeoh` or
`none`) and the constants.

---

### Printed parts: strength by layer direction

A printed part holds less where a load pulls its layers apart. **PETG (printed)**, **ASA (printed)** and **PLA (printed)** carry two
strengths: the yield strength is the one between layers (22, 20 and 25 MPa), and `strength_along_layers_mpa` the one along them
(38, 35 and 40 MPa). **PLA Plastic** is solid, moulded PLA with one strength of 50 MPa: do not use it for prints. PLA brands
differ a lot (data sheets give 21 to 40 MPa between layers), so test your own.

1. Give the body such a material and set **Printed** to the side that is up on the print bed (**GEOMETRY**, the body's
   form; MCP: `build_direction` of `edit_body`, `"+x"` to `"-z"` or a vector).
2. Solve. The safety factor now uses the full strength for stress along the layers and the lower one for stress across them.
3. **RESULTS ▸ PRINTING ▸ Way up** (MCP: `compare_build_directions`) tells you the strongest way to print it, without
   solving again. A fixed edge concentrates stress, so leave it out with `stress_away_from` if it decides the answer.

Without a build direction the lower strength counts everywhere, which is safe and a little heavy. Shape optimisation with
`process: fdm` uses the print `direction` you give there, unless the body has its own.

- The values are typical ones. Break a few printed bars and let SimCraft correct them
  ([Real tests](#real-tests-correct-the-material)), or enter your own in the material editor or with
  `define_material`: `yield_strength_mpa` between layers, `strength_along_layers_mpa`, and `layer_shear_strength_mpa` for
  sliding between layers (without it, the strength between layers divided by √3, which is an estimate).
- A layer fails where (pull across / strength between)² + (slide / shear strength)² reaches 1; pressing layers together does
  not part them. Along the layers the von Mises stress counts.
- Stiffness is the same in every direction. Fatigue, plasticity, sheet bodies and lattice walls use the lower strength.

## 6. Meshing

SimCraft fills the model with equal cubes ("voxels") of the **element size** you choose.

- **Auto** picks a size giving ~40 elements across the largest dimension.
- Rule of thumb: at least **3–4 elements through the thinnest wall** you care about
  (e.g. 2.5 mm for a 10 mm thick plate in bending).
- Halving the size gives 8× more elements; solve time grows faster than that.
- Limit: 2 000 000 elements for Static Structural, Thermal Stress and Steady Thermal (solved by
  matrix-free multigrid, §11), 400 000 for the other analyses, 12 M for full-wave EM (no matrix
  solve). Budget roughly 4 GB of memory per million elements.
- **Fit curved surfaces** (structural, thermal, modal and vibration, on by default — SOLVE ▸ settings, MCP
  `set_analysis boundary_fit`): holes, fillets, spheres, STEP B-rep surfaces, STL surfaces and faces that do not line up
  with the grid are fitted exactly. Flat faces aligned with an axis are meshed exactly by moving the
  nearest grid plane onto them (those elements become slightly longer or shorter boxes), so a 4 mm
  plate meshes the same way at 1.25, 1.5 or 2 mm. For curved and oblique faces SimCraft keeps the
  cubes whose corners are all inside the part,
  adds one layer of elements on every curved or off-grid surface and moves its outer nodes onto the
  true surface (the voxel nodes underneath step in to make room); faces that already lie on the grid
  are left alone. Those elements are general hexahedra (incompatible modes with Taylor's correction,
  stresses from Gauss points), all others stay identical cubes, so solve time barely changes. Peak
  stress at a hole drops from ~10–25 % error with plain voxels to ~2 % at the same element size
  (plate with hole Kt and thick cylinder, see §15). Thermal analyses use fitted conduction elements
  and true face areas for flux and convection (heat through a pipe wall: 4 % error → 0.1 %); masses
  and heat capacities use each element's true volume (rod bending frequency: 5 % → 0.8 %). Fitting
  applies to Static Structural, Thermal Stress, Steady and Transient Thermal, Modal, Harmonic,
  Response Spectrum, Random Vibration and Transient Structural. The viewport shows the fitted mesh.
  Where fitting would squash an element, the nodes around it move to make room; where there is none
  (a sloping rib running out into a plate) those few faces stay stair-stepped, so use smaller elements
  if the stress there matters.
- Other analyses (buckling, plasticity, EM, full-wave, CFD, topology) and models with an imported
  KiCad board use the plain voxel mesh, where curved surfaces are stair-stepped: global results stay
  accurate, peak values *on* a curved surface read high — refine there, or read a little away from
  the edge.
- Size the cubes so thin layers line up with the grid (e.g. 1 mm cubes for a 4 mm dielectric):
  a 4 mm layer meshed with 1.5 mm cubes becomes 4.5 mm.

### Local refinement and adaptive meshing

Small holes and fillets need small elements, but the rest of the part does not. **Local refinement**
builds an *octree* mesh: cubes are halved (each level halves the size) only where you ask, with at
most a factor 2 between neighbours. Where a small cube meets a large one, the extra ("hanging")
nodes are tied to the large cube's corners so the mesh stays continuous.

- **MESH ▸ Local refinement**: select faces or bodies in the viewport, set the size and click
  **Refine selection** (repeat for other features; **Clear** removes them). **Auto features**
  refines small holes, curved faces and thin walls automatically. **max levels** (1–5, default 3)
  caps how many times a cube is halved.
- **MESH ▸ Adaptive**: with **passes** > 0, SimCraft solves, estimates the discretisation error
  (Zienkiewicz–Zhu: the jump between element stresses or heat fluxes and their smoothed nodal
  values), refines the elements carrying half of the error, and solves again, until the estimate is
  below the **target** (default 2 %) or the passes run out. Each pass is listed in the results
  ("Adaptive pass n: ZZ error"); Static Structural and Steady Thermal show the estimate on every
  solve as "Estimated discretisation error".
- MCP / Python: `set_mesh {"element_size_mm": 2, "refinements": [{"faces": ["Hole.side"], "size_mm": 0.5}]}`,
  `{"feature_refinement": true}`, `{"adaptive_passes": 4, "adaptive_error_pct": 1}`.
- Works with Static Structural, Thermal Stress, Steady and Transient Thermal, Modal, Buckling,
  Plasticity, Harmonic, Response Spectrum, Random Vibration, Transient Structural, electrostatics,
  current flow and magnetostatics, with curved-surface fitting on top. CFD, full-wave EM, KiCad
  boards and models with contact pairs or bolt pretension stay on the uniform grid; octree models
  use the direct or PCG solver (not multigrid).
- Example (plate with a hole, §15): a 2 mm mesh refined to 0.5 mm at the hole gives the same Kt as a
  uniform 1 mm mesh with 7× fewer elements; the adaptive loop reaches 0.7 % estimated error with a
  fifth of the unknowns of the uniform 1 mm mesh.

The MESH tab also toggles element edges in the viewport.

---

## 7. The analyses

Pick the analysis in **SETUP ▸ Analysis**. The ribbon then shows only the loads that apply. Extra
settings appear in **SOLVE ▸ Settings**.

### Structural

**Static Structural** — stress and deflection under steady loads.
Needs at least one support (Fixed, Displacement, Compression-only or enough Symmetry planes) and a
load (Force, Pressure, Gravity or a prescribed Displacement). Results: deformation (total and X/Y/Z),
von Mises, max/min principal stress, safety factor (yield ÷ von Mises, capped at 15), reaction forces.
*Pitfall:* "under-constrained" means the part can still slide or rotate — add supports.

**Large deflection** (SOLVE ▸ **Large deflection**, `set_analysis` `large_deflection: true`) — for
parts that rotate or stretch a lot: rubber seals, snap fits, thin flexures and springs, buckled
columns, and **pneumatic soft actuators and grippers**. SimCraft then solves the exact nonlinear
equilibrium (Total-Lagrangian elements with incompatible modes, Newton iterations) in **load steps**
(default 10): the load is ramped up and a step that fails to converge is cut back automatically.
- Materials with rubber constants (§5) use them; every other material is neo-Hookean with its E and ν —
  the same as linear elasticity at small strain, but correct for large rotations.
- **Pressure follows the surface**: it stays normal to the deformed face and acts on its deformed
  area, which is what inflates a chamber. Forces and gravity keep their direction.
- Results are shown at **true scale**; the load slider in RESULTS steps through every load level
  (deformed shape and von Mises stress), and the chart shows the largest displacement against the load
  factor. Stresses are true (Cauchy) stresses on the deformed shape. Quantities: load factor reached,
  increments, cut-backs, Newton iterations, **max principal stretch** (rubber tears at a few ×), and —
  when the pressurised faces enclose a cavity — **chamber volume** and its change.
- For rubber the safety factor is tensile strength ÷ von Mises.
- *Soft actuator recipe:* model the body in silicone, cut the air chamber with a subtracted box or
  cylinder, add a stiffer strain-limiting layer (a stiffer silicone, fabric or paper as a thin body),
  fix the base, put a **Pressure** on all the chamber faces and solve. The finger bends towards the
  strain-limiting side. Use ≥ 2 elements across every wall.
- If it stops early ("did not converge even after cutting it back"), the part has snapped through,
  buckled with nothing to stop it, or a wall has ballooned (rubber has a pressure limit) — check the
  last frame; more load steps, a finer mesh or a displacement load instead of a force help.
- Supported with it: fixed supports, displacements, symmetry, forces, pressure, gravity, bonded
  bodies; springs and remote points act in their undeformed directions. Not yet: frictional/
  frictionless contact, bolt pretension, compression-only supports (treated as fixed), plasticity
  together with large deflection.

**Modal** — natural frequencies and mode shapes. Needs supports only (no loads). Setting: number of
modes (1–20). Results: frequency list; pick a mode in RESULTS and press **Animate**. A free-free part
shows near-zero "rigid-body" frequencies.

**Linear Buckling** — the load factor at which a slender part buckles. Apply supports and the
compressive load; the result is a multiplier: critical load = multiplier × applied load. Results: one
multiplier and buckled shape per mode. A negative/absent result means the load does not compress it.

**Transient Structural** — response over time to a load applied suddenly at t = 0 (impact, step loads).
Settings: end time, time steps, damping ratio (fraction of critical, default 2 %). Results: animated
response (time slider in RESULTS), peak displacement and when it occurs, the history of the maximum
displacement, stresses at the final time. Use ≥ 20 time steps per vibration period (SimCraft warns
if the step is too coarse).

**Nonlinear Structural (plasticity)** — loads beyond yield. Uses each material's yield strength and
tangent modulus (bilinear hardening). Setting: load steps (default 10). Results: stresses, equivalent
plastic strain, reaction forces, load-factor history. If a load step cannot converge the structure is
collapsing (plastic hinge) — the results show the last load level reached.

**Drop Test** — a part falls on a hard, flat floor, or is shot at a wall. It needs no supports and no loads.
- **SOLVE ▸ SETTINGS**: drop height (or the speed at the floor), the direction in which the part falls (the floor is square to
  it; `[1, 1, -1]` lands on a corner), friction of the floor and, if you want, the time to follow. MCP and `simcraft run`:
  `set_analysis` with `type: drop_test`, `drop_height_mm` or `impact_speed`, `drop_direction`, `floor_friction`, `drop_time_ms`.
- Point masses count: put a battery or a motor on the faces that hold it. All bodies are joined; loads and supports are ignored.
- Results: the highest stress and lowest safety factor over the whole impact, plastic strain, the bending that stays, the force
  on the floor over time, the deceleration in g, the speed after the bounce, and frames for the time slider. The frames leave out the flight
  and the turning of the part; the last one shows the highest stress of the whole drop on the shape that stays.
- By itself the test goes on while the part still falls: after a landing on one corner it turns, and the next corner is
  followed too. The time in the air costs nothing. A full bounce ends it.
- Metals and plastics yield and keep their new shape, with the yield strength and `tangent_modulus_gpa` of the material
  (`define_material`; 0 = 1 % of the stiffness).
- **Not covered**: cracks and pieces that break off (you get a warning where the tension reaches the breaking strength),
  strength that grows with speed, soft floors, rubber, contacts that open, bolts, sheet bodies.
- The stress right at a sharp corner that hits the floor rises as the mesh gets finer. Judge it a few elements away, or round
  the corner as on the real part. The energy balance error should stay below 2 %; SimCraft warns when it does not.
- The force is averaged over the time sound needs through about six elements, as a filter does in a real drop test.
- How good is it? A rod of 6061-T6 shot at a wall at 275 m/s (measured, Wilkins & Guinan 1973): length 3.7 % short, foot within
  1 %. At 373 m/s: length 2.8 % short, foot 9 % narrow, where the measured edge has lips. The copper bar that other programs
  use: within 1 %. The strength of the rod comes from published fits. Drops of printed parts have not been compared with tests.
- Time: seconds to a few minutes. Thin walls and small elements need many short steps. One element across a wall is enough
  for bending. Try `simcraft run examples/drop_test.yaml`.

**Harmonic Response** — steady-state vibration amplitude when the loads oscillate sinusoidally
(an unbalanced motor, a shaker, a pump). Forces and pressures you apply are the **amplitudes**; gravity
is ignored. Uses mode superposition (at least 12 modes, more for wide sweeps) with the damping ratio.
Settings (SOLVE): damping ratio, sweep From/To in Hz (0 = automatic around the modes), frequency points;
extra points are placed around every resonance automatically. Results: the frequency-response curve
of the largest amplitude (shown in the Browser and the report), and deformation/stress fields at the
peak frequency. Quantities: peak frequency, peak amplitude.

**Response Spectrum** — peak response to a shock or seismic base motion described by a design
spectrum. Supports only (the base is what moves). Settings: base direction (X/Y/Z), damping ratio,
combination **SRSS** (well-separated modes) or **CQC** (closely spaced modes), and the spectrum table
— one `frequency_Hz  acceleration_g` pair per line in the SPECTRUM box, then **Apply** (log-log
interpolated; **Example** loads a flat 1 g spectrum). Results: combined peak deformation and stresses
(always positive — they are envelopes, not a deformed shape), effective mass per mode and the
cumulative effective mass. *Pitfall:* if the cumulative effective mass is below 90 % SimCraft warns —
raise the number of modes.

**Random Vibration (PSD)** — statistical response to broadband vibration (vehicles, launch, transport
tests) given as an acceleration PSD. Settings: base direction, damping ratio, PSD table in
`frequency_Hz  g²/Hz` (**Example** loads a 20–2000 Hz profile). Results: **1σ (RMS)** deformation and
stresses; quantities: input Grms, 1σ and 3σ maxima, zero-crossing frequency ν₀. Multiply 1σ by 3 for
a 99.7 % peak estimate.

**Loads from motion** — strength and fatigue of a part whose loads change with time, such as a robot's link.
Set up a Static Structural model with its supports, then **SOLVE ▸ OVER TIME ▸ Motion** (MCP and `simcraft run`:
`motion_fatigue`, `examples/swinging_arm.yaml`). Give a file with the forces [N] and moments [N·m] that act on the part,
in the model's axes:

```
time, Arm.top Fx, Arm.top Mz, gx, gy, gz
0.00, 12.0, 0.3, 0, 0, -9.81
0.01, 12.4, 0.3, 0, 0, -9.80
```

`gx, gy, gz` [m/s²] is gravity less the part's own acceleration, which loads the part with its own mass. JSON works too,
with a point for each load and several faces in one load. A file may use other names than the faces, such as those of the
robot's links: `places: {hand: [Arm.top]}` then says where they are (case files take face selectors here too).
- SimCraft solves once for every load component and adds the stresses up for every moment. Other loads of the model act all
  the time. The worst moment is solved again directly, and **Sum against a direct solve** shows the difference.
- At every point the stress cycles are counted (rainflow), each with its own mean stress, and added up (Miner). **Fatigue
  life of the motion** is the number of repeats, **Fatigue lowest load factor** how much all loads could grow for the
  repeats you need.
- **Printed bodies** with a build direction are judged along their layers and between them.
- **Shaking:** the method is right only when the motion is slow against the part's own vibration. SimCraft compares both and
  warns. Masses that hang on the part lower its frequency: add them with **Point mass**.
- Leave out faces with sharp corners that are not real, such as a clamped one, with **Not judged around**.
- Not covered: contacts that open or slide, large deflection, sheet bodies, cycles that harm by plastic strain.

**Print warping** — how a printed plastic part bends when it cools and comes off the bed: **SOLVE ▸ OVER TIME ▸ Print
warping** (MCP and `simcraft run`: `print_warp`, `examples/print_warping.yaml`). Turn the part as it is printed, or give the
body a build direction; loads and supports are not needed. Each layer turns solid hot and shrinks onto the colder part below,
while the bed holds it. Then the part cools to the room and is let go.
- **Corner lift** is how far the underside bends off a table; the picture shows the part lying on it. **Shrinkage** is
  measured between the outermost points, **Pull of the bed** is how much the bed must hold down.
- **The shape bent the other way** (`export_path`) is the part's own surface moved against the warping, so that it warps into
  shape. Its underside is not flat: print it on a raft or on supports.
- **Approximate** until you measure one: print the part, measure how far a corner lifts and enter it (`measured_lift_mm`).
  Use the factor it gives (`scale`) for the same plastic, printer and settings.
- Use at least 4 elements over the height. Computed layers are thicker than printed ones; SimCraft computes two thicknesses
  and extends the answer to the printed one (`layer_mm`).
- Flat undersides are taken to lie on supports. Slopes up to 45° carry themselves.
- Not covered: a part that comes loose while printing, plastic that creeps or yields on a hot bed (both make the real lift
  smaller or larger than computed), infill (the part is solid), and the pull of the drawn lines along their direction.

**Fatigue (stress-life)** — post-processing of a solved Static, Harmonic, Response Spectrum or Random
Vibration result: **RESULTS ▸ FATIGUE ▸ Evaluate** (MCP `fatigue_life`). Uses the Basquin S-N curve
σa = σf′(2N)ᵇ of each material and its endurance limit; when a material has no fatigue data,
σf′ ≈ Su + 345 MPa, b ≈ −0.085 and (steels) Se ≈ 0.5 Su are estimated (soft materials such as plastics:
σf′ = Su, a quarter of it left at a million cycles), and a warning says so — enter
measured values with `define_material` for design work.
- *Static results*: choose how the solved load repeats — **Fully reversed** (±), **Zero-based** (0 → max)
  or **Ratio R** = σmin/σmax — and the mean-stress correction **Goodman** (default), **Gerber**,
  **Soderberg** or none. Compressive means are not credited.
- *Harmonic / spectrum*: the stresses are amplitudes, treated as fully reversed.
- *Random*: Steinberg's 3-band method (68.3 % of cycles at 1σ, 27.1 % at 2σ, 4.33 % at 3σ) at ν₀ over
  the exposure time (in hours in the window, `exposure_time_s` over MCP).
- *Load scale* multiplies the stresses (quick what-if without re-solving).

Fields: **Fatigue Safety Factor** (stress factor to reach the design life; capped at 15), **Fatigue
Life** (cycles; 10¹² = infinite) and **Fatigue Damage** (Miner sum for the design life or exposure;
≥ 1 means failure). Safety-factor and life plots use a reversed colour scale: **red = critical**.

**Contact interfaces (bonded, no separation, frictionless, frictional)** — touching bodies are bonded by default (they share mesh nodes). To model separate parts in **Static Structural** or **Thermal-Stress**, add a **Contact Pair** (`SETUP ▸ Contact Pair`, MCP `add_contact`):
- **Bonded**: shared nodes (rigidly welded across the interface).
- **No Separation**: ties normal motion (`g_n = 0`) while allowing free tangential sliding.
- **Frictionless**: transmits compression and separates freely when pulled into tension; solves fitted curved-on-flat contact (e.g. Hertz cylinder-on-flat) cleanly via Augmented Lagrange.
- **Frictional (μ)**: Coulomb stick/slip with friction coefficient `μ` and optional normal `offset_mm` (`> 0` interference / shrink fit, `< 0` initial clearance). Outputs **Contact Pressure** contours plus normal/tangential contact forces and open/closed node counts.

**Bolt pretension** (`SETUP ▸ Bolt Pretension`, MCP `add_bolt_pretension`) — splits a bolt body across an interior cut plane (defaulting to its cylinder/length axis midpoint) and solves in two steps: **Step 1** applies the target preload force (`force_n` N) or shortening (`adjustment_mm` mm) against supports and contacts; **Step 2** locks that adjustment and applies all external mechanical and thermal loads, reporting Step 1/2 bolt forces, locked adjustment, and **preload loss**.

**Connections (`Spring`, `Remote Force`, `Remote Displacement`, `Point Mass`)** — elastic springs (`N/mm` + optional preload, face-to-ground or face-to-face); distributing RBE3 **Remote Force / Moment** (`N` and `N·m` at any 3D point with zero face stiffening); **Remote Displacement** (`mm` and `rad` at a remote pilot, distributing RBE3 or rigid RBE2); and **Point Mass** (`kg`, surface or offset) participating in **Gravity**, **Modal**, **Vibration**, and **Transient Structural** analyses.

**Contact (compression-only support)** — available in Static Structural: the faces rest on a rigid
surface that pushes back but cannot pull. SimCraft finds which nodes stay in contact. If everything
lifts off, the part is free and you will get an "under-constrained" message.

### Thermal

**Steady-State Thermal** — temperatures once everything has settled. Needs at least one
Temperature, Convection or Radiation boundary (otherwise heat has nowhere to go). Heat inputs: Heat
Flux, Heat Generation (whole model or one body). Results: temperature, heat flux, heat flow through
fixed-temperature faces (positive = into the part, negative = out of it).

**Radiation** (SETUP ▸ THERMAL ▸ Radiation, MCP `add_radiation`) — faces emit εσT⁴ (Kelvin inside;
you enter °C). Give the emissivity ε (polished aluminium ≈ 0.05, oxidised metal 0.3–0.6, anodised,
painted or FR-4 0.8–0.95) and the surroundings' temperature:
- **To the surroundings** (default): each face exchanges with the ambient — a hot part in a room or
  in space. Combine with Convection on the same faces for natural cooling (radiation is often 30–50
  % of it at 60–100 °C).
- **Faces see each other (enclosure)**: all faces of enclosure radiation loads exchange heat with
  each other through view factors — fins facing each other, a chip under a lid, parts inside a
  sealed box. SimCraft groups the faces into patches (≤ 1 500), casts ~1 000 rays from each against
  the whole model (so parts shade each other), enforces reciprocity and solves the grey-diffuse
  radiosity equations; the part of each face's view that escapes, or hits a face without a radiation
  load, sees the surroundings. View factors are validated against Howell's catalogue (black
  parallel plates within 0.1 %, grey plates 0.2 %).
- Radiation makes the problem non-linear: SimCraft iterates (typically 10–30 times; the count is in
  the results) and reports the **heat radiated through each radiation load**.
- Also in Transient Thermal, Thermal-Stress, Microwave Heating and Conjugate Heat Transfer (there:
  radiation to the surroundings from faces on the outer boundary; surface-to-surface radiation across
  the fluid is not modelled yet).

**Temperature-dependent properties** — a material's thermal conductivity and specific heat can be
tables against temperature (MATERIAL ▸ New / edit material: *conductivity table* `20: 167; 200: 180`,
*specific heat table*; MCP `define_material` with `conductivity_table` / `specific_heat_table`),
linear between points and constant outside. Steady and transient thermal analyses then iterate
(Kirchhoff slab and enthalpy checks within 0.05 %).

**Transient Thermal** — temperatures over time. Settings: end time, time steps, initial temperature.
Uses density × specific heat. No sink is required (an insulated part simply heats up). Results:
temperature at every saved time (time slider), max-temperature history.

**Thermal-Stress** — a thermal solve followed by a structural solve with thermal expansion. Apply
both thermal loads and structural supports. Setting: stress-free reference temperature.

### Electromagnetic

**Electrostatic** — voltages on electrodes → potential, electric field, charge on each electrode,
capacitance and stored energy. Metals are treated as perfect conductors (equipotential). Add an
Enclosure to include the fringing field in the surrounding air.

**DC Current Flow** — current in conductors. Apply a Voltage (one face at 0 V as ground) and either a
second Voltage or a Current. Results: potential, current density (A/mm²), Joule heat (W/m³), current
through each terminal, resistance, total power.

**Thermal-Electric (Joule heating)** — DC current flow whose losses heat the part, then a thermal
solve. Add electrical terminals *and* thermal boundaries (e.g. convection on `all`).

**Magnetostatic** — magnetic fields of coils and permanent magnets, with iron parts. Needs an
Enclosure. Sources: **Coil** (current density in a body, flowing around an axis for windings or along
it for bus bars) and **Magnet** (remanence vector, e.g. `0, 0, 1.3` T for N42 along +Z; use the
NdFeB material). Results: B (T), H (A/m), stored energy, peak |B| in the solids. With a single coil
and no magnet it also reports the coil's **inductance factor A_L** (nH per turn²: multiply by N² for
an N-turn winding). View it with the cut plane.

**Eddy Currents (AC magnetic)** — a coil driven at one frequency (**Frequency**, Hz) induces currents
in nearby conductors: skin effect, eddy-current losses, magnetic shielding, transformer and
induction-coil design. Needs an Enclosure. The Coil's current density is the **peak** AC value; the
winding itself is stranded (no eddy currents inside it), every other solid with an electrical
conductivity is a conductor. Results: time-averaged loss density (W/m³) and total loss per body,
induced current density (peak, A/mm²), |B| (peak), the skin depth δ = √(2/ωμσ) of each conducting
material, and for a single coil its inductance factor A_L (nH/turn²), AC resistance factor
(mΩ/turn², the loss the conductors reflect into the coil; add the winding's own DC resistance) and
power factor. Mesh the conductors with **at least two elements per skin depth** near the surface
(a body refinement in MESH works well) — the preflight check and a results warning say when they are
coarser. Enclosure walls are *flux-parallel* (field lines run along them); a **Symmetry** face makes
its whole plane *flux-normal* (field lines cross it at right angles): use it on the mid-plane of a
coil to model half, or on all walls of a thin slice to model a very long coil.

**Induction Heating** — eddy currents, then transient heating of the solids by the time-averaged loss
over **End time**. Add Convection / Radiation on the workpiece for cooling (without them it heats
adiabatically). Results: temperatures over time, heating power, energy induced, mean workpiece
temperature and spread, plus all the eddy-current results. The electromagnetic properties are taken
at the start temperature (no Curie point or σ(T) yet).

### Motors (2D section)

**Motor (2D section)** solves a three-phase motor with permanent magnets: round, seen along its shaft, with an
inner or outer rotor and magnets on the surface or buried in the iron; or flat (axial flux). Any slot and pole
count works that can be wound with equal phases. The steel saturates (B–H curve). It is for motors you design; for one you buy, the datasheet is better.

The motor is described by numbers, not by 3D bodies, and lives beside the 3D model in the project. Choose
the analysis in **SETUP** and the **Motor** tab opens at the bottom: change a number and the picture
follows; an impossible shape says which number is wrong. **Solve motor** then shows the flux density with
flux lines at each rotor position, the curves and the results. **↗ Pop out** gives it more room. Agents and scripts use
`set_motor` (only the values that differ from the current motor, or from the 12-slot, 10-pole example),
then `solve`, `get_results` and `render_image` (`position` picks the rotor position).

- **Diameters**: *bore* is the stator surface at the air gap. The *yoke* diameters are the iron's edge away
  from the gap, so with an inner rotor the stator yoke is the outside of the motor and the rotor yoke the
  shaft; with an outer rotor it is the other way round.
- **Current** is the peak value per phase, driven as a sine in step with the back-EMF; **advance angle**
  moves it ahead for field weakening. **Best current angle** (`best_angle`) finds the angle that gives the most
  torque at this current and uses it; the curve *Torque over current angle* shows how much depends on it. It matters for
  buried magnets, where the iron adds torque of its own. *Direct* and *quadrature inductance* are given there too.
- **Buried magnets** (`magnet_layout` `flat` or `v`, inner rotor only): `magnet_width` is one piece, `magnet_depth` the
  iron above it at the pole's middle, `magnet_bridge` the thin iron between a pocket's end and the surface,
  `magnet_spacing` the iron between neighbouring poles. For a V also `magnet_v_angle` and `magnet_rib` (iron between the
  two pieces). Choosing them in the window starts from sizes that fit. Whether the bridges stand the pull of the
  magnets at speed is not checked.
- **Flat motors** (`flux: axial`): `disc_layout` is `single` (one stator, one rotor), `double_rotor` (a stator between
  two rotors; `yoke_thickness: 0` for loose teeth without a yoke) or `double_stator` (a rotor between two stators;
  `rotor_thickness: 0` when the magnets go right through a rotor without iron). Sizes: `outer_diameter`,
  `inner_diameter`, `stator_thickness` (one whole stator along the shaft), `rotor_thickness` (iron only), `yoke_thickness`,
  `slot_width` (parallel slots; `slot_opening` as wide makes them open). `air_gap` is each gap. Torque, voltage, resistance
  and mass are of the whole motor, both sides in series. *Pull between rotor and stator* is the force on each
  gap, which the bearings feel in a single motor. The motor is cut into `slices` rings, each solved on its own;
  the picture is the middle ring, unrolled. Temperatures from losses are not available for flat motors.
- **Results**: average torque and ripple, cogging torque (peak to peak, no current), back-EMF and its
  harmonics, torque and speed constant, inductance and resistance, copper and stator iron loss,
  efficiency, highest flux density in teeth and yoke, lowest in the magnets, mass of the active parts.
  *Torque from EMF and current* is worked out a second way: it should match the average torque.
- **Warnings** appear when the two torques disagree, when cogging does not average zero, or when the steel has
  no curve or no loss numbers, when the winding gets hotter than its insulation stands, and when magnets
  lose magnetisation or nearly do.
- **Magnets**: *Demagnetisation reserve* is how many times stronger the opposing field in the magnets could be
  before they lose magnetisation for good; below 1 part of them does. It follows from the grade's intrinsic
  `coercivity` (kA/m at 20 °C: N42 955, N42M 1114, N42H 1353, N42SH 1592) and `coercivity_temp_coeff`; 90 % of
  the coercivity counts as the bend of the curve. The default is plain N42 with −0.7 %/K, which is safe up to about
  80 °C. Grades for heat change less (N42H −0.57 %/K). Only the solved current counts: a short circuit or
  a start at full current can be worse, so solve that current too (`advance_angle` 90 is the worst case).
- **Heat**: give the temperatures of winding and magnets, or let them follow from the losses. For that, set
  `housing_resistance`: how much warmer the stator's far edge gets than the air for each watt (K/W; from a test, or
  1 ÷ (surface in m² × about 10 W/(m²·K)) in still air). Resistance, magnet strength, torque and
  temperatures are then made to fit each other, for a motor that runs like this for hours. The results are the
  winding's mean and hottest spot, the magnets and the stator's surface.
- **Warming up**: with `housing_resistance` set, the curves *Warm-up* show the temperatures from cold, *Warm-up time* is
  when 95 % of the rise is reached, and *Continuous current* and *Continuous torque* are what the winding stands for good.
  With more, you get *Time to winding limit*; a motor that would heat up without end gives that and a warning. Set
  `housing_mass` (kg) and `housing_heat_capacity` (aluminium 900, PETG 1200 J/(kg·K)) for what the stator is fixed to:
  they change the times, not where it ends.
- **Work cycle**: `cycle` is a list of stages such as `{"seconds": 2, "torque": 1.5, "speed_rpm": 60}` or
  `{"seconds": 8, "current": 0}` that repeats for ever. The temperatures are then those of the settled cycle: the winding's
  mean, and the peaks of the hottest spot, magnets and surface. Set `current` to the cycle's highest, because the torque per
  ampere is taken from there; more current than that gives a warning.
- **Steel**: the library's *Electrical Steel (M19)*, or your own with `define_material` (`bh_curve` as
  `[[H in A/m, B in T], …]`, and `iron_loss` as `{k_h, beta, k_e}` in W/kg). A steel without a curve is linear.
- **Mesh** `coarse` is for searching, `normal` for results, `fine` to check that the answer no longer moves.
- **Studies** can vary every number as `motor.<field>`, e.g. `motor.slot_opening`, with responses such as
  `quantity:Cogging torque`. A combination that cannot be wound or built fails alone and the study goes on.
  [`examples/joint_motor.yaml`](../examples/joint_motor.yaml) finds a light joint motor this way (about a minute).
  [`examples/buried_magnet_motor.yaml`](../examples/buried_magnet_motor.yaml) and
  [`examples/flat_motor.yaml`](../examples/flat_motor.yaml) are two real motors with published measurements.

**How far to trust it.** Against a motor that was built and measured (Ishak, Zhu & Howe 2005), the back-EMF
is within 1 %, the inductances within 5 % and the cogging torque within 5 % (its tooth tips were read from a
drawing and the steel is assumed, so expect less luck with yours).

*Buried magnets*, against the 2004 Prius motor (Oak Ridge, TM-2004/247): with the published magnet strength (1.24 T) the
voltage comes out 23 % too high, as in other published models of it (17–25 %). With the strength fitted to that one voltage
(1.04 T), the torque with the rotor held is within 8.2 % of the measured one from 50 to 250 A, and the best angle is 49°
(others: 48–50°). So measure the voltage of a real motor once, and set `remanence` to match.

*Flat motors*, against one that was built and measured (Corey 2019): voltage **8 % too high**, inductance within 2 %.
The author's own flat slices give the same voltage as SimCraft (135.2 and 135.6 V) and a 3D solution comes closer, so the
difference is mostly the field that spills over at the inner and outer edges, which rings leave out. For a second motor
(Mirimani & Vahedi 2010) SimCraft is **22 % above** the published 3D voltage and 18 % above its pull: its teeth
narrow to 1.6 mm at the inner edge and its steel is not named. Expect 5–10 % too much torque from a flat motor, more
when the ring is narrow against gap plus magnet, or when the inner teeth are thin.

Real motors differ from any 2D result:

- Flux that leaks at the ends of the stack is left out, so torque is somewhat high, more so for short,
  wide motors. The winding's resistance includes an estimate of its ends.
- Cogging depends on fractions of a millimetre in the tooth tips and on magnet tolerances: use it to compare
  designs, and expect tens of percent between a real motor and any calculation.
- Temperatures are an estimate, good for comparing designs and spotting trouble: 0.3 mm of paper around the coils and
  resin between the wires are assumed (its stored heat is left out, so short bursts come out slightly too hot), all heat leaves through the stator's far edge, the ends of the winding
  are as warm as the slots, and the magnets are as warm as the stator's teeth (an outer rotor in open air
  stays cooler). Losses in magnets, rotor iron, bearings
  and from fast switching are not included, so the efficiency is an upper limit.

### Full-wave electromagnetics (RF and microwaves)

**Full-Wave EM (FDTD)** — Maxwell's equations in the time domain on the voxel grid (Yee scheme), run
to a steady state at one frequency. Use it for microwave ovens and applicators, shielding boxes,
waveguides and RF fields around parts.
- **Enclosure** = the space the waves live in. Its outer boundary (SOLVE ▸ Outer boundary) is either
  **Metal cavity** (`em_boundary: pec` — oven walls, shields) or **Open** (`open` — a 10-cell absorbing
  layer, for things that radiate; parts touching the enclosure wall continue into the absorber, so a
  waveguide that reaches the wall is matched).
- **RF Port** (SETUP ▸ ELECTROMAGNETIC ▸ RF Port, MCP `add_port`) — where the power enters: pick a face
  (usually an Enclosure wall), the power in W and the electric-field direction, which must lie in the
  face. The **TE10** profile (default) is a half-sine across the face like a rectangular waveguide
  feed; *uniform* is constant. Fields are scaled so the port **delivers** exactly that power.
- **Materials**: εr, conductivity and the **loss tangent** tan δ (the absorbing part, ε″ = εr·tan δ).
  Library values at 2.45 GHz: Water (εr 78, tan δ 0.157), *Food (water-rich, 2.45 GHz)* (εr 52,
  tan δ 0.3), glass, PTFE, FR-4 … Metals whose skin depth is much smaller than a cell are perfect
  conductors. Add your own with `define_material` (`relative_permittivity`, `loss_tangent`).
- **Mesh**: at least **10 cells per wavelength in the densest material** — λ = 300 mm / (f[GHz]·√εr);
  food at 2.45 GHz needs ≤ 1.7 mm. SimCraft warns below 10 and refuses below 3; the automatic element
  size follows this rule. Full-wave meshes may have up to 12 M cells (the air counts).
- Settings: frequency (GHz), outer boundary, max RF periods (default 400; most cavities settle in
  50–150). Results: **|E|** (peak amplitude, V/m — view it with the cut plane), **Absorbed power
  density** (W/m³), **SAR** (W/kg), and quantities: input and absorbed power, absorbed fraction, power
  absorbed in each body, peak |E|, periods simulated, cells per wavelength. In a closed metal cavity
  the absorbed fraction is ~100 % (a check of convergence).
- **Far field and radiated emissions** (Open boundary): a near-to-far-field transform on a box just
  inside the absorbing layer (equivalent surface currents J = n×H, M = −n×E) gives the radiation
  pattern over the whole sphere. Quantities: **radiated power**, radiation efficiency, power balance
  (radiated + absorbed ≈ input), **max directivity and gain** (dBi) and their direction (θ, φ), the
  **field strength at 3 m and 10 m** in the strongest direction (rms, dBµV/m) and the margin to the
  **FCC Part 15 class B** (3 m) and **CISPR 32 class B** (10 m, 30 MHz–1 GHz) limits. The results chart
  shows the directivity cut through the main lobe. Keep all parts at least 2 cells away from the
  enclosure wall (SimCraft warns otherwise). A short dipole gives D = 1.52 (theory 1.5) and the
  radiated power converges to the input as the mesh refines (−3.9 % at 41 cells/λ, −0.2 % at 82).
  EMI values are free-space estimates for pre-compliance (no ground plane or antenna-height scan):
  expect ±6 dB against a test site.
- Runs on the GPU for grids ≥ 150 000 cells in Auto mode (single precision; same algorithm on the
  CPU). A 240 × 240 × 160 mm oven at 1.6 mm (2.25 M cells, 136 RF periods) takes ≈ 24 s on an
  RTX 3070 Ti Laptop.

**Broadband EM (S-parameters, emissions)** — one FDTD run with a short Gaussian-modulated pulse gives
the response over a whole band (SOLVE ▸ From / To / Points; MCP `set_analysis broadband_em
freq_min_ghz freq_max_ghz freq_steps`). Use it for antennas, RF interconnects and filters, and for
radiated-emissions estimates across frequency.
- **Lumped Port** (SETUP ▸ ELECTROMAGNETIC ▸ Lumped Port, MCP `add_lumped_port`): a resistive source
  across the gap between two conductors — an antenna feed, the end of a trace over its ground, a
  connector. Give the two points **From** and **To** on the two conductors, on a line parallel to
  x, y or z, crossing at least one cell of air or dielectric; the **impedance** (default 50 Ω) is the
  source / termination resistance and the S-parameter reference; **Source** (V) drives the port,
  0 V makes it a passive matched termination. With several driven ports SimCraft runs once per
  driven port, so the full S-matrix column of each is available.
- **Results**: the chart shows |S11| (dB) against frequency, plus |S21| … to the other ports and the
  emission spectrum; quantities give, per driven port, the best match (|S11|, frequency, Zin, VSWR),
  the −10 dB bandwidth, the **series resonance** (Im Zin = 0) with Re Zin there, Zin at the band
  centre and |S21| between ports. `get_results` returns the complex S-parameters and input
  impedances at every frequency (`s_parameters`) and every curve (`curves`); the viewport shows |E| at
  the band centre for the port voltages.
- **Emissions** (Open boundary): the far field at up to 21 frequencies across the band gives the field
  at **3 m and 10 m** against the **FCC Part 15 class B** and **CISPR 32 class B** limits, for the
  port voltage as a sine at each frequency, and the worst margin. By default this is the free-space
  field in the strongest direction; tick **Ground plane (test site)** (`ground_plane: true`,
  `eut_height_m`, default 0.8 m) for a metal ground plane under the model (image theory) with the
  receive antenna scanned from 1 to 4 m in height and the model turned on a turntable, taking the
  larger of horizontal and vertical polarisation — as on an open-area test site.
- **Mesh and enclosure**: ≥ 10 cells per wavelength at the top of the band. For radiated power, gain
  and emissions leave about **λ/4 at the bottom of the band** between the model and the enclosure
  wall — closer, the absorbing layer sits in the near field and results drift by 10 % or more
  (SimCraft warns). For S-parameters alone a smaller enclosure is fine.
- **Max periods** (default 400 periods of the band centre) caps the run if the pulse does not ring
  down (very high-Q resonators); SimCraft warns when that happens.
- Validation (`tests/broadband.rs`, bench `dipole_broadband`): a 145 mm dipole resonates at 0.90 GHz
  with Rin = 70.6 Ω, directivity 2.2 dBi and radiated = delivered power within 1.6 %; a 50 Ω-class
  microstrip (4 mm on 2 mm FR-4) gives Z₀ within 4 % and εeff within 5 % of Hammerstad–Jensen
  (de-embedded with two line lengths); a probe-fed 30 × 38 mm patch resonates within 5 % of the
  cavity model (2.23 vs 2.35 GHz with a 2-cell substrate); over a ground plane the height scan adds
  3.5–5 dB to a horizontal dipole's free-space field (image theory allows up to 6 dB).
- **Speed**: models of 150 000 cells or more run on the GPU, smaller ones on the CPU (`compute`).
- *Limits*: lumped ports are a single line of grid edges (their feed inductance shows above a few
  GHz on thick substrates); waveguide (RF Port) feeds are not used in this analysis.

#### Radiated emissions of a board

With an imported KiCad board, Broadband EM draws every track, arc, pad, filled zone and via as a perfect
conductor without thickness at the height of its copper layer, with the laminate between the layers. The
grid is its own: the element size sets the cells **across the board** (automatic: 1/150 of the longer
side, 0.2–1 mm), each layer of insulation gets one or more thin cells however thin it is, and the cells
grow through the air. The mesh in the viewport only shows the solids.
1. Fill all zones in KiCad, save, and import the board. Each entry of `copper_layers` in the reply has
   `height_mm`: the height of that layer above the bottom of the board.
2. Add an **Air** enclosure (λ/4 at the bottom of the band if you can: 2.5 m at 30 MHz is rarely
   practical, and 150–300 mm costs some accuracy at the low end) and an **Open** boundary.
3. Add a **Lumped Port** from a pad down to the plane under it: same x and y, z from the plane's
   `height_mm` to the pad's. An end that misses the copper by up to a cell is moved onto it; an end that
   touches none is reported.
4. Solve. The model is linear: for a real source scale the 1 V result by its spectrum.

- Nets never touch: two tracks closer than a cell are cut where they would, and a warning says so. A
  track narrower than a cell is drawn about one cell wide, joined to its pads.
- A track's width is rounded to whole cells, so **impedance needs cells much finer than emissions do**: a
  0.35 mm track over 0.2 mm of laminate is within 1 % of the textbook with 0.05 mm cells and 11 % high
  with 0.1 mm cells.
- **Time** for a 100 × 60 × 1.6 mm four-layer board with 150 mm of air on every side, 30 MHz–1 GHz, on an RTX
  3070 Ti Laptop: 21 s with 1 mm cells, 36 s with 0.7, 78 s with 0.5, 3 minutes with 0.35 and 5 minutes with
  0.25. The strongest emission stayed within about 1 dB over that range.
- Validation (`tests/board_em.rs`): impedance and εeff of a wide trace over the bottom plane and a thin
  one over an inner plane against Hammerstad–Jensen; the field of a small square loop at 3 m within
  0.6 dB of η π A I / (r λ²).
- *Limits*: copper has no loss and no thickness; components are blocks of plastic without their leads,
  cables are not included, and both radiate on a real product.

**Microwave Heating** — Full-Wave EM followed by transient heat conduction in the solid bodies, with
the absorbed power as the heat source (the cavity air is held at the initial temperature). Settings
add heating time (end time), time steps and initial temperature; thermal loads (convection on the
food, for example) apply to the solids. Results: temperature over time, the RF fields above, mean
temperature and coldest/hottest spot per body, temperature spread, heating power and energy. Try
**Examples ▸ Microwave oven heating** (800 W, 30 s, food from 5 °C). *Limits:* evaporation and
temperature-dependent properties are not modelled — above 100 °C SimCraft warns that water would boil
there; no turntable (average a few food positions by hand).

### Fluids

**Fluid Flow (CFD)** — steady incompressible flow through and around parts. Needs an Enclosure
filled with Air, Water or Oil, and something that drives the flow: a **Velocity Inlet** with a
**Pressure Outlet** (usually on opposite enclosure faces) or a **Moving Wall** (a lid, a belt).
Walls are no-slip by default; **Symmetry** makes a face free-slip (use it on the enclosure sides to
mimic open flow or a 2D slice one cell thick). Results: velocity magnitude and X/Y/Z components,
pressure, drag and lift on the solids, flow rate and mean pressure at each inlet/outlet, Reynolds
number. Settings: maximum iterations and **Turbulence**:
- **Laminar** — Reynolds numbers below ~2000 (small gaps, slow flows).
- **LVEL** — an algebraic turbulence model built for electronics enclosures, ducts and heat sinks: the
  turbulent viscosity follows Spalding's law of the wall from the local speed and the distance to the
  nearest wall, and wall shear uses the law of the wall, so coarse meshes still give sensible
  friction and heat transfer (plane-channel friction within ~14 % of Dean's correlation at Re 20 000).
- **k-ω SST** (`turbulence: sst`) — Menter's two-equation model (transport of turbulent kinetic
  energy k and specific dissipation ω, blended k-ω near walls / k-ε away from them, with the shear-
  stress limiter) for separated and external flows: wakes, steps, diffusers. Walls use wall functions
  (Spalding's law for the shear, ω from the viscous / log-layer blend, wall-function production), so
  the first cell can sit anywhere in y⁺ ≈ 1–300. Inlets carry 1 % turbulence intensity. Plane-channel
  friction is within ~11 % of Dean at Re 20 000 with 20 cells across (LVEL +14 %). SST needs the
  SIMPLE scheme and more resolution than LVEL: give a separating shear layer at least ~20 cells.

**Transient flow** (SOLVE ▸ Time ▸ Transient, MCP `set_analysis flow_time: transient`) — implicit
time stepping (second-order BDF2, SIMPLE iterations inside each step until it converges or reaches
**Iterations / step**, default 25) over **End time** in **Time steps**. The time step is not limited by
the cell size, but resolve what you want to see: ~20–30 steps per shedding period for a wake.
- Results: the time slider shows **instantaneous** velocity, pressure (and temperature in conjugate
  heat transfer) at up to 50 saved times; **Velocity / Pressure / Temperature (time-averaged)** are
  averaged from **Average from** × end time (default 0.5) to the end; the chart plots the **force on
  the solids** against time (X, Y, Z); quantities give the mean and rms forces and the **shedding
  frequency** (from the most oscillating force component).
- **Transient conjugate heat transfer**: the parts and the fluid heat up together (each cell's
  heat capacity ρcV/Δt in the energy equation), e.g. warm-up of electronics after switch-on.
- Fans keep their curve (re-solved for the operating point every step); works with laminar, LVEL
  and SST.
- Validation (`tests/transient_cfd.rs`, bench `cylinder_re100`, `block_heat_up`): circular cylinder at
  Re 100 (quasi-2D) sheds at **St = 0.163** with mean Cd 1.54 at D/h = 10 and **St 0.167, Cd 1.34**
  at D/h = 20 (Williamson / Henderson: 0.164, 1.33); an aluminium block heating in a duct follows the
  lumped model to 0.7 % after one time constant; a backward-facing step (Driver & Seegmiller,
  Re_H 37 500, SST) reattaches at x_r/H = 5.36 with 20 cells per step height (6.26 measured; 4.62
  at 10 cells — refine separating shear layers).
- Advection in momentum is bounded second-order (van Leer-limited linear upwind as a deferred
  correction on top of upwind + full diffusion where cells do not resolve the flow) for steady and
  transient runs alike.

**Scheme** (SOLVE ▸ settings, MCP `set_analysis cfd_scheme`):
- **Auto** (default) — the implicit **SIMPLE** method: each iteration solves the momentum equations
  implicitly (under-relaxed), then corrects the pressure so mass is conserved. It has no time-step
  limit, so it usually converges in a few hundred iterations however fine the mesh — a 92 000-cell
  electronics box with two 5 W parts takes ~20 s instead of 7 minutes. If the flow will not settle
  (vortex shedding behind bluff bodies, plumes), Auto switches to the projection method and says so.
- **SIMPLE** — SIMPLE only; if it does not settle you get the last iterate with a warning.
- **Projection** — explicit pseudo-time marching (Chorin). Slower on fine meshes, but it follows
  unsteady flows and time-averages them when they never settle.

Both give the same steady answer. Advection is second-order (central) where cells resolve the flow
and bounded second-order (limited linear upwind) where they do not; pressure solves use a direct factor or multigrid-
preconditioned CG on large meshes. **Max iterations** caps the SIMPLE iterations (at most 2500 in
Auto before switching) and the projection steps.

**Conjugate Heat Transfer (CFD + thermal)** — flow *and* temperature in the fluid **and the solid
parts together**: heat conducts through the parts, crosses into the air or liquid and is carried
away, so you get chip and heat-sink temperatures without guessing a convection coefficient. Typical
electronics-cooling setup:
1. Model the parts (chip, spreader, heat sink, board) and an Enclosure of Air around them — the duct
   or box the air flows through.
2. **Heat Generation** in the parts that dissipate power — give the total in W.
3. Forced air: **Velocity Inlet** with an inflow temperature (fan or duct speed) + **Pressure Outlet**.
   Natural convection: add **Gravity** (buoyancy, Boussinesq) and give the enclosure walls a
   **Temperature** or **Convection** boundary so the heat can leave.
4. Turbulence **LVEL** for fans and ducts; **Laminar** for natural convection and slow flows.

Results: temperature in parts and fluid (parts show their own temperature at interfaces), velocity,
pressure; quantities: max and mean temperature of every part, heat carried away by the flow, heat
through each Temperature/Convection boundary, heat generated and the energy balance (out/in ≈ 100 %
at convergence). Try **Examples ▸ Heat sink in a duct**: a 10 W chip under a six-fin aluminium sink in
a 2 m/s air stream. Settings: reference temperature (default inflow temperature and buoyancy
reference), maximum iterations, turbulence, scheme. Thermal loads on faces *between* a part and the fluid
are ignored — that exchange is computed; use them on the enclosure's outer faces.

---

**Electronics-cooling components** (fluid and conjugate heat transfer; SETUP ▸ FLUID / THERMAL):
- **Fan** (`add_fan`): give the fan curve from the datasheet as flow : static pressure points
  (m³/h : Pa, falling). On enclosure faces it is an **intake fan**; as a thin body inside the box
  (2–3 cells thick) it is an **internal fan** pushing air through itself along its thinnest axis (or
  `direction`). SimCraft solves the flow at a trial fan state, then moves it to the **operating
  point** where the fan curve meets the system resistance (a few outer steps); results report the
  operating flow and pressure rise, and the chart shows the fan curve. Fans use the SIMPLE scheme.
- **Grille / perforated plate** (`add_grille`): a thin body across the flow with its open-area
  ratio; the air passes with Δp = ζ·½ρu², ζ from Idelchik's thin-plate formula (ζ ≈ 4.4 at 50 %
  open). Results: flow through it, pressure drop, ζ.
- **Porous medium** (`add_porous_medium`): filters, foams, or a fin bank as a lumped resistance —
  Darcy–Forchheimer Δp/L = μu/K + ½ρC₂u² with permeability K and inertial coefficient C₂. Heat
  generation in the body still applies.
- **Opening backflow**: where air flows *in* through a pressure outlet (a vent drawn by an internal
  fan) it enters from the surroundings at rest, so it loses ½ρu² of static pressure on the way in.
- **Compact package (2R)** (`add_compact_package`, also steady and transient thermal): the JEDEC
  two-resistor model of a chip — power at a junction connected through θJC to the package top and
  θJB to its board side (`board_side`, default zmin); the package body itself does not conduct.
  Results: **junction temperature**, case and board-side temperatures, heat into the board.
- **PCB copper loss** (`add_pcb_copper_loss`, also steady and transient thermal): the DC current of
  one net of an imported KiCad board, from pad to pad, solved as in `pcb_dc`; its I²R loss is put
  into the board's copper where it occurs. Results: copper loss and net resistance.
- Validation (`tests/cooling.rs`, bench `grille_idelchik`, `fan_operating_point`, `package_2r`):
  grille Δp within 3 % of Idelchik, Darcy Δp within 1 %, intake and internal fan operating points
  within 0.1 % of the fan ∩ system curve intersection, 2R junction temperature equal to the hand
  network (0.000 °C), and the copper loss equal to pcb_dc's I²R with all of it leaving the board.

## 8. Loads and supports reference

| Load / support | Applies to | Inputs (units) | Notes |
|---|---|---|---|
| Fixed Support | faces | — | all directions fixed |
| Displacement | faces | x, y, z (mm), each optional | leave a component free for rollers |
| Compression-only | faces | — | rigid frictionless contact, static structural |
| Bolt Pretension | body | force_n (N) or adjustment_mm (mm), axis, cut_mm | two-step preload + locked working load |
| Elastic Spring | faces (+ optional to_faces) | stiffness_n_per_mm (N/mm), preload_n (N), anchor | face-to-ground or face-to-face |
| Remote Force | faces | point (mm), force (N), moment (N·m) | RBE3 distributing load (zero face stiffening) |
| Remote Displacement | faces | point (mm), x/y/z (mm), rx/ry/rz (rad), rigid | RBE3 distributing or RBE2 rigid spider |
| Point Mass | faces | mass_kg (kg), optional point (mm) | participates in Gravity and modal/vibration/transient |
| Symmetry | faces | — | zero normal motion (structural) / free-slip (CFD) |
| Force | faces | vector (N) | total force shared over the faces |
| Pressure | faces | MPa | positive pushes into the surface |
| Gravity | whole model | acceleration (m/s²) | default −9.81 Z |
| Temperature | faces | °C | |
| Heat Flux | faces | W/m² | positive flows in |
| Convection | faces | h (W/m²K), ambient (°C) | natural air ≈ 5–25, forced air 25–250, water 500+ |
| Radiation | faces | emissivity ε, surroundings (°C), enclosure on/off | to the surroundings, or surface-to-surface between enclosure faces; non-linear |
| Heat Generation | whole model or one body (e.g. a KiCad component `U1`) | total power (W) or W/m³ | total power is spread over the body (exact on any mesh); W/m³ = power ÷ body volume, e.g. 2 W in a 10×10×2 mm chip = 10⁷ W/m³ (corrected to the exact volume for boxes, cylinders and spheres) |
| Voltage | faces | V | electrostatic, current flow |
| Current | faces | A (into the body) | needs a 0 V ground elsewhere |
| Coil | body | current density (A/mm²), axis, around/along | magnetostatic, eddy currents (peak AC value), induction heating; ampere-turns = J × coil cross-section |
| Magnet | body | remanence (T) vector | magnetostatic |
| Velocity Inlet | faces | m/s into the domain, inflow temperature (°C, conjugate heat transfer) | CFD |
| Moving Wall | faces | wall velocity (m/s), tangential | CFD: lids, belts |
| Pressure Outlet | faces | Pa | CFD, usually 0 |
| RF Port | faces | power (W), E-field direction, TE10 / uniform | full-wave EM, microwave heating; direction must lie in the face |

---

## 9. Reading results

- **RESULTS** tab buttons switch the field (deformation, stresses — including cylindrical **Radial**, **Hoop**, and **Axial** stresses — safety, plastic strain,
  fatigue safety / life / damage, temperature, heat flux, potential, E-field, current density, Joule heat, absorbed power, SAR, B, H,
  velocity, pressure). When a cylindrical stress is selected, a contextual **CYLINDRICAL AXIS** group appears to pick the axis (`X`, `Y`, `Z` or `cylindrical_axis` vector) and origin (`cylindrical_origin` in `set_display` / `probe` / `plot_path`).
- The **legend** (top-left) shows the 9 colour bands with min/max. For safety factors and fatigue life the
  scale is reversed so that red is always the critical end.
- **Deformation scale**: Auto (≈ 5 % of the model size), True scale, or Undeformed.
- **Display options** (RESULTS ▸ DISPLAY & viewport corner toolbar): toggle mesh edges,
  **Perspective camera** (`set_display` / `render_image` with `perspective`), and **Translucent
  enclosure** (`translucent_enclosure`) to see solid interiors through air/fluid enclosures.
- **Animate** — smooth GPU uniform-driven animation of mode shapes, buckled shapes, and deformed shapes.
- **Step / time slider** — modes, buckling modes, or transient time points.
- **Cut plane** — slice through the model along X, Y or Z and slide it (preserving structural
  deformations across the cut); essential for fields in air and fluid flow.
- **🎯 Probe** (RESULTS ▸ TOOLS) — click the model to pin the value of the shown field at the nearest
  node; up to 8 markers, cleared with **✖ Clear** or when you solve again. MCP: `probe`.
- **📏 Path** (RESULTS ▸ TOOLS) — plot any result field along a straight segment between two points **A** and **B** (type coordinates, click **🎯 Pick 2 points** in 3D, or **Use last 2 probes**); export via **💾 Export CSV…** or **📋 Copy CSV**. Points outside the mesh or across holes are omitted cleanly without interpolating over voids. MCP: `plot_path` (with optional `csv_path`).
- **🖨 Way up** (RESULTS ▸ PRINTING) — shown for printed materials: the lowest safety factor with the layers across X, Y
  and Z. MCP: `compare_build_directions`.
- **📈 History** (RESULTS ▸ TOOLS) — chart of the result's history: transient response over time,
  harmonic frequency response, load–displacement steps, heating curves; hover for values. Studies
  with one parameter show each response against it in the study window (**📈 Chart**).
- **Browser ▸ Solution** — maxima, reactions, frequencies, quantities (capacitance, resistance,
  drag, peak displacement…), warnings, solve time and which solver/GPU ran it.
- **RESULTS ▸ Report** (or **File ▸ Export report**) — a self-contained HTML report: model, materials,
  loads, mesh, four rendered views, key results, pass/fail checks, study tables and charts. Open it in any
  browser and print to PDF. Agents can set their own checks: `make_report` with
  `checks: [{response: "max:von_mises", op: "<=", value: 150}]` (default check: yield safety factor ≥ 1).
- **File ▸ Export results (VTK)** — open in ParaView for advanced post-processing.
- **File ▸ Save image (PNG)**.
- Changing setup after solving marks results **stale** (⚠ in the Browser and legend).

---

## 10. Optimization studies

The **OPTIMIZE** tab turns single simulations into design answers. It works on copies of your model,
so nothing changes until you press **Apply**.

**Parameters** are numbers in the model, picked from a list with their current values:

| Target | Meaning |
|---|---|
| `Bracket.size.z`, `Bracket.min.x` | box size / corner position |
| `Hole.radius`, `Hole.height`, `Hole.base.x` | cylinder dimensions / position |
| `Ball.radius`, `Ball.center.y` | sphere |
| `Part.scale`, `Part.offset.z` | imported STEP or STL |
| `load2.vector.z`, `load3.value_mpa`, `load4.value` | load magnitudes (numbered as in the Browser) |
| `element_size` | mesh size (for convergence studies) |

**Responses** are results: `mass`, `volume`, `max:<field>` / `min:<field>` (e.g. `max:von_mises`,
`min:safety_factor`, `max:temperature`), `frequency:1`, `load_multiplier:1`, `reaction:<load id>` (or
`reaction:1:z`), `quantity:<name>` (e.g. `quantity:Capacitance`). The form suggests the ones that fit
the current analysis.

### Parameter study
Choose parameters with a range and a number of steps, tick the responses, **Run study**. Every
combination is solved (up to 400 designs) and shown in a table; **Apply** any row to adopt it.
Agents can also request Latin-hypercube sampling (`samples`).

### Optimize
Pick parameters and ranges, an **objective** (minimise or maximise a response) and any number of
**constraints** (`≤` / `≥`), e.g. *minimise mass with max:von_mises ≤ 150 and min:safety_factor ≥ 2*.
Two methods:
- **Surrogate (Bayesian)** — default. After a small space-filling sample, SimCraft fits Gaussian-process
  response surfaces to the objective and every constraint and picks each next design where the
  *expected improvement × probability of meeting the constraints* is highest. Every proposal is
  verified with a real solve, so the best design shown is always a real result. Typically 8–15 real
  solves for 1–3 parameters (e.g. lightest beam meeting a stress limit: 10 solves, on the limit to
  0.6 %). Reuses the designs of the current study when the parameters match.
- **Direct search** — Latin hypercube then a bounded Nelder–Mead search on real solves only; 20–40
  evaluations for 1–3 parameters. Robust for jumpy responses.

The results table marks the best feasible design ★ and designs that violate a constraint. In the
analyses with curved-surface fitting (§6), dimensions change smoothly; other analyses mesh in whole
cubes, so dimensions change in steps of one element — use a finer element size for finer answers.

### Tuning a FreeCAD part's own dimensions
A study can vary the dimensions of a real CAD part, not just SimCraft's own boxes and cylinders: for each
design FreeCAD rebuilds the part and SimCraft solves it. A rebuild takes about half a second.

1. Import the part's STEP file and set it up as usual (material, supports, loads).
2. **GEOMETRY ▸ Link CAD** (`link_cad` in the tools) and choose what builds the part:
   - a **FreeCAD document** (`.FCStd`): spreadsheet cells with an alias, VarSets, named sketch constraints
     and feature lengths become parameters. Computed values do not. Without a STEP import before, the part
     is added to the model;
   - a **build script** with a JSON or YAML file of numbers. It must find its files from its own place
     (`Path(__file__).resolve().parent`). Over the tools, `command` runs another program than FreeCAD.
3. In **Optimize** or **Parameter study** choose the parameters, named `cad.<name>`. **round to** keeps
   values makeable: 0.5 for half millimetres, 1 for a count.
4. **Apply** a design (`apply_design`): the part goes into the model and into a new folder, as STEP together
   with the parameter file or FreeCAD document that has the new values.

- **Your files are never changed.** Each design is built in a temporary copy of the part's folder. Put the
  values you like into the source yourself.
- **Loads stay on their faces**, also when the rebuild numbers them differently. If a face with a load or
  support is gone or cannot be told apart, that design fails and says so. Loads placed by coordinates (remote
  points) do not move with the part.
- **A design that cannot be built is a failed design.** The optimiser goes on and stays away from it.
- If the source changes after linking, the study asks you to link again.
- **Small differences can be mesh noise.** All designs use the same element size, and mass is the CAD part's
  own, but stress and movement can jump a few percent from one design to the next. Use elements no larger
  than half the thinnest wall, and check the chosen part with a finer mesh.
- **Scripts need your permission**, because they can do anything on your computer: choosing one in the window
  gives it, and the command line needs `--allow-scripts`. A FreeCAD document needs none.
- FreeCAD is found by itself (also as a Flatpak); `FREECADCMD` names another one. One linked source per
  model, solid parts only.

### What-if (surrogates)
Once a study has at least 3 solved designs, its window shows **🔮 What-if**: one slider per parameter
and an **instant estimate** of every response with a ±2σ band, from Gaussian-process response surfaces
fitted to the study (inputs scaled to their ranges, anisotropic squared-exponential kernel,
hyper-parameters by maximum likelihood). Estimates are labelled **not verified**; **Verify with a real
solve** applies the values and solves. Over MCP: `fit_surrogate` reports each response's quality —
leave-one-out RMSE and Q² (> 0.9 good) — and which parameters matter most; `predict_surrogate
{values}` gives estimates (and warns when you leave the studied range); `apply_design {values}` adopts
any design. Responses that jump (e.g. a maximum stress that moves from one place to another) fit
poorly — the quality report says so.

### Topology
**Topology** removes material that does little (SIMP method). It has two goals:

- **Stiffest**: the stiffest layout using only a chosen percentage of the material. For a **Steady
  Thermal** setup this is the **best heat path** instead.
- **Lightest within limits**: the lightest layout that meets the limits you set (below).

It works for **Static Structural**, **Steady Thermal** and **Thermal Stress** setups. Regions under supports and loads stay solid. Afterwards the
viewport shows the **Topology Density** field (red = keep, blue = remove; use the cut plane), and the
shape is exported as an STL (next to your project, or in `~/SimCraft/`). **Open optimized shape**
starts a new model from it so you can re-apply loads and verify the stresses. For CAD, ask for a
[solid](#cad-solid-step) as well.

#### Design space: what may be removed and what may not
Click a body in the Browser and choose its **Role** (`role` in the tools):

| Role | In a topology run | In an ordinary solve |
|---|---|---|
| **Design** (default) | may be removed | material |
| **Keep** | always solid: bosses, mounting pads | material |
| **Keep-out** | always empty: another part, a cable, a tool path. **Clearance** adds space on every side | ignored |
| **Starting shape** | where the first material goes | ignored |

- Any shape can take a role, including an imported STL or STEP part, so the neighbouring part itself can
  be the keep-out. Use STEP for rotated boxes and for the space a moving part sweeps.
- A keep-out empties every element it touches, so the space left is never smaller than you asked for.
- **Keep selected faces** (`keep_faces`, `keep_depth_mm`) keeps a solid layer behind faces, e.g. a
  bearing seat. **Mirror** (`mirror`) makes both sides of a plane equal. `repeat` (tools only) makes
  equal copies around an axis; other than for 2 and 4 copies these agree to within an element.
- The percentage applies to the material that may be removed. Keep regions come on top.
- The run stops at once if a keep and a keep-out overlap, a load acts on space that must stay empty, or a
  load cannot reach a support. Afterwards it reports the mass, the number of connected pieces and whether
  each region was respected, and warns about a keep region that nothing joins to the rest.
- Where two bodies share a surface, its face has the name of the one added first.
- With gravity, removed material still weighs its full amount; only keep-outs weigh nothing.

#### Load cases: loads that do not act at the same time
Give a load a **Load case** in its editor (`case` in the tools), e.g. `pull` and `knock`. Loads with the
same case act together, loads without a case act in every one, and supports are always shared. The shape
must then work in each case, not only in their sum. **Weight** says how much a case counts when looking
for the stiffest shape, and in Static Structural a case can have its own part **temperature** (`load_cases`).
An ordinary **Solve** still applies all loads together, and the pre-solve check says so.

#### Limits: the lightest shape that holds
| Limit (`limits` in the tools) | Meaning |
|---|---|
| `safety_factor` or `stress_mpa` | lowest yield strength / stress, or highest von Mises stress |
| `stress_away_from`, `stress_away_mm` | faces near which stress is not judged (default: within 2 elements). Use it for the edge of a fixed support, where stress grows without end as elements shrink |
| `displacement` | how far chosen faces may move, in total or along one `direction` |
| `frequency_hz` | lowest first natural frequency |
| `buckling_factor` | how many times a case's loads the part must take before it buckles. Use it for slender parts under compression; 3 is a common start, because real parts are never perfectly straight. Needs one of the limits above beside it |
| `temperature_c` | highest temperature (Steady Thermal, Thermal Stress) |

- Every limit holds in every load case. There is no material percentage to choose.
- The finished shape, without half-dense elements, is solved again on its own mesh, and the **Limits**
  table shows those values. If the first shape misses a limit or is heavier than needed, the optimiser
  corrects itself up to three times.
- If no shape that was tried meets every limit, you get the closest one, with the unmet limits marked **NO**.
- Expect roughly 5 to 20 times the time of a stiffest-shape run: minutes for ten thousand elements.
- Like every topology result, the shape is one good answer, not a proven best one.

#### Manufacturing: a shape that can be made
Choose under **Made by** how the part will be made (`manufacturing` in the tools). The optimiser then only
looks for shapes that can be made that way.

| Made by (`process`) | Rule | Settings |
|---|---|---|
| **3D print, layers** (`fdm`) | every layer rests on the one below | build `direction` (from the bed upwards), `max_overhang_deg` from the vertical, default 45 |
| **3D print, powder** (`sls`) | no enclosed cavities, so powder can get out | |
| **Milling** (`milling`) | a tool reaches all empty space | `directions` (the sides it comes from), `tool_diameter_mm` |
| **Extrusion** (`extrusion`) | one profile along an `axis` | |
| **Flat sheet** (`sheet`) | one flat cut sheet | `axis` across the sheet, `thickness_mm`, `at_mm` (default: where the loads are) |

**Members at least / at most** (`min_member_mm`, `max_member_mm`) limit how thin or thick walls and struts
are, with any process or none.

- These work together with load cases, limits and the design space. The finished shape is measured against
  each rule in the **Limits** table, along with whether every load still reaches a support. In a batch run a
  broken rule fails the case.
- The rules bind the material that is removed. Holes and hollows of the original part count as made
  afterwards, and keep regions may be as thick or thin as you drew them.
- A keep region, or a loaded or supported face, that hangs in the air of a print is reported with its area:
  print supports there, or turn the part.
- Cubic elements can only follow some overhang angles: 27, 35, 45, 55 and 63°. The next lower one is used.
- A smallest member needs elements of half its size (a third works better), and a sheet needs a whole number of elements through
  its thickness.
- If the rules need clearly more material than the percentage you asked for, the result says so.
- Bent sheet metal, draft angles, and tool length and holder are not covered.

#### Lattice inside: lighter with the same outside
For printed parts whose outside must stay as drawn (housings, grips, thick links). Tick **Lattice inside**, or pass
`lattice: {}` to `topology_optimize`. You get a solid skin with a gyroid inside, a wavy wall that mostly prints without
supports, denser where the load is high.

| Setting | Meaning | Default |
|---|---|---|
| **Cell size** (`cell_mm`) | one repeat of the lattice | 8 mm |
| **Skin** (`skin_mm`) | solid skin | 1.2 mm |
| **Thinnest wall** (`min_wall_mm`) | what your printer makes well; sets the lowest density | 0.8 mm |
| **Densest lattice** (`max_density`) | at most 0.8 | 0.6 |
| **Denser where the load is high** (`graded`) | off: the same everywhere | on |
| **Openings** (`openings`) | faces to drill one hole each into, and `diameter_mm` | none |

- **Stiffest** finds the stiffest part of a given weight. `volume_fraction` is then a share of the whole solid part
  (default: the middle of what is possible). **Lightest within limits** works as usual.
- The part must be thick: at least two cells between the skins, about 19 mm with the defaults. Thinner places are
  reported, since the numbers are unreliable there.
- A lattice saves weight but costs more stiffness and strength than its weight suggests: at 35 % density it has about
  14 % of the solid's stiffness, and the peak stress in its walls is about 8 times the average. Compare with the
  **Solid part** lines in the results. For one single load, a solid optimised shape is usually stiffer at the same weight.
- Stress limits are judged on the peak in the walls, an estimate good to about 15 %: ask for a safety factor with some
  margin. In tests against finely meshed walls, movement agreed within 7 %.
- **Mirror** mirrors the densities; the gyroid's own pattern is not mirrored.
- Behind loads, supports and keep regions the part stays solid for at least one element.
- Powder printing (`sls`) needs openings: trapped powder fails the check. Two openings let you blow it out. Openings
  are not part of the strength check, so keep them away from high stress.
- You get one closed STL and beside it a picture of a cut (`.section.png`). Files are large, about 80 MB for a part of
  100 × 60 × 40 mm; larger cells make smaller files.
- `buckling_factor` covers the part bending away as a whole. Its lattice walls themselves wrinkle only at a squeeze of
  about 6 %, long after ordinary printed plastics have failed; for rubbery materials you get a warning instead.
- Not judged: fatigue. Walls are judged with the strength between printed layers, the weakest one. Sharp outer edges may be
  rounded by up to about 0.5 mm. There is no STEP file, and `explore_outcomes` does not take a lattice.

#### CAD solid (STEP)
Tick **Also write a CAD solid (STEP)**, or pass `step: true` to `topology_optimize`. Next to the
blocky STL you get a `.step` file with one closed solid (or one per piece) in mm, which FreeCAD and
other CAD programs open as a normal part that you can cut, drill and measure.

- **Extruded, flat-sheet and one-direction milled shapes** get clean outlines of straight lines and
  arcs that stay within half an element of the result, so the file has some tens of faces.
- **Printed and free-form shapes** are smoothed and written with many small flat faces.
- **Original faces stay exact** where the shape still reaches them: flat faces of the design space
  and of keep regions, and holes that are left whole, which stay true cylinders. In a free-form shape
  a round face that is only partly left is made of small flat strips.

The file is read back, cut into elements of the same size and solved again with the same loads and
limits. Its answers are listed as `STEP: …`, and its limits count like the others: smoothing can thin
a member or raise a stress, and then the run says so. If no valid solid can be written there is no
file, a warning says why, and the limit "STEP file holds the shape" is not met.

Good to know: elements that touch only along an edge or at a corner are joined first, and reported.
Where the shape is too fine to be smoothed, the file follows the elements. Above 5000 faces CAD
programs get slow, so use larger elements or a larger smallest member. The file has no borders
between materials.

#### Heat
Bodies that make heat always stay. Only the surfaces of the original space are cooled: surfaces that
appear inside the shape count as uncooled, so the real part runs cooler than reported. Radiation,
temperature-dependent conductivity, compact chip packages and circuit-board heating are refused in a
topology run, and so are contacts and bolt pretension together with limits or temperatures.

The result is a stair-stepped shape: treat it as a guide for CAD, or import it and solve it again.

### Many outcomes (**OPTIMIZE ▸ Outcomes**)
Which material and which process? **Outcomes** runs a full topology optimisation for each mix you list and
compares the finished shapes. The rest of the form is the same as **Topology** and holds for every mix.

- **Mixes**: a material, how the part is made, and its own safety factor (often 3 for plastics, 2 for metals).
- **Strictness**: `1, 1.5` solves each mix twice, the second time with 1.5 times the safety factor and frequency
  and 1.5 times less stress and movement. Temperature limits are not scaled. With **Stiffest**, MCP and batch runs
  take a list of `volume_fraction` instead.
- **Best in**: mass, cost, time, movement (the largest movement anywhere) or temperature. An outcome gets a ★ when
  it meets every limit and no other such outcome is at least as good on all of these and better on one.

The **Studies** tab fills as outcomes finish. Click a heading to sort, and an outcome or its point on the chart to
open it: that puts its material on the model and shows its shape (one undo step). A mix that fails stays in the list
with the reason. Each outcome is a full optimisation of seconds to several minutes, and at most 40 run at once.

- The mix's material goes to the design bodies, and to keep bodies made of the same material. A steel insert stays steel.
- The STL, density and (if ticked) STEP files are in `<project>-outcomes/`. **Stop** keeps what is finished, and the
  next run into the same folder goes on from there. Anything that changes a shape solves it again; a price or rate never does.
- **PETG (printed)**, **ASA (printed)** and **PLA (printed)** are weaker between layers than along them. A mix with `process: fdm` is judged by
  its print `direction` (see [Printed parts](#printed-parts-strength-by-layer-direction)). For filled plastics such as PETG-CF,
  enter your supplier's values with `define_material`.

**Cost and time are rough. Use them to compare mixes, not as quotes.** Cost = material × price + (machine time + setup) × hourly
rate + fee, where `quantity` parts share the setup and the fee. Every default is a guess in rupees: put your own in
`rates`, and prices in `define_material` (`price_per_kg`).

| Process | Machine time | Material bought |
|---|---|---|
| `fdm` | volume / `deposit_mm3_s` + layers × `layer_extra_s` | volume × 1.1 |
| `sls` | lowest height / `height_mm_per_hour`, times the share of the bed its box takes | volume × 1.5 |
| `milling` | removed volume / `removal_cm3_min` + surface / `finish_cm2_min`; one setup per tool direction | box + 2 mm on each side |
| `extrusion` | `cut_s` per part; the fee is the die | volume × 1.05 |
| `sheet` | outline × thickness / `cut_mm2_min` | flat box + 5 mm on each side |

Printed parts are priced as solid, supports under keep regions are not counted, and sloping surfaces are measured along the
elements, which makes them up to 1.7 times too large.

### Mesh convergence (**OPTIMIZE ▸ Convergence**)
Solves the current model at three mesh sizes ($h$, $h / 1.4$, $h / 2$), computes 3-grid **Richardson extrapolation** for each chosen response (e.g. `min:deformation_z`, `max:von_mises`, `max:hoop_stress`), reports the observed convergence order, estimated fine-mesh discretisation error, GCI, and recommends the element size needed to meet your target error (%). Press **Apply** (or MCP `apply_design`) to adopt the recommended element size in one click (and undo with `Ctrl+Z` / `undo`).

MCP tools: `list_parameter_targets`, `run_parameter_study`, `optimize_design`, `surrogate_optimize`,
`fit_surrogate`, `predict_surrogate`, `mesh_convergence`, `topology_optimize`, `explore_outcomes`, `open_outcome`, `get_study`, `apply_design`; for boards,
`pcb_dc` (DC drop and current density in a net), `pcb_check` and `pcb_check_map` (all checks of a board in one list), `pcb_rails`, `pcb_power` and `pcb_power_map` (power check of the whole board), `pcb_signals` and `pcb_signals_map` (impedance and crosstalk of all its tracks), `pcb_eyes` and `pcb_eyes_map` (eye diagrams of its fast signals), `pcb_supply` and `pcb_supply_map` (supply noise at all its chips), `pcb_emissions` and `pcb_emissions_map` (what its signals and cables radiate).

---

### Real tests: correct the material

**OPTIMIZE ▸ REALITY ▸ Real tests** corrects a material by what you measured on printed bars and real parts, and later
solves with it show the range to expect.

1. **Save test kit…** writes three bars that lie as they must be printed (flat, on edge, upright), a guide for breaking
   them on two supports with a hanging scale, and a warm-up log for a motor.
2. **New…** makes a file for your tests. Enter each measurement: the breaking force, or how far a bar bends under a known
   force. For a real part, choose **Open model**: the open model is stored with the test, so set its loads as in the test.
3. **Correct the material** solves every test and makes a new material, `PETG (printed) (tested)`. The old one stays as it is.
   **Give it to the bodies** uses it.
4. **What to test next?** names the bar or part that would teach the most.

MCP and `simcraft run`: `make_test_kit`, `record_test`, `fit_to_tests`, `suggest_test`.

- **What is corrected**: stiffness, strength along the layers, between them, and in shear between them where the material
  has that number. A factor stays between 0.4 and 2.5, and one that no test depends on stays 1. Cooling is found from
  measured temperatures but only reported: multiply your convection coefficients by it.
- **When it is refused**: every test is predicted once by a fit that has not seen it. A correction counts only if it does
  better there than SimCraft without it, by more than chance would. It needs at least 3 tests of a kind (strength, stiffness
  or temperature).
- **Shape**: from 8 tests of a kind on at least 4 different shapes, SimCraft may also learn how the error depends on the
  wall thickness and on how much the load pulls the layers apart.
- **Slips**: a value far off all others (a wrong unit, a missing point) is named and left out. The file is not changed.
- **Expected range**: a static solve with the corrected material adds `Expected lowest safety factor, low end` and `high end`,
  and the same for the largest deformation if stiffness was tested: 9 of 10 real parts should lie between them. For a part
  unlike everything you tested there is a warning and no range.
- The breaking force of an open model is its total force times the lowest safety factor. A sharp inner corner or the
  edge of a fixed support has a stress that grows with a finer mesh, so do not use a part that breaks there.
- Bars that are bent hold more than bars that are pulled, by up to half for brittle prints. For parts that are pulled,
  test one of those too.

### Gears and bearings

**OPTIMIZE ▸ MACHINE PARTS ▸ Gears** calculates by formulas, without a mesh. The numbers follow every change. Torque and speed
are always those of the slow output.

- **Gear pair**: straight teeth, 20°. Ratio, distance of the shafts, size, mass, efficiency, stress at the root of the teeth
  and pressure on the flanks. Fewer than 17 teeth are undercut at the root: shift the small gear outwards.
- **Planetary**: sun drives, ring stands still, carrier is the output. The ring's teeth follow from sun and planet.
- **Bought gearbox** (harmonic, cycloidal, …): the numbers of its datasheet against your load, with the life it should reach.
- **Bearing**: life and static safety from the ratings in its catalogue. For a joint that swings, enter the angle.

**Save shapes** writes each gear as STL, to print it or to import it and solve it in 3D.

MCP and `simcraft run`: `design_gears`, `bearing_life`; both also take a repeated `cycle`. In a case file, put them under
`post`, add `"solve": false` if there is no model, and check their quantities by name.

- **Safety in bending** is the stress the material stands for good divided by the stress at the root; **contact safety** is
  the ratio of loads, so both can be compared. Limits for steel follow from its strength as for through-hardened gears;
  give `bending_limit_mpa` and `contact_limit_mpa` when you know better.
- **How exact**: root stress is within 8 % of a fine 2D solve for 12 to 100 teeth, and contact pressure within 1 % of
  textbook examples. For teeth of the ring only the bending formula of a straight rack is used, which is rougher.
- **Load factor** (1.5) stands for shocks, vibration and uneven contact, which are not calculated.
- **Plastic gears are approximate** until you test one: heat and wear are not calculated.

### Joint designer

**OPTIMIZE ▸ MACHINE PARTS ▸ Joint** finds the motor, the gears and the size for the work of a robot joint.

1. Enter the **work at the output** as stages that repeat for ever, the voltage, the space, and which gears are allowed.
2. Choose whether SimCraft **designs** the motor, or enter the datasheet of a **bought** brushless or stepper motor.
3. **Find joints** compares thousands of combinations and offers the best trade-offs of mass, winding temperature and
   efficiency. It takes a few minutes, because every designed motor is solved again finely with the whole cycle, and
   corrected until it keeps the torque, voltage and temperature. One that cannot is not offered.
4. **Make its housing** builds a solid with rooms for motor, gears and bearing, held at its back, loaded by the output torque
   and heated by the motor, and starts the shape optimiser on it. **Open its motor** shows the magnetic section.

MCP and `simcraft run`: `design_joint` and `joint_housing` (`examples/joint.yaml`). Several bought motors can be compared at once.

- **Cooling** is estimated from the housing's surface in still air (12 W/m²K). It decides how much a motor can do for long:
  give `housing_resistance` once you have measured it.
- **Speeding up** the joint's own mass is not added: put that torque into the stages.
- **Mass** is that of motor, gears and a plain 2.5 mm housing, without shafts, bearings and screws.
- **Steppers**: the torque at speed follows from holding torque, resistance, inductance and voltage. At most 70 % of it is used,
  because a stepper that loses steps does not notice. Resonance is not calculated.
- **Bearing rating needed** is the dynamic rating C to look for in a catalogue, for the load and life you gave.

## 11. CPU and GPU compute

**SOLVE ▸ Settings ▸ Compute**:

| Mode | Behaviour |
|---|---|
| **Auto** (default) | Small models use the CPU direct solver (fast and exact). Static structural, thermal-stress and steady-thermal models from 60 000 elements use **multigrid CG** on the CPU (below). Other large iterative solves (modal, transient, …, ≥ 50 000 unknowns) run on the GPU. |
| **CPU** | Never use the GPU. |
| **GPU** | Every linear solve on the GPU (Jacobi-preconditioned CG). |

**Multigrid** (static structural, thermal stress, steady thermal, ≥ 60 000 elements, Compute Auto or
CPU): the structural stiffness is never assembled — it is applied element by element — and a
geometric multigrid on the voxel lattice (2h, 4h, … with Galerkin coarse operators) preconditions CG,
so a solve needs 10–25 iterations instead of thousands. Steady thermal uses an aggregation multigrid.
That is what lets these analyses go to 2 million elements:

| Model | Multigrid (CPU) | Jacobi-PCG CPU | Jacobi-PCG GPU |
|---|---|---|---|
| Structural plate, 1.07 M unknowns | 3.0 s (≈ 20 iterations) | 59.8 s (2425) | 10.4 s |
| Thermal plate, 275 k unknowns | 0.54 s | 1.9 s | 0.36 s |
| Structural plate, 1.78 M elements / 5.6 M unknowns | ≈ 26 s (19 iterations) | — (too large to assemble) | — |

The Jacobi-PCG GPU numbers below remain what **Compute ▸ GPU** does.

The GPU solver runs double-precision conjugate gradients as Vulkan compute shaders and gives the same
answers as the CPU. Measured on an RTX 3070 Ti Laptop vs Ryzen 9 6900HS:

| Model | Linear solve CPU | GPU | Speed-up |
|---|---|---|---|
| Structural plate, 1.06 M unknowns | 56.2 s | 9.4 s | 6.0× |
| Thermal plate, 275 k unknowns | 2.2 s | 0.3 s | 7.4× |

Notes:

- The GPU is only touched while a solve uses it — never when the app starts — and released afterwards.
- The app window itself always draws on the integrated GPU (it is light work); on hybrid laptops this
  avoids waking the discrete GPU, which can disturb Wi-Fi/Bluetooth combo cards.
- If the GPU is missing, busy or out of memory (for example a local AI model is loaded in its
  memory), SimCraft solves on the CPU and says so in the results' warnings.
- Meshing, assembly and stress recovery always run on the CPU (all cores).
- Full-wave EM (FDTD) uses the GPU in single precision for grids ≥ 150 000 cells in Auto mode;
  GPU and CPU give the same answer (validated), the GPU ≈ 6× faster.

---

## 12. The Simulation Planner (local AI)

Open **✨ Planner**, describe what you want to simulate — *"simulate EMI on my PCB"*, *"how hot does
food get in a microwave"*, *"will this bracket bend under 2 kN"* — and press **Draft to-do list**.

A language model running **on your own computer** (through [Ollama](https://ollama.com)) returns a
checklist:

- each step is **ready** (SimCraft can do it now), **workaround** (an honest approximation inside
  SimCraft) or **missing in SimCraft**;
- the analysis to start with (with a **Set up this analysis** button);
- the inputs you need to collect (dimensions, CAD, material data, operating conditions);
- the capabilities SimCraft would need to do the job properly.

Tick steps off as you go; the list is saved with the project and visible to AI agents (`get_plan`).

**Setup**

```bash
# install Ollama from https://ollama.com, then download a model, e.g.
ollama pull qwen2.5:7b        # good structured answers, ~4.7 GB
```

SimCraft picks the best installed model automatically; choose another in the Planner's Model list.
The planner is grounded in SimCraft's real capabilities, and a built-in check flags physics SimCraft
cannot do (radiated EMI, eddy currents, phase change, compressible flow, …) even if the model
misses it. Small local models still make mistakes — treat the list as a draft. The model runs on
your GPU if it has one, so it competes with GPU solves for graphics memory while it stays loaded.

---

## 13. Driving SimCraft from AI agents (MCP)

**Connect AI** in the header shows ready-to-copy setup:

```bash
claude mcp add --scope user simcraft -- /path/to/simcraft/target/release/simcraft mcp
```

or for Antigravity / Cursor / other MCP clients:

```json
{ "mcpServers": { "simcraft": { "command": "/path/to/simcraft/target/release/simcraft", "args": ["mcp"] } } }
```

When the SimCraft window is open, the agent drives it live (you watch it build and solve); otherwise
it runs headless, and `launch_gui` opens the window with the current model. Agents can see results
with `render_image` (contour PNG) and `screenshot_gui` (the whole window), read your face selection
with `get_selection`, and use the planner (`plan_simulation`, `get_plan`, `set_plan_step`).

**Security** — the window and `simcraft serve` only accept connections that present the token in
`~/.config/simcraft/token` (created automatically with mode `0600`, readable only by you), so other
programs on the machine cannot drive SimCraft. To confine an AI agent or headless script to a
single project directory, pass `--workspace DIR` (or set `SIMCRAFT_WORKSPACE=DIR`); in the desktop
app, opening a `.simcraft` project that references `.step`, `.stp`, `.stl` or `.kicad_pcb` files outside its folder
prompts for confirmation first.

Agents can read this guide with `get_help` (contents, a section by number or name, or a search),
so they can look up how an analysis or load works before setting it up.

### Python scripting (`pysimcraft`)

```bash
pip install ./python
```

```python
import pysimcraft
with pysimcraft.connect() as sim:      # the open window, or a headless `simcraft serve` it starts
    sim.new_model()
    sim.add_box(name="Beam", size=[100, 10, 8])
    sim.add_fixed_support(faces=["Beam.xmin"])
    sim.add_force(faces=["Beam.xmax"], vector=[0, 0, -100])
    print(sim.solve()["fields"]["von_mises"]["max"])
    sim.make_report(path="beam.html")
```

Every tool is a method (`help(sim.add_force)` lists its arguments); errors raise `SimCraftError`. See
`python/examples/`. `simcraft schema` prints all tool definitions.

### Batch runs (`simcraft run`)

`simcraft run case.json --out results` solves one case file without a window or a server and writes
`results/result.json`. Use it in scripts and in checks that must be repeatable.

```json
{
  "id": "bracket_pull",
  "title": "Bracket: 50 N pull",
  "steps": [
    {"op": "import_step", "path": "cad/bracket.step", "name": "Bracket", "material": "Aluminum 6061-T6"},
    {"op": "set_mesh", "element_size_mm": 1.5},
    {"op": "add_fixed_support", "faces": [{"body": "Bracket", "normal": [0, 0, -1]}]},
    {"op": "add_force", "faces": [{"body": "Bracket", "facing": [80, 0, 30]}], "vector": [0, 0, -50]}
  ],
  "checks": [
    {"name": "safety factor", "field": "safety_factor", "stat": "min", "op": ">=", "value": 2},
    {"name": "tip deflection", "field": "total_deformation", "stat": "max", "op": "<=", "value": 0.5}
  ],
  "render": ["von_mises"]
}
```

The same case can be written in YAML (`.yaml`, `.yml`).

- **steps** are SimCraft tools in order (`op` = the tool's name, `simcraft schema` lists them with
  their arguments). The model is solved after the last step unless `"solve": false`. **post** holds
  steps to run after the solve, e.g. `fatigue_life`, `mesh_convergence`, `topology_optimize`.
- **Face selectors** can replace face names in `faces`, `to_faces`, `keep_faces` and inside `limits`, so a case survives a CAD rebuild
  that renumbers faces: `body`, `normal` and `centroid` (`null` = any; `tol` in mm, default 0.5),
  `min_area` (mm²), `facing` / `away_from` (a point the outward normal points to / away from) and
  `exclude` (a list of selectors). A selector that matches nothing stops the run.
- **checks** compare a result with a number: `field` + `stat` (`min` / `max`, optionally only in one
  `material`), a `quantity` by name, or `convergence` (error % of a `mesh_convergence` response).
  `excitation_hz` checks that natural frequencies stay 20 % away from the given frequencies. A check
  that cannot be evaluated fails.
- **Exit code**: 0 = every check passes, 1 = a check fails, 2 = the run could not complete (bad case,
  missing file, no convergence). `result.json` is then marked `"status": "error"`; a result of an earlier
  run is never left behind.
- **Files**: paths a case reads are relative to `--root` (default: the current directory), files it
  writes go to `--out`.
- **Is a result out of date?** `inputs` lists the SHA-256 of the case and every file it read, and
  `simcraft` the version and git commit of the solver. `run` holds what changes from run to run (time,
  duration, peak memory).
- **seed** (default 0) picks the sampled designs of parameter studies and optimisations.
- **CPU only** unless you add `--gpu`.
- **Memory**: `simcraft run case.json --estimate` builds the mesh and prints an upper estimate of the
  RAM and GPU memory without solving; with `--gpu`, `gpu_need` is a size like `"2G"`.

**Generating a part.** [`examples/gen_design.yaml`](../examples/gen_design.yaml) is a case that finds a
bracket between a mounting pad and a pivot while leaving another part 2 mm of room. It uses the roles of
§10 and checks that the result is one piece, respects every region and is light enough:

```yaml
steps:
  - {op: add_box, name: Space, size: [80, 40, 60], material: Aluminum 6061-T6, role: design}
  - {op: add_box, name: Pad, size: [4, 40, 60], role: keep}
  - {op: add_box, name: Thermoblock, min: [30, -10, -10], size: [60, 60, 34], role: keep_out, clearance_mm: 2}
  # … supports, loads and mesh
post:
  - {op: topology_optimize, volume_fraction: 0.2, mirror: [{axis: y, at: 20}]}
checks:
  - {name: one piece, quantity: Connected pieces, op: "<=", value: 1}
  - {name: regions respected, quantity: Regions not respected, op: "<=", value: 0}
```

[`examples/gen_limits.yaml`](../examples/gen_limits.yaml) asks for the lightest bracket that survives two
load cases instead. Each limit becomes a check, so a limit that is not met fails the run with exit code 1.
It takes a few minutes.

```yaml
steps:
  - {op: add_force, faces: [Pivot.side], vector: [0, 0, -1500], case: pull}
  - {op: add_force, faces: [Pivot.side], vector: [0, 400, 0], case: knock}
post:
  - op: topology_optimize
    limits: {safety_factor: 3, stress_away_from: [Space.xmin], displacement: [{faces: [Pivot.side], max_mm: 0.2}], frequency_hz: 800}
```

[`examples/gen_printed.yaml`](../examples/gen_printed.yaml) asks for a bracket that prints without supports
under the optimised material, with no wall thinner than 6 mm.

[`examples/gen_lattice.yaml`](../examples/gen_lattice.yaml) makes a thick robot link lighter with a lattice inside.
[`examples/gen_outcomes.yaml`](../examples/gen_outcomes.yaml) compares a printed, a sintered and a milled bracket
(§10, *Many outcomes*) in about two minutes. The case fails if no mix meets its limits. `Valid outcomes`, `Best trade-offs`, `Lowest mass`,
`Lowest cost` and `Shortest time` can be used in checks, and the files are in `<id>-outcomes/`:

```yaml
post:
  - op: explore_outcomes
    mixes:
      - {name: petg, material: PETG (printed), manufacturing: {process: fdm}, limits: {safety_factor: 3}}
      - {name: aluminium, material: Aluminum 6061-T6, manufacturing: {process: milling, directions: [+y, -y]}, limits: {safety_factor: 2}}
    limits: {stress_away_from: [Space.xmin]}
```

[`examples/tuned_bracket.yaml`](../examples/tuned_bracket.yaml) finds the lightest version of a FreeCAD
bracket that is stiff and strong enough (§10, *Tuning a FreeCAD part's own dimensions*). `study` in
`result.json` lists every design and `design` the chosen one; its files are in `<id>-design/`. Because it
runs a build script, it needs `--allow-scripts`:

```yaml
steps:
  - {op: import_step, path: tuned_bracket/bracket.step, name: Bracket}
  # … mesh, supports, loads
  - {op: link_cad, path: tuned_bracket/build.py, params: tuned_bracket/params.json}
  - op: surrogate_optimize
    parameters: [{target: cad.thickness, min: 3, max: 8, round_to: 0.5}]
    objective: {response: mass}
    constraints: [{response: "max:total_deformation", op: "<=", value: 0.1}]
  - {op: apply_design}          # then solved and checked as the last step
```

[`examples/joint_motor.yaml`](../examples/joint_motor.yaml) finds the lightest motor that gives 1.5 N·m within limits on
heat and cogging, then solves the winner again on the fine mesh and checks that (§7, *Motors*).

The case format is the one robot-studio's `run_fea.py` uses. That script looks up its own `value_from`,
`excitation_from` and physics tags; a case given to `simcraft run` directly must hold the numbers.

Example prompts:

- *"In SimCraft, model a 150 × 30 × 8 mm aluminium bracket with two 6 mm holes, fix the left end, load
  the right end with 800 N down, solve and tell me if it is safe."*
- *"Find the first three natural frequencies of this STL part (/home/me/part.stl) in steel, fixed on
  its bottom face."*
- *"Make a parallel-plate capacitor with FR-4 between 40 mm copper plates 4 mm apart and report the
  capacitance."*

---

## 14. Units cheat sheet

| Quantity | Unit |
|---|---|
| Length, displacement | mm |
| Force | N |
| Stress, pressure (structural) | MPa |
| Temperature | °C |
| Heat flux | W/m² |
| Film coefficient | W/(m²·K) |
| Heat generation, Joule heat | W/m³ |
| Voltage / current | V / A |
| Current density | A/mm² |
| Magnetic flux density | T |
| Fluid velocity / pressure | m/s / Pa |
| Material properties | SI (GPa for E, MPa for strengths, kg/m³, W/m·K, S/m) |

---

## 15. Accuracy and validation

`cargo test --release` checks every solver against textbook answers (cantilever deflection, stress
and frequency, Euler buckling, dynamic amplification, harmonic resonance amplification, response
spectrum vs. static 1 g, random-vibration RMS (Miles), Basquin/Goodman fatigue life, Steinberg damage,
WR-340 guide wavelength, closed-cavity power balance, microwave-heating energy balance, plastic yielding, conduction, transient heating,
thermal expansion, parallel-plate capacitance, resistance and Joule heating, ring-coil field,
laminar channel flow, large deflection (Bisshopp–Drucker cantilever, post-buckled elastica column,
Mooney–Rivlin uniaxial/biaxial rubber, inflated neo-Hookean tube with follower pressure), eddy
currents (round bar vs the Bessel solution, rectangular slab vs the exact Fourier series, coil
inductance vs magnetostatics and Wheeler's formula, induction-heating energy balance), shell
elements (simply supported and clamped plates vs Kirchhoff theory, plate frequency, Scordelis–Lo
roof, pinched cylinder, a STEP sheet vs the same plates, a sheet bonded into a solid),
plate-with-hole stress concentration, Lamé thick cylinder, pipe-wall conduction and rod bending frequency (boundary-fitted), lid-driven cavity (Ghia), natural convection (de Vahl Davis), LVEL turbulent
channel friction (Dean), conjugate-heat energy balance, contact reactions, cylindrical stress paths and Richardson mesh-convergence extrapolation) and the GPU solver against the CPU. See the README for the
numbers, and **[How accurate is SimCraft?](ACCURACY.md)** for every benchmark with its reference, difference and source,
and for the comparisons that came out badly.

### Benchmark suite (`simcraft bench`)

`simcraft bench` runs 60 reference cases — NAFEMS LE1 and T4, closed-form structural (including
large-deflection elastica and rubber, and shells: Kirchhoff plate, Scordelis–Lo roof, pinched cylinder), thermal and eddy-current /
electromagnetic problems, Ghia / de Vahl Davis / Dean flows, waveguide and dipole fields, a measured motor, KiCad copper,
cylindrical paths and convergence checks — each at several element sizes, and writes `bench-out/bench.json` and a self-contained
`bench-out/bench.html` (and `bench.md`, the accuracy page): per case the reference and its source, value, error, unknowns and time per
mesh, the observed convergence order, and a log-log plot of error against unknowns with the pass
tolerance. `--quick` runs the 41 cheap cases at one size (about a minute or two; CI runs it on every change and
fails if a case leaves its tolerance), `--filter thermal` selects by id or group.

**Comparing with another solver** (Ansys, COMSOL, Abaqus …): `simcraft bench --template > ansys.json`
lists every metric; fill in that solver's `value` (same unit) and optionally `dofs` and `seconds`,
then `simcraft bench --compare ansys.json` adds it to each case and plot (blue diamonds). Build the
same geometry, material, loads and output point as the case description, converge that solver's
mesh too, and check its licence terms before publishing comparisons.

---

## 16. Troubleshooting

| Message / symptom | Cause and fix |
|---|---|
| "under-constrained" / "matrix is singular" | The part can move freely: add supports (all 3 directions overall, and enough to stop rotation). |
| "face selector … matched nothing" | The face name doesn't exist in the current mesh; hover faces or use `list_faces`. Enclosure faces only exist in analyses that use the enclosure. |
| "needs an enclosure" | Add **GEOMETRY ▸ Enclosure** (electrostatic, magnetostatic, eddy currents, induction heating, CFD). |
| "thermal model needs at least one Temperature or Convection" | Give the heat a way out. |
| CFD "did not reach a steady state" / "SIMPLE did not settle" | The flow is unsteady: the projection method's time average is shown. Lower the velocity, enlarge the domain, or raise max iterations for a longer average. |
| Nonlinear step "did not converge" | The structure is collapsing at that load; reduce the load or add support. |
| Results look blocky | Use a smaller element size. |
| Solve is slow | Use a coarser mesh first; keep Compute on Auto so large structural/thermal models use multigrid; ■ Stop cancels a running job. |
| "internal error during solve: …" | A solver hit an unexpected condition; the model is unchanged and you can keep working. Please report it with the project file. |
| "the solution is not finite" | A part has no stiffness/conductivity, extreme property values, or a load on a part not connected to a support. |
| GPU warning in results | GPU unavailable or out of memory; the CPU was used instead. |
| Planner "cannot reach the local model server" | Install/start Ollama, or set `SIMCRAFT_LLM_URL`. |
| Planner "no local models" | `ollama pull qwen2.5:7b`. |
| MCP shows "bridge offline" | Another SimCraft window already uses the port; close it or set `SIMCRAFT_PORT`. |
| Dock shows an old icon | Re-run `scripts/install-desktop.sh`, or log out and back in. |

---

## 17. Limitations

- Voxel meshes stair-step curved surfaces in buckling, plasticity, EM, CFD and topology optimisation;
  structural, thermal, modal and vibration analyses fit them (see §6).
- Topology limits are judged on that stair-stepped mesh: re-solve the smoothed part before relying on a
  stress. Limits do not cover fatigue or plasticity, buckling is judged for straight, elastic parts, and surfaces that appear inside a heat
  sink count as uncooled.
- Magnetostatics and eddy currents use nodal elements (the A,v–A formulation): very high
  permeability contrasts and re-entrant iron corners are approximate. Eddy currents are linear and
  single-frequency (no B–H saturation, hysteresis loss or harmonics), coils are stranded windings
  with a prescribed current (no voltage-driven coils or circuits), and induction heating uses the
  properties at the start temperature (no σ(T), Curie point or re-solving the field as the part
  heats). Large eddy-current models solve more slowly than magnetostatics (a 4-unknown complex
  system: ~400 k unknowns in ~10 s, 280 k in a finely refined slice ~45 s).
- Motors: permanent magnets and sine current only (no brushed, induction or magnet-free reluctance motors). Flat motors are
  solved as rings, without the field lost at the inner and outer edges and without temperatures from losses (§7, Motors).
- CFD is incompressible; turbulence models are LVEL (algebraic) and k-ω SST with wall functions (no
  LES); separated flows need fine meshes with SST (a backward-facing step at 10 cells per step height
  reattaches too early); in
  conjugate heat transfer, radiation goes to the surroundings only (no surface-to-surface across the
  fluid). Thermal analyses without flow support both.
- KiCad boards: copper is homogenised per cell for heat conduction; `pcb_power` solves the rails and
  their ground, `pcb_dc` one net, for direct current only (no AC / skin effect); `pcb_signals` knows straight
  cross-sections only (no vias, connectors, losses or drivers); `pcb_eyes` has vias, losses and drivers, but no cables, chip packages or equalisers; `pcb_supply` takes the ground as whole and leaves out
  the chips' packages; `pcb_emissions` is an estimate from 30 MHz to 1 GHz without supply noise, housing or slits in the ground. Warpage from copper/FR-4 expansion mismatch and component 3D
  models are not imported (components are boxes).
- Full-wave EM solves one frequency per run with free-space far fields; use Broadband EM for a whole
  band, S-parameters and a ground plane. Neither has sub-cell thin wires; only Broadband EM draws the copper of an
  imported KiCad board; μr = 1.
- Radiation is grey and diffuse (no wavelength-dependent or specular surfaces, no participating
  media); temperature tables cover conductivity and specific heat (not density, expansion or E).
- Large deflection: no arc-length method yet (load control stops at a limit point or snap-through),
  no viscoelastic / Mullins damage in rubbers, and no frictional contact with large sliding.
- Shell elements (sheet bodies) are linear and work in Static Structural and Modal analyses only
  (no shell buckling, thermal stress, large deflection, plasticity or contact yet); thickness is
  uniform per body (no composite layups); sheets bond to solids only where their nodes lie on or in
  the solid. MITC4 converges more slowly for curved shells under point loads (pinched cylinder:
  use ≥ 30 elements along the quarter circle).
- Not included: phase change, strain-life (ε-N) and weld fatigue, acoustics, moving parts.
- Vibration analyses use mode superposition with proportional (modal) damping and the lumped mass
  matrix; very high modes are approximate.
  The Planner flags these when your goal needs them.
