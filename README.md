# SimCraft

[![CI](https://github.com/sushil-sundaram/simcraft/actions/workflows/ci.yml/badge.svg)](https://github.com/sushil-sundaram/simcraft/actions/workflows/ci.yml)

A finite-element simulation app written in Rust, with a simple Fusion-style UI and an MCP
server so AI agents (Claude Code, Antigravity, Cursor, …) can build models, run
simulations and look at the results.

```bash
cargo build --release
./target/release/simcraft            # desktop app
./target/release/simcraft mcp        # MCP server (stdio)
```

📖 **[User Guide](docs/USER_GUIDE.md)** · 🎯 **[How accurate is it?](docs/ACCURACY.md)** · 🗺 **[Roadmap](docs/ROADMAP.md)** — installation, every analysis, loads, results, GPU compute,
the local-AI Planner and MCP setup.

## Highlights
- 23 analyses plus fatigue across structural, thermal, electromagnetic and fluid physics, validated against theory.
- **GPU acceleration**: large iterative solves run as double-precision Vulkan compute on the GPU
  (6–7× faster linear solves on an RTX 3070 Ti), with automatic CPU fallback.
- **Optimization studies**: parameter sweeps, constrained design optimization (minimise mass subject to
  stress/safety limits) and SIMP topology optimization: stiffest shape or best heat path, or the
  lightest shape within stress, movement, frequency and temperature limits, for several load cases,
  with keep and keep-out regions, clearances, symmetry, manufacturing limits (3D printing, milling,
  extrusion, flat sheet, member sizes), exported as STL and as a STEP solid for CAD.
- **Many outcomes**: tries every mix of material and process (PETG printed, nylon SLS, aluminium milled, …) and
  marks the best trade-offs of mass, movement, rough cost and machine time (`examples/gen_outcomes.yaml`).
  For printed parts that keep their outside: a solid skin with a graded lattice inside (`examples/gen_lattice.yaml`).
- Tune a **FreeCAD part's own dimensions**: FreeCAD rebuilds it for every design, and loads stay on their faces.
- **✨ Simulation Planner**: describe a goal ("simulate EMI on my PCB") and a local model (Ollama)
  drafts a SimCraft to-do list, flagging steps SimCraft can do, workarounds and missing physics.
- **MCP server**: Claude Code, Antigravity and other agents can build, solve and inspect models live
  (token-protected local bridge).
- **Python**: `pysimcraft` (stdlib only) and `simcraft serve` for headless batch scripting.
- **Batch runs**: `simcraft run case.json --out DIR` solves a case file (JSON or YAML) without a window,
  checks limits, and records the solver commit and the SHA-256 of every input; exit code 0 / 1 / 2.
- **HTML reports** with rendered views, pass/fail checks, study tables and charts.

## PCB power and heat (KiCad)
`import_kicad` / **GEOMETRY ▸ KiCad PCB** reads a `.kicad_pcb` (KiCad 5–10): outline and cut-outs, stack-up,
tracks, pads, filled zones and vias become a board body with homogenised **orthotropic** copper
conductivity per cell; footprints become component boxes named by reference with optional power in W.
Solve it with thermal analyses (convection) or conjugate heat transfer (real airflow).
`pcb_check` / **SOLVE ▸ PCB ▸ Check all** runs all five checks below with one button and puts what they find in one list,
worst first; each problem opens in the check it comes from. Nothing has to be entered first, and what rests on a guess is
marked and comes last.
`pcb_power` / **SOLVE ▸ PCB ▸ Power** checks the whole board: SimCraft fills in what feeds each rail and what each part
probably draws (marked as worked out, from a datasheet, or a guess; type over what you know), and you
see voltage lost, current and heat on the copper, with the ground return and the weak spots (thin tracks, lone vias,
parts that lose too much) marked. Direct current only.
`pcb_signals` / **SOLVE ▸ PCB ▸ Signals** gives the impedance of every track and pair and the crosstalk between
neighbours, from cross-sections of the board's own copper and stack-up, without placing ports. What each net is and
which impedance it wants comes from its net class or its name (type over what you know); weak spots come with the
width or distance that would mend them.
`pcb_eyes` / **SOLVE ▸ PCB ▸ Eyes** draws the eye diagram of every fast signal (USB, HDMI, PCI Express, MIPI, memory): it is
followed from the chip through tracks, vias, parts and branches to the far end, with losses, crosstalk and jitter, and
compared with what the receiver needs. Speeds, drivers and receivers are estimated and can be typed over; for each eye
the answer says what closes it most.
`pcb_supply` / **SOLVE ▸ PCB ▸ Supply noise** tells how steady the capacitors keep the voltage at every chip when its
current jumps: the impedance over frequency at its pins, from the capacitors as they really are (less capacitance under
voltage, resistance, inductance), the way to them through the board's copper, and what feeds the supply. All of that is
estimated from the board and can be typed over; weak spots come with the capacitor that would mend them.
`pcb_emissions` / **SOLVE ▸ PCB ▸ EMI** estimates the radio noise of the board against the legal limits (FCC, CISPR 32), signal by
signal: how much each one radiates by itself, by driving the board against a cable or the space between its planes, or because it leaves on a cable. How
often signals switch, their edges and which cables hang on the board is filled in from parts, names and connectors and
can be typed over; weak spots come with what would help. An estimate for finding trouble early, not a test.
`pcb_dc` solves the DC current in one net between two pads: resistance, IR drop, Joule power, peak
current density and the IPC-2221 temperature rise of each track, with vias between layers.

## Analyses

| Group | Analysis | Results |
|---|---|---|
| Structural | **Static Structural** (bonded/no-separation/frictionless/frictional contact, bolt pretension, springs, remote loads/points, symmetry) | deformation, contact pressure, von Mises, principal stresses, safety factor, bolt forces, reactions |
| | **Modal** | natural frequencies + mode shapes |
| | **Linear Buckling** | critical load multipliers + buckled shapes |
| | **Transient Structural** | time history, peak displacement, animated response |
| | **Nonlinear Structural** (von Mises plasticity, bilinear hardening) | plastic strain, load–displacement curve |
| | **Harmonic Response** (mode superposition) | frequency response, amplitude and stress at the peak |
| | **Response Spectrum** (SRSS / CQC) | peak deformation and stress, effective mass |
| | **Random Vibration** (acceleration PSD) | 1σ / 3σ deformation and stress, Grms, zero-crossing rate |
| | **Fatigue** (post-processing: Basquin S-N, Goodman/Gerber/Soderberg, Steinberg) | life, damage, fatigue safety factor |
| Thermal | **Steady-State Thermal**, **Transient Thermal** | temperature, heat flux, heat flow |
| | **Thermal-Stress** | thermal expansion stresses |
| Electromagnetic | **Electrostatic** | potential, E-field, electrode charge, capacitance |
| | **DC Current Flow** | potential, current density, Joule heat, resistance |
| | **Thermal-Electric** (Joule heating) | all of the above + temperature |
| | **Magnetostatic** (coils, permanent magnets, iron) | B and H fields, stored energy |
| | **Motor (2D section)** — surface-magnet motors, inner or outer rotor, saturating steel | torque, ripple, cogging, back-EMF, inductance, copper and iron loss, efficiency |
| | **Full-Wave EM (FDTD, GPU)** — metal cavity or open boundary, RF ports | E field, absorbed power density, SAR, power per body; open boundary: far-field pattern, directivity/gain, radiated power, EMI field at 3 m / 10 m vs FCC / CISPR 32 class B |
| | **Microwave Heating** (full-wave EM → transient heat) | temperature history, hot/cold spots, absorbed power |
| Fluids | **Fluid Flow (CFD)** — steady incompressible, laminar or LVEL turbulence, moving walls | velocity (+ components), pressure, drag/lift, flow rates, Reynolds number |
| | **Conjugate Heat Transfer** — flow + temperature in fluid and parts, forced or natural convection | part temperatures, heat carried by the flow, energy balance |

Field and flow analyses use an **enclosure** (GEOMETRY ▸ Enclosure / `add_enclosure`): an air, water or
oil box around the parts. Results inside it are shown on a **cut plane** (RESULTS ▸ Cut plane).

Loads and supports: fixed support, displacement (rollers), compression-only support, symmetry, force,
pressure, gravity, temperature, heat flux, convection, heat generation, voltage, current, coil current
density, permanent magnet, velocity inlet, pressure outlet.

### Numerics
- **Elements**: 8-node hexahedra with incompatible modes (no shear locking); nodal recovery of stresses.
- **Linear solvers**: direct sparse Cholesky (RCM + skyline) when the estimated work is small; for
  large static structural / thermal models, CG preconditioned by geometric multigrid — matrix-free
  fine level (coloured element-by-element products), Galerkin coarse levels on the voxel lattice,
  Chebyshev smoothing — up to 2 M elements (5.6 M unknowns in ~26 s); otherwise Jacobi-preconditioned
  CG on the GPU (Vulkan compute, f64, ELLPACK) or CPU. SOLVE ▸ Compute: Auto / CPU / GPU.
- **Modal / buckling**: shifted subspace iteration with Rayleigh–Ritz.
- **Transient**: implicit Euler (thermal), Newmark average acceleration + Rayleigh damping (structural).
- **Plasticity**: J2 radial return, Newton–Raphson with the consistent tangent, load stepping.
- **Contact**: active-set iteration on compression-only supports.
- **Magnetostatics**: nodal vector potential, Coulomb-gauged curl-curl + div-div form.
- **CFD**: collocated finite volumes; implicit SIMPLE (hybrid advection, Rhie–Chow face velocities,
  pressure correction by PCG preconditioned with a refreshed factor / aggregation multigrid), with
  Chorin projection (time-averaging) as the fallback for unsteady flows; LVEL turbulence, Boussinesq
  buoyancy, conjugate heat transfer.
- **Mesher**: voxel hex mesh of a CSG model (add/subtract boxes, cylinders, spheres, closed STL files).
- **Shell elements for sheet bodies (P2.11)**: plates, cylindrical sheets and open STEP surfaces meshed with MITC4 shells (6 dofs per node, assumed transverse shear), clamped / simply supported / symmetry edges, point loads at corners, folds between sheets, and sheets bonded to the solids they touch or overlap; static structural and modal (Scordelis–Lo roof 0.6 %, pinched cylinder 0.03 %, Kirchhoff plates 0.2–0.4 %).
- **Local refinement (P2.5)**: 2:1-balanced octree meshes refined per face / body, automatically at small features, or adaptively from a Zienkiewicz–Zhu error estimate; hanging nodes are condensed inside the linear solver so every FE analysis supports them (plate with a hole: same Kt with 7× fewer elements).
- **Electronics-cooling components (P2.7)**: fans with datasheet curves (intake or internal, operating point solved), vent grilles from open area, porous filters (Darcy–Forchheimer), JEDEC two-resistor package models with junction temperature, and a KiCad net's copper loss as a heat source.
- **Transient CFD and k-ω SST (P2.8)**: implicit (BDF2) time stepping for flow and conjugate heat transfer with instantaneous frames, time-averaged fields, force history and shedding frequency (cylinder at Re 100: St 0.163); the k-ω SST turbulence model with wall functions next to LVEL.
- **Large deflection and rubber (P2.9)**: geometrically nonlinear static structural with neo-Hookean, Mooney–Rivlin and Yeoh materials (fit to test data), follower pressure for pneumatic soft actuators, load-level frames at true scale (Bisshopp–Drucker cantilever within 0.5 %, post-buckled column 0.7 %).
- **Eddy currents and induction heating (P2.10)**: AC coils with skin effect, eddy-current losses, coil inductance and AC resistance (nodal A,v–A formulation, complex FGMRES with a geometric-multigrid preconditioner), flux-normal symmetry planes, and transient induction heating of the conductors (round bar vs Bessel solution 0.8–1.9 %, slab vs exact series 2.5 %, inductance vs magnetostatics 0.7 %).
- **Broadband EM (P2.6)**: one pulsed FDTD run gives S-parameters, input impedance, VSWR and resonances at lumped ports, plus the radiated-emissions spectrum at 3 m / 10 m against FCC / CISPR limits, in free space or over a ground plane with an antenna-height scan (dipole: Rin 70.6 Ω at resonance, radiated = delivered within 1.6 %).
- **Motors (P3.8)**: 2D section of round three-phase motors with surface magnets, described by numbers; every one can be varied in a study (`examples/joint_motor.yaml` finds a light joint motor in about a minute)
- **More motors (P4.9)**: magnets buried in the rotor, flat or in a V, with the current angle of most torque (2004 Prius motor: torque within 8.2 % once the magnets fit its measured voltage), and flat (axial-flux) motors with one or two rotors or stators (a built motor: voltage 8 % high, because edge effects are left out)
- **Drop tests (P4.10)**: a part falls on a hard floor, on a face or a corner: peak stress, permanent bending, force on the floor, further corners (rods shot at a wall in published tests: final length within 3.7 %). Cracks are not followed
- **Printed parts (P3.9)**: safety factors that know the layers: full strength along them, less between them, from the way up the part is printed; `compare_build_directions` finds the strongest way up from one solve

### Validation (`cargo test --release`)
| Case | SimCraft | Theory |
|---|---|---|
| Cantilever tip deflection | 0.1996 mm | 0.200 mm |
| Cantilever root bending stress | 61.1 MPa | 60 MPa |
| First bending frequency | 813.8 Hz | 815 Hz |
| Euler column buckling load | ×10.290 | ×10.281 |
| Step load dynamic amplification | 0.391 mm | 0.399 mm (2 × static) |
| Plastic bar force past yield | 25 544 N | 25 544 N |
| Heat flow through copper bar | 39.10 W | 39.1 W |
| Uniform transient heating | 29.352 K | 29.352 K |
| Free thermal expansion | 0.0600 mm, ~0 stress | 0.06 mm, 0 stress |
| Parallel-plate capacitance | 14.875 pF | 14.875 pF |
| Copper bar resistance / Joule power | 17.241 µΩ / 58.0 mW | 17.241 µΩ / 58.0 mW |
| Ring-coil centre field | 4.92 mT | 5.03 mT |
| Eddy loss, round bar R/δ = 2.5 / 5 (per H0²) | +1.9 % / +0.8 % | Bessel solution |
| Eddy loss, 4 × 24 mm slab, δ = 1.5 mm | +2.5 % | exact Fourier series |
| Coil A_L, eddy (50 Hz) vs magnetostatic | 48.34 / 48.03 nH | Wheeler 50.39 nH |
| Induction heating, adiabatic mean ΔT | 17.91 K | 17.97 K (E / ρcV) |
| Motor 12s/10p, built and measured: phase EMF, 400 rpm | 14.52 V | 14.53 V (Ishak et al. 2005) |
| The same motor: cogging peak / self inductance | 0.094 N·m / 3.05 mH | 0.09 N·m / 2.91 mH (measured) |
| Shell plate 100 × 100 × 1 mm, simply supported, 0.01 MPa: centre w / σ | 0.22215 mm / 28.77 MPa | 0.22180 mm / 28.74 MPa (Navier) |
| Shell plate, clamped edges: centre w | 0.06909 mm | 0.06880 mm (0.00126 qa⁴/D) |
| Shell plate 200 × 200 × 2 mm, simply supported: first frequency | 239.29 Hz | 239.93 Hz (Kirchhoff) |
| Scordelis–Lo roof: free-edge mid-span deflection | 0.3006 | 0.3024 (MacNeal & Harder) |
| Pinched cylinder with diaphragms: deflection under the load | 18.242 mm | 18.248 mm (1.8248e-5 P/E) |
| L-bracket as an open STEP surface vs two plates: tip deflection | 3.0165 mm | 3.0147 mm |
| Sheet strip embedded 10 mm in a block, tip load | 0.8983 mm | 0.9113 mm (cantilever, free length) |
| Laminar channel peak velocity | 1.47 mm/s | 1.50 mm/s |
| Channel pressure drop (incl. entrance) | 7.8 mPa | 7.2 mPa fully developed |
| Compression-only reaction / lift-off | 1000 N / detected | 1000 N |
| Harmonic resonance amplification (ζ = 2 %) | 24.28 × static | 24.27 × |
| Response spectrum, flat 1 g, tip / static 1 g | 1.0147 | 1.0134 (mode 1) |
| Random vibration 1σ tip displacement | 0.02244 mm | 0.02245 mm (Miles) |
| Basquin fatigue life at 100 MPa | 1.743 × 10⁹ cycles | 1.743 × 10⁹ |
| Steinberg 3-band damage | 1.3194 × 10⁻¹² | 1.3194 × 10⁻¹² |
| WR-340 guide wavelength (λg/2 from standing-wave nulls) | 86.99 mm | 87.06 mm |
| Closed-cavity power balance (absorbed / delivered) | 100.45 % | 100 % |
| Microwave heating: mean temperature rise | 2.32526 K | 2.32525 K (P·t / m·c) |
| FDTD GPU vs CPU (absorbed power) | identical to 6 digits | — |
| Lid-driven cavity, Re 100 (16 profile points) | max deviation 0.0074 U | Ghia et al. 1982 |
| Natural convection, Ra 10⁴ / 10⁵: Nusselt | 2.257 / 4.556 | 2.243 / 4.519 (de Vahl Davis) |
| Turbulent channel (LVEL), Re 20 000: dp/dx | 94.6 Pa/m | 83.2 Pa/m (Dean) |
| Conjugate heat balance, heated block in a duct | 0.200 W carried | 0.200 W generated |
| Cantilever, 115 k elements (multigrid CG, 10 iterations): tip deflection | 1.4381 mm | 1.4478 mm (Timoshenko) |
| NAFEMS LE1 elliptic membrane (STL), σyy at D, h = 25 mm | 93.28 MPa (fitted) / 79.8 (voxel) | 92.7 MPa |
| Copper cube radiating 2 W (ε 0.8): temperature rise | 107.47 K | 107.46 K (Stefan–Boltzmann) |
| Black parallel plates 100 × 100 mm, 50 mm apart (view factors) | 197.84 W | 198.05 W (F₁₂ = 0.4153, Howell) |
| Grey parallel plates (ε 0.5) | 95.33 W | 95.55 W (radiosity network) |
| Slab with k(T) = 50 (1 + 0.005 T): heat flow / midpoint T | 30.000 W / 116.228 °C | 30 W / 116.228 °C (Kirchhoff) |
| Heated block in a duct + radiation (CHT): carried + radiated | 0.2000 W | 0.2 W generated |
| Plate with hole (d/W = 0.1) Kt, h = r/10 | fitted 3.08 / voxel 3.31 | 3.03 (Heywood) |
| Plate with hole Kt, octree 2 mm refined to 0.5 mm at the hole (49 k DOF) | 3.063 (uniform 1 mm, 273 k DOF: 3.069) | 3.03 (Heywood) |
| Lamé thick cylinder, bore hoop stress | fitted 16.95 / voxel 21.05 MPa | 16.67 MPa |
| Radial conduction through a pipe wall (quarter, ri 10 / ro 20 mm) | fitted 354.43 / voxel 369.46 W | 354.43 W (2πkLΔT / ln(ro/ri)) |
| Cantilever round rod (r 3.3, L 80 mm), first bending frequency | fitted 722.5 / voxel 764.5 Hz | 728.2 Hz (Euler–Bernoulli) |
| Surrogate what-if (6 designs), beam deflection at unseen thickness | 0.65 % from the real solve | — |
| Bayesian optimisation, lightest beam with σ ≤ 150 MPa | 10 solves, σ = 149.1 MPa | direct search: 24 evaluations |
| KiCad DC: 2 A in a 20 mm × 0.5 mm track (35 µm) | 18.80 mΩ | 18.67 mΩ (ρL/wt) |
| KiCad DC: track → via → track | 19.83 mΩ | 19.84 mΩ (series) |
| KiCad power check: 1 A and 0.5 A on a shared trunk, drop to the first part on the way there | 33.50 mV | 33.54 mV (Σ I·ρL/wt) |
| KiCad signal check: track 0.2 mm wide between planes 0.6 mm apart, εr 4.3 | 58.8 Ω | 59.5 Ω (Cohn, exact for flat strips) |
| KiCad signal check: crosstalk of two such tracks 0.2 mm apart, 100 mm long | 7.3 % | 7.0 % (even and odd mode) |
| KiCad eye diagrams: a bit through chip, line, open via end, pad, resistor, line and receiver, at its peak | 0.4216 V | 0.4216 V (ngspice) |
| KiCad eye diagrams: what a loss tangent of 0.02 takes over 100 mm between planes at 2.5 GHz | 0.970 dB | 0.944 dB (exact) |
| KiCad eye diagrams: impedance of a pair of vias through many planes, odd mode | 31.2 Ω | 32.8 Ω (Simonovich, published model that fits a field solver) |
| KiCad supply noise check: loop along 79 mm of a supply 20 mm wide, 0.2 mm over ground | 0.936 nH | 0.950 nH (Hammerstad) |
| KiCad supply noise check: peak of 100 µF against 100 nF on that supply | 0.67 Ω at 10.0 MHz | 0.70 Ω at 10.2 MHz (circuit by hand) |
| KiCad emissions check: track 60 mm long, 1.5 mm over a board of 100 × 40 mm with a cable of 0.3 m, at the cable's resonances | 71.6 / 79.9 dBµV/m | 68.5 / 80.3 dBµV/m (broadband field solver, 335 / 715 MHz) |
| KiCad emissions check: voltage between board and cable for 1 V on a track of 50 mm | 11.8 mV | 9.7 mV (Shim and Hubing 2005) |
| KiCad emissions check: 1 mA through two planes of 120 × 80 mm, 1.5 mm apart, at 400 / 700 / 1000 MHz | 36.0 / 50.3 / 54.2 dBµV/m | 36.4 / 50.9 / 55.9 dBµV/m (broadband field solver) |
| Short dipole far field (FDTD + NTFF): directivity, radiated/input | 1.516, 96.1 % (41 cells/λ) → 99.8 % (82) | 1.5, 100 % |
| KiCad board, copper plane in-plane conduction | 0.034817 W | 0.034861 W (Σkt) |
| KiCad board, through-plane with 40 thermal vias | 3.0395 W | 3.0333 W (series ∥ via copper) |
| Lamé 45° diagonal path: hoop (r = 12 mm) / radial (r = 14 mm) | 12.67 / −3.39 MPa | 12.59 / −3.47 MPa |
| Cantilever Richardson extrapolation (3 coarse meshes, 4 → 2 mm) | 2.6617 mm | 2.6719 mm (Timoshenko, 0.38 %) |

### Benchmarks (`simcraft bench`)
57 reference cases (NAFEMS LE1 and T4, closed forms, Hertz & Coulomb contact, RBE3 remote moment, large-deflection elastica and rubber, eddy currents and induction heating, shells (Kirchhoff plate, Scordelis–Lo, pinched cylinder), Ghia, de Vahl Davis, Dean, waveguide and dipole
fields, a measured motor, KiCad copper, cylindrical paths and Richardson convergence), each at several mesh sizes → `bench-out/bench.html` with error-vs-unknowns
plots and convergence order. `--quick` (40 cases) gates every CI run; `--template` /
`--compare FILE` put another solver's results (e.g. Ansys) next to SimCraft's in the same report.

### Limitations
- Structural, thermal, modal and vibration analyses fit curved and off-grid surfaces (pillow layer +
  node projection, ~2 % peak stress); buckling, plasticity, EM, CFD and topology use stair-stepped
  voxels — global results stay accurate, peaks on curved surfaces read high.
- Magnetostatics uses nodal elements: very high permeability contrasts (iron cores) are approximate.
- CFD is steady and incompressible with laminar or LVEL turbulence (the solver reports when the flow
  does not settle, e.g. vortex shedding); conjugate heat transfer radiates to the surroundings only.
- Full-wave EM is single-frequency with free-space far fields (Broadband EM covers a band, S-parameters
  and a ground plane); traces of imported KiCad boards are not in the FDTD grid.
- Thermal radiation is grey and diffuse.
- Assembly contact uses small-sliding Augmented-Lagrange pairing (large-sliding finite-deformation contact is not yet supported).

## Desktop app
Ribbon tabs **GEOMETRY · MATERIAL · SETUP · MESH · SOLVE · RESULTS**, a model browser, a
properties panel and a 3D viewport. Light/dark theme via the ☀/🌙 button (remembered between runs).

Linux desktop launcher + icon: `scripts/install-desktop.sh`.

- Left-drag orbit · right/middle-drag pan · wheel zoom · click a face to select (Shift adds).
- Try **Examples ▸** bracket, heat sink, tuning fork, column buckling, capacitor, bus-bar Joule heating,
  coil with iron core, or flow past a cylinder — then **SOLVE ▸ Solve**.
- **File** menu: open/save `.simcraft` projects, import STL, export VTK (ParaView), save PNG.

Units: **mm, N, MPa, °C** (heat flux W/m², film coefficient W/m²K, generation W/m³).

## MCP (control from Claude Code / Antigravity)

**Claude Code**
```bash
claude mcp add simcraft -- /path/to/simcraft/target/release/simcraft mcp
```
(or copy `.mcp.json.example` to `.mcp.json` with your path to register it for this project.)

**Antigravity / Cursor / other clients**: add this to the client's MCP config
(Antigravity: *Agent panel ▸ … ▸ MCP Servers ▸ Manage ▸ View raw config*):
```json
{ "mcpServers": { "simcraft": { "command": "/path/to/simcraft/target/release/simcraft", "args": ["mcp"] } } }
```

How it connects: when the SimCraft window is open, every MCP tool call is forwarded to it over
`127.0.0.1:47800` (change with `SIMCRAFT_PORT`), so you watch the model being built live and can click
faces that the agent reads with `get_selection`. When no window is open the MCP runs headless;
`launch_gui` opens the window and carries the current model over.

Tools: `get_model`, `new_model`, `add_box`, `add_cylinder`, `add_sphere`, `import_stl`, `import_step`, `add_enclosure`,
`remove_body`, `list_materials`, `define_material`, `set_material`, `set_analysis`, `set_motor`, `list_faces`,
`add_fixed_support`, `add_displacement`, `add_compression_only_support`, `add_symmetry`, `add_force`,
`add_pressure`, `add_gravity`, `add_temperature`, `add_heat_flux`, `add_convection`, `add_heat_generation`,
`add_voltage`, `add_current`, `add_coil`, `add_magnet`, `add_inlet`, `add_outlet`, `add_moving_wall`, `remove_load`,
`get_help`, `edit_body`, `edit_load`, `transform_body`, `undo`, `redo`, `cancel`, `import_kicad`, `add_port`, `clear_loads`, `set_mesh`, `solve`, `fatigue_life`, `make_report`, `get_results`, `probe`, `set_display` (incl. cut plane, dark mode),
`render_image` (PNG), `screenshot_gui` (PNG of the window), `export_vtk`, `save_project`, `open_project`,
`get_selection`, `get_status`, `launch_gui`, `plan_simulation`, `get_plan`, `set_plan_step`,
`list_local_models`, `list_parameter_targets`, `run_parameter_study`, `optimize_design`, `surrogate_optimize`, `fit_surrogate`, `predict_surrogate`, `pcb_nets`, `pcb_dc`, `pcb_check`, `pcb_check_map`, `pcb_rails`, `pcb_power`, `pcb_power_map`, `pcb_signals`, `pcb_signals_map`, `pcb_eyes`, `pcb_eyes_map`, `pcb_supply`, `pcb_supply_map`, `pcb_emissions`, `pcb_emissions_map`,
`topology_optimize`, `explore_outcomes`, `open_outcome`, `get_study`, `apply_design`.

Example prompt: *"In SimCraft, make a 150×30×8 mm aluminium bracket with two 6 mm holes, fix the left
end, put 800 N down on the right end, solve, and show me the von Mises stress. Is it safe?"*

## Layout
```
src/geometry.rs  CSG primitives, STL loading + face segmentation
src/step.rs      STEP AP203/AP214/AP242 B-rep importer, units & analytic faces
src/mesh.rs      voxel hex mesher, named CAD faces
src/cad.rs       FreeCAD parts whose own dimensions a study varies (cad_freecad.py runs inside FreeCAD)
src/outcome.rs   optimised shape → CAD solid (profile.rs: outlines, skin.rs: free-form, brep.rs: STEP writer)
src/fem.rs       element matrices, structural / thermal / modal solvers
src/sparse.rs    sparse matrices, direct Cholesky, PCG, dense helpers
src/session.rs   model state + the tool API shared by GUI and MCP
src/render.rs    software renderer (viewport + PNG export)
src/gui.rs       egui desktop app
src/bridge.rs    GUI ⇄ MCP local socket
src/mcp.rs       MCP stdio server
```

## License
MIT — see [LICENSE](LICENSE).

The app bundles the **Adwaita Sans** (GNOME's build of Inter) and **Adwaita Mono** typefaces from
`assets/fonts`, used under the SIL Open Font License 1.1 (`assets/fonts/OFL-*.txt`).
