# How accurate is SimCraft?

Made by `simcraft bench` with SimCraft 0.1.0 (a6338c03e372), 2026-12-25 22:18 UTC. 76 of 76 values are inside the difference allowed.

Each value is the one from the finest mesh of the case. "Allowed" is a limit that every change of SimCraft has to keep; it is not a promise for your part. Your own result also depends on the mesh, the material values and how well the loads match reality.

## Known differences

- **Second flat motor, compared with a published 3D solution: missed.** The voltage is 22 % too high and the pull between the discs 18 % too high. The aims were 5 % and 10 %. The paper does not name its steel, and the inner teeth are only 1.6 mm wide. Flat motors leave out the field lost at the inner and outer edges.
- **First flat motor (built and measured):** the voltage is 8.5 % too high for the same reason. The 10 % allowed in the table was chosen after seeing this.
- **2004 Prius motor:** the strength of its magnets was fitted to its measured voltage. With the published strength the voltage is 23 % too high.
- **Rods shot at a wall:** at 373 m/s the foot comes out 9 % too narrow (15.1 mm, measured 16.6 mm). The table shows the slower test.
- **Turbulent flow:** pressure drop and the length of a wake come out 10 to 14 % off. Use it to compare designs, not for exact values.
- **Not compared with a real part yet:** print warping, printed parts that are dropped, printed parts judged by layer direction. Test a printed bar before you rely on them (`make_test_kit`).

## Structural

| What | Reference | SimCraft | Difference | Allowed | Source of the reference |
|---|---|---|---|---|---|
| Cantilever tip deflection (120 × 12 × 10 mm steel, 500 N): tip deflection | 1.4478 mm | 1.4381 mm | 0.7 % | 2 % | Timoshenko beam theory: FL³/3EI + FL/κGA |
| Strip with a hole in tension, d/W = 0.1: stress concentration: Kt (gross section) | 3.0322 | 3.0688 | 1.2 % | 3 % | Heywood / Howland: Kt(net) = 2 + (1 − d/W)³, on the gross section ÷ (1 − d/W) |
| Strip with a hole, octree mesh refined 4× at the hole only (P2.5): Kt (gross section) | 3.0322 | 3.0606 | 0.9 % | 3 % | Heywood / Howland: Kt(net) = 2 + (1 − d/W)³, on the gross section ÷ (1 − d/W) |
| Strip with a hole, adaptive Zienkiewicz–Zhu refinement to 1 % error (P2.5): Kt (gross section) | 3.0322 | 3.0602 | 0.9 % | 3 % | Heywood / Howland: Kt(net) = 2 + (1 − d/W)³, on the gross section ÷ (1 − d/W) |
| STEP B-rep strip with circular hole in tension, d/W = 0.1: stress concentration: Kt (gross section) | 3.0322 | 3.0594 | 0.9 % | 3 % | Heywood / Howland: Kt(net) = 2 + (1 − d/W)³, imported via AP214 STEP B-rep + cylindrical hole fitting |
| Thick cylinder under 10 MPa internal pressure: bore hoop stress: bore hoop stress | 16.6667 MPa | 16.969 MPa | 1.8 % | 3 % | Lamé: σθ = p (ro² + ri²) / (ro² − ri²) |
| Thick cylinder 45° diagonal path: cylindrical hoop (r=12) and radial (r=14) stress: hoop stress at r = 12 mm (45°) | 12.5926 MPa | 12.6715 MPa | 0.6 % | 2 % | Lamé: σθ = A(1 + ro²/r²), σr = A(1 − ro²/r²) along rotated path |
| Thick cylinder 45° diagonal path: cylindrical hoop (r=12) and radial (r=14) stress: radial stress at r = 14 mm (45°) | -3.4694 MPa | -3.3867 MPa | 2.4 % | 3 % | Lamé: σθ = A(1 + ro²/r²), σr = A(1 − ro²/r²) along rotated path |
| Large-deflection cantilever under a dead tip load PL²/EI = 3 (P2.9): vertical tip deflection v/L | 0.6032 | 0.605 | 0.3 % | 2 % | Bisshopp & Drucker (1945), Mattiasson (1981): elastica u/L = 0.25442, v/L = 0.60325 |
| Large-deflection cantilever under a dead tip load PL²/EI = 3 (P2.9): horizontal tip deflection u/L | 0.2544 | 0.2551 | 0.3 % | 4 % | Bisshopp & Drucker (1945), Mattiasson (1981): elastica u/L = 0.25442, v/L = 0.60325 |
| Post-buckled cantilever column at P = 1.1517 P_cr, 60° tip rotation (P2.9): lateral tip deflection δ/L | 0.5932 | 0.5973 | 0.7 % | 3 % | Euler elastica: P/P_cr = (2K(k)/π)², k = sin 30°; δ/L = 2k/K(k) = 0.5932 |
| Mooney–Rivlin rubber block stretched to λ = 2 (ν = 0.49): nominal stress (P2.9): nominal stress | 0.5845 MPa | 0.5746 MPa | 1.7 % | 3 % | Incompressible closed form P = 2(λ − λ⁻²)(C10 + C01/λ), C10 = 0.16, C01 = 0.014 MPa |
| Neo-Hookean tube inflated by follower pressure p = 0.4 μ (plane strain): inner stretch (P2.9): inner radius stretch λa | 1.4422 | 1.4418 | 0.0 % | 2 % | Incompressible closed form p = μ[ln(λa/λb) + 1/(2λb²) − 1/(2λa²)], A = 10, B = 20 mm: λa = 1.44224 |
| Mesh-convergence Richardson extrapolation (240 × 12 × 12 mm cantilever from 3 coarse meshes): extrapolated tip deflection | 2.6719 mm | 2.6617 mm | 0.4 % | 0.5 % | Timoshenko beam theory + 3-grid Richardson extrapolation (h, h/1.4, h/2) |
| NAFEMS LE1: elliptic membrane under outward pressure, σyy at D: σyy at D (max principal) | 92.7 MPa | 93.2258 MPa | 0.6 % | 5 % | NAFEMS LE1 (The Standard NAFEMS Benchmarks): σyy(D) = 92.7 MPa |
| Bar held between rigid walls, heated by 100 K: axial stress: axial stress (min principal) | -240 MPa | -240 MPa | 0.0 % | 1 % | σ = −E α ΔT |
| Cantilever round rod (r 3.3, L 80 mm): first bending frequency: first frequency | 728.2041 Hz | 724.833 Hz | 0.5 % | 2 % | Euler–Bernoulli: f₁ = (1.8751²/2π)·√(EI/ρA)/L² |
| Sliding block on flat plane with Coulomb friction μ = 0.25: tangential friction force | 200 N | 200 N | 0.0 % | 2 % | Amontons–Coulomb friction: F = μ N = 0.25 × 800 N = 200 N |
| Hertz cylinder-on-flat fitted contact (R = 40 mm): peak contact pressure: peak contact pressure | 73.7645 MPa | 71.2315 MPa | 3.4 % | 10 % | Hertz (1882): p₀ = √(F' E* / πR) |
| Cantilever beam under RBE3 remote moment (20 N·m): tip deflection: tip deflection | 0.4167 mm | 0.4145 mm | 0.5 % | 2 % | Euler–Bernoulli: δ = M L² / (2 E I) |
| Fixed–free column 10 × 10 × 200 mm: Euler buckling load: critical load | 10280.8379 N | 10286.7 N | 0.1 % | 4 % | Euler: Pcr = π²EI / (4L²) |
| Cantilever under white-noise base acceleration: 1σ tip displacement: 1σ tip / Miles | 1 | 0.9993 | 0.1 % | 4 % | Miles' equation with the mode-1 tip participation 1.566 (ratio to the closed form) |
| Bar stretched to 0.5 % strain, bilinear hardening: reaction force: reaction force | 25543.75 N | 25543.8 N | 0.0 % | 1 % | σ = σy + Et (ε − σy/E), F = σA |
| Elastic bar landing on its end at 2 m/s: time on the floor and mean force: contact time | 0.0393 ms | 0.0396 ms | 0.8 % | 4 % | One-dimensional wave: time 2L/c, force ρ c v A, c = √(E/ρ) |
| Elastic bar landing on its end at 2 m/s: time on the floor and mean force: mean force on the floor | 687.386 N | 673.754 N | 2.0 % | 4 % | One-dimensional wave: time 2L/c, force ρ c v A, c = √(E/ρ) |
| 6061-T6 rod shot at a wall at 275 m/s: length and foot afterwards: final length | 38.6 mm | 37.1676 mm | 3.7 % | 5 % | Wilkins & Guinan 1973, read from Figure 41 of B. Banerjee's collection of Taylor tests; 324 MPa yield, straight-line hardening of 170 MPa, no friction |
| 6061-T6 rod shot at a wall at 275 m/s: length and foot afterwards: final foot diameter | 12.7 mm | 12.5628 mm | 1.1 % | 10 % | Wilkins & Guinan 1973, read from Figure 41 of B. Banerjee's collection of Taylor tests; 324 MPa yield, straight-line hardening of 170 MPa, no friction |
| Simply supported square plate (100 × 100 × 1 mm) under 0.01 MPa, MITC4 shells (P2.11): centre deflection | 0.2218 mm | 0.2221 mm | 0.2 % | 2 % | Kirchhoff plate, Navier series; centre stress 0.2874 q a²/t² (Timoshenko & Woinowsky-Krieger) |
| Simply supported square plate (100 × 100 × 1 mm) under 0.01 MPa, MITC4 shells (P2.11): centre bending stress | 28.74 MPa | 28.7725 MPa | 0.1 % | 4 % | Kirchhoff plate, Navier series; centre stress 0.2874 q a²/t² (Timoshenko & Woinowsky-Krieger) |
| Scordelis–Lo roof (quarter model): free-edge mid-span deflection under self weight, MITC4 shells (P2.11): free-edge deflection | 0.3024 mm | 0.3006 mm | 0.6 % | 3 % | MacNeal & Harder (1985) standard benchmark: 0.3024 (ft, scaled here to mm) |
| Pinched cylinder with rigid end diaphragms (one eighth): deflection under the load, MITC4 shells (P2.11): deflection under the load | 18.248 mm | 18.2417 mm | 0.0 % | 6 % | MacNeal & Harder (1985): w = 1.8248e-5 · P/E for R = 300, L = 600, t = 3 (here in mm with E = 3 MPa, P = 1 N) |

## Thermal

| What | Reference | SimCraft | Difference | Allowed | Source of the reference |
|---|---|---|---|---|---|
| NAFEMS T4: 2-D conduction with convection, temperature at E: temperature at E | 18.25 °C | 18.2603 °C | 0.1 % | 2 % | NAFEMS T4: T(E) = 18.25 °C (k 52 W/m·K, h 750 W/m²·K, 100 °C base) |
| Slab with uniform heat generation between two cold faces: peak rise: peak temperature rise | 20.6612 K | 20.6612 K | 0.0 % | 1 % | ΔTmax = q L² / (8k) |
| Radial conduction through a quarter copper pipe wall (ri 10, ro 20 mm): heat flow | 354.4306 W | 354.396 W | 0.0 % | 1 % | Q = (π/2) k L ΔT / ln(ro/ri) |
| Copper cube cooling by convection for one time constant: temperature at t = τ | 49.4304 °C | 49.5069 °C | 0.2 % | 1 % | Lumped capacitance (Bi ≪ 0.1): T = T∞ + (T₀ − T∞) e^(−t/τ) |
| Copper cube dissipating 2 W by radiation only (ε 0.8, 20 °C surroundings): temperature rise | 107.456 K | 107.474 K | 0.0 % | 1 % | Stefan–Boltzmann: P = εσA(T⁴ − T∞⁴) |
| Black parallel plates 100 × 100 mm, 50 mm apart: radiation exchange (view factors): heat into the hot plate | 198.0476 W | 197.843 W | 0.1 % | 2 % | Q = Aσ(T₁⁴ − F₁₂T₂⁴), F₁₂ from the coaxial-rectangles formula (Howell C-11) |
| Slab with k = 50 (1 + 0.005 T) between 200 °C and 0 °C: heat flow: heat flow | 30 W | 30 W | 0.0 % | 1 % | Kirchhoff transform: q = (A/L) ∫ k dT |
| Two-resistor package (θJC 5, θJB 10 K/W, 2 W): junction temperature: junction temperature | 54.6154 °C | 54.6154 °C | 0.0 % | 0.2 % | JEDEC 2R network: board side 40 °C, h = 50 W/m²K to 25 °C on the 20 × 20 mm top |

## Fluids

| What | Reference | SimCraft | Difference | Allowed | Source of the reference |
|---|---|---|---|---|---|
| Laminar plane channel (water, 4 mm gap): centreline velocity: u_max / U | 1.5 | 1.4927 | 0.5 % | 3 % | Plane Poiseuille flow: u_max = 1.5 U_mean |
| Lid-driven cavity, Re 100: u on the vertical centreline at y = 0.4531: u/U at y = 0.4531 | -0.2109 | -0.2106 | 0.1 % | 4 % | Ghia, Ghia & Shin (1982), Table I: u/U = −0.21090 |
| Differentially heated square cavity, Ra 10⁴: mean Nusselt number: Nusselt number | 2.243 | 2.2573 | 0.6 % | 3 % | de Vahl Davis (1983): Nu = 2.243 |
| Turbulent plane channel, Re 20 000 (LVEL): developed pressure gradient: dp/dx | 83.1926 Pa/m | 94.6137 Pa/m | 13.7 % | 15 % | Dean (1978): Cf = 0.073 Re⁻¹ᐟ⁴ |
| Turbulent plane channel, Re 20 000 (k-ω SST): developed pressure gradient (P2.8): dp/dx | 83.1926 Pa/m | 74.7047 Pa/m | 10.2 % | 12 % | Dean (1978): Cf = 0.073 Re⁻¹ᐟ⁴ |
| Backward-facing step, Re_H 37 500 (k-ω SST): reattachment length (P2.8): x_r / H | 6.26 | 5.362 | 14.3 % | 15 % | Driver & Seegmiller (1985): x_r/H = 6.26 (quasi-2D, expansion 9/8, 20 cells per step height) |
| Circular cylinder at Re 100, transient: vortex-shedding Strouhal number (P2.8): Strouhal number | 0.164 | 0.1632 | 0.5 % | 5 % | Williamson (1996): St = 0.164 at Re 100 (quasi-2D, 5 % blockage, voxel cylinder D/h = 10) |
| Block heating up in a duct (transient CHT): temperature rise after one time constant (P2.8): ΔT(τ) / ΔT_ss | 0.6321 | 0.6273 | 0.8 % | 3 % | lumped capacitance: ΔT(τ)/ΔT_ss = 1 − e⁻¹, τ = m c ΔT_ss / P (ΔT_ss from the steady solution) |
| Heated block in a duct (CHT): heat carried away by the air: heat carried away | 0.2 W | 0.2 W | 0.0 % | 1 % | Energy conservation: carried = generated (0.2 W) |
| Perforated plate (50 % open) across a duct: pressure drop: pressure drop at 2 m/s | 10.5218 Pa | 10.7745 Pa | 2.4 % | 4 % | Idelchik thin perforated plate: Δp = ζ·½ρu², ζ = (0.707(1−f)^0.375 + 1 − f)²/f² |
| Intake fan blowing through a grille: operating point: operating flow | 17.9974 m³/h | 17.9914 m³/h | 0.0 % | 3 % | fan curve ∩ system curve (Δp = ζ·½ρ(Q/A)²) |

## Electromagnetics

| What | Reference | SimCraft | Difference | Allowed | Source of the reference |
|---|---|---|---|---|---|
| Parallel-plate capacitor, PTFE 40 × 40 × 2 mm: capacitance | 14.875 pF | 14.875 pF | 0.0 % | 2 % | C = ε₀εr A / d |
| Copper bar 100 × 10 × 10 mm: DC resistance: resistance | 17.2414 µΩ | 17.2414 µΩ | 0.0 % | 1 % | R = L / (σA) |
| Ring coil (160 A·turns, mean radius 20 mm): field at the centre: B at the centre | 5.0265 mT | 4.9168 mT | 2.2 % | 12 % | Thin loop: B = μ₀ I / (2R) |
| Eddy currents in a round bar (R = 10 mm, σ = 10 MS/m, δ = 4 mm) in a long solenoid: loss per metre / H0² (P2.10): loss per metre / H0² | 634.3588 nW·m/A² | 646.1475 nW·m/A² | 1.9 % | 3 % | Exact Bessel solution J = H0 γ I1(γr)/I0(γR), γ = (1+j)/δ |
| Eddy currents in a 4 × 24 mm conducting slab (δ = 1.5 mm) in a long solenoid: loss per metre / H0² (P2.10): loss per metre / H0² | 1660.9037 nW·m/A² | 1701.946 nW·m/A² | 2.5 % | 3 % | Exact 2-D Fourier-series solution of ∇²H = γ²H in the rectangle, H = H0 on its surface |
| Induction heating of the round bar for 2 s (adiabatic): mean temperature rise / H0² (P2.10): mean temperature rise / H0² | 1.6693 nK·m²/A² | 1.6943 nK·m²/A² | 1.5 % | 3 % | Bessel loss × time / (ρ c V), aluminium ρc = 2700 × 896 J/(m³K) |
| Short air-cored coil (r = 18–22 mm, 10 mm long): inductance factor from the eddy-current solver at 50 Hz (P2.10): A_L | 50.3937 nH/turn² | 48.3447 nH/turn² | 4.1 % | 6 % | Wheeler's multilayer-coil formula L = 0.8 r²N²/(6r + 9l + 10b) (inches, µH; ~1–2 % for such coils) |
| WR-340 waveguide at 2.45 GHz: guide wavelength from the standing wave: λg/2 (null spacing) | 87.0589 mm | 86.9868 mm | 0.1 % | 2 % | λg = λ₀ / √(1 − (λ₀/2a)²) |
| Short dipole in free space (FDTD + near-to-far-field): directivity and power: directivity (linear) | 1.5 | 1.5233 | 1.6 % | 3 % | Hertzian dipole: D = 1.5; radiated = delivered (lossless) |
| Short dipole in free space (FDTD + near-to-far-field): directivity and power: (radiated + absorbed) / input | 1 | 0.9839 | 1.6 % | 5 % | Hertzian dipole: D = 1.5; radiated = delivered (lossless) |
| Centre-fed dipole (145 mm), broadband FDTD with a lumped port: resonance and energy balance (P2.6): Rin at resonance | 70 Ω | 70.6149 Ω | 0.9 % | 8 % | half-wave dipole: directivity 1.64 (2.15 dBi); radiated = delivered; Rin ≈ 70 Ω at resonance (King, L/a ≈ 50) |
| Centre-fed dipole (145 mm), broadband FDTD with a lumped port: resonance and energy balance (P2.6): radiated / delivered (1 GHz) | 1 | 0.9839 | 1.6 % | 4 % | half-wave dipole: directivity 1.64 (2.15 dBi); radiated = delivered; Rin ≈ 70 Ω at resonance (King, L/a ≈ 50) |
| Centre-fed dipole (145 mm), broadband FDTD with a lumped port: resonance and energy balance (P2.6): directivity (linear, 1 GHz) | 1.64 | 1.6664 | 1.6 % | 6 % | half-wave dipole: directivity 1.64 (2.15 dBi); radiated = delivered; Rin ≈ 70 Ω at resonance (King, L/a ≈ 50) |
| Three-phase motor, 12 slots and 10 poles: built and measured: phase EMF at 400 rpm, first harmonic | 14.53 V | 14.516 V | 0.1 % | 5 % | Ishak, Zhu & Howe 2005, IEEE Trans. Ind. Appl. 41(2): measured EMF (read from Fig. 12), cogging (Fig. 14) and inductance (Table IV) |
| Three-phase motor, 12 slots and 10 poles: built and measured: cogging torque, peak | 0.09 N·m | 0.0942 N·m | 4.7 % | 25 % | Ishak, Zhu & Howe 2005, IEEE Trans. Ind. Appl. 41(2): measured EMF (read from Fig. 12), cogging (Fig. 14) and inductance (Table IV) |
| Three-phase motor, 12 slots and 10 poles: built and measured: self inductance | 2.91 mH | 3.0514 mH | 4.9 % | 10 % | Ishak, Zhu & Howe 2005, IEEE Trans. Ind. Appl. 41(2): measured EMF (read from Fig. 12), cogging (Fig. 14) and inductance (Table IV) |
| Three-phase motor, 12 slots and 10 poles: built and measured: mutual inductance | -0.32 mH | -0.3329 mH | 4.0 % | 10 % | Ishak, Zhu & Howe 2005, IEEE Trans. Ind. Appl. 41(2): measured EMF (read from Fig. 12), cogging (Fig. 14) and inductance (Table IV) |
| The same motor with ideal steel against the authors' field formula: phase EMF at 400 rpm, harmonic 1 | 15.39 V | 15.4187 V | 0.2 % | 1 % | Ishak, Zhu & Howe 2005, Table III |
| The same motor with ideal steel against the authors' field formula: phase EMF at 400 rpm, harmonic 3 | 1.89 V | 1.8817 V | 0.4 % | 3 % | Ishak, Zhu & Howe 2005, Table III |
| Flat motor, 60 slots and 10 poles, two stators: built and measured: phase EMF of one stator at 1800 rpm, RMS | 125.1 V | 135.7306 V | 8.5 % | 10 % | C. Corey, thesis, University of Wisconsin-Madison 2019: Tables II, VII and IX; magnet thickness and yoke read from Figure 29. Rings leave out the field lost at the inner and outer edges: the author's own 16 flat slices give 135.2 V |
| Flat motor, 60 slots and 10 poles, two stators: built and measured: self inductance of one stator | 1.62 mH | 1.5925 mH | 1.7 % | 10 % | C. Corey, thesis, University of Wisconsin-Madison 2019: Tables II, VII and IX; magnet thickness and yoke read from Figure 29. Rings leave out the field lost at the inner and outer edges: the author's own 16 flat slices give 135.2 V |
| 2004 Prius motor, magnets buried in a V: torque with the rotor held: highest torque at 100 A | 158 N·m | 161.6004 N·m | 2.3 % | 10 % | Oak Ridge National Laboratory TM-2004/247. The magnets' strength (1.041 T) is fitted to the measured voltage of 315.7 V; the published 1.24 T gives 23 % too much |
| 2004 Prius motor, magnets buried in a V: torque with the rotor held: highest torque at 250 A | 339 N·m | 366.6566 N·m | 8.2 % | 10 % | Oak Ridge National Laboratory TM-2004/247. The magnets' strength (1.041 T) is fitted to the measured voltage of 315.7 V; the published 1.24 T gives 23 % too much |

## Electronics

| What | Reference | SimCraft | Difference | Allowed | Source of the reference |
|---|---|---|---|---|---|
| PCB DC: 20 mm of 0.5 mm track (35 µm) between two pads: resistance | 18.6743 mΩ | 18.7971 mΩ | 0.7 % | 2 % | R = ρL/(w·t) between the pad edges |
| PCB DC: track → via → track to the other layer: resistance | 19.8423 mΩ | 19.8263 mΩ | 0.1 % | 2 % | series: two tracks + via barrel ρL/(π d t_plating) |
| KiCad board with a full copper plane: in-plane heat conduction: heat flow | 34.8613 mW | 34.8166 mW | 0.1 % | 2 % | k∥t = Σ kᵢtᵢ; Q = (k∥t)·W·ΔT / L |
