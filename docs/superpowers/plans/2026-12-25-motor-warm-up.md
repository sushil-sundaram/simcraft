# Motor Warm-Up (P4.2) Build Plan

> **For agentic workers:** REQUIRED SUB-SKILL: superpowers:executing-plans. Executed natively in one session.

**Goal:** how long a motor lasts at a current, how hot a repeated work cycle gets, and what it stands for good.

**Spec:** `docs/superpowers/specs/2026-12-25-phase-4-design.md`, P4.2

## Decisions
- The stator's section is solved over time directly (the same triangles as the steady solve), instead of by a few lumped
  masses checked against it. Steady state and warm-up come from one system of equations, so the end state agrees.
- The paper around the coils is a thermal resistance between coil and iron in the section, so short bursts heat the copper alone.
  The rotor is one mass behind the air gap; the housing is a mass on the stator's far edge.
- Time steps: a two-stage method of second order that damps fast parts (SDIRK2); steps double while the motor warms up.
- A cycle is settled by shifting its start until its mean equals the steady state of its mean heat; peaks come from the
  settled cycle. Time to the limit: the first 30 rounds as they are, then mean heat plus the peaks.
- A motor that never settles no longer stops with an error: it gives the time to its limit and a warning.
- New fields of `set_motor`: `housing_mass`, `housing_heat_capacity`, `cycle`. No new tool.

## Tests (`tests/warm_up.rs`)
- [x] One heavy mass follows the formula with growing copper loss within 1 %.
- [x] A short burst heats only the copper: P / (m c).
- [x] Warm-up ends at the steady temperatures; heat out equals losses.
- [x] Too much current: time to the limit and a warning. Continuous current solved again reaches the limit.
- [x] Quick cycles equal their mean, very slow ones reach the steady peak; torque and speed per stage; bad cycles refused;
  projects keep cycles.
