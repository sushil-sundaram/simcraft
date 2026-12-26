# Test and Correct (P4.1) Build Plan

> **For agentic workers:** REQUIRED SUB-SKILL: superpowers:executing-plans. Executed natively in one session.

**Goal:** measurements of real parts make SimCraft's predictions better, or are refused when they would not.

**Architecture:** one new module `src/tested.rs` holds the records, the fit and the expected range. A record stores the
model that was tested, so any case can be a test; the standard bars are ordinary models built for the user. The outcome is
a material with a `tested` block, which every later solve reads. Four tools: `make_test_kit`, `record_test`,
`fit_to_tests`, `suggest_test`.

**Spec:** `docs/superpowers/specs/2026-12-25-phase-4-design.md`, P4.1

## Decisions
- **Records**: one JSON file, a list, appended to. Each has id, quantity, value, unit, uncertainty (1 sigma), date, printer,
  filament, note and the model as in a project file. Existing records are never changed.
- **What can be measured**: `break_force` [N], `deflection` [mm], `temperature` [C], or any study response by name.
  Break force = the applied force times the lowest safety factor; the model holds the measured force.
- **Bar**: 80 x 10 x 4 mm on a 64 mm span, pushed in the middle. Model: a quarter bar with symmetry at the middle and
  along its length, held at the support and loaded in the middle, so that no point contact spoils the stress there.
- **Fit**: work on logarithms, so errors are shares and nothing goes negative. Unknown factors on stiffness, strength
  along layers, between layers, layer shear and convection; each has a prior of 1 with a spread of 30 % and stays within
  0.4 to 2.5. Damped Gauss-Newton with solved differences. A factor no test responds to stays 1 and is reported as untested.
- **Left-over error**: from 8 tests of one kind (strength, stiffness, temperature) up, a Gaussian process over two
  descriptions of the part: how much of the critical stress pulls the layers apart, and the wall thickness (volume / area).
- **Held-back check**: every test is predicted by a fit that has not seen it. Accepted if the error is at least 5 % lower
  than that of plain SimCraft; the Gaussian process only if it lowers the held-back error further. Fewer than 3 tests: refused.
- **Result**: a new material `<base> (tested)`. The base is never changed. The convection factor cannot live in a
  material; it is reported for the user to apply.
- **Expected range**: 90 %, from the held-back error; given as result quantities, so that the window, MCP and `simcraft run`
  checks all have it. A part unlike every tested one gets a warning instead of a promise.
- **Next test**: of the bars (three directions, break or bend) and the open model, the one that narrows the factors most.

## Changed while building
- The learned effect of the shape also needs 4 clearly different shapes: with two shapes it fitted plain scatter
  (caught by the test that nothing may be corrected without reason).
- Layer shear gets a factor only where the material has that number of its own.

## Review Focus
- Tests of one direction only: the other strength must stay as it was and be called untested.
- A typing slip (value ten times too large): named as an outlier, not averaged in silently.
- Noise only, SimCraft already right: refused, no new material.
- Same tests twice, or a file that is not a list of tests: clear message, file untouched.
- Old projects without `tested` load; a project with a tested material reopens with the same range.

### Task 1: Records and kit
Files: `src/tested.rs`, `src/session.rs`; test `tests/tested.rs`.
- [x] Tests: recorded test reads back equal; a second one appends; a bad file is refused and untouched; kit has three
  STL bars, watertight, of the right size and lying as printed, a guide and a warm-up log; bar stress equals 3FL/2bh2 within 3 %.

### Task 2: Fit
- [x] Tests: made-up measurements from known factors (0.8, 1.25, 0.6) come back within 5 %, and within 10 % with 5 % noise;
  too few refused; noise around the truth refused; a slip is named; base material unchanged; a hidden thickness effect is
  learned from 8 tests up and not from 7.

### Task 3: Range and next test
- [x] Tests: the 90 % range holds the truth in at least 80 % of made-up trials; an unlike part warns; `suggest_test` asks
  for the direction not tested yet; works in a batch case.

### Task 4: Window, guide, roadmap
- [x] A "Real tests" window; user guide section; screenshots looked at; full suite, strict lint, quick benchmarks.
