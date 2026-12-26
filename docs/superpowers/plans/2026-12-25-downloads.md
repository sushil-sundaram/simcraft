# P4.11 Downloads: build plan

Spec: `docs/superpowers/specs/2026-12-25-phase-4-design.md`, P4.11.

1. `.github/workflows/downloads.yml`: Linux (Ubuntu 22.04, for older systems), Windows, macOS (Apple silicon). Each build runs the
   quick structural benchmarks on its own system, so the numbers are checked there too.
2. A version tag makes a **draft** release with checksums. Publishing it is a separate step for the owner.
3. The packed files for Windows and macOS say that nobody tried them by hand.
4. `simcraft::home()`: the user's folder on every system (`HOME` is not set on Windows).
5. `simcraft bench` writes `bench.md`; the full run is kept as `docs/ACCURACY.md`. Known misses stand before the tables. A test fails
   when a benchmark is missing on the page.
