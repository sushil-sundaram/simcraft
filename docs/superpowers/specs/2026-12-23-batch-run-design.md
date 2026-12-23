# Batch mode: `simcraft run` — design

**Intent.** robot-studio's gate needs simulations it can repeat, pin and check for staleness
without a window or a server. This is the first of the generative-design pieces; later pieces
(keep regions, several load cases, manufacturing limits, STEP export) will be driven by the same command.

**Goals**
- `simcraft run case.json --out DIR` reads a case (JSON or YAML), solves it and writes `DIR/result.json`.
- The case format is the one robot-studio's `run_fea.py` already uses: `steps`, face selectors, `post`, `checks`, `render`.
- `result.json` holds results, pass/fail checks, warnings, seed, SimCraft version + commit, and a SHA-256
  of the case and every file it reads (same `inputs: {path: sha256}` shape as `run_fea.py`).
- Exit codes: 0 pass, 1 a check failed, 2 the run could not complete.
- `--estimate` meshes and prints the RAM and GPU memory needed, without solving.
- CPU only unless `--gpu`.

**Non-goals.** Physics tags, `value_from` and `excitation_from` (the caller fills them in first; the
command says so and exits 2). Several cases per call. STEP output of generated shapes (later piece).
Heatmap `.glb` files (robot-studio's own step).

**Anti-goals.** A stale or half-written `result.json` that reads as a pass. A misspelt key that is silently ignored.

**Approaches**
1. *Built-in subcommand* (picked): one pinned binary, no Python or port, calls the same `Core::call` as MCP and the GUI.
2. Extend `run_fea.py`: least code, but the gate must pin Python, numpy and a server as well.
3. New `gen_design.yaml` format now: a second format for the same thing; it belongs to the next piece.

**Decisions**
- Paths that are read resolve against `--root` (default: current directory), paths that are written against `--out`.
- An old `result.json` is removed at the start; the new one is written to a temporary file and renamed.
- A check that cannot be evaluated fails (with a reason); it never passes.
- Unknown tools and invalid checks stop the run before anything is solved; unknown keys and arguments are warnings.
- Values that differ from run to run (time, seconds, memory) are kept under `run`, so the rest of the file can be compared.
- `seed` (default 0) is also a new optional argument of the study tools; 0 gives the samples used until now.
