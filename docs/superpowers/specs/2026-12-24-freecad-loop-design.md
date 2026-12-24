# P3.6 Optimise a CAD part's own dimensions

**Why:** studies could only vary SimCraft's own boxes and cylinders. robot-studio's parts are built in FreeCAD
from `params.json`, so the optimiser has to change a parameter, let FreeCAD rebuild the part, and solve that.

**Asked for with** the tool `link_cad`: it ties an imported STEP part to what built it. Every number in the
source then becomes a study parameter `cad.<name>`, usable in the three existing study tools.

## Sources
- **A build script** (`build.py` + `params.json` or YAML), run by FreeCAD, or by any other program with `command`.
- **A FreeCAD document** (`.FCStd`): spreadsheet aliases, VarSets, named sketch constraints, feature lengths.

## Approaches
1. Change the project's own parameter file, build, and put it back: simple, but a crash leaves the project changed.
2. Keep FreeCAD open and talk to it: saves about 0.4 s per design, but scripts could no longer run unchanged.
3. **Chosen:** build every design in a throw-away copy of the source folder. The project is never written to.

## Rules
- **A failed build is a failed design, never an old shape.** FreeCAD exits with 0 even when a script crashes, so the
  old STEP is removed from the copy first, and the log, exit code and new file are all checked.
- **Loads stay on their faces.** A rebuild can renumber faces. Each face is found again by kind, direction and place
  within the part; the same number is preferred if it fits. If a face with a load cannot be told apart, the design fails.
- **The link is checked when made:** the source must rebuild the imported STEP file, otherwise that file is out of date.
- **Source changed since linking:** the study refuses to run until the part is linked again.
- **Scripts need permission.** A case, project or chat could name any program. `--allow-scripts` on the command line,
  or choosing the script in the window, gives it. A FreeCAD document needs none.
- **One element size for all designs of a study,** so a finer or coarser automatic mesh is not taken for a better part.
- `round_to` keeps values makeable (0.5 mm steps, whole numbers of ribs).
- **`apply_design`** writes the chosen part (STEP, and the parameter file or FreeCAD document with the new values) to
  a new folder and puts it in the model. The source keeps its values: FreeCAD stays the source of truth.

## Not included
Loads placed by coordinates do not move with the part. Sheet bodies, several linked sources in one model, and
writing values back into the source.
