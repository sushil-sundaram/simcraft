# Builds bracket.step from params.json: an L-bracket with a rib. Run with FreeCADCmd.
import json
from pathlib import Path

import FreeCAD as App
import Part

HERE = Path(__file__).resolve().parent  # not a fixed path: SimCraft builds each design in a copy
P = json.loads((HERE / "params.json").read_text())
a, b, w, t, rt, rh, d = (P[k] for k in ("leg_a", "leg_b", "width", "thickness", "rib_thickness", "rib_height", "hole_d"))
V = App.Vector

shape = Part.makeBox(a, w, t).fuse(Part.makeBox(t, w, b))
y = (w - rt) / 2
rib = Part.Face(Part.makePolygon([V(t, y, t), V(t + rh, y, t), V(t, y, t + rh), V(t, y, t)])).extrude(V(0, rt, 0))
shape = shape.fuse(rib)
for y in (w / 5, 4 * w / 5):
    shape = shape.cut(Part.makeCylinder(d / 2, t + 2, V(-1, y, b - 10), V(1, 0, 0)))
shape = shape.removeSplitter()
if not shape.isValid() or len(shape.Solids) != 1:
    raise ValueError("these dimensions do not give one solid")
shape.exportStep(str(HERE / "bracket.step"))
