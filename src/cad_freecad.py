# Runs inside FreeCAD (headless), started by SimCraft. Reads job.json next to this file:
#   file: document to open; values: {parameter: number}; object: what to export (optional);
#   step / save: files to write (optional). Writes reply.json: {params, object, error}.
import json
import os
import traceback

import FreeCAD as App
import Part

HERE = os.path.dirname(os.path.abspath(__file__))
FEATURE = ("App::PropertyLength", "App::PropertyDistance", "App::PropertyAngle", "App::PropertyQuantityConstraint", "App::PropertyIntegerConstraint", "App::PropertyFloatConstraint")
SETTING = FEATURE + ("App::PropertyFloat", "App::PropertyInteger", "App::PropertyArea", "App::PropertyVolume")


def number(v):
    if isinstance(v, bool):
        return None
    if isinstance(v, (int, float)):
        return float(v)
    v = getattr(v, "Value", None)
    return float(v) if isinstance(v, (int, float)) else None


def parameters(doc):
    """{name: (value, setter)} of every number that is typed in, not computed."""
    labels = [o.Label for o in doc.Objects]
    out = {}

    def add(name, value, setter):
        if value is not None and name not in out:
            out[name] = (value, setter)

    for o in doc.Objects:
        name = o.Label if labels.count(o.Label) == 1 else o.Name
        driven = {e[0].lstrip(".") for e in getattr(o, "ExpressionEngine", [])}
        if o.TypeId == "Spreadsheet::Sheet":
            for cell in o.getNonEmptyCells() if hasattr(o, "getNonEmptyCells") else o.getUsedCells():
                alias = o.getAlias(cell)
                if not alias:
                    continue
                text = o.getContents(cell).lstrip("=").strip()
                try:
                    q = App.Units.Quantity(text)  # a plain number with or without a unit; formulas fail
                except Exception:
                    continue
                unit = text.lstrip("+-0123456789.eE ").strip() if q.Unit != App.Units.Unit() else ""
                one = App.Units.Quantity("1 " + unit).Value if unit else 1.0
                add(f"{name}.{alias}", q.Value, lambda v, o=o, c=cell, u=unit, k=one: o.set(c, f"={v / k!r} {u}".strip()))
        elif o.TypeId == "App::VarSet":
            for p in o.PropertiesList:
                if o.getTypeIdOfProperty(p) in SETTING and p not in driven and o.getGroupOfProperty(p) != "":
                    add(f"{name}.{p}", number(getattr(o, p)), lambda v, o=o, p=p: put(o, p, v))
        else:
            if o.TypeId.startswith("Sketcher::"):
                for i, c in enumerate(o.Constraints):
                    if c.Name and c.Driving and f"Constraints.{c.Name}" not in driven and f"Constraints[{i}]" not in driven:
                        deg = c.Type == "Angle"
                        value = o.getDatum(i)
                        add(f"{name}.{c.Name}", number(value), lambda v, o=o, i=i, d=deg: o.setDatum(i, App.Units.Quantity(f"{v!r} {'deg' if d else 'mm'}")))
                continue
            if not hasattr(o, "Shape") or o.TypeId.startswith("App::"):
                continue
            for p in o.PropertiesList:
                if o.getTypeIdOfProperty(p) in FEATURE and p not in driven and "ReadOnly" not in o.getEditorMode(p) and "Hidden" not in o.getEditorMode(p):
                    v = number(getattr(o, p))
                    if v:
                        add(f"{name}.{p}", v, lambda v, o=o, p=p: put(o, p, v))
    return out


def put(o, p, v):
    whole = "Integer" in o.getTypeIdOfProperty(p)
    if whole and v != round(v):
        raise ValueError(f"{o.Label}.{p} must be a whole number, not {v} (use round_to: 1)")
    setattr(o, p, int(v) if whole else v)


def solids(o):
    try:
        s = Part.getShape(o)
        return s if s.Solids else None
    except Exception:
        return None


def pick(doc, wanted):
    if wanted:
        o = doc.getObject(wanted) or next(iter(doc.getObjectsByLabel(wanted)), None)
        if o is None:
            raise ValueError(f"no object '{wanted}' in the document; it has: {', '.join(x.Label for x in doc.Objects)}")
        if solids(o) is None:
            raise ValueError(f"object '{wanted}' is not a solid")
        return o
    inside = {m.Name for o in doc.Objects if o.TypeId == "PartDesign::Body" for m in o.Group}
    found = [o for o in doc.Objects if o.Name not in inside and hasattr(o, "Shape") and solids(o)
             and not any(solids(i) for i in o.InList if i.TypeId != "App::Part" and hasattr(i, "Shape"))]
    if len(found) != 1:
        raise ValueError("say which 'object' to use: " + (", ".join(o.Label for o in found) or "the document has no solid"))
    return found[0]


def work(job):
    doc = App.openDocument(job["file"], True)
    params = parameters(doc)
    for k, v in job.get("values", {}).items():
        if k not in params:
            raise ValueError(f"parameter '{k}' is not in the document any more")
        if abs(params[k][0] - v) > 1e-12 * max(1.0, abs(v)):
            params[k][1](v)
    for _ in range(3):
        doc.recompute()
        if not any("Touched" in o.State for o in doc.Objects):
            break
    broken = [f"{o.Label}: {o.getStatusString()}" for o in doc.Objects if "Invalid" in o.State or "Error" in o.State]
    if broken:
        raise ValueError("FreeCAD could not rebuild " + "; ".join(broken))
    o = pick(doc, job.get("object"))
    shape = solids(o)
    if shape is None or not shape.isValid():
        raise ValueError(f"'{o.Label}' is not a valid solid with these values")
    if job.get("step"):
        shape.exportStep(job["step"])
    if job.get("save"):
        doc.saveCopy(job["save"])
    return {"params": {k: v[0] for k, v in parameters(doc).items()}, "object": o.Name}


try:
    with open(os.path.join(HERE, "job.json"), encoding="utf-8") as f:
        reply = work(json.load(f))
except Exception as e:
    reply = {"error": str(e) or type(e).__name__, "trace": traceback.format_exc()}
with open(os.path.join(HERE, "reply.json"), "w", encoding="utf-8") as f:
    json.dump(reply, f)
