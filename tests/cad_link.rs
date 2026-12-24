//! Studies over the dimensions of a linked CAD part (P3.6).
//!
//! `build.py` below stands in for FreeCAD: it writes an extruded outline as a STEP file, numbers the faces
//! differently above a height of 7 mm, and fails or hangs when asked to.

use serde_json::{Value, json};
use simcraft::batch::{self, Options};
use simcraft::cad::match_faces;
use simcraft::step::load_step_part;
use std::path::Path;

const BUILD: &str = r##"
import json, time
from pathlib import Path
H = Path(__file__).resolve().parent
P = json.loads((H / "params.json").read_text())
L, W, T, N = P["length"], P["width"], P["size"]["t"], P["notches"]
if P["fail"] == 1: raise SystemExit("no such part")
if P["fail"] == 2: raise SystemExit(0)
if P["fail"] == 3: time.sleep(60)
# outline in x-z with N notches in the top, extruded along y
pts = [(0, 0), (L, 0), (L, T)]
for i in reversed(range(N)):
    c = L * (i + 1) / (N + 1)
    pts += [(c + 1, T), (c + 1, T - 1), (c - 1, T - 1), (c - 1, T)]
pts += [(0, T)]
n = len(pts)
out = []
def e(s): out.append(s); return "#%d" % (len(out) + 9)
def tup(v): return "(" + ",".join("%.9f" % x for x in v) + ")"
V = [[e("VERTEX_POINT('',%s)" % e("CARTESIAN_POINT('',%s)" % tup((x, y, z)))) for x, z in pts] for y in (0, W)]
C = [[(x, y, z) for x, z in pts] for y in (0, W)]
def edge(a, b, va, vb):
    d = [q - p for p, q in zip(a, b)]; l = sum(x * x for x in d) ** .5
    v = e("VECTOR('',%s,1.)" % e("DIRECTION('',%s)" % tup([x / l for x in d])))
    return e("EDGE_CURVE('',%s,%s,%s,.T.)" % (va, vb, e("LINE('',%s,%s)" % (e("CARTESIAN_POINT('',%s)" % tup(a)), v))))
R = [[edge(C[k][i], C[k][(i + 1) % n], V[k][i], V[k][(i + 1) % n]) for i in range(n)] for k in (0, 1)]
S = [edge(C[0][i], C[1][i], V[0][i], V[1][i]) for i in range(n)]
def face(loop, p, nrm, ref):
    l = e("EDGE_LOOP('',(%s))" % ",".join(e("ORIENTED_EDGE('',*,*,%s,.%s.)" % x) for x in loop))
    ax = e("AXIS2_PLACEMENT_3D('',%s,%s,%s)" % (e("CARTESIAN_POINT('',%s)" % tup(p)), e("DIRECTION('',%s)" % tup(nrm)), e("DIRECTION('',%s)" % tup(ref))))
    return e("ADVANCED_FACE('',(%s),%s,.T.)" % (e("FACE_BOUND('',%s,.T.)" % l), e("PLANE('',%s)" % ax)))
F = [face([(R[0][i], "T") for i in range(n)], C[0][0], (0, -1, 0), (1, 0, 0)),
     face([(R[1][i], "F") for i in reversed(range(n))], C[1][0], (0, 1, 0), (1, 0, 0))]
for i in range(n):
    j = (i + 1) % n
    dx, dz = pts[j][0] - pts[i][0], pts[j][1] - pts[i][1]; l = (dx * dx + dz * dz) ** .5
    F.append(face([(R[0][i], "F"), (S[i], "T"), (R[1][i], "T"), (S[j], "F")], C[0][i], (dz / l, 0, -dx / l), (0, 1, 0)))
if T > 7: F = F[3:] + F[:3]
b = e("MANIFOLD_SOLID_BREP('Bar',%s)" % e("CLOSED_SHELL('',(%s))" % ",".join(F)))
u = [e("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))"), e("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))"), e("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())")]
ctx = e("(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((%s))REPRESENTATION_CONTEXT('',''))" % ",".join(u))
e("ADVANCED_BREP_SHAPE_REPRESENTATION('',(%s),%s)" % (b, ctx))
o = H.parent / "exports"; o.mkdir(exist_ok=True)
(o / "bar.step").write_text("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n"
    + "".join("#%d=%s;\n" % (i + 10, s) for i, s in enumerate(out)) + "ENDSEC;\nEND-ISO-10303-21;\n")
"##;

fn write(dir: &Path, name: &str, v: &Value) {
    std::fs::write(dir.join(name), v.to_string()).unwrap();
}

fn params(t: f64, notches: usize) -> Value {
    json!({"length": 40.0, "width": 10.0, "size": {"t": t}, "notches": notches, "fail": 0, "material": "aluminium"})
}

/// A project with its STEP file built for these numbers.
fn project(p: &Value) -> tempfile::TempDir {
    let d = tempfile::tempdir().unwrap();
    std::fs::create_dir_all(d.path().join("cad/src")).unwrap();
    std::fs::write(d.path().join("cad/src/build.py"), BUILD).unwrap();
    build(d.path(), p);
    d
}

fn build(dir: &Path, p: &Value) {
    write(&dir.join("cad/src"), "params.json", p);
    let o = std::process::Command::new("python3").arg(dir.join("cad/src/build.py")).output().unwrap();
    assert!(o.status.success(), "{}", String::from_utf8_lossy(&o.stderr));
}

/// A cantilever: held at x = 0, pulled down at the free end.
fn steps(more: &[Value]) -> Value {
    let mut s = vec![
        json!({"op": "import_step", "path": "cad/exports/bar.step", "name": "Bar", "material": "Aluminum 6061-T6"}),
        json!({"op": "set_mesh", "element_size_mm": 2}),
        json!({"op": "add_fixed_support", "faces": [{"body": "Bar", "normal": [-1, 0, 0], "centroid": [0, null, null]}]}),
        json!({"op": "add_force", "faces": [{"body": "Bar", "normal": [1, 0, 0], "centroid": [40, null, null]}], "vector": [0, 0, -50]}),
        link(),
    ];
    s.extend_from_slice(more);
    json!(s)
}

fn link() -> Value {
    json!({"op": "link_cad", "path": "cad/src/build.py", "params": "cad/src/params.json", "command": ["python3", "{source}"]})
}

fn run(dir: &Path, case: Value, scripts: bool) -> Value {
    write(dir, "case.json", &case);
    batch::run(&Options { case: dir.join("case.json"), out: dir.join("out"), root: dir.to_path_buf(), gpu: false, scripts }).result
}

fn tree(dir: &Path) -> Vec<(String, Vec<u8>)> {
    let mut v: Vec<_> = ["cad/src", "cad/exports"].iter().flat_map(|d| std::fs::read_dir(dir.join(d)).unwrap()).map(|e| e.unwrap().path()).map(|p| (p.to_string_lossy().to_string(), std::fs::read(&p).unwrap())).collect();
    v.sort();
    v
}

#[test]
fn faces_are_found_again_after_a_rebuild() {
    let load = |t: f64, n: usize| {
        let d = project(&params(t, n));
        load_step_part(&d.path().join("cad/exports/bar.step").to_string_lossy(), 0, 1.0, [0.0; 3]).unwrap()
    };
    let old = load(5.0, 1);
    // same numbering
    assert!(match_faces(&old, &load(6.5, 1)).iter().enumerate().all(|(i, m)| *m == Ok(i)));
    // other numbering: every face moves three places back
    let n = old.faces.len();
    let got = match_faces(&old, &load(9.0, 1));
    assert_eq!(got, (0..n).map(|i| Ok((i + n - 3) % n)).collect::<Vec<_>>());
    // two notches more: the ends, sides and bottom are certain, the one notch floor is not
    let got = match_faces(&old, &load(5.0, 3));
    assert_eq!(got[..4], [Ok(0), Ok(1), Ok(2), Ok(3)]);
    assert!(got[3 + 1 + 1..].iter().any(|m| m.is_err()), "{got:?}");
}

#[test]
fn a_study_rebuilds_the_part_and_keeps_loads_on_their_faces() {
    let d = project(&params(5.0, 0));
    let before = tree(d.path());
    let study = json!({"op": "run_parameter_study", "parameters": [{"target": "cad.size.t", "min": 4, "max": 10, "steps": 3}], "responses": ["mass", "max:total_deformation"]});
    let r = run(d.path(), json!({"id": "bar", "steps": steps(&[study, json!({"op": "apply_design", "run": 3})])}), true);
    assert_eq!(r["status"], "pass", "{}", r["error"]);
    assert_eq!(tree(d.path()), before, "the project was changed");
    let runs = r["study"]["runs"].as_array().unwrap();
    assert_eq!(runs.len(), 3);
    for x in runs {
        let (t, mass, move_) = (x["cad.size.t"].as_f64().unwrap(), x["mass"].as_f64().unwrap(), x["max:total_deformation"].as_f64().unwrap());
        // exact mass, not the mesh's
        assert!((mass / (40.0 * 10.0 * t * 2.7e-6) - 1.0).abs() < 1e-6, "{x}");
        // Timoshenko beam; at 10 mm the file numbers its faces differently
        let (e, i, a) = (68900.0, 10.0 * t.powi(3) / 12.0, 10.0 * t);
        let want = 50.0 * 40f64.powi(3) / (3.0 * e * i) + 50.0 * 40.0 / (5.0 / 6.0 * a * e / 2.66);
        assert!((move_ / want - 1.0).abs() < 0.08, "{x}: expected {want}");
    }
    // the chosen design: in the model, solved, and on disk with its numbers
    assert!((r["fields"]["total_deformation"]["max"].as_f64().unwrap() / runs[2]["max:total_deformation"].as_f64().unwrap() - 1.0).abs() < 1e-6);
    assert_eq!(r["design"]["values"]["cad.size.t"], 10.0);
    assert_eq!(r["files"], json!(["bar-design/bar.step", "bar-design/params.json"]));
    let p: Value = serde_json::from_slice(&std::fs::read(d.path().join("out/bar-design/params.json")).unwrap()).unwrap();
    assert_eq!((&p["size"]["t"], &p["length"], &p["material"], p["notches"].is_u64()), (&json!(10.0), &json!(40.0), &json!("aluminium"), true));
    // everything the result depends on, and nothing it wrote
    let inputs: Vec<&String> = r["inputs"].as_object().unwrap().keys().collect();
    assert_eq!(inputs, ["cad/exports/bar.step", "cad/src/build.py", "cad/src/params.json", "case.json"]);
}

#[test]
fn both_optimisers_find_the_thinnest_bar_that_holds() {
    let d = project(&params(8.0, 0));
    // deflection ∝ 1/t³ (and some shear): the limit is met from about 6 mm
    let goal = json!({"response": "mass"});
    let limit = json!([{"response": "max:total_deformation", "op": "<=", "value": 0.09}]);
    let par = json!([{"target": "cad.size.t", "min": 3, "max": 10, "round_to": 0.5}]);
    for (tool, budget) in [("surrogate_optimize", "max_solves"), ("optimize_design", "max_evaluations")] {
        let r = run(d.path(), json!({"id": "bar", "solve": false, "steps": steps(&[json!({"op": tool, "parameters": par, "objective": goal, "constraints": limit, budget: 25})])}), true);
        assert_eq!(r["status"], "pass", "{}", r["error"]);
        let st = &r["study"];
        let runs = st["runs"].as_array().unwrap();
        let mut seen: Vec<f64> = runs.iter().map(|x| x["cad.size.t"].as_f64().unwrap()).collect();
        assert!(seen.iter().all(|t| (t * 2.0).fract() == 0.0), "{tool}: {seen:?}");
        let best = &runs[st["best_run"].as_u64().unwrap() as usize - 1];
        seen.sort_by(f64::total_cmp);
        let n = seen.len();
        seen.dedup();
        assert_eq!(seen.len(), n, "{tool} solved a design twice");
        assert_eq!(best["cad.size.t"], 6.0, "{tool}: {}", st["message"]);
    }
}

#[test]
fn failed_builds_are_failed_designs() {
    let d = project(&params(5.0, 0));
    // 0 builds; 1 ends with an error; 2 writes no file although the project has an old one
    let study = json!({"op": "run_parameter_study", "parameters": [{"target": "cad.fail", "min": 0, "max": 2, "steps": 3}], "responses": ["mass"]});
    let r = run(d.path(), json!({"id": "bar", "solve": false, "steps": steps(&[study])}), true);
    let e = |i: usize| r["study"]["runs"][i]["error"].as_str().unwrap_or("").to_string();
    assert_eq!(e(0), "", "{r}");
    assert!(e(1).contains("no such part"), "{}", e(1));
    assert!(e(2).contains("did not write exports/bar.step"), "{}", e(2));
    // none works: say why at once
    let opt = json!({"op": "surrogate_optimize", "parameters": [{"target": "cad.fail", "min": 1, "max": 2, "round_to": 1}], "objective": {"response": "mass"}});
    let r = run(d.path(), json!({"id": "bar", "steps": steps(&[opt])}), true);
    assert_eq!(r["status"], "error");
    assert!(r["error"].as_str().unwrap().contains("none of the first 2 designs"), "{}", r["error"]);
}

#[test]
fn a_slow_build_is_stopped() {
    let mut p = params(5.0, 0);
    let d = project(&p);
    p["fail"] = json!(3);
    write(&d.path().join("cad/src"), "params.json", &p);
    let mut l = link();
    l["timeout_s"] = json!(1);
    let t = std::time::Instant::now();
    let r = run(d.path(), json!({"id": "bar", "steps": [{"op": "import_step", "path": "cad/exports/bar.step"}, l]}), true);
    assert!(r["error"].as_str().unwrap().contains("stopped after 1 s"), "{}", r["error"]);
    assert!(t.elapsed().as_secs() < 10);
}

#[test]
fn scripts_need_permission_and_an_up_to_date_part() {
    let d = project(&params(5.0, 0));
    let r = run(d.path(), json!({"id": "bar", "steps": steps(&[])}), false);
    assert!(r["error"].as_str().unwrap().contains("--allow-scripts"), "{}", r["error"]);
    // an old STEP file
    write(&d.path().join("cad/src"), "params.json", &params(5.5, 0));
    let r = run(d.path(), json!({"id": "bar", "steps": steps(&[])}), true);
    assert!(r["error"].as_str().unwrap().contains("build it again"), "{}", r["error"]);

    // a project file may name a script, but opening it is no permission to run it
    build(d.path(), &params(5.0, 0));
    let at = |p: &str| d.path().join(p).to_string_lossy().to_string();
    let study = json!({"parameters": [{"target": "cad.size.t", "min": 4, "max": 6}], "responses": ["mass"], "samples": 2});
    let c = simcraft::session::new_core();
    c.allow_scripts();
    c.call("import_step", &json!({"path": at("cad/exports/bar.step"), "name": "Bar"})).unwrap();
    c.call("link_cad", &json!({"path": at("cad/src/build.py"), "params": at("cad/src/params.json"), "command": ["python3", "{source}"]})).unwrap();
    c.call("run_parameter_study", &study).unwrap();
    c.call("save_project", &json!({"path": at("bar.simcraft")})).unwrap();
    let other = simcraft::session::new_core();
    other.call("open_project", &json!({"path": at("bar.simcraft")})).unwrap();
    let e = other.call("run_parameter_study", &study).err().unwrap().to_string();
    assert!(e.contains("permission"), "{e}");
    // a source that changed since
    write(&d.path().join("cad/src"), "params.json", &params(6.0, 0));
    let e = c.call("run_parameter_study", &study).err().unwrap().to_string();
    assert!(e.contains("changed since"), "{e}");
}

#[test]
fn a_loaded_face_that_is_gone_fails_the_design() {
    let d = project(&params(5.0, 1));
    let floor = json!({"op": "add_pressure", "faces": [{"body": "Bar", "normal": [0, 0, 1], "centroid": [20, null, 4]}], "value_mpa": 1});
    let study = json!({"op": "run_parameter_study", "parameters": [{"target": "cad.notches", "min": 0, "max": 1, "steps": 2, "round_to": 1}], "responses": ["mass"]});
    let r = run(d.path(), json!({"id": "bar", "solve": false, "steps": steps(&[floor, study])}), true);
    let runs = &r["study"]["runs"];
    let e = runs[0]["error"].as_str().unwrap();
    assert!(e.contains("carries a load") || e.contains("became one face"), "{e}");
    assert!(runs[1]["error"].is_null(), "{r}");
}

/// The real thing: a build script and a document in FreeCAD. `cargo test -- --ignored` with FreeCAD installed.
#[test]
#[ignore = "needs FreeCAD"]
fn freecad_rebuilds_a_script_and_a_document() {
    let d = tempfile::tempdir().unwrap();
    let root = std::fs::canonicalize(d.path()).unwrap();
    for f in ["build.py", "params.json"] {
        std::fs::copy(Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/tuned_bracket").join(f), root.join(f)).unwrap();
    }
    std::fs::write(
        root.join("doc.py"),
        r#"
import os
import FreeCAD as App
d = App.newDocument("plate")
s = d.addObject("Spreadsheet::Sheet", "Dims")
for i, (n, v) in enumerate([("thickness", "=5 mm"), ("length", "=6 cm"), ("double", "=thickness * 2")]):
    s.set(f"B{i + 1}", v); s.setAlias(f"B{i + 1}", n)
d.recompute()
b = d.addObject("Part::Box", "Plate"); b.Width = 20
b.setExpression("Length", "Dims.length"); b.setExpression("Height", "Dims.thickness")
d.recompute()
d.saveAs(os.path.join(os.path.dirname(os.path.abspath(__file__)), "plate.FCStd"))
"#,
    )
    .unwrap();
    let mut w = simcraft::cad::freecad().unwrap();
    if w[0].ends_with("flatpak") {
        w.insert(2, format!("--filesystem={}", root.display()));
    }
    for f in ["build.py", "doc.py"] {
        let o = std::process::Command::new(&w[0]).args(&w[1..]).arg(root.join(f)).stdin(std::process::Stdio::null()).output().unwrap();
        assert!(!String::from_utf8_lossy(&o.stdout).contains("Exception"), "{}", String::from_utf8_lossy(&o.stdout));
    }
    let study = |t: &str| json!({"op": "run_parameter_study", "parameters": [{"target": t, "min": 3, "max": 6, "steps": 2}], "responses": ["mass", "volume"]});
    let r = run(&root, json!({"id": "s", "solve": false, "steps": [{"op": "import_step", "path": "bracket.step"}, {"op": "add_fixed_support", "faces": [{"normal": [-1, 0, 0]}]}, {"op": "link_cad", "path": "build.py", "params": "params.json"}, study("cad.thickness")]}), true);
    assert_eq!(r["status"], "pass", "{}", r["error"]);
    assert!(r["study"]["runs"][1]["volume"].as_f64() > r["study"]["runs"][0]["volume"].as_f64());
    // a document needs no permission and no STEP file; computed cells are no parameters
    let r = run(&root, json!({"id": "d", "solve": false, "steps": [{"op": "link_cad", "path": "plate.FCStd"}, {"op": "add_fixed_support", "faces": [{"normal": [-1, 0, 0]}]}, study("cad.Dims.thickness"), {"op": "apply_design", "run": 1}]}), false);
    assert_eq!(r["status"], "pass", "{}", r["error"]);
    assert!((r["study"]["runs"][0]["volume"].as_f64().unwrap() - 3600.0).abs() < 1e-3, "{}", r["study"]);
    assert_eq!(r["files"], json!(["d.step", "d-design/d.step", "d-design/plate.FCStd"]));
    let r = run(&root, json!({"id": "x", "steps": [{"op": "link_cad", "path": "plate.FCStd"}, {"op": "add_fixed_support", "faces": [{"normal": [-1, 0, 0]}]}, study("cad.Dims.double")]}), false);
    assert!(r["error"].as_str().unwrap().contains("no parameter 'Dims.double'"), "{}", r["error"]);
}
