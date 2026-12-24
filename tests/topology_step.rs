//! STEP solids of topology results: read back with the STEP importer and compared with the shape.

use serde_json::{Value, json};
use simcraft::batch::{Options, run};
use simcraft::session::{Shared, new_core};
use simcraft::step::{StepData, load_step_bodies};
use std::path::Path;

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(json!({"message": o.text}))
}
fn q(v: &Value, name: &str) -> f64 {
    v["quantities"].as_array().unwrap().iter().find(|x| x["name"] == json!(name)).unwrap_or_else(|| panic!("no {name} in {v}"))["value"].as_f64().unwrap()
}
fn read(p: &Path) -> Vec<StepData> {
    load_step_bodies(p.to_str().unwrap(), 1.0, [0.0; 3], None).unwrap()
}
/// 48 × 24 × 12 plate at 2 mm with an eye that is kept around its bolt hole.
fn plate() -> Shared {
    let c = new_core();
    let al = "Aluminum 6061-T6";
    call(&c, "add_box", json!({"name": "D", "size": [48, 24, 12], "material": al}));
    call(&c, "add_cylinder", json!({"name": "Eye", "base": [40, 12, 0], "radius": 6, "height": 12, "role": "keep", "material": al}));
    call(&c, "add_cylinder", json!({"name": "Bolt", "base": [40, 12, 0], "radius": 3, "height": 12, "operation": "subtract"}));
    call(&c, "set_mesh", json!({"element_size_mm": 2}));
    call(&c, "set_analysis", json!({"compute": "cpu"}));
    call(&c, "add_fixed_support", json!({"faces": ["D.xmin"]}));
    call(&c, "add_force", json!({"faces": ["Bolt.side"], "vector": [0, -300, 0]}));
    c
}
fn export(more: Value) -> (Value, Vec<StepData>, tempfile::TempDir) {
    let d = tempfile::tempdir().unwrap();
    let mut a = json!({"iterations": 20, "volume_fraction": 0.4, "step": true, "export_path": d.path().join("out.stl").to_string_lossy()});
    a.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
    let r = call(&plate(), "topology_optimize", a);
    let b = read(&d.path().join("out.step"));
    assert_eq!(r["step_path"], json!(d.path().join("out.step").to_string_lossy()), "{r}");
    assert_eq!(b.len(), 1, "one solid");
    let v = q(&r, "STEP: volume");
    assert!((b[0].volume_mm3 / v - 1.0).abs() < 0.01, "{} read, {v} written", b[0].volume_mm3);
    (r, b, d)
}
/// Radii of the true cylinders in the file.
fn radii(b: &StepData) -> Vec<f64> {
    b.faces.iter().filter(|f| f.name.contains("cylinder")).filter_map(|f| if let simcraft::step::StepSurfaceAnalytic::Cylinder { radius, .. } = f.analytic { Some(radius) } else { None }).collect()
}

#[test]
fn an_extruded_shape_is_lines_and_arcs() {
    let (r, b, _d) = export(json!({"manufacturing": {"process": "extrusion", "axis": "z"}}));
    assert!(b[0].faces.len() < 80, "{} faces", b[0].faces.len());
    let radii = radii(&b[0]);
    assert!(radii.iter().any(|x| (x - 3.0).abs() < 1e-6), "the bolt hole is exact: {radii:?}");
    assert!(radii.iter().any(|x| (x - 6.0).abs() < 1e-6), "so is the eye: {radii:?}");
    assert!((b[0].mesh.min[2]).abs() < 1e-9 && (b[0].mesh.max[2] - 12.0).abs() < 1e-9);
    // the solid behaves like the shape that was checked
    let (a, s) = (q(&r, "Largest movement"), q(&r, "STEP: Largest movement"));
    assert!((s / a - 1.0).abs() < 0.2, "{a} then {s}");
}

#[test]
fn a_free_shape_is_a_closed_solid_with_its_hole() {
    let (r, b, _d) = export(json!({"manufacturing": {"min_member_mm": 4}}));
    assert!(!simcraft::step::is_open_surface(&b[0].mesh.tris));
    assert!(radii(&b[0]).iter().any(|x| (x - 3.0).abs() < 1e-6), "the bolt hole is exact");
    let (a, s) = (q(&r, "Largest movement"), q(&r, "STEP: Largest movement"));
    assert!((s / a - 1.0).abs() < 0.2, "{a} then {s}");
}

#[test]
fn a_case_lists_the_solid_and_never_overwrites_an_input() {
    let d = tempfile::tempdir().unwrap();
    let case = json!({
        "id": "plate", "solve": false,
        "steps": [
            {"op": "add_box", "name": "D", "size": [24, 8, 12], "material": "Aluminum 6061-T6"},
            {"op": "set_mesh", "element_size_mm": 2}, {"op": "set_analysis", "compute": "cpu"},
            {"op": "add_fixed_support", "faces": ["bbox.xmin"]},
            {"op": "add_force", "faces": ["bbox.xmax"], "vector": [0, 0, -100]}
        ],
        "post": [{"op": "topology_optimize", "iterations": 10, "volume_fraction": 0.5, "step": true}]
    });
    let p = d.path().join("plate.json");
    std::fs::write(&p, case.to_string()).unwrap();
    let go = |p: std::path::PathBuf| run(&Options { case: p, out: d.path().join("out"), root: d.path().into(), gpu: false, scripts: false });
    let o = go(p);
    assert_eq!(o.exit_code, 0, "{}", o.result);
    assert!(o.result["files"].as_array().unwrap().contains(&json!("plate-topology.step")), "{}", o.result);
    let file = d.path().join("out/plate-topology.step");
    let before = std::fs::read(&file).unwrap();
    // the same case again, now starting from that file
    let mut again = case;
    again["steps"][0] = json!({"op": "import_step", "path": "out/plate-topology.step", "name": "D", "material": "Aluminum 6061-T6"});
    let p = d.path().join("again.json");
    std::fs::write(&p, again.to_string()).unwrap();
    let o = go(p);
    assert_eq!(o.exit_code, 2, "{}", o.result);
    assert!(o.result["error"].as_str().unwrap().contains("overwrite an input"), "{}", o.result);
    assert_eq!(std::fs::read(&file).unwrap(), before);
}

#[test]
fn an_export_never_replaces_the_imported_part() {
    let d = tempfile::tempdir().unwrap();
    let c = plate();
    call(&c, "topology_optimize", json!({"iterations": 5, "step": true, "export_path": d.path().join("part.stl").to_string_lossy()}));
    let part = d.path().join("part.step");
    let before = std::fs::read(&part).unwrap();
    let c = new_core();
    call(&c, "import_step", json!({"path": part.to_string_lossy(), "name": "P", "material": "Aluminum 6061-T6"}));
    call(&c, "set_mesh", json!({"element_size_mm": 2}));
    call(&c, "add_fixed_support", json!({"faces": ["bbox.xmin"]}));
    call(&c, "add_force", json!({"faces": ["bbox.xmax"], "vector": [0, -100, 0]}));
    let e = c.call("topology_optimize", &json!({"iterations": 5, "step": true, "export_path": d.path().join("part.stl").to_string_lossy()})).err().expect("refused");
    assert!(format!("{e:#}").contains("would overwrite"), "{e:#}");
    assert_eq!(std::fs::read(&part).unwrap(), before);
}
