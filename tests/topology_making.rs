//! Manufacturing limits in topology optimisation. The rules are checked here on the exported STL with
//! plain code of their own, not with the optimiser's.

use serde_json::{Value, json};
use simcraft::batch::{Options, run};
use simcraft::session::{Shared, new_core};
use std::collections::HashSet;

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(json!({"message": o.text}))
}
fn err(c: &Shared, tool: &str, a: Value) -> String {
    format!("{:#}", c.call(tool, &a).err().unwrap_or_else(|| panic!("{tool} should fail")))
}
fn topo(c: &Shared, mut a: Value) -> (Value, tempfile::TempDir) {
    let d = tempfile::tempdir().unwrap();
    a["export_path"] = json!(d.path().join("out.stl").to_string_lossy());
    (call(c, "topology_optimize", a), d)
}
fn q(v: &Value, name: &str) -> f64 {
    v["quantities"].as_array().unwrap().iter().find(|x| x["name"] == json!(name)).unwrap_or_else(|| panic!("no {name} in {}", v["quantities"]))["value"].as_f64().unwrap()
}
fn limit<'a>(v: &'a Value, name: &str) -> &'a Value {
    v["limits"].as_array().unwrap().iter().find(|x| x["name"] == json!(name)).unwrap_or_else(|| panic!("no {name} in {}", v["limits"]))
}

/// 54 × 18 × 36 block at 3 mm held at x = 0, with a loaded pad at half height.
fn bracket() -> Shared {
    let c = new_core();
    call(&c, "add_box", json!({"name": "D", "size": [54, 18, 36], "material": "Aluminum 6061-T6"}));
    call(&c, "add_box", json!({"name": "Pad", "min": [54, 6, 15], "size": [3, 6, 6], "role": "keep"}));
    call(&c, "set_mesh", json!({"element_size_mm": 3}));
    call(&c, "set_analysis", json!({"compute": "cpu"}));
    call(&c, "add_fixed_support", json!({"faces": ["D.xmin"]}));
    call(&c, "add_force", json!({"faces": ["Pad.xmax"], "vector": [0, 0, -500]}));
    c
}
type Cells = HashSet<[i64; 3]>;
/// Cells of 3 mm that the exported file fills.
fn cells(dir: &tempfile::TempDir) -> Cells {
    let o = new_core();
    call(&o, "import_stl", json!({"path": dir.path().join("out.stl"), "name": "P"}));
    call(&o, "set_mesh", json!({"element_size_mm": 3}));
    let m = o.session.lock().unwrap().ensure_plain_mesh().unwrap();
    m.elem_cell.iter().map(|c| std::array::from_fn(|k| (m.origin[k] / 3.0).round() as i64 + c[k] as i64)).collect()
}
/// Pad and supported face: they stay whatever the rule.
fn fixed(c: &[i64; 3]) -> bool {
    c[0] == 0 || c[0] == 18
}
fn made(m: Value) -> (Value, Cells) {
    let (r, d) = topo(&bracket(), json!({"iterations": 25, "volume_fraction": 0.3, "manufacturing": m}));
    assert_eq!(q(&r, "Limits not met"), 0.0, "{r}");
    assert_eq!(q(&r, "Connected pieces"), 1.0, "{r}");
    let c = cells(&d);
    assert!(c.len() > 200 && c.len() < 900, "{}", c.len());
    (r, c)
}

#[test]
fn printed_shapes_rest_on_the_layer_below() {
    for (dir, a, s) in [("+z", 2, 1), ("-z", 2, -1), ("+x", 0, 1)] {
        let (_, c) = made(json!({"process": "fdm", "direction": dir}));
        let bed = c.iter().map(|p| p[a] * s).min().unwrap();
        for p in c.iter().filter(|p| p[a] * s > bed && !fixed(p)) {
            let ok = [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)].iter().any(|(i, j)| {
                let mut b = *p;
                b[a] -= s;
                b[(a + 1) % 3] += i;
                b[(a + 2) % 3] += j;
                c.contains(&b)
            });
            assert!(ok, "{dir}: nothing holds {p:?}");
        }
    }
    // without the rule the same bracket would not print
    let (r, d) = topo(&bracket(), json!({"iterations": 25, "volume_fraction": 0.3}));
    assert!(r["limits"].as_array().is_none_or(|l| l.is_empty()));
    let c = cells(&d);
    assert!(c.iter().any(|p| p[2] > 0 && !fixed(p) && [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)].iter().all(|(i, j)| !c.contains(&[p[0] + i, p[1] + j, p[2] - 1]))));
}

#[test]
fn milled_shapes_are_open_to_a_tool() {
    // from both sides along y: whatever is empty is empty all the way to one side
    let (_, c) = made(json!({"process": "milling", "directions": ["+y", "-y"]}));
    for x in 0..18 {
        for z in 0..12 {
            let y: Vec<i64> = (0..6).filter(|&y| c.contains(&[x, y, z])).collect();
            assert!(y.windows(2).all(|w| w[1] == w[0] + 1), "undercut at {x}, {z}: {y:?}");
        }
    }
    // from above only: no roofs
    let (_, c) = made(json!({"process": "milling", "directions": ["+z"], "tool_diameter_mm": 6}));
    assert!(c.iter().filter(|p| p[2] > 0 && p[0] < 18).all(|p| c.contains(&[p[0], p[1], p[2] - 1])));
}

#[test]
fn profiles_and_sheets_are_constant_through_their_depth() {
    let (_, c) = made(json!({"process": "extrusion", "axis": "y"}));
    assert!(c.iter().filter(|p| p[0] < 18).all(|p| (0..6).all(|y| c.contains(&[p[0], y, p[2]]))));
    // the sheet is where the pad is: y = 6 to 12 mm
    let (r, d) = topo(&bracket(), json!({"iterations": 25, "volume_fraction": 0.4, "manufacturing": {"process": "sheet", "axis": "y", "thickness_mm": 6}}));
    assert_eq!(q(&r, "Limits not met"), 0.0, "{r}");
    let c = cells(&d);
    assert!(c.iter().all(|p| (2..4).contains(&p[1]) && c.contains(&[p[0], 5 - p[1], p[2]])), "{c:?}");
}

#[test]
fn members_are_neither_thin_nor_thick() {
    let r = made(json!({"min_member_mm": 6, "max_member_mm": 12})).0;
    assert!(limit(&r, "Thinnest member")["value"].as_f64().unwrap() >= 6.0);
    let v = limit(&r, "Thickest member")["value"].as_f64().unwrap();
    assert!(v <= 12.0, "{v}");
    // a plain run has a thicker member than 9 mm; asked for, there is none
    let r = made(json!({"max_member_mm": 9})).0;
    assert!(limit(&r, "Thickest member")["value"].as_f64().unwrap() <= 9.0);
}

#[test]
fn rules_and_limits_hold_together() {
    let m = json!({"process": "fdm", "min_member_mm": 6});
    let lim = json!({"displacement": [{"faces": ["Pad.xmax"], "max_mm": 0.15}]});
    let r = topo(&bracket(), json!({"iterations": 30, "limits": lim, "manufacturing": m})).0;
    assert_eq!(r["limits"].as_array().unwrap().len(), 4);
    assert_eq!(q(&r, "Limits not met"), 0.0, "{r}");
    assert!(q(&r, "Kept material (ρ ≥ 0.5)") < 70.0, "{r}");
}

/// A keep-out in the middle: the tool needs a way to it, a profile has to leave it out everywhere.
#[test]
fn keep_outs_are_opened_to_the_tool() {
    let with_hole = |at: [i64; 3], size: [i64; 3], m: Value| {
        let c = bracket();
        call(&c, "add_box", json!({"name": "Cable", "min": at, "size": size, "role": "keep_out"}));
        let d = tempfile::tempdir().unwrap();
        c.call("topology_optimize", &json!({"iterations": 15, "volume_fraction": 0.4, "manufacturing": m, "export_path": d.path().join("out.stl")})).map(|_| cells(&d)).map_err(|e| format!("{e:#}"))
    };
    let c = with_hole([24, 6, 12], [6, 6, 6], json!({"process": "milling", "directions": ["+z"]})).unwrap();
    assert!((2..12).all(|z| z < 4 || !c.contains(&[8, 2, z])));
    let c = with_hole([24, 6, 12], [6, 6, 6], json!({"process": "extrusion", "axis": "y"})).unwrap();
    assert!((0..6).all(|y| !c.contains(&[8, y, 4])));
    // under the supported face's elements there is no way in from above
    let e = with_hole([0, 6, 12], [6, 6, 6], json!({"process": "milling", "directions": ["+z"]})).unwrap_err();
    assert!(e.contains("cannot be milled free from +z"), "{e}");
}

#[test]
fn bad_input_is_refused_before_iterating() {
    let c = bracket();
    let mirror = |a: &str| json!([{"axis": a, "at": 18}]);
    for (m, more, want) in [
        (json!({"process": "casting"}), Value::Null, "must be fdm, sls"),
        (json!({"process": "sls", "direction": "+z"}), Value::Null, "has no 'direction'"),
        (json!({"process": "fdm", "direction": "up"}), Value::Null, "a direction must be"),
        (json!({"process": "fdm", "max_overhang_deg": 10}), Value::Null, "measured from the vertical"),
        (json!({"process": "fdm"}), mirror("z"), "across the build direction"),
        (json!({"process": "milling"}), Value::Null, "needs directions"),
        (json!({"process": "milling", "directions": []}), Value::Null, "needs directions"),
        (json!({"process": "milling", "directions": ["+z"]}), mirror("z"), "from both sides"),
        (json!({"process": "extrusion"}), Value::Null, "needs \"axis\""),
        (json!({"process": "sheet", "axis": "y"}), Value::Null, "needs thickness_mm"),
        (json!({"process": "sheet", "axis": "y", "thickness_mm": 4}), Value::Null, "whole number"),
        (json!({"process": "sheet", "axis": "y", "thickness_mm": 3}), Value::Null, "more than one 3 mm sheet"),
        (json!({"process": "sheet", "axis": "y", "thickness_mm": 6, "at_mm": 0}), Value::Null, "not wholly in the sheet"),
        (json!({"min_member_mm": 4}), Value::Null, "needs elements of 2.000 mm"),
        (json!({"min_member_mm": 9, "max_member_mm": 10}), Value::Null, "at least one element larger"),
        (json!({"min_member_mm": "6"}), Value::Null, "must be a number"),
    ] {
        let mut a = json!({"manufacturing": m});
        if !more.is_null() {
            a["mirror"] = more;
        }
        let e = err(&c, "topology_optimize", a.clone());
        assert!(e.contains(want), "{a}: {e}");
    }
}

/// The printed bracket of the user guide, as shipped.
#[test]
fn the_printed_example_passes_its_own_checks() {
    let d = tempfile::tempdir().unwrap();
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let o = run(&Options { case: root.join("examples/gen_printed.yaml"), out: d.path().into(), root: root.into(), gpu: false, scripts: false });
    assert_eq!(o.exit_code, 0, "{}", o.result);
    let names: Vec<&str> = o.result["checks"].as_array().unwrap().iter().map(|c| c["name"].as_str().unwrap()).collect();
    assert!(names.contains(&"limit: Material printed over nothing") && names.contains(&"limit: Thinnest member"), "{names:?}");
}

/// Following the rules is not enough: the load must still have a real way to the support.
#[test]
fn rules_do_not_leave_a_load_hanging_by_a_corner() {
    let plain = topo(&bracket(), json!({"volume_fraction": 0.3, "manufacturing": {"process": "sls"}})).0;
    for m in [json!({"process": "fdm", "min_member_mm": 6}), json!({"process": "extrusion", "axis": "y", "min_member_mm": 6}), json!({"process": "milling", "directions": ["+y", "-y"], "min_member_mm": 6})] {
        let r = topo(&bracket(), json!({"volume_fraction": 0.3, "manufacturing": m})).0;
        assert_eq!(q(&r, "Limits not met"), 0.0, "{r}");
        let (a, b) = (q(&r, "Largest movement"), q(&plain, "Largest movement"));
        assert!(a < 3.0 * b, "{m}: {a} mm, without the rule {b} mm");
    }
}
