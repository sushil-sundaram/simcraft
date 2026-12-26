//! The benchmark suite itself: well-formed cases, comparison template, report rendering and the accuracy page.
use serde_json::json;
use simcraft::bench;

#[test]
fn cases_are_well_formed() {
    let cases = bench::cases();
    let mut ids = std::collections::HashSet::new();
    for c in &cases {
        assert!(ids.insert(c.id), "duplicate case id {}", c.id);
        assert!(!c.sizes.is_empty() && !c.metrics.is_empty() && !c.source.is_empty(), "{}", c.id);
        for m in &c.metrics {
            assert!(m.reference.is_finite() && m.tol > 0.0, "{}", m.id);
            assert!(ids.insert(m.id), "duplicate metric id {}", m.id);
        }
    }
    assert!(cases.len() >= 27, "{} cases", cases.len());
    assert!(cases.iter().filter(|c| c.quick).count() >= 15);
    // the comparison template lists every metric
    let t = bench::template();
    for c in &cases {
        for m in &c.metrics {
            assert!(t.get(m.id).is_some(), "template misses {}", m.id);
        }
    }
}

#[test]
fn report_renders_with_another_solver() {
    let r = json!({
        "simcraft_version": "test", "mode": "full", "seconds": 1.0, "passed": 1, "failed": 0, "machine": {"cpu": "x", "threads": 4},
        "other_solver_name": "Ansys",
        "cases": [{"id": "cantilever", "group": "Structural", "title": "Cantilever", "source": "beam theory", "size_unit": "mm",
            "runs": [{"size": 2.0}, {"size": 1.0}],
            "metrics": [{"id": "cantilever.tip", "title": "tip", "unit": "mm", "reference": 1.0, "tolerance": 0.02, "value": 1.005, "error": 0.005, "pass": true,
                "points": [{"size": 2.0, "value": 1.03, "error": 0.03, "dofs": 1000, "seconds": 0.1}, {"size": 1.0, "value": 1.005, "error": 0.005, "dofs": 8000, "seconds": 0.3}],
                "other_solver": {"value": 1.002, "dofs": 5000}}]}]
    });
    let h = bench::html(&r);
    assert!(h.contains("<svg") && h.contains("PASS") && h.contains("Ansys: 1.002 mm (0.20 % error, 5000 unknowns)"), "{}", &h[..h.len().min(400)]);
}

/// The accuracy page: every value with its source, failures marked, and what is known to be wrong said first.
#[test]
fn accuracy_page_lists_values_and_misses() {
    let metric = |title: &str, value: Option<f64>, error: Option<f64>, pass: bool| json!({"title": title, "unit": "mm", "reference": 2.0, "tolerance": 0.05, "absolute": false, "value": value, "error": error, "pass": pass});
    let r = json!({
        "simcraft_version": "9.9", "commit": "abc", "date": "2026-12-26", "mode": "full", "passed": 1, "failed": 2, "machine": {"cpu": "x", "os": "linux"},
        "cases": [
            {"id": "a", "group": "Structural", "title": "Beam | end load", "source": "theory", "metrics": [metric("tip", Some(2.02), Some(0.01), true), metric("root", Some(3.0), Some(0.5), false)]},
            {"id": "b", "group": "Thermal", "title": "Rod", "source": "test", "metrics": [metric("heat", None, None, false)]},
        ]
    });
    let m = bench::markdown(&r);
    assert!(m.contains("SimCraft 9.9 (abc)") && m.contains("## Structural") && m.contains("## Thermal"), "{m}");
    assert!(m.contains("| Beam \\| end load: tip | 2 mm | 2.02 mm | 1.0 % | 5 % |"), "{m}");
    assert!(m.contains("**50.0 %, outside**") && m.contains("**no result**"), "{m}");
    assert!(m.contains("1 of 3"), "{m}");
    let (known, first) = (m.find("## Known differences").unwrap(), m.find("## Structural").unwrap());
    assert!(known < first && m[known..first].contains("22 %"));
}

/// The page in the repository is made by `simcraft bench`; it must list every case.
#[test]
fn accuracy_page_in_the_repository_is_complete() {
    let page = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/docs/ACCURACY.md")).unwrap();
    let known = |m: &str| m.split("## Known differences").nth(1).unwrap().split("\n## ").next().unwrap().trim().to_string();
    assert_eq!(known(&page), known(&bench::markdown(&json!({}))), "the remarks on docs/ACCURACY.md are not those of the program");
    for c in bench::cases() {
        assert!(page.contains(&c.title.replace('|', "\\|")), "docs/ACCURACY.md misses '{}': run simcraft bench and copy bench.md there", c.title);
    }
}
