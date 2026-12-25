//! Strength of printed parts by layer direction. A printed part is strongest along its layers and weakest between them.
//! With a build direction on the body and a strength along the layers on the material, a point fails when the von Mises
//! stress reaches the strength along the layers, or when tension across and shear along a layer boundary open it:
//! (σₙ⁺/Z)² + (τ/S)² = 1, the quadratic delamination rule for laminates. Without either, the material's strength
//! (for printed materials the weakest one) counts in every direction.

use anyhow::{Result, anyhow, bail};
use rayon::prelude::*;
use serde_json::{Value, json};

use crate::geometry::V3;
use crate::material::Material;
use crate::mesh::Mesh;
use crate::model::Model;
use crate::results::safety_factor;

/// Strengths of a layered material [MPa] and the unit normal of its layers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Layers {
    pub normal: V3,
    pub along: f64,
    pub across: f64,
    pub shear: f64,
}

pub(crate) fn von_mises2(s: &[f64; 6]) -> f64 {
    0.5 * ((s[0] - s[1]).powi(2) + (s[1] - s[2]).powi(2) + (s[2] - s[0]).powi(2)) + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5])
}

impl Layers {
    /// None when the body has no build direction or the material no strength along its layers.
    pub fn of(m: &Material, build: Option<V3>) -> Option<Layers> {
        let (d, along) = (build?, m.strength_along_layers_mpa?);
        let l = crate::geometry::norm(d);
        (l > 0.0 && m.hyperelastic.is_none()).then(|| Layers {
            normal: d.map(|v| v / l),
            along,
            across: m.yield_strength_mpa,
            shear: m.layer_shear_strength_mpa.unwrap_or(m.yield_strength_mpa / 3f64.sqrt()),
        })
    }

    /// Stress vector on a layer boundary, split into its normal part (tension positive) and the shear vector.
    pub(crate) fn traction(&self, s: &[f64; 6]) -> (f64, V3) {
        let n = self.normal;
        let p = [s[0] * n[0] + s[3] * n[1] + s[5] * n[2], s[3] * n[0] + s[1] * n[1] + s[4] * n[2], s[5] * n[0] + s[4] * n[1] + s[2] * n[2]];
        let sn = crate::geometry::dot(p, n);
        (sn, std::array::from_fn(|i| p[i] - sn * n[i]))
    }

    /// Stress to compare with `along`, squared, and half its derivative by the stress components
    /// (xx, yy, zz, xy, yz, zx): the von Mises stress, or the pull on the layers scaled to the same strength.
    pub fn judged2(&self, s: &[f64; 6]) -> (f64, [f64; 6]) {
        let vm2 = von_mises2(s);
        let (sn, t) = self.traction(s);
        let (open, slip) = ((self.along / self.across).powi(2), (self.along / self.shear).powi(2));
        let pull = sn.max(0.0);
        let layer2 = open * pull * pull + slip * crate::geometry::dot(t, t);
        if vm2 >= layer2 || layer2.is_nan() || vm2.is_nan() {
            let mean = (s[0] + s[1] + s[2]) / 3.0;
            return (if layer2.is_nan() { f64::NAN } else { vm2 }, std::array::from_fn(|r| if r < 3 { 1.5 * (s[r] - mean) } else { 3.0 * s[r] }));
        }
        // t is normal to n, so its own change of direction drops out of d(t·t)/2 = t·(dσ·n)
        let n = self.normal;
        let v: V3 = std::array::from_fn(|i| open * pull * n[i] + slip * t[i]);
        (layer2, [v[0] * n[0], v[1] * n[1], v[2] * n[2], v[0] * n[1] + v[1] * n[0], v[1] * n[2] + v[2] * n[1], v[0] * n[2] + v[2] * n[0]])
    }

    pub fn safety(&self, s: &[f64; 6]) -> f64 {
        safety_factor(self.judged2(s).0.sqrt(), self.along)
    }

    /// For stresses that are envelopes (amplitudes, 1σ values) and have lost their signs: the worst combination of signs.
    fn worst_signs(&self, s: &[f64; 6]) -> f64 {
        let l = Layers { normal: self.normal.map(f64::abs), ..*self };
        let (sn, t) = l.traction(&s.map(f64::abs));
        // with other signs the whole pull on the boundary could slide instead of open
        let slide = crate::geometry::dot(t, t) + sn * sn;
        let layer = ((sn / self.across).powi(2) + slide / self.shear.powi(2)).sqrt();
        safety_factor(layer, 1.0).min(safety_factor(von_mises2(s).sqrt(), self.along))
    }
}

pub fn layers_of(model: &Model, mesh: &Mesh, e: usize) -> Option<Layers> {
    let b = model.bodies.get(*mesh.elem_body.get(e)? as usize)?;
    Layers::of(&mesh.materials[mesh.elem_mat[e] as usize], b.build_direction)
}

/// Lowest safety factor at each node over the materials that meet there. `strength` is the material's own one, for
/// bodies without layers; `envelope` marks stresses without signs.
pub fn safety(model: &Model, mesh: &Mesh, stress: &[[f64; 6]], vm: &[f64], envelope: bool, strength: impl Fn(&Material) -> f64) -> Vec<f64> {
    Judge::new(model, mesh, vm.len(), strength).safety(stress, vm, envelope)
}

/// The strengths that meet at each node, worked out once for many looks at the stresses.
pub struct Judge {
    plain: Vec<f64>,
    layered: Vec<((u16, u16), Layers, Vec<bool>)>,
}

impl Judge {
    pub fn new(model: &Model, mesh: &Mesh, nodes: usize, strength: impl Fn(&Material) -> f64) -> Judge {
        let mut plain = vec![f64::INFINITY; nodes];
        let mut layered: Vec<((u16, u16), Layers, Vec<bool>)> = vec![];
        for (e, en) in mesh.elems.iter().enumerate() {
            let key = (mesh.elem_mat[e], mesh.elem_body.get(e).copied().unwrap_or(0));
            let at = layered.iter().position(|l| l.0 == key).or_else(|| {
                layered.push((key, layers_of(model, mesh, e)?, vec![false; nodes]));
                Some(layered.len() - 1)
            });
            match at {
                Some(i) => en.iter().for_each(|&n| layered[i].2[n as usize] = true),
                None => {
                    let y = strength(&mesh.materials[key.0 as usize]);
                    en.iter().for_each(|&n| plain[n as usize] = plain[n as usize].min(y));
                }
            }
        }
        Judge { plain, layered }
    }

    pub fn safety(&self, stress: &[[f64; 6]], vm: &[f64], envelope: bool) -> Vec<f64> {
        (0..vm.len())
            .into_par_iter()
            .map(|n| {
                let mut v = safety_factor(vm[n], self.plain[n]);
                for (_, l, _) in self.layered.iter().filter(|l| l.2[n]) {
                    let w = if envelope { l.worst_signs(&stress[n]) } else { l.safety(&stress[n]) };
                    v = if v.is_nan() || w.is_nan() { f64::NAN } else { v.min(w) };
                }
                v
            })
            .collect()
    }
}

/// The lowest safety factor of printed bodies for layers across each axis, from solved stresses.
pub fn compare(model: &Model, mesh: &Mesh, r: &crate::results::Results, body: Option<&str>, away: &[String], away_mm: Option<f64>) -> Result<Value> {
    use crate::model::AnalysisType as A;
    let stress = r.stress.as_ref().filter(|s| s.len() >= mesh.nodes.len()).ok_or_else(|| anyhow!("no stresses: solve a structural analysis first"))?;
    if let Some(b) = body
        && !model.bodies.iter().any(|x| x.name.eq_ignore_ascii_case(b))
    {
        bail!("no body named '{b}'");
    }
    if !(away_mm.unwrap_or(1.0) > 0.0) {
        bail!("stress_away_mm must be more than 0");
    }
    let near = crate::limits::near_faces(mesh, away, away_mm.unwrap_or(2.0 * mesh.h))?;
    let envelope = matches!(r.analysis, A::HarmonicResponse | A::ResponseSpectrum | A::RandomVibration);
    let ours = |b: &crate::geometry::Body| body.is_none_or(|n| b.name.eq_ignore_ascii_case(n));
    let lib = model.materials();
    let able = |b: &crate::geometry::Body| crate::material::find(&lib, &b.material).is_some_and(|m| m.strength_along_layers_mpa.is_some());
    let judged: Vec<usize> = (0..model.bodies.len()).filter(|&i| ours(&model.bodies[i]) && able(&model.bodies[i])).collect();
    let elems: Vec<usize> = (0..mesh.elems.len()).filter(|&e| judged.contains(&(mesh.elem_body[e] as usize))).collect();
    if elems.is_empty() {
        bail!("no printed body to judge: it needs a material with strength_along_layers_mpa, such as 'PETG (printed)' (define_material sets it)");
    }
    let lowest = |d: &dyn Fn(usize) -> Option<V3>| -> Result<(f64, u32)> {
        let mut low = (f64::INFINITY, 0);
        for &e in &elems {
            let m = &mesh.materials[mesh.elem_mat[e] as usize];
            let l = Layers::of(m, d(e));
            for &n in mesh.elems[e].iter().filter(|&&n| !near[n as usize]) {
                let s = &stress[n as usize];
                let v = match l {
                    Some(l) if envelope => l.worst_signs(s),
                    Some(l) => l.safety(s),
                    None => safety_factor(von_mises2(s).sqrt(), m.yield_strength_mpa),
                };
                if v.is_nan() {
                    bail!("the solve gave stresses that are not numbers");
                }
                if v < low.0 {
                    low = (v, n);
                }
            }
        }
        if low.0.is_infinite() {
            bail!("stress_away_from leaves no part of the body to judge: reduce stress_away_mm");
        }
        Ok(low)
    };
    let row = |name: &str, (v, n): (f64, u32)| json!({"layers_across": name, "lowest_safety_factor": crate::results::float(v), "at_mm": mesh.nodes[n as usize].map(crate::results::float)});
    let mut rows = vec![];
    for (i, name) in ["x", "y", "z"].iter().enumerate() {
        rows.push((*name, lowest(&|_| Some(std::array::from_fn(|k| (k == i) as u8 as f64)))?));
    }
    let now = lowest(&|e| model.bodies[mesh.elem_body[e] as usize].build_direction)?;
    let top = rows.iter().map(|r| r.1.0).fold(0.0, f64::max);
    let best: Vec<&str> = rows.iter().filter(|r| r.1.0 >= 0.99 * top).map(|r| r.0).collect();
    let set = judged.iter().all(|&i| model.bodies[i].build_direction.is_some());
    let summary = format!(
        "Strongest printed with the layers across {}: lowest safety factor {}. {}",
        best.join(" or "),
        rows.iter().map(|r| format!("{} {:.2}", r.0, r.1.0)).collect::<Vec<_>>().join(", "),
        if set { format!("As set now: {:.2}.", now.0) } else { format!("Without a build direction the weakest strength counts everywhere: {:.2}.", now.0) }
    );
    Ok(json!({"summary": summary, "best": best, "directions": rows.iter().map(|r| row(r.0, r.1)).collect::<Vec<_>>(), "now": row(if set { "as set" } else { "not set" }, now),
        "bodies": judged.iter().map(|&i| model.bodies[i].name.clone()).collect::<Vec<_>>()}))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn petg() -> Layers {
        Layers { normal: [0.0, 0.0, 1.0], along: 38.0, across: 22.0, shear: 12.0 }
    }

    #[test]
    fn each_direction_has_its_own_strength() {
        let l = petg();
        assert!((l.safety(&[19.0, 0.0, 0.0, 0.0, 0.0, 0.0]) - 2.0).abs() < 1e-12); // along
        assert!((l.safety(&[0.0, 0.0, 11.0, 0.0, 0.0, 0.0]) - 2.0).abs() < 1e-12); // pulled apart
        assert!((l.safety(&[0.0, 0.0, -19.0, 0.0, 0.0, 0.0]) - 2.0).abs() < 1e-12); // pressed together
        assert!((l.safety(&[0.0, 0.0, 0.0, 0.0, 6.0, 0.0]) - 2.0).abs() < 1e-12); // layers slide
        // tension and shear add up
        let both = l.safety(&[0.0, 0.0, 11.0, 0.0, 6.0, 0.0]);
        assert!((both - 2.0 / 2f64.sqrt()).abs() < 1e-12, "{both}");
        // shear within a layer is not the layers' business: 38/(√3·10)
        assert!((l.safety(&[0.0, 0.0, 0.0, 10.0, 0.0, 0.0]) - 38.0 / 300f64.sqrt()).abs() < 1e-12);
    }

    #[test]
    fn a_turned_part_with_turned_layers_is_as_strong() {
        // tension of 11 MPa along (1,1,1)/√3, the layers across it
        let n = [1.0 / 3f64.sqrt(); 3];
        let s = [11.0 * n[0] * n[0], 11.0 * n[1] * n[1], 11.0 * n[2] * n[2], 11.0 * n[0] * n[1], 11.0 * n[1] * n[2], 11.0 * n[0] * n[2]];
        assert!((Layers { normal: n, ..petg() }.safety(&s) - 2.0).abs() < 1e-9);
    }

    #[test]
    fn the_derivative_matches_differences() {
        let l = Layers { normal: [0.36, 0.48, 0.8], ..petg() };
        for s in [[3.0, -2.0, 9.0, 1.0, 4.0, -2.0], [20.0, -15.0, -9.0, 8.0, 0.5, 0.2], [1.0, 2.0, -9.0, 1.0, 9.0, -7.0]] {
            let g = l.judged2(&s).1;
            for r in 0..6 {
                let (mut a, mut b) = (s, s);
                a[r] += 1e-5;
                b[r] -= 1e-5;
                let d = (l.judged2(&a).0 - l.judged2(&b).0) / 4e-5;
                assert!((d - g[r]).abs() < 1e-5 * (1.0 + g[r].abs()), "{s:?} {r}: {d} {}", g[r]);
            }
        }
    }

    #[test]
    fn invalid_stress_is_never_safe_and_lost_signs_count_against() {
        for i in 0..6 {
            let mut s = [1.0; 6];
            s[i] = f64::NAN;
            assert!(petg().safety(&s).is_nan());
        }
        let l = Layers { normal: [0.6, 0.0, -0.8], ..petg() };
        let s = [5.0, 1.0, 6.0, 1.0, 2.0, 4.0];
        for k in 0..64 {
            let signed: [f64; 6] = std::array::from_fn(|i| if k >> i & 1 == 1 { -s[i] } else { s[i] });
            let layer = { let (sn, t) = l.traction(&signed); ((sn.max(0.0) / l.across).powi(2) + crate::geometry::dot(t, t) / l.shear.powi(2)).sqrt() };
            assert!(l.worst_signs(&s) <= safety_factor(layer, 1.0) + 1e-12);
        }
    }
}
