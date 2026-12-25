//! Stresses and fatigue of a part under loads that change with time, from forces and moments at its faces.
//!
//! The part is solved once for every component of every load; the stress at any moment is their sum (the motion must be
//! slow against the part's own vibration, which is checked). At each point the cycles are counted by rainflow, and each
//! cycle's amplitude is that of the whole stress tensor between its two ends. Printed bodies are judged twice: by the
//! stress along their layers and by the pull and shear between them.

use anyhow::{Context, Result, anyhow, bail};
use rayon::prelude::*;
use serde::Deserialize;
use serde_json::json;

use crate::fatigue::INFINITE;
use crate::fem::{self, Prog};
use crate::geometry::V3;
use crate::mesh::Mesh;
use crate::model::{AnalysisType, ContactKind, Load, Model};
use crate::results::{Field, Results, float};
use crate::strength::Layers;

const ROWS: usize = 200_000;
/// Moments closer to a straight line in time than this share of each load's range are left out.
const THIN: f64 = 0.003;
const MAX_SAFETY: f64 = 15.0;

/// Forces [N] and moments [N·m] that act on the part, in the model's axes.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Motion {
    /// [s], rising.
    pub time: Vec<f64>,
    #[serde(default)]
    pub loads: Vec<At>,
    /// Gravity as the part feels it, less its own acceleration [m/s²].
    #[serde(default)]
    pub gravity: Vec<V3>,
    /// Who wrote the file; not used.
    #[serde(default)]
    pub source: Option<serde_json::Value>,
}
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct At {
    pub faces: Vec<String>,
    /// Where force and moment act [mm] (default: middle of the faces).
    #[serde(default)]
    pub point: Option<V3>,
    #[serde(default)]
    pub force: Vec<V3>,
    #[serde(default)]
    pub moment: Vec<V3>,
}

pub struct Options {
    /// How often the motion has to repeat.
    pub repeats: f64,
    pub correction: String,
    pub away_from: Vec<String>,
    pub away_mm: Option<f64>,
    /// Compare the motion with the part's first natural frequency.
    pub check_speed: bool,
}

impl Motion {
    pub fn read(text: &str) -> Result<Motion> {
        if text.trim_start().starts_with('{') { serde_json::from_str(text).context("the motion file") } else { Self::table(text) }
    }

    /// Columns: time, then "<face> Fx" (Fy, Fz, Mx, My, Mz) and gx, gy, gz.
    fn table(text: &str) -> Result<Motion> {
        let mut lines = text.lines().filter(|l| !l.trim().is_empty());
        let head: Vec<&str> = lines.next().unwrap_or("").split(',').map(|c| c.trim().trim_matches('"')).collect();
        if !head[0].to_lowercase().starts_with('t') {
            bail!("the first column of the motion file must be time");
        }
        let mut m = Motion::default();
        // (load, component) of each column; loads.len() stands for gravity
        let mut place = vec![];
        for h in &head[1..] {
            let axis = |s: &str| ["x", "y", "z"].iter().position(|a| *a == s);
            let (face, c) = h.rsplit_once([' ', ':']).unwrap_or(("", h));
            let c = c.to_lowercase();
            let (kind, i) = c.split_at_checked(1).and_then(|(k, a)| Some((k.to_string(), axis(a)?))).ok_or_else(|| anyhow!("column '{h}' should end in Fx, Fy, Fz, Mx, My or Mz, or be gx, gy or gz"))?;
            place.push(match (kind.as_str(), face.trim()) {
                ("g", "") => (usize::MAX, i),
                ("f" | "m", f) if !f.is_empty() => {
                    let at = m.loads.iter().position(|l| l.faces[0] == f).unwrap_or_else(|| {
                        m.loads.push(At { faces: vec![f.into()], ..At::default() });
                        m.loads.len() - 1
                    });
                    (at, i + if kind == "m" { 3 } else { 0 })
                }
                _ => bail!("column '{h}' should be like \"Arm.top Fx\", or gx, gy or gz"),
            });
        }
        for (n, l) in lines.enumerate() {
            let v = l.split(',').map(|c| c.trim().parse::<f64>()).collect::<Result<Vec<_>, _>>().map_err(|_| anyhow!("line {} of the motion file has something that is not a number", n + 2))?;
            if v.len() != head.len() {
                bail!("line {} of the motion file has {} columns, not {}", n + 2, v.len(), head.len());
            }
            m.time.push(v[0]);
            m.loads.iter_mut().for_each(|l| {
                l.force.push([0.0; 3]);
                l.moment.push([0.0; 3]);
            });
            for (&(at, i), x) in place.iter().zip(&v[1..]) {
                if at == usize::MAX {
                    if m.gravity.len() < m.time.len() {
                        m.gravity.push([0.0; 3]);
                    }
                    m.gravity[n][i] = *x;
                } else if i < 3 {
                    m.loads[at].force[n][i] = *x;
                } else {
                    m.loads[at].moment[n][i - 3] = *x;
                }
            }
        }
        Ok(m)
    }

    fn check(&self) -> Result<()> {
        let n = self.time.len();
        if !(2..=ROWS).contains(&n) {
            bail!("a motion needs from 2 to {ROWS} moments, not {n}");
        }
        if !self.time.windows(2).all(|w| w[1] > w[0]) {
            bail!("the times of the motion must rise");
        }
        for (what, v) in self.loads.iter().flat_map(|l| [(format!("force on {}", l.faces.join(", ")), &l.force), (format!("moment on {}", l.faces.join(", ")), &l.moment)]).chain([("gravity".to_string(), &self.gravity)]) {
            if !v.is_empty() && v.len() != n {
                bail!("the {what} has {} moments, the time {n}", v.len());
            }
            if v.iter().flatten().any(|x| !x.is_finite()) {
                bail!("the {what} has something that is not a number");
            }
        }
        if self.loads.iter().any(|l| l.faces.is_empty()) {
            bail!("a load of the motion has no faces");
        }
        Ok(())
    }
}

/// One component of one load, with its course.
struct Channel {
    name: String,
    /// Load for 1 N, N·m or m/s².
    unit: Box<dyn Fn(f64) -> Load + Sync>,
    course: Vec<f64>,
    peak: f64,
}

fn channels(m: &Motion, mesh: &Mesh) -> Result<Vec<Channel>> {
    let mut out = vec![];
    let mut add = |name: String, course: Vec<f64>, unit: Box<dyn Fn(f64) -> Load + Sync>| {
        let peak = course.iter().fold(0.0, |a: f64, b| a.max(b.abs()));
        if peak > 0.0 {
            out.push(Channel { name, unit, course, peak });
        }
    };
    for l in &m.loads {
        let point = match l.point {
            Some(p) => p,
            None => fem::surface_spec(mesh, &l.faces)?.centroid_m.map(|v| v * 1e3),
        };
        for c in 0..6 {
            let (list, i) = if c < 3 { (&l.force, c) } else { (&l.moment, c - 3) };
            let faces = l.faces.clone();
            let unit = move |v: f64| {
                let mut a = [[0.0; 3]; 2];
                a[c / 3][i] = v;
                Load::RemoteForce { faces: faces.clone(), point, force: a[0], moment: a[1] }
            };
            add(format!("{} {}{}", l.faces.join("+"), ["F", "M"][c / 3], ["x", "y", "z"][i]), list.iter().map(|v| v[i]).collect(), Box::new(unit));
        }
    }
    for i in 0..3 {
        let unit = move |v: f64| {
            let mut a = [0.0; 3];
            a[i] = v;
            Load::Gravity { acceleration: a }
        };
        add(format!("gravity {}", ["x", "y", "z"][i]), m.gravity.iter().map(|v| v[i]).collect(), Box::new(unit));
    }
    if out.is_empty() {
        bail!("the motion has no loads: give force or moment of a load, or gravity");
    }
    Ok(out)
}

/// Moments that matter: straight stretches of all loads together are reduced to their ends.
fn thin(time: &[f64], ch: &[Channel]) -> Vec<usize> {
    let range: Vec<f64> = ch.iter().map(|c| c.course.iter().copied().fold(f64::MIN, f64::max) - c.course.iter().copied().fold(f64::MAX, f64::min)).collect();
    let mut keep = vec![false; time.len()];
    keep[0] = true;
    keep[time.len() - 1] = true;
    let mut todo = vec![(0, time.len() - 1)];
    while let Some((a, b)) = todo.pop() {
        let mut far = (THIN, 0);
        for i in a + 1..b {
            let f = (time[i] - time[a]) / (time[b] - time[a]);
            for (c, r) in ch.iter().zip(&range).filter(|x| *x.1 > 0.0) {
                let d = (c.course[i] - c.course[a] - f * (c.course[b] - c.course[a])).abs() / r;
                if d > far.0 {
                    far = (d, i);
                }
            }
        }
        if far.1 > 0 {
            keep[far.1] = true;
            todo.extend([(a, far.1), (far.1, b)]);
        }
    }
    (0..time.len()).filter(|&i| keep[i]).collect()
}

/// Rainflow counting (ASTM E1049, three-point method): the ends of each cycle and its count, 1 or ½.
pub fn rainflow(x: &[f64]) -> Vec<(usize, usize, f64)> {
    let mut out = vec![];
    let mut stack: Vec<usize> = vec![];
    for i in turns(x) {
        stack.push(i);
        while stack.len() >= 3 {
            let n = stack.len();
            let r = |a: usize, b: usize| (x[stack[a]] - x[stack[b]]).abs();
            let (now, before) = (r(n - 1, n - 2), r(n - 2, n - 3));
            if now < before {
                break;
            }
            if n == 3 {
                out.push((stack[0], stack[1], 0.5));
                stack.remove(0);
            } else {
                out.push((stack[n - 3], stack[n - 2], 1.0));
                stack.drain(n - 3..n - 1);
            }
        }
    }
    out.extend(stack.windows(2).map(|w| (w[0], w[1], 0.5)));
    out
}

/// Peaks and valleys, with both ends.
fn turns(x: &[f64]) -> Vec<usize> {
    let mut t: Vec<usize> = vec![];
    for i in 0..x.len() {
        if t.last().is_some_and(|&l| x[l] == x[i]) {
            continue;
        }
        if t.len() >= 2 && (x[t[t.len() - 1]] - x[t[t.len() - 2]]) * (x[i] - x[t[t.len() - 1]]) > 0.0 {
            t.pop();
        }
        t.push(i);
    }
    t
}

/// Something that ages by cycles: amplitudes are distances between points, means a number at each.
struct Way {
    /// Strength against a mean, S-N curve, all in the unit of the points.
    strength: f64,
    sigma_f: f64,
    b: f64,
    endurance: f64,
}

struct Aged {
    damage: f64,
    /// All loads can grow by this until the motion no longer repeats often enough.
    safety: f64,
}

fn age<const N: usize>(p: &[[f64; N]], mean: &[f64], way: &Way, o: &Options, x: &mut Vec<f64>) -> Aged {
    let dist2 = |a: &[f64; N], b: &[f64; N]| a.iter().zip(b).map(|(a, b)| (a - b).powi(2)).sum::<f64>();
    let far = |from: &[f64; N]| (0..p.len()).fold((0, 0.0), |m, i| { let d = dist2(&p[i], from); if d > m.1 { (i, d) } else { m } });
    // the longest way between two moments: the cycles are counted along it
    let a = far(&p[0]).0;
    let (b, d) = far(&p[a]);
    if d <= 0.0 {
        return Aged { damage: 0.0, safety: MAX_SAFETY };
    }
    let l = d.sqrt();
    let dir: [f64; N] = std::array::from_fn(|i| (p[b][i] - p[a][i]) / l);
    // the motion repeats: begin at the end of the longest way
    let n = p.len();
    x.clear();
    x.extend((0..=n).map(|k| p[(b + k) % n].iter().zip(&dir).map(|(p, d)| p * d).sum::<f64>()));
    let mut sum = 0.0;
    let mut top = 0.0f64;
    for (i, j, count) in rainflow(x) {
        let (i, j) = ((b + i) % n, (b + j) % n);
        let amp = dist2(&p[i], &p[j]).sqrt() / 2.0;
        let m = ((mean[i] + mean[j]) / 2.0).max(0.0);
        let left = match o.correction.as_str() {
            "goodman" => 1.0 - m / way.strength,
            "gerber" => 1.0 - (m / way.strength).powi(2),
            _ => 1.0,
        };
        if left <= 0.0 {
            return Aged { damage: f64::INFINITY, safety: 0.0 };
        }
        let s = amp / left;
        top = top.max(s);
        if s > 0.0 {
            sum += count * 2.0 * (s / way.sigma_f).powf(-1.0 / way.b);
        }
    }
    // small cycles harm too once a larger one is above the endurance limit
    let damage = if top <= way.endurance { 0.0 } else { sum };
    let by_life = (sum * o.repeats).powf(way.b);
    Aged { damage, safety: by_life.max(way.endurance / top).min(MAX_SAFETY) }
}

/// A stress as a point whose distance from another is the von Mises stress of their difference.
fn plain(s: &[f64; 6]) -> [f64; 6] {
    let (h, t) = (0.5f64.sqrt(), 3f64.sqrt());
    [(s[0] - s[1]) * h, (s[1] - s[2]) * h, (s[2] - s[0]) * h, s[3] * t, s[4] * t, s[5] * t]
}
/// Pull and shear between layers as shares of their strengths.
fn between(l: &Layers, s: &[f64; 6]) -> [f64; 4] {
    let (n, t) = l.traction(s);
    [n.max(0.0) / l.across, t[0] / l.shear, t[1] / l.shear, t[2] / l.shear]
}

fn linear(model: &Model, mesh: &Mesh) -> Result<()> {
    if model.analysis.kind != AnalysisType::StaticStructural || model.analysis.large_deflection {
        bail!("a motion adds up stresses, which needs the static structural analysis without large deflection (set_analysis)");
    }
    if model.contacts.iter().any(|c| !matches!(c.kind, ContactKind::Bonded | ContactKind::NoSeparation)) || model.loads.iter().any(|l| matches!(l.load, Load::CompressionOnly { .. })) {
        bail!("a motion adds up stresses, so parts cannot open or slide: use bonded contacts and no compression-only support");
    }
    if mesh.elems.is_empty() || !mesh.shell.is_empty() {
        bail!("a motion needs solid bodies; sheet bodies are not covered");
    }
    if !model.loads.iter().any(|l| l.load.is_support()) {
        bail!("hold the part first, for example with add_fixed_support: the motion gives the loads, not the supports");
    }
    Ok(())
}

/// Frequency below which 99 % of a load's change lies [Hz].
fn fastest(time: &[f64], ch: &[Channel]) -> f64 {
    let n = time.len().clamp(64, 4096);
    let span = time[time.len() - 1] - time[0];
    let mut worst = 0.0f64;
    for c in ch {
        let mut k = 0;
        let x: Vec<f64> = (0..n)
            .map(|i| {
                let t = time[0] + span * i as f64 / n as f64;
                while k + 2 < time.len() && time[k + 1] < t {
                    k += 1;
                }
                c.course[k] + (c.course[k + 1] - c.course[k]) * ((t - time[k]) / (time[k + 1] - time[k])).clamp(0.0, 1.0)
            })
            .collect();
        let mean = x.iter().sum::<f64>() / n as f64;
        let power: Vec<f64> = (1..n / 2)
            .into_par_iter()
            .map(|f| {
                let w = std::f64::consts::TAU * f as f64 / n as f64;
                let (re, im) = x.iter().enumerate().fold((0.0, 0.0), |a, (i, v)| {
                    let (s, c) = (w * i as f64).sin_cos();
                    (a.0 + (v - mean) * c, a.1 + (v - mean) * s)
                });
                re * re + im * im
            })
            .collect();
        let all: f64 = power.iter().sum();
        // loads that hardly change do not shake the part
        if all.sqrt() < 1e-3 * c.peak * n as f64 {
            continue;
        }
        let mut sum = 0.0;
        for (f, p) in power.iter().enumerate() {
            sum += p;
            if sum >= 0.99 * all {
                worst = worst.max((f + 1) as f64 / span);
                break;
            }
        }
    }
    worst
}

/// What one point of the part goes through.
struct Point {
    /// Highest use of the static strength, and when.
    used: (f64, usize),
    aged: Aged,
    between: bool,
}

pub fn run(model: &Model, mesh: &Mesh, motion: &Motion, o: &Options, prog: Prog) -> Result<Results> {
    motion.check()?;
    linear(model, mesh)?;
    if !(o.repeats >= 1.0 && o.repeats <= 1e15) || !matches!(o.correction.as_str(), "goodman" | "gerber" | "none") || !(o.away_mm.unwrap_or(1.0) > 0.0) {
        bail!("repeats must be 1 or more, correction goodman, gerber or none, and away_mm more than 0");
    }
    let near = crate::limits::near_faces(mesh, &o.away_from, o.away_mm.unwrap_or(2.0 * mesh.h))?;
    let ch = channels(motion, mesh)?;
    let nn = mesh.nodes.len();
    let extra = |loads: Vec<Load>| {
        let mut m = model.clone();
        let first = m.loads.iter().map(|l| l.id).max().unwrap_or(0) + 1;
        m.loads.extend(loads.into_iter().enumerate().map(|(i, load)| crate::model::LoadItem { id: first + i as u32, load, case: None }));
        m
    };
    // what always acts: other loads, preload, moved supports
    let zero = |v: &Option<f64>| v.unwrap_or(0.0) == 0.0;
    let still = |l: &Load| match l {
        Load::FixedSupport { .. } | Load::Symmetry { .. } | Load::PointMass { .. } => true,
        Load::Displacement { x, y, z, .. } => zero(x) && zero(y) && zero(z),
        Load::RemoteDisplacement { x, y, z, rx, ry, rz, .. } => [x, y, z, rx, ry, rz].into_iter().all(zero),
        Load::Spring { preload_n, .. } => *preload_n == 0.0,
        _ => false,
    };
    let has_base = model.loads.iter().any(|l| !still(&l.load));
    let runs = ch.len() + 2 + has_base as usize;
    let part = |i: usize| prog.slice(0.85 * i as f64 / runs as f64, 0.85 / runs as f64);
    let stress = |m: &Model, i: usize| -> Result<Vec<[f64; 6]>> { fem::solve(m, mesh, part(i))?.stress.filter(|s| s.len() >= nn).ok_or_else(|| anyhow!("the solve gave no stresses")) };
    let base = if has_base { Some(stress(model, ch.len())?) } else { None };
    let mut unit = vec![];
    for (i, c) in ch.iter().enumerate() {
        prog.report(0.85 * i as f64 / runs as f64, &format!("Solving for {}", c.name))?;
        let mut s = stress(&extra(vec![(c.unit)(c.peak)]), i)?;
        s.par_iter_mut().enumerate().for_each(|(n, s)| (0..6).for_each(|k| s[k] = (s[k] - base.as_ref().map_or(0.0, |b| b[n][k])) / c.peak));
        unit.push(s);
    }
    prog.report(0.85, "Counting stress cycles")?;
    let kept = thin(&motion.time, &ch);
    let share: Vec<Vec<f64>> = kept.iter().map(|&t| ch.iter().map(|c| c.course[t]).collect()).collect();
    let at = |n: usize, t: usize| {
        let mut s = base.as_ref().map_or([0.0; 6], |b| b[n]);
        for (u, f) in unit.iter().zip(&share[t]) {
            (0..6).for_each(|k| s[k] += u[n][k] * f);
        }
        s
    };

    // materials and layers that meet at each node
    let mut kinds: Vec<((u16, u16), Option<Layers>)> = vec![];
    let mut meets: Vec<Vec<u16>> = vec![vec![]; nn];
    for (e, el) in mesh.elems.iter().enumerate().filter(|(e, _)| mesh.elem_region[*e] == crate::mesh::REGION_SOLID) {
        let key = (mesh.elem_mat[e], mesh.elem_body.get(e).copied().unwrap_or(0));
        let k = kinds.iter().position(|k| k.0 == key).unwrap_or_else(|| {
            kinds.push((key, crate::strength::layers_of(model, mesh, e)));
            kinds.len() - 1
        });
        for &n in el {
            if !meets[n as usize].contains(&(k as u16)) {
                meets[n as usize].push(k as u16);
            }
        }
    }
    let curves: Vec<_> = mesh.materials.iter().map(|m| m.sn_curve()).collect();
    let point = |n: usize, x: &mut Vec<f64>| -> Point {
        let s: Vec<[f64; 6]> = (0..kept.len()).map(|t| at(n, t)).collect();
        let mut out = Point { used: (0.0, 0), aged: Aged { damage: 0.0, safety: MAX_SAFETY }, between: false };
        let whole: Vec<[f64; 6]> = s.iter().map(plain).collect();
        let mean: Vec<f64> = s.iter().map(|s| s[0] + s[1] + s[2]).collect();
        for &k in &meets[n] {
            let ((m, _), layers) = &kinds[k as usize];
            let (mat, c) = (&mesh.materials[*m as usize], &curves[*m as usize]);
            for (t, s) in s.iter().enumerate() {
                let u = match layers {
                    Some(l) => l.judged2(s).0.sqrt() / l.along,
                    None => crate::strength::von_mises2(s).sqrt() / mat.yield_strength_mpa,
                };
                if u > out.used.0 || u.is_nan() {
                    out.used = (u, t);
                }
            }
            let mut take = |a: Aged, between: bool| {
                if a.safety < out.aged.safety || a.damage > out.aged.damage {
                    out.between = between;
                }
                out.aged = Aged { damage: a.damage.max(out.aged.damage), safety: a.safety.min(out.aged.safety) };
            };
            let su = mat.ultimate_strength_mpa.max(1e-9);
            // S-N data of a printed material belongs, like its strength, to the weakest direction
            let k = layers.map_or(1.0, |l| l.along / l.across);
            take(age(&whole, &mean, &Way { strength: su * k, sigma_f: c.sigma_f * k, b: c.b, endurance: c.endurance * k }, o, x), false);
            if let Some(l) = layers {
                let p: Vec<[f64; 4]> = s.iter().map(|s| between(l, s)).collect();
                let mean: Vec<f64> = p.iter().map(|p| p[0]).collect();
                take(age(&p, &mean, &Way { strength: su / l.across, sigma_f: c.sigma_f / l.across, b: c.b, endurance: c.endurance / l.across }, o, x), true);
            }
        }
        out
    };
    let points: Vec<Point> = (0..nn).into_par_iter().map_init(Vec::new, |x, n| if prog.cancel.load(std::sync::atomic::Ordering::Relaxed) { Point { used: (0.0, 0), aged: Aged { damage: 0.0, safety: MAX_SAFETY }, between: false } } else { point(n, x) }).collect();
    prog.check()?;
    let ours = |n: &usize| !meets[*n].is_empty() && !near[*n];
    if points.iter().any(|p| p.used.0.is_nan()) {
        bail!("the solve gave stresses that are not numbers");
    }
    let worst = (0..nn).filter(ours).max_by(|&a, &b| points[a].used.0.total_cmp(&points[b].used.0)).ok_or_else(|| anyhow!("away_from leaves nothing of the part to judge: reduce away_mm"))?;
    let tired = (0..nn).filter(ours).min_by(|&a, &b| points[a].aged.safety.total_cmp(&points[b].aged.safety).then(points[b].aged.damage.total_cmp(&points[a].aged.damage))).unwrap();
    let harm = (0..nn).filter(ours).map(|n| points[n].aged.damage).fold(0.0, f64::max);

    // the moments that are the worst for some point, each once
    let mut top = vec![0.0f64; kept.len()];
    for n in (0..nn).filter(ours) {
        let (u, t) = points[n].used;
        top[t] = top[t].max(u);
    }
    let mut order: Vec<usize> = (0..kept.len()).filter(|&t| top[t] > 0.3 * points[worst].used.0).collect();
    order.sort_by(|&a, &b| top[b].total_cmp(&top[a]));
    let mut moments: Vec<usize> = vec![];
    for t in order {
        let differs = |m: &usize| ch.iter().enumerate().any(|(i, c)| (share[t][i] - share[*m][i]).abs() > 0.15 * c.peak);
        if moments.len() < 6 && moments.iter().all(differs) {
            moments.push(t);
        }
    }

    // the worst moment solved again as it is, which also checks the sum
    let t = points[worst].used.1;
    let full = extra(ch.iter().zip(&share[t]).filter(|x| *x.1 != 0.0).map(|(c, f)| (c.unit)(*f)).collect());
    let mut res = fem::solve(&full, mesh, prog.slice(0.88, 0.06))?;
    let direct = res.stress.as_ref().ok_or_else(|| anyhow!("the solve gave no stresses"))?;
    let (sum, one) = (at(worst, t), direct[worst]);
    let off = crate::strength::von_mises2(&std::array::from_fn(|k| sum[k] - one[k])).sqrt() / crate::strength::von_mises2(&one).sqrt().max(1e-12);

    let life: Vec<f64> = points.iter().map(|p| if p.aged.damage > 0.0 { (1.0 / p.aged.damage).min(INFINITE) } else { INFINITE }).collect();
    let span = motion.time[motion.time.len() - 1] - motion.time[0];
    let used = points[worst].used.0;
    let lasts = if harm > 0.0 { (1.0 / harm).min(INFINITE) } else { INFINITE };
    res.quantities.retain(|q| !q.name.starts_with("Fatigue"));
    res.quantity("Motion lowest safety factor", if used > 0.0 { (1.0 / used).min(MAX_SAFETY) } else { MAX_SAFETY }, "");
    res.quantity("Motion worst moment", motion.time[kept[t]], "s");
    res.quantity("Fatigue life of the motion", lasts, "repeats");
    res.quantity("Fatigue life in time", lasts * span / 3600.0, "h");
    res.quantity("Fatigue lowest load factor", points[tired].aged.safety, "");
    res.quantity("Sum against a direct solve", 100.0 * off, "%");
    let mut warnings = vec![];
    if off > 0.02 {
        warnings.push(format!("adding up the stresses differs by {:.1} % from solving the worst moment directly: something in the model is not linear", 100.0 * off));
    }
    if o.check_speed {
        let mut m = model.clone();
        m.analysis.kind = AnalysisType::Modal;
        m.analysis.modes = 1;
        m.loads.retain(|l| l.load.applies_to(AnalysisType::Modal));
        let fast = fastest(&motion.time, &ch);
        res.quantity("Fastest change of the loads", fast, "Hz");
        match fem::solve(&m, mesh, prog.slice(0.94, 0.06)) {
            Ok(r) if !r.modes.is_empty() => {
                let own = r.modes[0].frequency_hz;
                res.quantity("First natural frequency of the part", own, "Hz");
                if fast > own / 3.0 {
                    warnings.push(format!("the loads change at up to {fast:.0} Hz and the part vibrates by itself at {own:.0} Hz: it will shake, and the real stresses can be much higher than these"));
                }
            }
            Ok(_) => warnings.push("the part's natural frequency was not found, so it is not checked whether the motion shakes it".into()),
            Err(e) => {
                prog.check()?;
                warnings.push(format!("it is not checked whether the motion shakes the part: {e:#}"));
            }
        }
    }
    let mut guessed: Vec<&str> = kinds.iter().filter(|k| curves[k.0.0 as usize].estimated).map(|k| mesh.materials[k.0.0 as usize].name.as_str()).collect();
    guessed.sort_unstable();
    guessed.dedup();
    if !guessed.is_empty() {
        warnings.push(format!("Fatigue: S-N data estimated from the ultimate strength for {}; enter measured values in the material for design use", guessed.join(", ")));
    }
    res.warnings.extend(warnings);
    let loads_at = |t: usize| ch.iter().zip(&share[t]).map(|(c, f)| (c.name.clone(), json!(float(*f)))).collect::<serde_json::Map<_, _>>();
    let lowest = |u: f64| float((1.0 / u).min(MAX_SAFETY));
    res.data.insert(
        "motion".into(),
        json!({
            "seconds": float(span), "moments": motion.time.len(), "used_moments": kept.len(), "solves": runs,
            "worst": {"at_mm": mesh.nodes[worst].map(float), "time_s": float(motion.time[kept[t]]), "safety_factor": lowest(used)},
            "tired": {"at_mm": mesh.nodes[tired].map(float), "load_factor": float(points[tired].aged.safety), "life_repeats": float(life[tired]), "between_layers": points[tired].between},
            "worst_moments": moments.iter().map(|&t| json!({"time_s": float(motion.time[kept[t]]), "safety_factor": lowest(top[t]), "loads": loads_at(t)})).collect::<Vec<_>>(),
        }),
    );
    let vm = |n: usize| kept.iter().enumerate().map(|(t, &i)| (motion.time[i], crate::strength::von_mises2(&at(n, t)).sqrt())).collect::<Vec<_>>();
    res.history = vm(worst);
    res.history_label = "Stress at the worst point [MPa]".into();
    res.history_x = "time [s]".into();
    if tired != worst {
        res.series.push(("Stress where it tires first [MPa]".into(), vm(tired), true));
    }
    let solid = |n: usize, v: f64| if meets[n].is_empty() { 0.0 } else { v };
    res.extra.insert(Field::FatigueLife, life.iter().enumerate().map(|(n, v)| solid(n, *v)).collect());
    res.extra.insert(Field::FatigueDamage, points.iter().enumerate().map(|(n, p)| solid(n, (p.aged.damage * o.repeats).min(1e12))).collect());
    res.extra.insert(Field::FatigueSafety, points.iter().enumerate().map(|(n, p)| solid(n, p.aged.safety)).collect());
    res.note = format!("at {:.4} s, the worst moment; fatigue of the whole motion repeated {:.3e} times", motion.time[kept[t]], o.repeats);
    Ok(res)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// ASTM E1049-85, figure 5: cycles by range.
    #[test]
    fn rainflow_counts_the_published_example() {
        let x: [f64; 9] = [-2.0, 1.0, -3.0, 5.0, -1.0, 3.0, -4.0, 4.0, -2.0];
        let mut by = std::collections::BTreeMap::new();
        for (i, j, n) in rainflow(&x) {
            *by.entry((x[i] - x[j]).abs() as u32).or_insert(0.0) += n;
        }
        assert_eq!(by.into_iter().collect::<Vec<_>>(), [(3, 0.5), (4, 1.5), (6, 0.5), (8, 1.0), (9, 0.5)]);
    }

    #[test]
    fn points_on_the_way_are_not_turns() {
        assert_eq!(turns(&[0.0, 1.0, 2.0, 2.0, 1.0, 0.0, 3.0]), [0, 2, 5, 6]);
        assert!(rainflow(&[1.0, 1.0]).is_empty());
    }

    #[test]
    fn tables_are_read() {
        let m = Motion::read("time, Arm.top Fx, Arm.top Mz, gz\n0, 1, 2, -9.8\n0.5, 3, 4, -9\n").unwrap();
        assert_eq!((m.time.len(), m.loads.len()), (2, 1));
        assert_eq!((m.loads[0].force[1], m.loads[0].moment[1], m.gravity[0]), ([3.0, 0.0, 0.0], [0.0, 0.0, 4.0], [0.0, 0.0, -9.8]));
        for (bad, word) in [("time, Fx\n0,1", "Arm.top"), ("time, A.x Fx\n0,b", "not a number"), ("x,y\n", "time"), ("time, A.x Fx\n0", "columns")] {
            let e = format!("{:#}", Motion::read(bad).unwrap_err());
            assert!(e.contains(word), "{e}");
        }
    }

    fn sine(hz: f64, seconds: f64, n: usize) -> (Vec<f64>, Vec<Channel>) {
        let time: Vec<f64> = (0..n).map(|i| seconds * i as f64 / n as f64).collect();
        let course = time.iter().map(|t| 5.0 * (std::f64::consts::TAU * hz * t).sin()).collect();
        (time, vec![Channel { name: String::new(), unit: Box::new(|_| unreachable!()), course, peak: 5.0 }])
    }
    #[test]
    fn speed_and_thinning_of_a_sine() {
        let (t, c) = sine(7.0, 2.0, 1000);
        assert!((fastest(&t, &c) - 7.0).abs() < 1.0, "{}", fastest(&t, &c));
        let k = thin(&t, &c);
        assert!(k.len() < 500 && k.len() > 100, "{}", k.len());
        let top = k.iter().map(|&i| c[0].course[i]).fold(0.0, f64::max);
        assert!(top > 4.97);
    }
}
