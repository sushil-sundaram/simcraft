//! Boundary representation of a solid with flat and cylindrical faces, and its STEP file (AP214, mm).

use crate::geometry::{V3, add, cross, dot, norm, normalize, scale, sub};
use anyhow::{Context, Result, bail};
use std::collections::HashMap;
use std::fmt::Write as _;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Curve {
    Line,
    /// Counter-clockwise about `axis` from the edge's start to its end (all the way round if they are one).
    Circle { center: V3, axis: V3, radius: f64 },
}

#[derive(Clone, Copy, Debug)]
pub struct Edge {
    pub a: usize,
    pub b: usize,
    pub curve: Curve,
}

#[derive(Clone, Copy, Debug)]
pub enum Surface {
    /// `n` points out of the solid.
    Plane { o: V3, n: V3 },
    /// `outward`: the solid is inside the cylinder. Spans `turn` radians counter-clockwise from direction
    /// `from`, and `height` from `o` along `axis`.
    Cylinder { o: V3, axis: V3, radius: f64, outward: bool, from: V3, turn: f64, height: f64 },
}

#[derive(Clone, Debug)]
pub struct Face {
    pub name: String,
    pub surface: Surface,
    /// Edges and whether they run forward; counter-clockwise seen from outside, holes clockwise.
    pub loops: Vec<Vec<(usize, bool)>>,
}

#[derive(Clone, Debug, Default)]
pub struct Brep {
    pub verts: Vec<V3>,
    pub edges: Vec<Edge>,
    pub faces: Vec<Face>,
}

/// Any direction at right angles to `a`.
pub fn across(a: V3) -> V3 {
    let k = (0..3).min_by(|&i, &j| a[i].abs().total_cmp(&a[j].abs())).unwrap();
    let mut e = [0.0; 3];
    e[k] = 1.0;
    normalize(cross(a, e))
}

/// Angle from `p` to `q` counter-clockwise about `axis`, in (0, 2π].
pub fn turn(axis: V3, p: V3, q: V3) -> f64 {
    let t = dot(axis, cross(p, q)).atan2(dot(p, q));
    if t <= 1e-9 { t + std::f64::consts::TAU } else { t }
}

impl Brep {
    /// Area vector of a loop: exact for straight and circular edges.
    fn loop_area(&self, l: &[(usize, bool)]) -> V3 {
        let mut s = [0.0; 3];
        let Some(&(first, fwd)) = l.first() else { return s };
        let o = self.verts[if fwd { self.edges[first].a } else { self.edges[first].b }];
        for &(e, fwd) in l {
            let e = &self.edges[e];
            let (p, q) = (sub(self.verts[e.a], o), sub(self.verts[e.b], o));
            let mut t = scale(cross(p, q), 0.5);
            if let Curve::Circle { center, axis, radius } = e.curve {
                let c = sub(center, o);
                let (u, v) = (sub(p, c), sub(q, c));
                let th = if e.a == e.b { std::f64::consts::TAU } else { turn(axis, u, v) };
                // the part between chord and arc
                t = add(t, scale(axis, 0.5 * radius * radius * (th - th.sin())));
            }
            s = add(s, scale(t, if fwd { 1.0 } else { -1.0 }));
        }
        s
    }

    fn face_volume(&self, f: &Face) -> f64 {
        match f.surface {
            Surface::Plane { o, n } => f.loops.iter().map(|l| dot(self.loop_area(l), n)).sum::<f64>() * dot(o, n) / 3.0,
            Surface::Cylinder { o, axis, radius, outward, from, turn, height } => {
                let side = cross(axis, from);
                let v = radius * height * (radius * turn + dot(o, from) * turn.sin() + dot(o, side) * (1.0 - turn.cos())) / 3.0;
                if outward { v } else { -v }
            }
        }
    }

    pub fn volume(&self) -> f64 {
        self.faces.iter().map(|f| self.face_volume(f)).sum()
    }

    /// Faces joined through edges. Fails unless every edge joins two faces that run along it in opposite
    /// directions and every loop is closed: then the shells enclose space.
    pub fn shells(&self) -> Result<Vec<Vec<usize>>> {
        let mut used: Vec<[Option<usize>; 2]> = vec![[None; 2]; self.edges.len()];
        for (fi, f) in self.faces.iter().enumerate() {
            for l in &f.loops {
                for (i, &(e, fwd)) in l.iter().enumerate() {
                    if used[e][fwd as usize].replace(fi).is_some() {
                        bail!("an edge is used twice in the same direction");
                    }
                    let (n, nf) = l[(i + 1) % l.len()];
                    let (end, start) = (if fwd { self.edges[e].b } else { self.edges[e].a }, if nf { self.edges[n].a } else { self.edges[n].b });
                    if end != start {
                        bail!("the outline of a face is not closed");
                    }
                }
            }
        }
        let mut up: Vec<usize> = (0..self.faces.len()).collect();
        fn root(up: &mut [usize], mut i: usize) -> usize {
            while up[i] != i {
                up[i] = up[up[i]];
                i = up[i];
            }
            i
        }
        for u in &used {
            match u {
                [Some(a), Some(b)] => {
                    let (a, b) = (root(&mut up, *a), root(&mut up, *b));
                    up[a.max(b)] = a.min(b);
                }
                [None, None] => {}
                _ => bail!("the surface is not closed"),
            }
        }
        let mut of: HashMap<usize, usize> = HashMap::new();
        let mut out: Vec<Vec<usize>> = Vec::new();
        for f in 0..self.faces.len() {
            let r = root(&mut up, f);
            let i = *of.entry(r).or_insert_with(|| {
                out.push(vec![]);
                out.len() - 1
            });
            out[i].push(f);
        }
        Ok(out)
    }

    /// The solids: an outer shell and the shells of the voids inside it.
    fn solids(&self) -> Result<Vec<(Vec<usize>, Vec<Vec<usize>>)>> {
        let mut solids: Vec<(Vec<usize>, Vec<Vec<usize>>)> = vec![];
        let mut voids = vec![];
        for s in self.shells()? {
            let v: f64 = s.iter().map(|&f| self.face_volume(&self.faces[f])).sum();
            if v > 0.0 { solids.push((s, vec![])) } else { voids.push(s) }
        }
        let bounds = |s: &[usize]| {
            let mut b = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for &(e, _) in s.iter().flat_map(|&f| self.faces[f].loops.iter().flatten()) {
                for p in [self.verts[self.edges[e].a], self.verts[self.edges[e].b]] {
                    for k in 0..3 {
                        b.0[k] = b.0[k].min(p[k]);
                        b.1[k] = b.1[k].max(p[k]);
                    }
                }
            }
            b
        };
        for v in voids {
            let b = bounds(&v);
            // the smallest solid around it
            let size = |b: &(V3, V3)| (0..3).map(|k| b.1[k] - b.0[k]).product::<f64>();
            let host = solids
                .iter_mut()
                .map(|s| (bounds(&s.0), s))
                .filter(|(o, _)| (0..3).all(|k| o.0[k] <= b.0[k] + 1e-9 && o.1[k] >= b.1[k] - 1e-9))
                .min_by(|x, y| size(&x.0).total_cmp(&size(&y.0)));
            match host {
                Some((_, s)) => s.1.push(v),
                None => bail!("a void lies outside every solid"),
            }
        }
        if solids.is_empty() {
            bail!("there is no solid");
        }
        Ok(solids)
    }

    /// Text of a STEP file with one solid per piece.
    pub fn step(&self, name: &str) -> Result<String> {
        let mut w = Writer::default();
        let origin = w.put("CARTESIAN_POINT('',(0.,0.,0.))".into());
        let (z, x) = (w.dir([0.0, 0.0, 1.0]), w.dir([1.0, 0.0, 0.0]));
        let world = w.put(format!("AXIS2_PLACEMENT_3D('',#{origin},#{z},#{x})"));
        let points: Vec<usize> = self.verts.iter().map(|p| w.point(*p)).collect();
        let verts: Vec<usize> = points.iter().map(|p| w.put(format!("VERTEX_POINT('',#{p})"))).collect();
        let edges: Vec<usize> = self
            .edges
            .iter()
            .map(|e| {
                let c = match e.curve {
                    Curve::Line => {
                        let d = w.dir(normalize(sub(self.verts[e.b], self.verts[e.a])));
                        let v = w.put(format!("VECTOR('',#{d},1.)"));
                        w.put(format!("LINE('',#{},#{v})", points[e.a]))
                    }
                    Curve::Circle { center, axis, radius } => {
                        let a = w.placement(center, axis, normalize(sub(self.verts[e.a], center)));
                        w.put(format!("CIRCLE('',#{a},{})", real(radius)))
                    }
                };
                w.put(format!("EDGE_CURVE('',#{},#{},#{c},.T.)", verts[e.a], verts[e.b]))
            })
            .collect();
        let faces: Vec<usize> = self
            .faces
            .iter()
            .map(|f| {
                let area: Vec<f64> = f.loops.iter().map(|l| norm(self.loop_area(l))).collect();
                let outer = (0..area.len()).max_by(|&a, &b| area[a].total_cmp(&area[b])).unwrap_or(0);
                let mut order: Vec<usize> = (0..f.loops.len()).collect();
                order.swap(0, outer);
                let mut bounds = vec![];
                for i in order {
                    let es: Vec<String> = f.loops[i].iter().map(|&(e, fwd)| format!("#{}", w.put(format!("ORIENTED_EDGE('',*,*,#{},{})", edges[e], flag(fwd))))).collect();
                    let l = w.put(format!("EDGE_LOOP('',({}))", es.join(",")));
                    bounds.push(format!("#{}", w.put(format!("{}('',#{l},.T.)", if i == outer { "FACE_OUTER_BOUND" } else { "FACE_BOUND" }))));
                }
                let (s, same) = match f.surface {
                    Surface::Plane { o, n } => {
                        let a = w.placement(o, n, across(n));
                        (w.put(format!("PLANE('',#{a})")), true)
                    }
                    Surface::Cylinder { o, axis, radius, outward, from, .. } => {
                        let a = w.placement(o, axis, from);
                        (w.put(format!("CYLINDRICAL_SURFACE('',#{a},{})", real(radius))), outward)
                    }
                };
                w.put(format!("ADVANCED_FACE({},({}),#{s},{})", text(&f.name), bounds.join(","), flag(same)))
            })
            .collect();
        let list = |s: &[usize]| s.iter().map(|&f| format!("#{}", faces[f])).collect::<Vec<_>>().join(",");
        let name = text(name);
        let mut items = vec![format!("#{world}")];
        for (outer, voids) in self.solids()? {
            let s = w.put(format!("CLOSED_SHELL('',({}))", list(&outer)));
            let voids: Vec<String> = voids
                .iter()
                .map(|v| {
                    let c = w.put(format!("CLOSED_SHELL('',({}))", list(v)));
                    // faces already point out of the solid
                    format!("#{}", w.put(format!("ORIENTED_CLOSED_SHELL('',*,#{c},.T.)")))
                })
                .collect();
            let id = if voids.is_empty() { w.put(format!("MANIFOLD_SOLID_BREP({name},#{s})")) } else { w.put(format!("BREP_WITH_VOIDS({name},#{s},({}))", voids.join(","))) };
            items.push(format!("#{id}"));
        }
        let mm = w.put("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))".into());
        let rad = w.put("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))".into());
        let sr = w.put("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())".into());
        let unc = w.put(format!("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#{mm},'distance_accuracy_value','')"));
        let ctx = w.put(format!("(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{mm},#{rad},#{sr})) REPRESENTATION_CONTEXT('',''))"));
        let shape = w.put(format!("ADVANCED_BREP_SHAPE_REPRESENTATION({name},({}),#{ctx})", items.join(",")));
        let app = w.put("APPLICATION_CONTEXT('core data for automotive mechanical design processes')".into());
        w.put(format!("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{app})"));
        let pc = w.put(format!("PRODUCT_CONTEXT('',#{app},'mechanical')"));
        let p = w.put(format!("PRODUCT({name},{name},'',(#{pc}))"));
        w.put(format!("PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#{p}))"));
        let pf = w.put(format!("PRODUCT_DEFINITION_FORMATION('','',#{p})"));
        let dc = w.put(format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')"));
        let pd = w.put(format!("PRODUCT_DEFINITION('design','',#{pf},#{dc})"));
        let ps = w.put(format!("PRODUCT_DEFINITION_SHAPE('','',#{pd})"));
        w.put(format!("SHAPE_DEFINITION_REPRESENTATION(#{ps},#{shape})"));
        Ok(format!(
            "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('SimCraft optimised shape'),'2;1');\nFILE_NAME({name},'',(''),(''),'SimCraft','SimCraft','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));\nENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n",
            w.text
        ))
    }

    pub fn write_step(&self, name: &str, path: &str) -> Result<()> {
        std::fs::write(path, self.step(name)?).with_context(|| format!("writing STEP '{path}'"))
    }
}

#[derive(Default)]
struct Writer {
    text: String,
    n: usize,
}

impl Writer {
    fn put(&mut self, s: String) -> usize {
        self.n += 1;
        let _ = writeln!(self.text, "#{}={s};", self.n);
        self.n
    }
    fn point(&mut self, p: V3) -> usize {
        self.put(format!("CARTESIAN_POINT('',({},{},{}))", real(p[0]), real(p[1]), real(p[2])))
    }
    fn dir(&mut self, p: V3) -> usize {
        self.put(format!("DIRECTION('',({},{},{}))", real(p[0]), real(p[1]), real(p[2])))
    }
    fn placement(&mut self, o: V3, z: V3, x: V3) -> usize {
        let (o, z, x) = (self.point(o), self.dir(z), self.dir(x));
        self.put(format!("AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})"))
    }
}

fn flag(b: bool) -> &'static str {
    if b { ".T." } else { ".F." }
}

/// STEP reals need a decimal point.
fn real(v: f64) -> String {
    let v = if v.abs() < 1e-13 { 0.0 } else { v };
    let s = format!("{v}");
    if s.contains('.') { s } else { format!("{s}.") }
}

fn text(s: &str) -> String {
    let clean: String = s.chars().map(|c| if c.is_ascii() && !c.is_ascii_control() && c != '\\' { c } else { '_' }).collect();
    format!("'{}'", clean.replace('\'', "''"))
}
