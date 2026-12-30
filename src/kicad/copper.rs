//! The copper of one net as a network of resistors, and the direct current in it.
//!
//! Tracks, arcs, filled zones, pads and via pads are rasterised per layer with 2×2 sub-samples; each pixel is a node of a
//! sheet-resistance network (conductance σ·t between neighbours, harmonic mean of their coverage). Via barrels and plated
//! holes join the layers (σ·π·d·t_plating / Δz, spread over the via pad's pixels). A pad that current enters or leaves by
//! is one conductor: a soldered pin holds all of it at one voltage. Solved with multigrid CG.

use super::*;
use crate::sparse::NodeSparse;
use rayon::prelude::*;

/// Copper resistivity at 20 °C [Ω·m] and its temperature coefficient [1/K].
const RHO20: f64 = 1.72e-8;
const ALPHA_CU: f64 = 0.00393;
const NONE: u32 = u32::MAX;

pub(super) struct Pad {
    pub reference: String,
    pub number: String,
    pub net: Option<String>,
    /// KiCad's electrical type of the pin ("power_in", "power_out", …), if the file has it.
    pub kind: String,
    /// Copper layers, top first.
    pub layers: Vec<usize>,
    pub geo: PadGeo,
    pub drill: Option<f64>,
    pub centre: P2,
}

/// A board file with its nets' names. Positions are those of the file (y down) unless said otherwise.
pub(super) struct BoardNets {
    pub board: PcbData,
    pub pads: Vec<Pad>,
    pub root: Sx,
    pub table: BTreeMap<String, String>,
}

impl BoardNets {
    pub fn load(path: &str) -> Result<BoardNets> {
        let meta = std::fs::metadata(path).map_err(|e| anyhow!("reading {path}: {e}"))?;
        if meta.len() > MAX_PCB_BYTES {
            bail!("KiCad board '{path}' is too large ({} MB; limit {} MB)", meta.len() / (1024 * 1024), MAX_PCB_BYTES / (1024 * 1024));
        }
        Self::from_text(&std::fs::read_to_string(path).map_err(|e| anyhow!("reading {path}: {e}"))?, path)
    }

    pub fn from_text(text: &str, path: &str) -> Result<BoardNets> {
        let board = PcbData::from_text(text, path)?;
        let root = parse(text)?;
        let table: BTreeMap<String, String> = root.all("net").filter_map(|n| Some((n.atom(1)?.to_string(), n.atom(2).unwrap_or("").to_string()))).collect();
        let mut out = BoardNets { board, pads: vec![], root, table };
        let mut pads = Vec::new();
        for fp in out.root.all("footprint").chain(out.root.all("module")) {
            let (fx, fy, frot) = fp.xy("at").unwrap_or((0.0, 0.0, 0.0));
            let reference = fp.all("property").find(|p| p.atom(1) == Some("Reference")).and_then(|p| p.atom(2)).or_else(|| fp.all("fp_text").find(|t| t.atom(1) == Some("reference")).and_then(|t| t.atom(2))).unwrap_or("?").to_string();
            for pad in fp.all("pad").filter(|p| p.atom(2) != Some("np_thru_hole")) {
                let mut layers: Vec<usize> = pad.layers().iter().filter(|l| l.ends_with(".Cu")).flat_map(|l| out.on(l)).collect();
                layers.sort_unstable();
                layers.dedup();
                let Some(geo) = pad_geometry(fx, fy, frot, pad).filter(|_| !layers.is_empty()) else { continue };
                let (px, py, _) = pad.xy("at").unwrap_or((0.0, 0.0, 0.0));
                let r = rot(px, py, frot);
                pads.push(Pad {
                    reference: reference.clone(),
                    number: pad.atom(1).unwrap_or("").to_string(),
                    net: dc::net_name(pad, &out.table),
                    kind: pad.str_of("pintype").unwrap_or("").to_string(),
                    layers,
                    geo,
                    drill: pad.get("drill").and_then(|d| d.num(1).or_else(|| d.num(2))),
                    centre: [fx + r[0], fy + r[1]],
                });
            }
        }
        out.pads = pads;
        Ok(out)
    }

    /// Copper layers that a layer name of the file stands for.
    pub fn on(&self, name: &str) -> Vec<usize> {
        let n = self.board.layers.len();
        match name {
            "*.Cu" => (0..n).collect(),
            "F&B.Cu" => vec![0, n - 1],
            _ => self.board.layers.iter().position(|l| l.0 == name).into_iter().collect(),
        }
    }

    /// Board coordinates: y up, origin at the lower left corner of the outline.
    pub fn to_board(&self, p: P2) -> P2 {
        [p[0] - self.board.frame[0], self.board.frame[1] - p[1]]
    }
}

pub(super) struct Barrel {
    pub at: P2,
    pub drill: f64,
    /// Resistors between each pair of layers: ranges of `edges`.
    pairs: Vec<(usize, usize)>,
}

/// The copper of one net on its raster.
pub(super) struct NetCopper {
    pub nx: usize,
    pub ny: usize,
    /// Pixel size [mm].
    pub res: f64,
    pub x0: f64,
    pub y0: f64,
    /// Narrowest track, via or round pad [mm].
    pub narrowest: f64,
    /// Straight pieces of track: layer, ends, width.
    pub tracks: Vec<(usize, P2, P2, f64)>,
    pub barrels: Vec<Barrel>,
    cover: Vec<Raster>,
    /// Node of each pixel (layer by layer), or NONE.
    id: Vec<u32>,
    /// Column, row and layer of each node.
    pub nodes: Vec<[u32; 3]>,
    edges: Vec<(u32, u32, f64)>,
    ptr: Vec<usize>,
    nbr: Vec<(u32, f64)>,
    /// Sheet conductance of each layer [S].
    sheet: Vec<f64>,
    thick: Vec<f64>,
}

/// Direct current in a net's copper.
pub(super) struct Flow {
    /// Voltage of each node against the reference [V]; 0 where no copper leads to the reference.
    pub v: Vec<f64>,
    pub live: Vec<bool>,
    /// Pads that current enters or leaves by, in the order given: voltage, or None when not joined to the reference.
    pub pad_volts: Vec<Option<f64>>,
    at_pad: Vec<bool>,
    pub unknowns: usize,
    pub iterations: usize,
}

pub(super) fn paint(r: &mut Raster, geo: &PadGeo) {
    match geo {
        PadGeo::Poly(p) => r.polygon(p),
        PadGeo::Capsule(a, b, w) => r.capsule(*a, *b, *w),
    }
}

/// Who is joined to each node: start of its list, and node and conductance.
fn neighbours(nodes: usize, edges: &[(u32, u32, f64)]) -> (Vec<usize>, Vec<(u32, f64)>) {
    let mut ptr = vec![0usize; nodes + 1];
    for &(a, b, _) in edges {
        ptr[a as usize + 1] += 1;
        ptr[b as usize + 1] += 1;
    }
    for i in 0..nodes {
        ptr[i + 1] += ptr[i];
    }
    let mut next = ptr.clone();
    let mut nbr = vec![(0u32, 0.0); edges.len() * 2];
    for &(a, b, g) in edges {
        for (p, q) in [(a, b), (b, a)] {
            nbr[next[p as usize]] = (q, g);
            next[p as usize] += 1;
        }
    }
    (ptr, nbr)
}

/// A net with some pads as conductors, ready for any currents into them.
pub(super) struct Wired {
    group: Vec<u32>,
    /// A node of each pad; one that lies under another pad shares that one's.
    first: Vec<Option<u32>>,
    pub live: Vec<bool>,
    row_of: Vec<u32>,
    lead: Vec<u32>,
    pad_row: Vec<u32>,
    /// Equations, and column, row and layer of each unknown.
    a: NodeSparse,
    at: Vec<[u32; 3]>,
}
impl Wired {
    fn right(&self, amps: &[f64]) -> Vec<f64> {
        let mut rhs = vec![0.0; self.lead.len()];
        for (r, amps) in self.pad_row[1..].iter().zip(amps) {
            if *r != NONE {
                rhs[*r as usize] += *amps;
            }
        }
        rhs
    }
    fn spread(&self, x: &[f64]) -> Vec<f64> {
        self.row_of.iter().map(|r| if *r == NONE { 0.0 } else { x[*r as usize] }).collect()
    }
    /// Voltage of each node, and the steps it took, with `amps` into each pad.
    fn volts(&self, amps: &[f64]) -> Result<(Vec<f64>, usize)> {
        let rhs = self.right(amps);
        let mut x = vec![0.0; rhs.len()];
        let mut steps = 0;
        if rhs.iter().any(|v| *v != 0.0) {
            steps = crate::multigrid::Multigrid::new(&self.a, &self.at)?.solve(&rhs, &mut x, 1e-9, 3000)?;
        }
        Ok((self.spread(&x), steps))
    }
    /// What `take` makes of the voltages for each of many sets of currents: factored once.
    pub fn each<T: Send>(&self, sets: &[Vec<f64>], take: impl Fn(Vec<f64>) -> T + Sync) -> Result<Vec<T>> {
        let a = &self.a;
        let entries = || (0..self.lead.len()).flat_map(|r| (a.ptr[r]..a.ptr[r + 1]).map(move |k| (r as u32, a.adj[k], a.vals[k]))).filter(|e| e.0 >= e.1);
        let places: Vec<P2> = self.at.iter().map(|c| [c[0] as f64, c[1] as f64]).collect();
        let shape = crate::motor::sparse2d::Pattern::new(places.len(), &entries().map(|e| (e.0, e.1)).collect::<Vec<_>>(), &places);
        let mut vals = shape.zeros();
        entries().for_each(|(r, c, v)| vals[shape.place(r, c)] += v);
        let f = shape.factor(&vals)?;
        Ok(sets.par_iter().map(|s| take(self.spread(&f.solve(&self.right(s))))).collect())
    }
    /// Voltage of pad `i` in an answer of `volts`; None when no copper joins it to the reference.
    pub fn at_pad(&self, v: &[f64], i: usize) -> Option<f64> {
        let k = self.first[i + 1]? as usize;
        self.live[k].then(|| v[k])
    }
}

impl NetCopper {
    /// `extra`: pads that belong to the net although the file does not say so.
    pub fn build(b: &BoardNets, net: &str, extra: &[usize], temperature_c: f64, max_pixels: usize) -> Result<NetCopper> {
        let nl = b.board.layers.len();
        let ours = |s: &Sx| dc::net_name(s, &b.table).as_deref() == Some(net);
        // ---- copper of the net
        let mut tracks: Vec<(usize, P2, P2, f64)> = Vec::new();
        for s in b.root.all("segment").chain(b.root.all("arc")).filter(|s| ours(s)) {
            let (Some(p), Some(q), Some(w)) = (s.xy("start"), s.xy("end"), s.get("width").and_then(|w| w.num(1))) else { continue };
            let (p, q) = ([p.0, p.1], [q.0, q.1]);
            let pts = s.xy("mid").map_or(vec![p, q], |m| arc_points(p, [m.0, m.1], q));
            for l in b.on(s.str_of("layer").unwrap_or("F.Cu")) {
                tracks.extend(pts.windows(2).map(|p| (l, p[0], p[1], w)));
            }
        }
        let mut vias: Vec<(P2, f64, f64, usize, usize)> = Vec::new();
        for v in b.root.all("via").filter(|v| ours(v)) {
            if let (Some((x, y, _)), Some(d)) = (v.xy("at"), v.get("size").and_then(|s| s.num(1))) {
                let drill = via_drill(v, d);
                let span: Vec<usize> = v.layers().iter().flat_map(|l| b.on(l)).collect();
                let (l0, l1) = (span.iter().copied().min().unwrap_or(0), span.iter().copied().max().unwrap_or(nl - 1));
                vias.push(([x, y], d, drill, l0, l1));
            }
        }
        let mut zones: Vec<(String, Vec<P2>)> = Vec::new();
        for z in b.root.all("zone").filter(|z| ours(z)) {
            for fp in z.all("filled_polygon") {
                let layer = fp.str_of("layer").map(String::from).or_else(|| z.layers().first().cloned()).unwrap_or_default();
                let pts: Vec<P2> = fp.get("pts").map(|p| p.all("xy").filter_map(|q| Some([q.num(1)?, q.num(2)?])).collect()).unwrap_or_default();
                zones.push((layer, pts));
            }
        }
        let pads: Vec<&Pad> = b.pads.iter().enumerate().filter(|(i, p)| extra.contains(i) || p.net.as_deref() == Some(net)).map(|(_, p)| p).collect();
        // ---- raster frame around it
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        let mut grow = |p: P2, r: f64| {
            lo = [lo[0].min(p[0] - r), lo[1].min(p[1] - r)];
            hi = [hi[0].max(p[0] + r), hi[1].max(p[1] + r)];
        };
        let mut wmin = f64::INFINITY;
        for t in &tracks {
            grow(t.1, t.3);
            grow(t.2, t.3);
            wmin = wmin.min(t.3);
        }
        for z in &zones {
            z.1.iter().for_each(|p| grow(*p, 0.0));
        }
        for v in &vias {
            grow(v.0, v.1);
            wmin = wmin.min(v.1);
        }
        for p in &pads {
            match &p.geo {
                PadGeo::Poly(p) => p.iter().for_each(|q| grow(*q, 0.0)),
                PadGeo::Capsule(a, b, w) => {
                    grow(*a, *w);
                    grow(*b, *w);
                    wmin = wmin.min(*w);
                }
            }
        }
        if !wmin.is_finite() {
            wmin = 0.5;
        }
        let (sx, sy) = (hi[0] - lo[0], hi[1] - lo[1]);
        if !sx.is_finite() || !sy.is_finite() {
            bail!("net '{net}' has no copper on this board");
        }
        let mut res = (wmin / 4.0).clamp(0.02, 0.25);
        while ((sx / res) + 3.0) * ((sy / res) + 3.0) * nl as f64 > max_pixels as f64 {
            res *= 1.25;
        }
        let (nx, ny) = ((sx / res).ceil() as usize + 2, (sy / res).ceil() as usize + 2);
        let np = nx.checked_mul(ny).ok_or_else(|| anyhow!("DC raster dimensions overflow"))?;
        if nl.checked_mul(np).is_none_or(|tot| tot > max_pixels * 2) {
            bail!("DC raster exceeds pixel limit");
        }
        let (x0, y0) = (lo[0] - res, lo[1] - res);
        let mut cover: Vec<Raster> = (0..nl).map(|_| Raster { nx, ny, res, x0, y0, bits: vec![0u8; np] }).collect();
        for (l, p, q, w) in &tracks {
            cover[*l].capsule(*p, *q, *w);
        }
        for (layer, pts) in &zones {
            for l in b.on(layer) {
                cover[l].polygon(pts);
            }
        }
        for p in &pads {
            for &l in &p.layers {
                paint(&mut cover[l], &p.geo);
            }
        }
        for v in &vias {
            for r in cover.iter_mut().take(v.4 + 1).skip(v.3) {
                r.capsule(v.0, v.0, v.1);
            }
        }
        // ---- network
        let sigma = 1.0 / (RHO20 * (1.0 + ALPHA_CU * (temperature_c - 20.0)));
        let sheet: Vec<f64> = b.board.layers.iter().map(|l| sigma * l.1 * 1e-3).collect();
        let mut id = vec![NONE; nl * np];
        let mut nodes: Vec<[u32; 3]> = Vec::new();
        for (l, r) in cover.iter().enumerate() {
            for (k, _) in r.bits.iter().enumerate().filter(|(_, b)| **b != 0) {
                id[l * np + k] = nodes.len() as u32;
                nodes.push([(k % nx) as u32, (k / nx) as u32, l as u32]);
            }
        }
        let share = |l: usize, k: usize| cover[l].bits[k].count_ones() as f64 / 4.0;
        let mut edges: Vec<(u32, u32, f64)> = Vec::new();
        for (a, n) in nodes.iter().enumerate() {
            let (i, j, l) = (n[0] as usize, n[1] as usize, n[2] as usize);
            let k = i + j * nx;
            for k2 in [(i + 1 < nx).then_some(k + 1), (j + 1 < ny).then_some(k + nx)].into_iter().flatten() {
                let q = id[l * np + k2];
                if q != NONE {
                    let (f1, f2) = (share(l, k), share(l, k2));
                    edges.push((a as u32, q, sheet[l] * 2.0 * f1 * f2 / (f1 + f2)));
                }
            }
        }
        // barrels: vias and plated pad holes; (centre, pad diameter, drill, first and last layer)
        let mut holes = vias;
        for p in &pads {
            if let (Some(d), [first, .., last]) = (p.drill, p.layers.as_slice()) {
                let w = match &p.geo {
                    PadGeo::Capsule(_, _, w) => *w,
                    PadGeo::Poly(_) => d * 1.5,
                };
                holes.push((p.centre, w.max(d), d, *first, *last));
            }
        }
        let mut barrels = Vec::new();
        for (c, d, drill, l0, l1) in holes {
            let r = (d / 2.0).max(0.75 * res);
            let (i0, i1) = (((c[0] - r - x0) / res).floor().max(0.0) as usize, (((c[0] + r - x0) / res).ceil() as usize).min(nx - 1));
            let (j0, j1) = (((c[1] - r - y0) / res).floor().max(0.0) as usize, (((c[1] + r - y0) / res).ceil() as usize).min(ny - 1));
            let ring: Vec<usize> = (j0..=j1)
                .flat_map(|j| (i0..=i1).map(move |i| (i, j)))
                .filter(|&(i, j)| {
                    let p = [x0 + (i as f64 + 0.5) * res, y0 + (j as f64 + 0.5) * res];
                    (p[0] - c[0]).powi(2) + (p[1] - c[1]).powi(2) <= r * r
                })
                .map(|(i, j)| i + j * nx)
                .collect();
            let mut pairs = Vec::new();
            for l in l0..l1 {
                let joined: Vec<(u32, u32)> = ring.iter().map(|&k| (id[l * np + k], id[(l + 1) * np + k])).filter(|(a, b)| *a != NONE && *b != NONE).collect();
                if joined.is_empty() {
                    continue;
                }
                let dz = (b.board.heights[l] - b.board.heights[l + 1]).max(1e-3) * 1e-3;
                let g = sigma * std::f64::consts::PI * drill * 1e-3 * PLATING * 1e-3 / dz / joined.len() as f64;
                let s0 = edges.len();
                edges.extend(joined.into_iter().map(|(a, b)| (a, b, g)));
                pairs.push((s0, edges.len()));
            }
            barrels.push(Barrel { at: c, drill, pairs });
        }
        let (ptr, nbr) = neighbours(nodes.len(), &edges);
        let thick = b.board.layers.iter().map(|l| l.1).collect();
        Ok(NetCopper { nx, ny, res, x0, y0, narrowest: wmin, tracks, barrels, cover, id, nodes, edges, ptr, nbr, sheet, thick })
    }

    /// Copper share of a pixel of a layer.
    pub fn share(&self, l: usize, k: usize) -> f64 {
        self.cover[l].bits[k].count_ones() as f64 / 4.0
    }

    /// Node of a pixel of a layer, if there is copper.
    pub fn node(&self, l: usize, k: usize) -> Option<usize> {
        let n = self.id[l * self.nx * self.ny + k];
        (n != NONE).then_some(n as usize)
    }

    /// Node at a point of a layer, if there is copper.
    pub fn node_at(&self, l: usize, p: P2) -> Option<usize> {
        let (i, j) = (((p[0] - self.x0) / self.res).floor(), ((p[1] - self.y0) / self.res).floor());
        if i < 0.0 || j < 0.0 || i >= self.nx as f64 || j >= self.ny as f64 {
            return None;
        }
        let n = self.id[l * self.nx * self.ny + i as usize + j as usize * self.nx];
        (n != NONE).then_some(n as usize)
    }

    pub fn centre(&self, n: usize) -> P2 {
        self.cover[0].centre(self.nodes[n][0] as usize, self.nodes[n][1] as usize)
    }

    /// Nodes under a pad, on all its layers.
    pub fn pad_nodes(&self, b: &BoardNets, pad: usize) -> Vec<u32> {
        let p = &b.pads[pad];
        let np = self.nx * self.ny;
        let mut r = Raster { nx: self.nx, ny: self.ny, res: self.res, x0: self.x0, y0: self.y0, bits: vec![0u8; np] };
        paint(&mut r, &p.geo);
        let under: Vec<usize> = (0..np).filter(|&k| r.bits[k] != 0).collect();
        p.layers.iter().flat_map(|l| under.iter().map(move |k| l * np + k)).map(|k| self.id[k]).filter(|n| *n != NONE).collect()
    }

    /// Copper joined to the `reference` pads: the pads of `enter` count as one conductor each.
    fn joined(&self, group: &[u32], members: &[Vec<u32>]) -> Vec<bool> {
        let mut seen = vec![false; self.nodes.len()];
        let mut stack: Vec<u32> = members[0].clone();
        stack.iter().for_each(|&i| seen[i as usize] = true);
        while let Some(i) = stack.pop() {
            let mut visit = |j: u32| {
                if !seen[j as usize] {
                    seen[j as usize] = true;
                    stack.push(j);
                }
            };
            self.nbr[self.ptr[i as usize]..self.ptr[i as usize + 1]].iter().for_each(|e| visit(e.0));
            if group[i as usize] != NONE {
                members[group[i as usize] as usize].iter().for_each(|&j| visit(j));
            }
        }
        seen
    }

    /// The net with the `reference` pads held at 0 V and each of `pads` as one conductor.
    pub fn wire(&self, b: &BoardNets, reference: &[usize], pads: &[usize]) -> Result<Wired> {
        let n = self.nodes.len();
        // group 0 is the reference
        let mut group = vec![NONE; n];
        let mut members: Vec<Vec<u32>> = vec![vec![]; pads.len() + 1];
        let mut first = vec![None; pads.len() + 1];
        for (g, pad) in reference.iter().map(|p| (0, *p)).chain(pads.iter().enumerate().map(|(i, p)| (i + 1, *p))) {
            for k in self.pad_nodes(b, pad) {
                first[g] = first[g].or(Some(k));
                if group[k as usize] == NONE {
                    group[k as usize] = g as u32;
                    members[g].push(k);
                }
            }
        }
        let live = self.joined(&group, &members);
        // ---- unknowns: one for each node, but one for a whole pad
        let mut row_of = vec![NONE; n];
        let mut lead: Vec<u32> = Vec::new();
        let mut pad_row = vec![NONE; members.len()];
        for i in 0..n {
            let g = group[i];
            if !live[i] || g == 0 {
                continue;
            }
            if g != NONE && pad_row[g as usize] != NONE {
                row_of[i] = pad_row[g as usize];
                continue;
            }
            row_of[i] = lead.len() as u32;
            if g != NONE {
                pad_row[g as usize] = lead.len() as u32;
            }
            lead.push(i as u32);
        }
        for (r, k) in pad_row.iter_mut().zip(&first).skip(1).filter(|p| *p.0 == NONE) {
            *r = k.map_or(NONE, |k| row_of[k as usize]);
        }
        let mut ptr = vec![0usize];
        let (mut adj, mut vals) = (Vec::with_capacity(5 * lead.len()), Vec::with_capacity(5 * lead.len()));
        let mut row: Vec<(u32, f64)> = Vec::new();
        for (r, i) in lead.iter().enumerate() {
            let one = [*i];
            let g = group[*i as usize];
            let from: &[u32] = if g == NONE { &one } else { &members[g as usize] };
            row.clear();
            row.push((r as u32, 0.0));
            for i in from {
                for &(j, g) in &self.nbr[self.ptr[*i as usize]..self.ptr[*i as usize + 1]] {
                    let q = row_of[j as usize];
                    if q == r as u32 {
                        continue;
                    }
                    row[0].1 += g;
                    if q != NONE {
                        row.push((q, -g));
                    }
                }
            }
            row.sort_unstable_by_key(|e| e.0);
            let start = adj.len();
            for &(c, v) in &row {
                if adj.len() > start && adj.last() == Some(&c) {
                    *vals.last_mut().unwrap() += v;
                } else {
                    adj.push(c);
                    vals.push(v);
                }
            }
            ptr.push(adj.len());
        }
        // layers are coupled only through via barrels: keep them apart in the aggregation (the layer
        // coordinate is spread so 2×2×2 blocks never merge two layers)
        let at: Vec<[u32; 3]> = lead.iter().map(|&i| self.nodes[i as usize]).map(|c| [c[0], c[1], c[2] << 16]).collect();
        let a = NodeSparse { bs: 1, ptr, adj, vals, hang: None, condensed: false };
        Ok(Wired { group, first, live, row_of, lead, pad_row, a, at })
    }

    /// Hold the `reference` pads at 0 V and let `enter` amps in at each of the other pads (negative: out).
    pub fn solve(&self, b: &BoardNets, reference: &[usize], enter: &[(usize, f64)]) -> Result<Flow> {
        let pads: Vec<usize> = enter.iter().map(|p| p.0).collect();
        let w = self.wire(b, reference, &pads)?;
        let (v, iterations) = w.volts(&enter.iter().map(|p| p.1).collect::<Vec<_>>())?;
        let pad_volts = (0..pads.len()).map(|i| w.at_pad(&v, i)).collect();
        Ok(Flow { v, live: w.live, pad_volts, at_pad: w.group.iter().map(|g| *g != NONE).collect(), unknowns: w.lead.len(), iterations })
    }

    /// Give the copper other conductances: per square at each node, and of a barrel (its drill) between two layers [mm apart].
    pub fn reweigh(&mut self, b: &BoardNets, sheet: &[f64], barrel: impl Fn(f64, f64) -> f64) {
        let flat = self.barrels.iter().flat_map(|b| &b.pairs).map(|p| p.0).min().unwrap_or(self.edges.len());
        for k in 0..flat {
            let (p, q, _) = self.edges[k];
            let f = |n: u32| {
                let c = self.nodes[n as usize];
                self.share(c[2] as usize, c[0] as usize + c[1] as usize * self.nx) * sheet[n as usize]
            };
            let (f, g) = (f(p), f(q));
            self.edges[k].2 = 2.0 * f * g / (f + g);
        }
        for r in &self.barrels {
            for &(s, e) in &r.pairs {
                let (p, q, _) = self.edges[s];
                let at = |n: u32| b.board.heights[self.nodes[n as usize][2] as usize];
                let g = barrel(r.drill, (at(p) - at(q)).abs().max(1e-3)) / (e - s) as f64;
                self.edges[s..e].iter_mut().for_each(|x| x.2 = g);
            }
        }
        (self.ptr, self.nbr) = neighbours(self.nodes.len(), &self.edges);
    }

    /// Which of `pads` copper joins to the `reference` pads.
    pub fn reaches(&self, b: &BoardNets, reference: &[usize], pads: &[usize]) -> Vec<bool> {
        let mut members = vec![vec![]];
        members[0] = reference.iter().flat_map(|p| self.pad_nodes(b, *p)).collect();
        let live = self.joined(&vec![NONE; self.nodes.len()], &members);
        pads.iter().map(|p| self.pad_nodes(b, *p).iter().any(|n| live[*n as usize])).collect()
    }

    /// Sheet current K = −G□ ∇V at a pixel [A/m].
    fn sheet_current(&self, f: &Flow, l: usize, i: usize, j: usize) -> [f64; 2] {
        let np = self.nx * self.ny;
        let at = |i: usize, j: usize| -> Option<f64> {
            let a = self.id[l * np + i + j * self.nx];
            (a != NONE && f.live[a as usize]).then(|| f.v[a as usize])
        };
        let Some(c) = at(i, j) else { return [0.0; 2] };
        let h = self.res * 1e-3;
        let d = |p: Option<f64>, q: Option<f64>| match (p, q) {
            (Some(p), Some(q)) => (q - p) / (2.0 * h),
            (Some(p), None) => (c - p) / h,
            (None, Some(q)) => (q - c) / h,
            _ => 0.0,
        };
        let gx = d(if i > 0 { at(i - 1, j) } else { None }, if i + 1 < self.nx { at(i + 1, j) } else { None });
        let gy = d(if j > 0 { at(i, j - 1) } else { None }, if j + 1 < self.ny { at(i, j + 1) } else { None });
        // a partly covered edge pixel carries current only in its copper share
        let g = self.sheet[l] * self.share(l, i + j * self.nx);
        [-g * gx, -g * gy]
    }

    /// Current density at a node [A/mm²].
    pub fn density(&self, f: &Flow, n: usize) -> f64 {
        let [i, j, l] = self.nodes[n].map(|x| x as usize);
        let k = self.sheet_current(f, l, i, j);
        k[0].hypot(k[1]) / (self.thick[l] * 1e-3) / 1e6
    }

    /// Highest current density outside the pads the current enters by, and between edge pixels: (A/mm², layer, place).
    pub fn peak_density(&self, f: &Flow) -> (f64, usize, P2) {
        let mut best = (0.0f64, 0usize, [0.0; 2]);
        for (n, c) in self.nodes.iter().enumerate() {
            let l = c[2] as usize;
            if !f.live[n] || f.at_pad[n] || self.share(l, c[0] as usize + c[1] as usize * self.nx) < 1.0 {
                continue;
            }
            let d = self.density(f, n);
            if d > best.0 {
                best = (d, l, self.centre(n));
            }
        }
        best
    }

    /// Current through a track: K·t̂ integrated across its width at the middle of the segment [A].
    pub fn through(&self, f: &Flow, l: usize, a: P2, b: P2, w: f64) -> f64 {
        let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt().max(1e-12);
        let t = [(b[0] - a[0]) / len, (b[1] - a[1]) / len];
        let m = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
        let n = ((w / (self.res / 2.0)).ceil() as usize).max(4);
        let ds = w / n as f64;
        let pixel = |x: f64, lo: f64, n: usize| (((x - lo) / self.res).floor().max(0.0) as usize).min(n - 1);
        (0..n)
            .map(|q| {
                let s = -w / 2.0 + (q as f64 + 0.5) * ds;
                let k = self.sheet_current(f, l, pixel(m[0] - s * t[1], self.x0, self.nx), pixel(m[1] + s * t[0], self.y0, self.ny));
                (k[0] * t[0] + k[1] * t[1]) * ds * 1e-3
            })
            .sum::<f64>()
            .abs()
    }

    /// Current in each barrel: the most of its layer pairs [A].
    pub fn barrel_currents(&self, f: &Flow) -> Vec<f64> {
        self.barrels.iter().map(|b| b.pairs.iter().map(|&(s, e)| self.edges[s..e].iter().map(|&(p, q, g)| g * (f.v[p as usize] - f.v[q as usize])).sum::<f64>().abs()).fold(0.0, f64::max)).collect()
    }

    /// Heat made in the copper: (board x, y, height above the bottom face [mm], W), all of the I²R loss.
    pub fn heat(&self, b: &BoardNets, f: &Flow) -> Vec<([f64; 3], f64)> {
        let mut w = vec![0.0; self.nodes.len()];
        for &(p, q, g) in &self.edges {
            let (p, q) = (p as usize, q as usize);
            if f.live[p] && f.live[q] {
                let e = 0.5 * g * (f.v[p] - f.v[q]).powi(2);
                w[p] += e;
                w[q] += e;
            }
        }
        w.iter()
            .enumerate()
            .filter(|(_, w)| **w > 0.0)
            .map(|(n, w)| {
                let p = b.to_board(self.centre(n));
                ([p[0], p[1], b.board.heights[self.nodes[n][2] as usize]], *w)
            })
            .collect()
    }
}
