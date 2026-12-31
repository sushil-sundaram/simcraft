//! The fields in a cut across parallel tracks: capacitance and inductance per metre of every line in it.
//!
//! The cut is a stack of bands (insulation, copper layers, solder mask, air) with bars of copper in them. Potentials live on
//! the nodes of a rectangular grid that is fine at the edges of the copper and grows with the distance from it; each cell
//! has its own permittivity. The same cut without any insulation gives the inductance, L = µ₀ε₀ C₀⁻¹: the current runs on
//! the surface of the copper, as it does from some 10 MHz up. The grid's equations are solved directly.

const EPS0: f64 = 8.854_187_812_8e-12;
const MU0: f64 = 1.256_637_062_12e-6;
/// Growth of the cells with the distance from an edge of copper.
const APART: f64 = 0.1;
const GROW: f64 = 0.2;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bar {
    pub x0: f64,
    pub x1: f64,
    pub band: usize,
    /// 0: ground and supplies, held at 0 V; 1, 2, …: the lines.
    pub line: usize,
}

/// Lengths in mm, bands from the bottom up.
#[derive(Debug, Clone, Default)]
pub struct Section {
    pub half: f64,
    /// Height and permittivity.
    pub bands: Vec<(f64, f64)>,
    pub bars: Vec<Bar>,
    /// Solder mask over the outer copper layers, given by their bands: (band, copper faces up), thickness and permittivity.
    pub coat: Vec<(usize, bool)>,
    pub mask: (f64, f64),
}

/// Per metre of length, line by line: capacitance [F/m] and inductance [H/m] matrices.
#[derive(Debug, Clone)]
pub struct Lines {
    pub c: Vec<Vec<f64>>,
    pub l: Vec<Vec<f64>>,
    /// How much of the outside each line sees [mm]: the width of bare plane that catches as many field lines from afar.
    pub open: Vec<f64>,
}

impl Lines {
    /// Impedance of one line while the others are quiet [Ω].
    pub fn z0(&self, i: usize) -> f64 {
        (self.l[i][i] / self.c[i][i]).sqrt()
    }
    /// Delay of one line [s/m].
    pub fn delay(&self, i: usize) -> f64 {
        (self.l[i][i] * self.c[i][i]).sqrt()
    }
    /// Impedance between two lines that carry opposite signals [Ω].
    pub fn zdiff(&self, i: usize, j: usize) -> f64 {
        ((self.l[i][i] + self.l[j][j] - 2.0 * self.l[i][j]) / (0.25 * (self.c[i][i] + self.c[j][j] - 2.0 * self.c[i][j]))).sqrt()
    }
    /// Crosstalk coefficients of line j on line i: backward (share of the swing on a long coupled run) and forward
    /// (dimensionless; times delay over rise time).
    pub fn coupling(&self, i: usize, j: usize) -> (f64, f64) {
        let kc = -self.c[i][j] / (self.c[i][i] * self.c[j][j]).sqrt();
        let kl = self.l[i][j] / (self.l[i][i] * self.l[j][j]).sqrt();
        (0.25 * (kc + kl), 0.5 * (kc - kl))
    }
}

/// Places from `hard[0]` to its last, through all of them, with steps of about `size`.
fn steps(hard: &[f64], size: &dyn Fn(f64) -> f64) -> Vec<f64> {
    let mut out = vec![hard[0]];
    for w in hard.windows(2) {
        let mut at = vec![0.0];
        let mut s = 0.0;
        while s < w[1] - w[0] {
            // the size half a step on, so that cells also shrink towards the next edge
            let h = size(w[0] + s);
            s += size((w[0] + s + 0.5 * h).min(w[1]));
            at.push(s);
        }
        let n = at.len();
        // the last step may be a sliver: drop it when that fits better
        if n > 2 && s - (w[1] - w[0]) > 0.5 * (at[n - 1] - at[n - 2]) {
            at.pop();
        }
        let scale = (w[1] - w[0]) / at[at.len() - 1];
        out.extend(at[1..at.len() - 1].iter().map(|a| w[0] + a * scale));
        out.push(w[1]);
    }
    out
}

thread_local! {
    /// The matrix's memory, kept for the next cut: asking the system for a megabyte each time costs more than the arithmetic.
    static ROOM: std::cell::RefCell<Vec<f64>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// Symmetric positive definite band matrix, factored in place as LDLᵀ; `a[i·(b+1) + k]` holds the entry (i, i+k).
struct Band {
    n: usize,
    b: usize,
    a: Vec<f64>,
}
impl Band {
    /// Four rows at a time, which spares the memory.
    fn factor(&mut self) {
        const M: usize = 4;
        let w = self.b + 1;
        // the rows as they are before they are divided by their diagonal, with zeros behind
        let mut rows = [(); M].map(|_| vec![0.0; w + M]);
        for i in (0..self.n).step_by(M) {
            let m = M.min(self.n - i);
            let mut d = [0.0; M];
            for p in 0..M {
                if p >= m {
                    rows[p].fill(0.0);
                    continue;
                }
                let own = &mut self.a[(i + p) * w..(i + p + 1) * w];
                for q in 0..p {
                    let f = rows[q].get(p - q).copied().unwrap_or(0.0) * d[q];
                    own.iter_mut().zip(&rows[q][p - q..]).for_each(|(t, r)| *t -= f * r);
                }
                rows[p][..w].copy_from_slice(own);
                d[p] = 1.0 / own[0];
                own[1..].iter_mut().for_each(|v| *v *= d[p]);
            }
            let [r0, r1, r2, r3] = &rows;
            for t in i + M..(i + M + self.b).min(self.n) {
                let k = t - i;
                let at = |r: &[f64], p: usize| r.get(k - p).copied().unwrap_or(0.0) * d[p];
                let f = [at(r0, 0), at(r1, 1), at(r2, 2), at(r3, 3)];
                if f == [0.0; M] {
                    continue;
                }
                let len = (w + 3).saturating_sub(k);
                let to = &mut self.a[t * w..t * w + len];
                let (r0, r1, r2, r3) = (&r0[k..k + len], &r1[k - 1..k - 1 + len], &r2[k - 2..k - 2 + len], &r3[k - 3..k - 3 + len]);
                for x in 0..len {
                    to[x] -= f[0] * r0[x] + f[1] * r1[x] + f[2] * r2[x] + f[3] * r3[x];
                }
            }
        }
    }
    /// L⁻¹x in place, and what D⁻¹ then makes of it: aᵀA⁻¹b is the product of the two.
    fn halfway(&self, x: &mut [f64]) -> Vec<f64> {
        let w = self.b + 1;
        for i in 0..self.n {
            let v = x[i];
            if v != 0.0 {
                let m = w.min(self.n - i);
                x[i + 1..i + m].iter_mut().zip(&self.a[i * w + 1..i * w + m]).for_each(|(x, a)| *x -= a * v);
            }
        }
        x.iter().enumerate().map(|(i, v)| v / self.a[i * w]).collect()
    }
}

impl Section {
    /// `fine`: cells across the smallest measure of the first line (its width or thickness), at its edges.
    pub fn solve(&self, fine: f64) -> Lines {
        self.run(fine, false).0
    }

    /// Also how much of the skin's resistance each line has per metre: R = Rs·m, with Rs the resistance of a square of
    /// copper as deep as the current. By Wheeler's rule it is what the inductance gains when all copper loses a thin skin.
    pub fn solve_lossy(&self, fine: f64) -> (Lines, Vec<Vec<f64>>) {
        let (l, m) = self.run(fine, true);
        (l, m.unwrap_or_default())
    }

    fn run(&self, fine: f64, lossy: bool) -> (Lines, Option<Vec<Vec<f64>>>) {
        let n_lines = self.bars.iter().map(|b| b.line).max().unwrap_or(0);
        let mut z = vec![0.0];
        for b in &self.bands {
            z.push(z[z.len() - 1] + b.0);
        }
        // ---- cell sizes: h0 at the edges of the first line, coarser at copper far from it
        let mine: Vec<&Bar> = self.bars.iter().filter(|b| b.line == 1).collect();
        let measure = |b: &Bar| (b.x1 - b.x0).min(4.0 * self.bands[b.band].0.max(0.02 * (b.x1 - b.x0)));
        let small = mine.iter().map(|b| measure(b)).fold(f64::INFINITY, f64::min);
        // a narrow gap to a neighbour needs fine cells as much as a narrow track
        let gap = self.bars.iter().filter(|b| b.line != 1 && b.band == mine[0].band).flat_map(|b| mine.iter().map(move |m| (b.x0 - m.x1).max(m.x0 - b.x1))).filter(|g| *g > 1e-6).fold(f64::INFINITY, f64::min);
        let h0 = small.min(gap) / fine;
        // the skin that is taken off: thin, but as thick as the grid can tell
        let skin = lossy.then(|| {
            let t = mine.iter().map(|b| self.bands[b.band].0).fold(f64::INFINITY, f64::min);
            (0.45 * h0).min(t / 4.0)
        });
        let far = |x: f64, zz: f64| mine.iter().map(|b| (b.x0 - x).max(x - b.x1).max(0.0).hypot((z[b.band] - zz).max(zz - z[b.band + 1]).max(0.0))).fold(f64::INFINITY, f64::min);
        let mut xs: Vec<(f64, f64)> = Vec::new();
        let mut zs: Vec<(f64, f64)> = Vec::new();
        for b in &self.bars {
            for (x, zz) in [(b.x0, z[b.band]), (b.x1, z[b.band]), (b.x0, z[b.band + 1]), (b.x1, z[b.band + 1])] {
                // the two edges of a line never become one, however far away it is
                let h = if b.line > 0 { (h0.max(measure(b).min(gap) / fine) + 0.01 * far(x, zz)).min(0.6 * (b.x1 - b.x0)) } else { h0 + APART * far(x, zz) };
                if x.abs() < self.half * (1.0 - 1e-9) {
                    xs.push((x, h));
                    zs.push((zz, h));
                } else {
                    // a face that runs through: no corner here
                    zs.push((zz, 2.0 * h0 + 0.2 * far(x.clamp(mine[0].x0, mine[0].x1), zz)));
                }
            }
        }
        let size = |p: &[(f64, f64)], q: f64| p.iter().map(|(a, h)| h + GROW * (q - a).abs()).fold(self.half / 3.0, f64::min);
        // edges closer together than the cells there become one
        let mut hard = vec![-self.half, self.half];
        let mut order: Vec<(f64, f64)> = xs.clone();
        order.sort_by(|a, b| a.1.total_cmp(&b.1).then(a.0.total_cmp(&b.0)));
        for (x, h) in &order {
            if hard.iter().all(|q| (q - x).abs() > 0.4 * h) {
                hard.push(*x);
            }
        }
        for b in self.bars.iter().filter(|_| lossy) {
            for (x, side) in [(b.x0, 1.0), (b.x1, -1.0)] {
                let Some(d) = skin.filter(|d| 2.5 * d < b.x1 - b.x0 && x.abs() < self.half * (1.0 - 1e-9)) else { continue };
                let to = hard.iter().copied().min_by(|p, q| (p - x).abs().total_cmp(&(q - x).abs())).unwrap_or(x) + side * d;
                if hard.iter().all(|q| (q - to).abs() > 0.5 * d) {
                    hard.push(to);
                }
            }
        }
        hard.sort_by(f64::total_cmp);
        let snap = |x: f64| hard.iter().copied().min_by(|a, b| (a - x).abs().total_cmp(&(b - x).abs())).unwrap_or(x);
        let bars: Vec<Bar> = self.bars.iter().map(|b| Bar { x0: snap(b.x0), x1: snap(b.x1), ..*b }).filter(|b| b.x1 > b.x0).collect();
        let gx = steps(&hard, &|q| size(&xs, q));
        let mut level = z.clone();
        let coat: Vec<(f64, f64, usize, bool)> = self.coat.iter().filter(|_| self.mask.0 > 0.0).map(|(b, up)| if *up { (z[*b], z[*b + 1], *b, true) } else { (z[*b + 1], z[*b], *b, false) }).collect();
        for (foot, top, _, up) in &coat {
            let m = if *up { self.mask.0 } else { -self.mask.0 };
            for q in [foot + m, top + m] {
                if q > 0.0 && q < z[z.len() - 1] && level.iter().all(|l| (l - q).abs() > 0.2 * self.mask.0) {
                    level.push(q);
                }
            }
        }
        // faces of the copper without its skin
        let peel = |b: &Bar| skin.map_or(0.0, |d| d.min(0.25 * self.bands[b.band].0));
        if lossy {
            level.extend(bars.iter().flat_map(|b| [z[b.band] + peel(b), z[b.band + 1] - peel(b)]));
        }
        level.sort_by(f64::total_cmp);
        level.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        let gz = steps(&level, &|q| size(&zs, q));
        let (nx, nz) = (gx.len(), gz.len());

        // ---- which line each node belongs to, and the permittivity of each cell
        const FREE: usize = usize::MAX;
        let mut own = vec![FREE; nx * nz];
        let near = |v: &[f64], q: f64| v.iter().position(|p| (p - q).abs() < 1e-9).unwrap_or(0);
        for b in &bars {
            let (i0, i1, k0, k1) = (near(&gx, b.x0), near(&gx, b.x1), near(&gz, z[b.band]), near(&gz, z[b.band + 1]));
            for i in i0..=i1 {
                own[i * nz + k0..=i * nz + k1].fill(b.line);
            }
        }
        let eps = |x: f64, q: f64| {
            for (foot, top, band, up) in &coat {
                let above = |level: f64| if *up { q - level } else { level - q };
                if above(*foot) < 0.0 {
                    continue;
                }
                let over = bars.iter().any(|b| b.band == *band && x > b.x0 - self.mask.0 && x < b.x1 + self.mask.0);
                if above(*foot) < self.mask.0 || over && above(*top) < self.mask.0 {
                    return self.mask.1;
                }
            }
            let b = z[1..].iter().position(|t| q < *t).unwrap_or(self.bands.len() - 1);
            self.bands[b].1
        };
        let mut er = vec![1.0; (nx - 1) * (nz - 1)];
        for i in 0..nx - 1 {
            for k in 0..nz - 1 {
                er[i * (nz - 1) + k] = eps(0.5 * (gx[i] + gx[i + 1]), 0.5 * (gz[k] + gz[k + 1]));
            }
        }
        // ---- charge on each line for 1 V on each in turn
        // and, without insulation, what field from outside ends on it: one line of it for each mm of width
        let above = self.coat.iter().any(|c| c.1);
        let below = self.coat.iter().any(|c| !c.1);
        let charges = |own: &[usize], er: &dyn Fn(usize, usize) -> f64| -> (Vec<Vec<f64>>, Vec<f64>) {
            let mut a = ROOM.take();
            a.clear();
            a.resize(nx * nz * (nz + 1), 0.0);
            let mut m = Band { n: nx * nz, b: nz, a };
            let mut edges: Vec<(usize, usize, f64)> = Vec::with_capacity(2 * nx * nz);
            let cell = |i: usize, k: usize, du: f64, other: bool| if other { er(i, k) * 0.5 * du } else { 0.0 };
            for i in 0..nx {
                for k in 0..nz {
                    let a = i * nz + k;
                    if i + 1 < nx {
                        let g = cell(i, k.wrapping_sub(1), if k > 0 { gz[k] - gz[k - 1] } else { 0.0 }, k > 0) + cell(i, k, if k + 1 < nz { gz[k + 1] - gz[k] } else { 0.0 }, k + 1 < nz);
                        edges.push((a, a + nz, g / (gx[i + 1] - gx[i])));
                    }
                    if k + 1 < nz {
                        let g = cell(i.wrapping_sub(1), k, if i > 0 { gx[i] - gx[i - 1] } else { 0.0 }, i > 0) + cell(i, k, if i + 1 < nx { gx[i + 1] - gx[i] } else { 0.0 }, i + 1 < nx);
                        edges.push((a, a + 1, g / (gz[k + 1] - gz[k])));
                    }
                }
            }
            let mut rhs = vec![vec![0.0; nx * nz]; n_lines];
            // charge = what flows to the free nodes at 0 V, less what their own voltage sends back
            let mut q = vec![vec![0.0; n_lines]; n_lines];
            for &(a, b, g) in &edges {
                for (p, o) in [(a, b), (b, a)] {
                    if own[p] == FREE {
                        m.a[p * (nz + 1)] += g;
                        if own[o] != FREE && own[o] > 0 {
                            rhs[own[o] - 1][p] += g;
                        }
                    } else if own[p] > 0 && own[o] != own[p] {
                        q[own[p] - 1][own[p] - 1] += g;
                        if own[o] != FREE && own[o] > 0 {
                            q[own[p] - 1][own[o] - 1] -= g;
                        }
                    }
                }
                if own[a] == FREE && own[b] == FREE {
                    m.a[a * (nz + 1) + b - a] -= g;
                }
            }
            (0..nx * nz).filter(|a| own[*a] != FREE).for_each(|a| m.a[a * (nz + 1)] = 1.0);
            m.factor();
            let scaled: Vec<Vec<f64>> = rhs.iter_mut().map(|v| m.halfway(v)).collect();
            for i in 0..n_lines {
                for j in 0..n_lines {
                    q[i][j] = EPS0 * (q[i][j] - rhs[i].iter().zip(&scaled[j]).map(|(a, b)| a * b).sum::<f64>());
                }
            }
            let mut sky = vec![0.0; nx * nz];
            for i in 0..nx {
                let wide = 0.5 * ((gx[(i + 1).min(nx - 1)] - gx[i]) + (gx[i] - gx[i.saturating_sub(1)]));
                for (k, open) in [(nz - 1, above), (0, below)] {
                    if open && own[i * nz + k] == FREE {
                        sky[i * nz + k] = wide;
                    }
                }
            }
            m.halfway(&mut sky);
            let open = scaled.iter().map(|v| v.iter().zip(&sky).map(|(a, b)| a * b).sum()).collect();
            ROOM.set(m.a);
            (q, open)
        };
        let (c, _) = charges(&own, &|i, k| er[i * (nz - 1) + k]);
        let (empty, open) = charges(&own, &|_, _| 1.0);
        let l: Vec<Vec<f64>> = inverse(empty).into_iter().map(|r| r.into_iter().map(|v| v * MU0 * EPS0).collect()).collect();
        let more = skin.map(|d| {
            let mut bare = vec![FREE; nx * nz];
            for b in &bars {
                let side = |x: f64, to: f64| if x.abs() > self.half * (1.0 - 1e-9) || 2.5 * d >= b.x1 - b.x0 { x } else { snap(to) };
                let (i0, i1) = (near(&gx, side(b.x0, b.x0 + d)), near(&gx, side(b.x1, b.x1 - d)));
                let (k0, k1) = (near(&gz, z[b.band] + peel(b)), near(&gz, z[b.band + 1] - peel(b)));
                for i in i0..=i1 {
                    bare[i * nz + k0..=i * nz + k1].fill(b.line);
                }
            }
            let m = inverse(charges(&bare, &|_, _| 1.0).0);
            (0..n_lines).map(|i| (0..n_lines).map(|j| (m[i][j] * EPS0 - l[i][j] / MU0) / (d * 1e-3)).collect()).collect()
        });
        (Lines { c, l, open }, more)
    }
}

/// Inverse of a small, diagonally dominant matrix.
fn inverse(mut a: Vec<Vec<f64>>) -> Vec<Vec<f64>> {
    let n = a.len();
    for p in 0..n {
        let d = 1.0 / a[p][p];
        a[p][p] = 1.0;
        a[p].iter_mut().for_each(|v| *v *= d);
        let row = a[p].clone();
        for (_, r) in a.iter_mut().enumerate().filter(|(i, _)| *i != p) {
            let f = std::mem::take(&mut r[p]);
            r.iter_mut().zip(&row).for_each(|(v, q)| *v -= f * q);
        }
    }
    a
}

#[cfg(test)]
mod tests {
    use super::*;

    /// K(k)/K(√(1−k²)) by the arithmetic-geometric mean.
    fn k_ratio(k: f64) -> f64 {
        let agm = |mut a: f64, mut b: f64| {
            for _ in 0..40 {
                (a, b) = (0.5 * (a + b), (a * b).sqrt());
            }
            a
        };
        agm(1.0, k) / agm(1.0, (1.0 - k * k).sqrt())
    }
    const C_LIGHT: f64 = 299_792_458.0;
    const ETA: f64 = 376.730_313_668;
    fn near(what: &str, got: f64, want: f64, tol: f64) {
        println!("{what}: {got:.4}, reference {want:.4} ({:+.2} %)", 100.0 * (got / want - 1.0));
        assert!((got / want - 1.0).abs() < tol, "{what}: {got} instead of {want}");
    }
    const FINE: f64 = super::super::signals::FINE;

    /// Square bar in a square tube of twice its size: C = 10.2341 ε₀ (conformal mapping).
    #[test]
    fn square_coax() {
        let wall = |band| [Bar { x0: -1.2, x1: -1.0, band, line: 0 }, Bar { x0: 1.0, x1: 1.2, band, line: 0 }];
        let mut bars = vec![Bar { x0: -1.2, x1: 1.2, band: 0, line: 0 }, Bar { x0: -1.2, x1: 1.2, band: 4, line: 0 }, Bar { x0: -0.5, x1: 0.5, band: 2, line: 1 }];
        (1..4).for_each(|b| bars.extend(wall(b)));
        let s = Section { half: 1.2, bands: vec![(0.2, 1.0), (0.5, 1.0), (1.0, 1.0), (0.5, 1.0), (0.2, 1.0)], bars, ..Default::default() };
        near("square coax C/ε₀", s.solve(FINE).c[0][0] / EPS0, 10.2341, 0.015);
    }

    /// The skin's resistance: between wide plates as by hand, and in a square tube, where 4w/g + 2.2341 is the capacitance.
    #[test]
    fn resistance_of_the_skin() {
        let wall = |band| [Bar { x0: -1.2, x1: -1.0, band, line: 0 }, Bar { x0: 1.0, x1: 1.2, band, line: 0 }];
        let mut bars = vec![Bar { x0: -1.2, x1: 1.2, band: 0, line: 0 }, Bar { x0: -1.2, x1: 1.2, band: 4, line: 0 }, Bar { x0: -0.5, x1: 0.5, band: 2, line: 1 }];
        (1..4).for_each(|b| bars.extend(wall(b)));
        // the walls end at the edge of the picture: their outer skin is not looked at
        let s = Section { half: 1.2, bands: vec![(0.2, 1.0), (0.5, 1.0), (1.0, 1.0), (0.5, 1.0), (0.2, 1.0)], bars, ..Default::default() };
        let l = |w: f64, g: f64| 1.0 / (4.0 * w / g + 2.2341);
        let d = 1e-6;
        let want = (l(1.0 - 2.0 * d, 0.5 + 2.0 * d) - l(1.0, 0.5)) / d * 1e3;
        near("square tube [1/m]", s.solve_lossy(FINE).1[0][0], want, 0.04);
        // a wide strip over a plane: 1/w on each side, and a little at the edges
        let s = Section { half: 12.0, bands: vec![(0.035, 1.0), (0.1, 1.0), (0.035, 1.0), (3.0, 1.0)], bars: vec![Bar { x0: -12.0, x1: 12.0, band: 0, line: 0 }, Bar { x0: -4.0, x1: 4.0, band: 2, line: 1 }], ..Default::default() };
        let m = s.solve_lossy(FINE).1[0][0];
        println!("wide strip {m} against {}", 2.0 / 8e-3);
        assert!((0.9..1.05).contains(&(m / (2.0 / 8e-3))));
    }

    /// Flat strips midway between two planes: Cohn's exact results.
    #[test]
    fn striplines() {
        let (b, er) = (0.6, 4.3);
        let plane = |band| Bar { x0: -6.0, x1: 6.0, band, line: 0 };
        let strip = |x0: f64, w: f64, line| Bar { x0, x1: x0 + w, band: 2, line };
        let make = |bars: Vec<Bar>| Section { half: 6.0, bands: vec![(0.02, 1.0), (b / 2.0, er), (1e-4, er), (b / 2.0, er), (0.02, 1.0)], bars, ..Default::default() };
        let pi = std::f64::consts::PI;
        for w in [0.1, 0.25, 0.8] {
            let k = (pi * w / (2.0 * b)).tanh();
            let l = make(vec![plane(0), plane(4), strip(-w / 2.0, w, 1)]).solve(FINE);
            near(&format!("stripline {w} mm [Ω]"), l.z0(0), ETA / (4.0 * er.sqrt() * k_ratio(k)), 0.012);
            near("its delay", l.delay(0), er.sqrt() / C_LIGHT, 1e-6);
            assert!(l.open[0].abs() < 1e-9, "{:?}", l.open);
        }
        for (w, s) in [(0.2, 0.1), (0.2, 0.3), (0.12, 0.6)] {
            let (p, q) = ((pi * w / (2.0 * b)).tanh(), (pi * (w + s) / (2.0 * b)).tanh());
            let (odd, even) = (ETA / (4.0 * er.sqrt() * k_ratio(p / q)), ETA / (4.0 * er.sqrt() * k_ratio(p * q)));
            let l = make(vec![plane(0), plane(4), strip(-w / 2.0, w, 1), strip(w / 2.0 + s, w, 2)]).solve(FINE);
            near(&format!("pair {w}/{s} [Ω]"), l.zdiff(0, 1), 2.0 * odd, 0.015);
            // backward crosstalk is half of what separates the two modes; between planes nothing goes forward
            near("its backward crosstalk", l.coupling(0, 1).0, 0.5 * (even - odd) / (even + odd), 0.04);
            assert!(l.coupling(0, 1).1.abs() < 1e-6);
        }
    }

    /// A flat track over a plane: Hammerstad and Jensen (1980), good to 0.2 %.
    #[test]
    fn microstrips() {
        let h = 0.2;
        for (w, er) in [(0.1, 4.3), (0.35, 4.3), (1.0, 4.3), (0.35, 9.8)] {
            let u: f64 = w / h;
            let pi = std::f64::consts::PI;
            let f = 6.0 + (2.0 * pi - 6.0) * (-(30.666 / u).powf(0.7528)).exp();
            let z1 = ETA / (2.0 * pi) * (f / u + (1.0 + 4.0 / (u * u)).sqrt()).ln();
            let a = 1.0 + ((u.powi(4) + (u / 52.0).powi(2)) / (u.powi(4) + 0.432)).ln() / 49.0 + (1.0 + (u / 18.1).powi(3)).ln() / 18.7;
            let b = 0.564 * ((er - 0.9) / (er + 3.0_f64)).powf(0.053);
            let ee = (er + 1.0) / 2.0 + (er - 1.0) / 2.0 * (1.0 + 10.0 / u).powf(-a * b);
            let s = Section { half: 4.0, bands: vec![(0.02, 1.0), (h, er), (1e-4, 1.0), (3.0, 1.0)], bars: vec![Bar { x0: -4.0, x1: 4.0, band: 0, line: 0 }, Bar { x0: -w / 2.0, x1: w / 2.0, band: 2, line: 1 }], ..Default::default() };
            let l = s.solve(FINE);
            near(&format!("microstrip {w} mm on εr {er} [Ω]"), l.z0(0), z1 / ee.sqrt(), 0.015);
            near("its slowing", (l.delay(0) * C_LIGHT).powi(2), ee, 0.01);
            // a field from above over the plane is the same everywhere: between it and the track there is as much of it as
            // the height, and the track's own field per ampere is its inductance
            let s = Section { coat: vec![(2, true)], mask: (0.0, 1.0), ..s };
            near("what it sees of the outside [mm]", s.solve(FINE).open[0], MU0 * h / l.l[0][0], 0.02);
        }
    }
}
