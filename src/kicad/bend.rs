//! Bending of a board from uneven copper: a layered plate on the board's outline. Copper shrinks more than the laminate
//! when the board cools from the temperature where the laminate was set, and pulls towards its side.
//!
//! In every cell each copper layer is a mix of copper and laminate by its real coverage, at its real height. Stretching and
//! bending are coupled (classical laminate theory); the element is the rectangle with 12 bending terms (Adini, Clough,
//! Melosh) and 8 for stretching. Unknowns per node: u, v, w, ∂w/∂x, ∂w/∂y.

use super::PcbData;
use crate::fem::Prog;
use crate::material::Material;
use crate::sparse::{NodeSparse, Solver, dense_inverse};
use anyhow::{Result, bail};
use std::collections::HashMap;

const BS: usize = 5;
const ND: usize = 4 * BS;
const MAX_CELLS: usize = 40_000;

pub struct Copper {
    pub youngs_gpa: f64,
    pub poisson: f64,
    pub expansion: f64,
}

/// Bent board: movements of the middle plane at the corners of square cells.
pub struct Bent {
    h: f64,
    nx: usize,
    ny: usize,
    /// Node number of each cell corner, by grid point.
    node: Vec<u32>,
    /// Grid points that are nodes.
    at: Vec<usize>,
    /// u, v [mm], w [mm], slopes, per node; the best plane is taken out.
    u: Vec<[f64; BS]>,
    pub cells: usize,
    pub unknowns: usize,
    /// Area of the cells [mm²]
    pub area: f64,
    pub left_out: usize,
    /// Highest less lowest point [mm].
    pub flat_mm: f64,
    /// Bow along x and y and twist [%], IPC-TM-650 2.4.22.
    pub bow: [f64; 2],
    pub twist: f64,
}

/// Plane-stress stiffness: [Q11, Q12, Q66] [Pa].
fn plane(e_gpa: f64, nu: f64) -> [f64; 3] {
    let e = e_gpa * 1e9;
    [e / (1.0 - nu * nu), nu * e / (1.0 - nu * nu), e / (2.0 * (1.0 + nu))]
}

/// Curvature (w,xx, w,yy, 2 w,xy) of the 12 bending unknowns at (x, y) from the cell's centre, given the inverse of the
/// polynomial's values at the corners.
fn curvature(inv: &[f64], x: f64, y: f64) -> [[f64; 12]; 3] {
    // 1 x y x² xy y² x³ x²y xy² y³ x³y xy³
    let xx = [0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 6.0 * x, 2.0 * y, 0.0, 0.0, 6.0 * x * y, 0.0];
    let yy = [0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 2.0 * x, 6.0 * y, 0.0, 6.0 * x * y];
    let xy = [0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 4.0 * x, 4.0 * y, 0.0, 6.0 * x * x, 6.0 * y * y];
    [xx, yy, xy].map(|r| std::array::from_fn(|c| (0..12).map(|k| r[k] * inv[k * 12 + c]).sum()))
}

/// `temps` gives the change of temperature at the bottom and the top of the board at (x, y).
pub fn bend(d: &PcbData, base: &Material, cu: &Copper, cell_mm: Option<f64>, temps: &(dyn Fn(f64, f64) -> [f64; 2] + Sync), prog: Prog) -> Result<Bent> {
    let [lx, ly] = d.size;
    let want = cell_mm.unwrap_or_else(|| (lx * ly / 5000.0).sqrt().max(0.2));
    if !(want > 0.0 && want.is_finite()) {
        bail!("cell_mm must be above 0");
    }
    // square cells that fit the longer side; the other side is covered to half a cell
    let (nx, ny) = if lx >= ly { let n = (lx / want).round().max(4.0); (n as usize, (ly / (lx / n)).round().max(2.0) as usize) } else { let n = (ly / want).round().max(4.0); ((lx / (ly / n)).round().max(2.0) as usize, n as usize) };
    if nx * ny > MAX_CELLS {
        bail!("{} cells are too many (limit {MAX_CELLS}): use a larger cell_mm", nx * ny);
    }
    // cells may be slightly off square
    let (hx, hy) = (lx / nx as f64, ly / ny as f64);
    let h = [hx, hy];
    let mut keep: Vec<bool> = (0..nx * ny).map(|c| d.inside(((c % nx) as f64 + 0.5) * hx, ((c / nx) as f64 + 0.5) * hy)).collect();
    let inside = keep.iter().filter(|k| **k).count();
    // the largest piece whose cells share edges
    let mut piece = vec![0u32; nx * ny];
    let mut best = (0, 0);
    let mut n = 0;
    for s in 0..nx * ny {
        if !keep[s] || piece[s] != 0 {
            continue;
        }
        n += 1;
        let (mut todo, mut size) = (vec![s], 0);
        piece[s] = n;
        while let Some(c) = todo.pop() {
            size += 1;
            let (i, j) = (c % nx, c / nx);
            for (ok, q) in [(i > 0, c.wrapping_sub(1)), (i + 1 < nx, c + 1), (j > 0, c.wrapping_sub(nx)), (j + 1 < ny, c + nx)] {
                if ok && keep[q] && piece[q] == 0 {
                    piece[q] = n;
                    todo.push(q);
                }
            }
        }
        best = best.max((size, n));
    }
    keep.iter_mut().zip(&piece).for_each(|(k, p)| *k &= *p == best.1);
    if best.0 < 4 {
        bail!("the board's outline is empty or too narrow for cells of {:.2} mm", hx);
    }
    let gp = |i: usize, j: usize| i + (nx + 1) * j;
    let mut node = vec![u32::MAX; (nx + 1) * (ny + 1)];
    let mut at = vec![];
    let mut elems: Vec<(usize, [u32; 4])> = vec![];
    for c in (0..nx * ny).filter(|c| keep[*c]) {
        let (i, j) = (c % nx, c / nx);
        elems.push((c, [gp(i, j), gp(i + 1, j), gp(i + 1, j + 1), gp(i, j + 1)].map(|g| {
            if node[g] == u32::MAX {
                node[g] = at.len() as u32;
                at.push(g);
            }
            node[g]
        })));
    }
    // ---- element terms, in metres
    let (a, b) = (hx * 5e-4, hy * 5e-4);
    let corner = [[-a, -b], [a, -b], [a, b], [-a, b]];
    let mut values = vec![0.0; 144];
    for (n, [x, y]) in corner.iter().enumerate() {
        let (x, y) = (*x, *y);
        let rows = [
            [1.0, x, y, x * x, x * y, y * y, x * x * x, x * x * y, x * y * y, y * y * y, x * x * x * y, x * y * y * y],
            [0.0, 1.0, 0.0, 2.0 * x, y, 0.0, 3.0 * x * x, 2.0 * x * y, y * y, 0.0, 3.0 * x * x * y, y * y * y],
            [0.0, 0.0, 1.0, 0.0, x, 2.0 * y, 0.0, x * x, 2.0 * x * y, 3.0 * y * y, x * x * x, 3.0 * x * y * y],
        ];
        for (k, r) in rows.iter().enumerate() {
            values[(n * 3 + k) * 12..(n * 3 + k + 1) * 12].copy_from_slice(r);
        }
    }
    // the cubic terms are tiny in metres: scale the columns before inverting
    let len = a.max(b);
    let size = [0, 1, 1, 2, 2, 2, 3, 3, 3, 3, 4, 4].map(|p| len.powi(p));
    let slope = |r: usize| if r.is_multiple_of(3) { 1.0 } else { len };
    let scaled: Vec<f64> = (0..144).map(|i| values[i] / size[i % 12] * slope(i / 12)).collect();
    let mut inv = dense_inverse(&scaled, 12);
    for (i, v) in inv.iter_mut().enumerate() {
        *v *= slope(i % 12) / size[i / 12];
    }
    // strains [εx, εy, γxy, κx, κy, κxy] of the 20 unknowns at 3×3 points, with κ = −w″
    let g = (0.6f64).sqrt();
    let mut points: Vec<(f64, [[f64; ND]; 6])> = vec![];
    for (gx, wx) in [(-g, 5.0 / 9.0), (0.0, 8.0 / 9.0), (g, 5.0 / 9.0)] {
        for (gy, wy) in [(-g, 5.0 / 9.0), (0.0, 8.0 / 9.0), (g, 5.0 / 9.0)] {
            let mut m = [[0.0; ND]; 6];
            let k = curvature(&inv, gx * a, gy * b);
            for n in 0..4 {
                let (sx, sy) = (corner[n][0].signum(), corner[n][1].signum());
                let (nx, ny) = (sx * (1.0 + sy * gy) / (4.0 * a), sy * (1.0 + sx * gx) / (4.0 * b));
                m[0][n * BS] = nx;
                m[1][n * BS + 1] = ny;
                m[2][n * BS] = ny;
                m[2][n * BS + 1] = nx;
                for r in 0..3 {
                    for c in 0..3 {
                        m[3 + r][n * BS + 2 + c] = -k[r][n * 3 + c];
                    }
                }
            }
            points.push((wx * wy * a * b, m));
        }
    }
    // ---- laminate of every cell
    let t = d.thickness * 1e-3;
    let (qb, qc) = (plane(base.youngs_modulus_gpa, base.poisson_ratio), plane(cu.youngs_gpa, cu.poisson));
    let stretch = |q: &[f64; 3], alpha: f64| (q[0] + q[1]) * alpha;
    let nn = at.len();
    let mut edges = vec![];
    for (_, en) in &elems {
        for i in 0..4 {
            for j in i..4 {
                edges.push((en[i], en[j]));
            }
        }
    }
    let mut k = NodeSparse::new_with_edges(nn, &[], &edges, BS);
    let mut f = vec![0.0; nn * BS];
    for (e, (c, en)) in elems.iter().enumerate() {
        if e % 1024 == 0 {
            prog.report(0.6 * e as f64 / elems.len() as f64, "layering the board")?;
        }
        let (x0, y0) = ((c % nx) as f64 * hx, (c / nx) as f64 * hy);
        let (cover, _) = d.column(x0, y0, x0 + hx, y0 + hy);
        let [below, above] = temps(x0 + hx / 2.0, y0 + hy / 2.0);
        let (mid, rise) = (0.5 * (below + above), (above - below) / t);
        // moments of a layer between two heights: ∫1, ∫z, ∫z², ∫z³… of the stiffness and of the free stress
        let mut stiff = [[0.0; 3]; 3]; // A, B, D for Q11, Q12, Q66
        let mut free = [0.0; 2]; // N, M
        let mut add = |lo: f64, hi: f64, q: [f64; 3], s: f64| {
            let p = |n: i32| (hi.powi(n + 1) - lo.powi(n + 1)) / (n + 1) as f64;
            for (n, row) in stiff.iter_mut().enumerate() {
                for (r, q) in row.iter_mut().zip(q) {
                    *r += q * p(n as i32);
                }
            }
            free[0] += s * (mid * p(0) + rise * p(1));
            free[1] += s * (mid * p(1) + rise * p(2));
        };
        add(-t / 2.0, t / 2.0, qb, stretch(&qb, base.thermal_expansion));
        for ((share, (_, tl)), deep) in cover.iter().zip(&d.layers).zip(&d.depth) {
            // copper in place of laminate
            let (z, tl) = (t / 2.0 - deep * 1e-3, tl * 1e-3);
            add(z - tl / 2.0, z + tl / 2.0, std::array::from_fn(|i| share * (qc[i] - qb[i])), share * (stretch(&qc, cu.expansion) - stretch(&qb, base.thermal_expansion)));
        }
        // [N; M] = [A B; B D] [ε; κ]
        let mut s = [[0.0; 6]; 6];
        for (r, row) in s.iter_mut().enumerate() {
            for (c, v) in row.iter_mut().enumerate() {
                let m = &stiff[r / 3 + c / 3];
                *v = match (r % 3, c % 3) {
                    (2, 2) => m[2],
                    (2, _) | (_, 2) => 0.0,
                    (i, j) if i == j => m[0],
                    _ => m[1],
                };
            }
        }
        let load = [free[0], free[0], 0.0, free[1], free[1], 0.0];
        let mut ke = [[0.0; ND]; ND];
        let mut fe = [0.0; ND];
        for (w, m) in &points {
            let sm: [[f64; ND]; 6] = std::array::from_fn(|r| std::array::from_fn(|c| (0..6).map(|q| s[r][q] * m[q][c]).sum::<f64>() * w));
            for i in 0..ND {
                for (j, v) in ke[i].iter_mut().enumerate() {
                    *v += (0..6).map(|r| m[r][i] * sm[r][j]).sum::<f64>();
                }
                fe[i] += (0..6).map(|r| m[r][i] * load[r]).sum::<f64>() * w;
            }
        }
        for i in 0..4 {
            for j in 0..4 {
                let block: Vec<f64> = (0..BS * BS).map(|q| ke[i * BS + q / BS][j * BS + q % BS]).collect();
                k.add_block(en[i] as usize, en[j] as usize, &block);
            }
            for c in 0..BS {
                f[en[i] as usize * BS + c] += fe[i * BS + c];
            }
        }
    }
    // ---- free board: held at one node, and against turning about z at a far one
    let place = |n: usize| [(at[n] % (nx + 1)) as f64 * h[0], (at[n] / (nx + 1)) as f64 * h[1]];
    let mut fixed = vec![None; nn * BS];
    fixed[..BS].fill(Some(0.0));
    let p0 = place(0);
    let far = (0..nn).max_by(|a, b| (place(*a)[0] - p0[0]).abs().total_cmp(&(place(*b)[0] - p0[0]).abs())).unwrap();
    fixed[far * BS + 1] = Some(0.0);
    k.apply_dirichlet(&fixed, &mut f);
    prog.report(0.6, "bending")?;
    let mut x = vec![0.0; nn * BS];
    Solver::for_many(&k)?.solve(&k, &f, &mut x, 1e-11, &prog.check_scalar())?;
    let mut u: Vec<[f64; BS]> = (0..nn).map(|n| [x[n * BS] * 1e3, x[n * BS + 1] * 1e3, x[n * BS + 2] * 1e3, x[n * BS + 3], x[n * BS + 4]]).collect();

    // ---- best plane, then the best parabola
    let centre = [lx / 2.0, ly / 2.0];
    let fit = |terms: &dyn Fn(f64, f64) -> Vec<f64>, u: &[[f64; BS]]| -> Vec<f64> {
        let m = terms(0.0, 0.0).len();
        let (mut a, mut g) = (vec![0.0; m * m], vec![0.0; m]);
        for (n, v) in u.iter().enumerate() {
            let p = place(n);
            let r = terms((p[0] - centre[0]) / lx, (p[1] - centre[1]) / ly);
            for i in 0..m {
                g[i] += r[i] * v[2];
                (0..m).for_each(|j| a[i * m + j] += r[i] * r[j]);
            }
        }
        let inv = dense_inverse(&a, m);
        (0..m).map(|i| (0..m).map(|j| inv[i * m + j] * g[j]).sum()).collect()
    };
    let flat = fit(&|x, y| vec![1.0, x, y], &u);
    let middle = [0, 1].map(|c| u.iter().map(|v| v[c]).sum::<f64>() / nn as f64);
    for (n, v) in u.iter_mut().enumerate() {
        let p = place(n);
        v[2] -= flat[0] + flat[1] * (p[0] - centre[0]) / lx + flat[2] * (p[1] - centre[1]) / ly;
        v[3] -= flat[1] / lx;
        v[4] -= flat[2] / ly;
        (0..2).for_each(|c| v[c] -= middle[c]);
    }
    let shape = fit(&|x, y| vec![1.0, x, y, x * x, x * y, y * y], &u);
    let (lo, hi) = u.iter().fold((f64::MAX, f64::MIN), |(l, h), v| (l.min(v[2]), h.max(v[2])));
    Ok(Bent {
        h: 0.5 * (hx + hy),
        nx,
        ny,
        node,
        at,
        u,
        cells: best.0,
        unknowns: nn * BS,
        area: best.0 as f64 * hx * hy,
        left_out: inside - best.0,
        flat_mm: hi - lo,
        // rise of the arc over its chord: c x² over ±½
        bow: [shape[3].abs() / 4.0 / lx * 100.0, shape[5].abs() / 4.0 / ly * 100.0],
        // three corners down, the fourth is up by the whole twist; half of it counts, over the diagonal
        twist: shape[4].abs() / (2.0 * lx.hypot(ly)) * 100.0,
    })
}

impl Bent {
    /// Movement [mm] at board coordinates (x, y) and height z above the middle plane.
    pub fn moved(&self, size: [f64; 2], x: f64, y: f64, z: f64) -> [f64; 3] {
        let (hx, hy) = (size[0] / self.nx as f64, size[1] / self.ny as f64);
        let (gx, gy) = ((x / hx).clamp(0.0, self.nx as f64), (y / hy).clamp(0.0, self.ny as f64));
        let (i, j) = ((gx as usize).min(self.nx - 1), (gy as usize).min(self.ny - 1));
        let (s, t) = (gx - i as f64, gy - j as f64);
        let ids = [(0, 0, (1.0 - s) * (1.0 - t)), (1, 0, s * (1.0 - t)), (1, 1, s * t), (0, 1, (1.0 - s) * t)].map(|(a, b, w)| (self.node[i + a + (self.nx + 1) * (j + b)], w));
        let mut v = [0.0; BS];
        if ids.iter().all(|(n, _)| *n != u32::MAX) {
            for (n, w) in ids {
                (0..BS).for_each(|c| v[c] += w * self.u[n as usize][c]);
            }
        } else {
            // beside the plate (rounded corners, slots): go on straight from the nearest node
            let far = |n: &usize| { let g = self.at[*n]; ((g % (self.nx + 1)) as f64 * hx - x).hypot((g / (self.nx + 1)) as f64 * hy - y) };
            let n = (0..self.at.len()).min_by(|a, b| far(a).total_cmp(&far(b))).unwrap();
            let g = self.at[n];
            v = self.u[n];
            v[2] += v[3] * (x - (g % (self.nx + 1)) as f64 * hx) + v[4] * (y - (g / (self.nx + 1)) as f64 * hy);
        }
        [v[0] - z * v[3], v[1] - z * v[4], v[2]]
    }
    pub fn cell_mm(&self) -> f64 {
        self.h
    }
}

/// Movement of all nodes of a mesh that carries the board; parts ride along.
pub fn on_mesh(b: &Bent, d: &PcbData, offset: [f64; 3], nodes: &[[f64; 3]]) -> Vec<[f64; 3]> {
    let mut seen: HashMap<[u64; 2], ([f64; 3], [f64; 3])> = HashMap::new();
    nodes
        .iter()
        .map(|p| {
            let (x, y, z) = (p[0] - offset[0], p[1] - offset[1], p[2] - offset[2] - d.thickness / 2.0);
            // the movement is linear in the height: two heights per column are enough
            let (m, s) = *seen.entry([x.to_bits(), y.to_bits()]).or_insert_with(|| {
                let (m, o) = (b.moved(d.size, x, y, 0.0), b.moved(d.size, x, y, 1.0));
                (m, std::array::from_fn(|k| o[k] - m[k]))
            });
            std::array::from_fn(|k| m[k] + z * s[k])
        })
        .collect()
}
