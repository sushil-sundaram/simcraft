//! Method of moving asymptotes (Svanberg 1987; primal-dual interior point for the subproblem, 2007):
//! minimise f₀(x) subject to gⱼ(x) ≤ 0 and box limits, with many variables and a few constraints.
//! Constraints that cannot be met yet are relaxed at a high price, so an infeasible start is fine.

pub struct Mma {
    low: Vec<f64>,
    upp: Vec<f64>,
    old1: Vec<f64>,
    old2: Vec<f64>,
    iter: usize,
    /// Largest change of a variable in one step, as a share of its range.
    pub step: f64,
}

/// Price of violating a constraint.
const C: f64 = 1000.0;

impl Mma {
    pub fn new(n: usize, step: f64) -> Mma {
        Mma { low: vec![0.0; n], upp: vec![0.0; n], old1: vec![], old2: vec![], iter: 0, step }
    }

    /// Next point from the current one, its gradients `df` and `dg[j]`, and constraint values `g`.
    pub fn next(&mut self, x: &[f64], xmin: &[f64], xmax: &[f64], df: &[f64], g: &[f64], dg: &[Vec<f64>]) -> Vec<f64> {
        let (n, m) = (x.len(), g.len());
        self.iter += 1;
        for i in 0..n {
            let range = (xmax[i] - xmin[i]).max(1e-5);
            if self.iter <= 2 {
                self.low[i] = x[i] - 0.5 * range;
                self.upp[i] = x[i] + 0.5 * range;
            } else {
                let turn = (x[i] - self.old1[i]) * (self.old1[i] - self.old2[i]);
                let f = if turn > 0.0 { 1.2 } else if turn < 0.0 { 0.7 } else { 1.0 };
                self.low[i] = (x[i] - f * (self.old1[i] - self.low[i])).clamp(x[i] - 10.0 * range, x[i] - 0.01 * range);
                self.upp[i] = (x[i] + f * (self.upp[i] - self.old1[i])).clamp(x[i] + 0.01 * range, x[i] + 10.0 * range);
            }
        }
        let (low, upp) = (&self.low, &self.upp);
        let range = |i: usize| (xmax[i] - xmin[i]).max(1e-5);
        let alfa: Vec<f64> = (0..n).map(|i| (low[i] + 0.1 * (x[i] - low[i])).max(x[i] - self.step * range(i)).max(xmin[i])).collect();
        let beta: Vec<f64> = (0..n).map(|i| (upp[i] - 0.1 * (upp[i] - x[i])).min(x[i] + self.step * range(i)).min(xmax[i])).collect();
        let split = |d: &[f64]| -> (Vec<f64>, Vec<f64>) {
            (0..n)
                .map(|i| {
                    let (p, q) = (d[i].max(0.0), (-d[i]).max(0.0));
                    let extra = 0.001 * (p + q) + 1e-5 / range(i);
                    ((p + extra) * (upp[i] - x[i]).powi(2), (q + extra) * (x[i] - low[i]).powi(2))
                })
                .unzip()
        };
        let (p0, q0) = split(df);
        let (p, q): (Vec<_>, Vec<_>) = dg.iter().map(|d| split(d)).unzip();
        let b: Vec<f64> = (0..m).map(|j| (0..n).map(|i| p[j][i] / (upp[i] - x[i]) + q[j][i] / (x[i] - low[i])).sum::<f64>() - g[j]).collect();
        let sub = Sub { low, upp, alfa: &alfa, beta: &beta, p0: &p0, q0: &q0, p: &p, q: &q, b: &b };
        let new = sub.solve();
        self.old2 = std::mem::replace(&mut self.old1, x.to_vec());
        new
    }
}

/// min Σ p₀/(u−x) + q₀/(x−l) + Σ C y + y²/2  s.t.  Σ pⱼ/(u−x) + qⱼ/(x−l) − yⱼ ≤ bⱼ, α ≤ x ≤ β, y ≥ 0
struct Sub<'a> {
    low: &'a [f64],
    upp: &'a [f64],
    alfa: &'a [f64],
    beta: &'a [f64],
    p0: &'a [f64],
    q0: &'a [f64],
    p: &'a [Vec<f64>],
    q: &'a [Vec<f64>],
    b: &'a [f64],
}

#[derive(Clone)]
struct Point {
    x: Vec<f64>,
    y: Vec<f64>,
    lam: Vec<f64>,
    xsi: Vec<f64>,
    eta: Vec<f64>,
    mu: Vec<f64>,
    s: Vec<f64>,
}

impl Sub<'_> {
    /// p₀ + λᵀp, q₀ + λᵀq and the constraint functions.
    fn sums(&self, w: &Point) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        let (n, m) = (w.x.len(), self.b.len());
        let (mut pl, mut ql) = (self.p0.to_vec(), self.q0.to_vec());
        let mut g = vec![0.0; m];
        let inv: Vec<(f64, f64)> = (0..n).map(|i| (1.0 / (self.upp[i] - w.x[i]), 1.0 / (w.x[i] - self.low[i]))).collect();
        for j in 0..m {
            for i in 0..n {
                pl[i] += w.lam[j] * self.p[j][i];
                ql[i] += w.lam[j] * self.q[j][i];
                g[j] += self.p[j][i] * inv[i].0 + self.q[j][i] * inv[i].1;
            }
        }
        (pl, ql, g)
    }

    /// Norm and largest entry of the optimality residual.
    fn residual(&self, w: &Point, eps: f64) -> (f64, f64) {
        let (pl, ql, g) = self.sums(w);
        let (mut sq, mut mx) = (0.0f64, 0.0f64);
        let mut add = |r: f64| {
            sq += r * r;
            mx = mx.max(r.abs());
        };
        for i in 0..w.x.len() {
            let d = pl[i] / (self.upp[i] - w.x[i]).powi(2) - ql[i] / (w.x[i] - self.low[i]).powi(2);
            add(d - w.xsi[i] + w.eta[i]);
            add(w.xsi[i] * (w.x[i] - self.alfa[i]) - eps);
            add(w.eta[i] * (self.beta[i] - w.x[i]) - eps);
        }
        for j in 0..self.b.len() {
            add(C + w.y[j] - w.mu[j] - w.lam[j]);
            add(g[j] - w.y[j] + w.s[j] - self.b[j]);
            add(w.mu[j] * w.y[j] - eps);
            add(w.lam[j] * w.s[j] - eps);
        }
        (sq.sqrt(), mx)
    }

    fn solve(&self) -> Vec<f64> {
        let (n, m) = (self.alfa.len(), self.b.len());
        // room between the limits, so that nothing divides by zero for a variable that cannot move
        let gap = |a: f64| a.max(1e-12);
        let x: Vec<f64> = (0..n).map(|i| 0.5 * (self.alfa[i] + self.beta[i])).collect();
        let mut w = Point {
            xsi: (0..n).map(|i| (1.0 / gap(x[i] - self.alfa[i])).max(1.0)).collect(),
            eta: (0..n).map(|i| (1.0 / gap(self.beta[i] - x[i])).max(1.0)).collect(),
            x,
            y: vec![1.0; m],
            lam: vec![1.0; m],
            mu: vec![0.5 * C; m],
            s: vec![1.0; m],
        };
        let mut eps = 1.0;
        while eps > 1e-7 {
            let (mut norm, mut worst) = self.residual(&w, eps);
            for _ in 0..100 {
                if worst <= 0.9 * eps {
                    break;
                }
                let (pl, ql, g) = self.sums(&w);
                let mut delx = vec![0.0; n];
                let mut diagx = vec![0.0; n];
                let mut gg = vec![vec![0.0; n]; m];
                for i in 0..n {
                    let (u, l) = (self.upp[i] - w.x[i], w.x[i] - self.low[i]);
                    let (a, b) = (gap(w.x[i] - self.alfa[i]), gap(self.beta[i] - w.x[i]));
                    delx[i] = pl[i] / (u * u) - ql[i] / (l * l) - eps / a + eps / b;
                    diagx[i] = 2.0 * (pl[i] / u.powi(3) + ql[i] / l.powi(3)) + w.xsi[i] / a + w.eta[i] / b;
                    for j in 0..m {
                        gg[j][i] = self.p[j][i] / (u * u) - self.q[j][i] / (l * l);
                    }
                }
                let dely: Vec<f64> = (0..m).map(|j| C + w.y[j] - w.lam[j] - eps / w.y[j]).collect();
                let diagy: Vec<f64> = (0..m).map(|j| 1.0 + w.mu[j] / w.y[j]).collect();
                let mut a = vec![vec![0.0; m + 1]; m];
                for j in 0..m {
                    for k in 0..m {
                        a[j][k] = (0..n).map(|i| gg[j][i] * gg[k][i] / diagx[i]).sum();
                    }
                    a[j][j] += w.s[j] / w.lam[j] + 1.0 / diagy[j];
                    a[j][m] = g[j] - w.y[j] - self.b[j] + eps / w.lam[j] + dely[j] / diagy[j] - (0..n).map(|i| gg[j][i] * delx[i] / diagx[i]).sum::<f64>();
                }
                let dlam = gauss(a);
                let dx: Vec<f64> = (0..n).map(|i| -(delx[i] + (0..m).map(|j| gg[j][i] * dlam[j]).sum::<f64>()) / diagx[i]).collect();
                let dy: Vec<f64> = (0..m).map(|j| (dlam[j] - dely[j]) / diagy[j]).collect();
                let dxsi: Vec<f64> = (0..n).map(|i| -w.xsi[i] + (eps - w.xsi[i] * dx[i]) / gap(w.x[i] - self.alfa[i])).collect();
                let deta: Vec<f64> = (0..n).map(|i| -w.eta[i] + (eps + w.eta[i] * dx[i]) / gap(self.beta[i] - w.x[i])).collect();
                let dmu: Vec<f64> = (0..m).map(|j| -w.mu[j] + (eps - w.mu[j] * dy[j]) / w.y[j]).collect();
                let ds: Vec<f64> = (0..m).map(|j| -w.s[j] + (eps - w.s[j] * dlam[j]) / w.lam[j]).collect();
                // longest step that keeps everything positive
                let mut worst_ratio = 1.0f64;
                for (v, d) in [(&w.y, &dy), (&w.lam, &dlam), (&w.xsi, &dxsi), (&w.eta, &deta), (&w.mu, &dmu), (&w.s, &ds)] {
                    for (a, b) in v.iter().zip(d) {
                        worst_ratio = worst_ratio.max(-1.01 * b / a);
                    }
                }
                for i in 0..n {
                    worst_ratio = worst_ratio.max(-1.01 * dx[i] / gap(w.x[i] - self.alfa[i])).max(1.01 * dx[i] / gap(self.beta[i] - w.x[i]));
                }
                let mut t = 1.0 / worst_ratio;
                let old = w.clone();
                let mut better = false;
                for _ in 0..30 {
                    let go = |v: &[f64], d: &[f64]| -> Vec<f64> { v.iter().zip(d).map(|(a, b)| a + t * b).collect() };
                    w = Point { x: go(&old.x, &dx), y: go(&old.y, &dy), lam: go(&old.lam, &dlam), xsi: go(&old.xsi, &dxsi), eta: go(&old.eta, &deta), mu: go(&old.mu, &dmu), s: go(&old.s, &ds) };
                    let r = self.residual(&w, eps);
                    worst = r.1;
                    if r.0 < norm {
                        norm = r.0;
                        better = true;
                        break;
                    }
                    t *= 0.5;
                }
                if !better {
                    // as exact as rounding allows
                    w = old;
                    break;
                }
            }
            eps *= 0.1;
        }
        w.x.iter().enumerate().map(|(i, v)| v.clamp(self.alfa[i], self.beta[i].max(self.alfa[i]))).collect()
    }
}

/// Solve a small dense system given as rows with the right-hand side in the last column.
fn gauss(mut a: Vec<Vec<f64>>) -> Vec<f64> {
    let m = a.len();
    for c in 0..m {
        let best = (c..m).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs())).unwrap();
        a.swap(c, best);
        let pivot = a[c].clone();
        for r in a.iter_mut().skip(c + 1) {
            let f = r[c] / pivot[c];
            for (v, p) in r.iter_mut().zip(&pivot).skip(c) {
                *v -= f * p;
            }
        }
    }
    let mut x = vec![0.0; m];
    for c in (0..m).rev() {
        x[c] = (a[c][m] - (c + 1..m).map(|k| a[c][k] * x[k]).sum::<f64>()) / a[c][c];
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A size and constraints like those of a real part, some far from met: each step must stay cheap.
    #[test]
    fn many_variables_are_quick() {
        let n = 20_000;
        let c = |j: usize, i: usize| 1.0 + ((i * (7 + j) + j * 13) % 17) as f64 / 17.0;
        let mut x = vec![0.5f64; n];
        let mut mma = Mma::new(n, 0.15);
        let t = std::time::Instant::now();
        // lightest x with cⱼ/x³ averages below 2, 3, … 8
        let g = |x: &[f64]| -> Vec<f64> { (0..7).map(|j| (0..n).map(|i| c(j, i) / x[i].powi(3)).sum::<f64>() / n as f64 / (2.0 + j as f64) - 1.0).collect() };
        for _ in 0..30 {
            let dg: Vec<Vec<f64>> = (0..7).map(|j| (0..n).map(|i| -3.0 * c(j, i) / x[i].powi(4) / n as f64 / (2.0 + j as f64)).collect()).collect();
            x = mma.next(&x, &vec![0.01; n], &vec![1.0; n], &vec![10.0 / n as f64; n], &g(&x), &dg);
        }
        let worst = g(&x).into_iter().fold(f64::NEG_INFINITY, f64::max);
        assert!(worst.abs() < 2e-3, "{worst}");
        assert!(t.elapsed().as_secs_f64() < 20.0, "{:?}", t.elapsed());
        eprintln!("30 steps in {:?}", t.elapsed());
    }

    /// Svanberg's five-segment cantilever: minimise 0.0624 Σx subject to
    /// 61/x₁³ + 37/x₂³ + 19/x₃³ + 7/x₄³ + 1/x₅³ ≤ 1. Published optimum 1.340.
    #[test]
    fn svanbergs_cantilever() {
        let a: [f64; 5] = [61.0, 37.0, 19.0, 7.0, 1.0];
        let mut x = vec![5.0f64; 5];
        let mut mma = Mma::new(5, 0.5);
        for _ in 0..40 {
            let g = a.iter().zip(&x).map(|(a, x)| a / x.powi(3)).sum::<f64>() - 1.0;
            let dg = vec![a.iter().zip(&x).map(|(a, x)| -3.0 * a / x.powi(4)).collect::<Vec<_>>()];
            x = mma.next(&x, &[1.0; 5], &[10.0; 5], &[0.0624; 5], &[g], &dg);
        }
        let f = 0.0624 * x.iter().sum::<f64>();
        assert!((f - 1.340).abs() < 1e-3, "{f} at {x:?}");
        for (x, want) in x.iter().zip([6.016, 5.309, 4.494, 3.502, 2.153]) {
            assert!((x - want).abs() < 0.02, "{x} instead of {want}");
        }
    }

    /// The nearest point of a disc-and-half-plane from an infeasible start, with a variable that cannot move.
    #[test]
    fn two_constraints_from_an_infeasible_start() {
        // min (x-3)² + (y-3)²  s.t.  x² + y² ≤ 4,  x ≤ 1   →  (1, √3)
        let mut x = vec![3.0f64, 3.0, 0.5];
        let mut mma = Mma::new(3, 0.2);
        for _ in 0..80 {
            let g = [(x[0] * x[0] + x[1] * x[1]) / 4.0 - 1.0, x[0] - 1.0];
            let dg = vec![vec![x[0] / 2.0, x[1] / 2.0, 0.0], vec![1.0, 0.0, 0.0]];
            let df = [2.0 * (x[0] - 3.0), 2.0 * (x[1] - 3.0), 0.0];
            x = mma.next(&x, &[0.0, 0.0, 0.5], &[4.0, 4.0, 0.5], &df, &g, &dg);
        }
        assert!((x[0] - 1.0).abs() < 1e-3 && (x[1] - 3f64.sqrt()).abs() < 2e-3 && x[2] == 0.5, "{x:?}");
    }
}
