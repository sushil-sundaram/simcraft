//! Sparse Cholesky for the flat meshes of the motor section. Ordering by nested dissection of the points, which
//! keeps the factor of a 2D mesh small; the symbolic part is shared by all Newton steps of one rotor position.

use anyhow::{Result, bail};

pub struct Ordering {
    /// perm[new] = old, and its inverse.
    perm: Vec<u32>,
    inv: Vec<u32>,
}

impl Ordering {
    /// Neighbours of each unknown (CSR, both directions, without the diagonal) and its position.
    pub fn new(ptr: &[usize], adj: &[u32], at: &[[f64; 2]]) -> Ordering {
        let n = at.len();
        let mut perm = Vec::with_capacity(n);
        let mut side = vec![0u32; n];
        let mut stamp = 0;
        // work list: a part to split, or a separator to number after its two halves
        enum Work {
            Split(Vec<u32>),
            Number(Vec<u32>),
        }
        let mut stack = vec![Work::Split((0..n as u32).collect())];
        while let Some(w) = stack.pop() {
            match w {
                Work::Number(v) => perm.extend(v),
                Work::Split(mut v) if v.len() > 24 => {
                    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
                    for &i in &v {
                        for k in 0..2 {
                            lo[k] = lo[k].min(at[i as usize][k]);
                            hi[k] = hi[k].max(at[i as usize][k]);
                        }
                    }
                    let long = (hi[1] - lo[1] > hi[0] - lo[0]) as usize;
                    let mid = v.len() / 2;
                    // across the longer side, unless that cut runs along a fine layer and the other one is shorter
                    let mut cut = |v: &mut Vec<u32>, k: usize| {
                        v.select_nth_unstable_by(mid, |a, b| at[*a as usize][k].total_cmp(&at[*b as usize][k]).then(a.cmp(b)));
                        stamp += 2;
                        for &i in &v[..mid] {
                            side[i as usize] = stamp;
                        }
                        for &i in &v[mid..] {
                            side[i as usize] = stamp + 1;
                        }
                        let (sep, keep): (Vec<u32>, Vec<u32>) = v[..mid].iter().partition(|&&i| adj[ptr[i as usize]..ptr[i as usize + 1]].iter().any(|&j| side[j as usize] == stamp + 1));
                        (sep, keep, v[mid..].to_vec())
                    };
                    let mut best = cut(&mut v, long);
                    if best.0.len() * best.0.len() > 4 * v.len() {
                        let other = cut(&mut v, 1 - long);
                        if other.0.len() < best.0.len() {
                            best = other;
                        }
                    }
                    let (sep, keep, right) = best;
                    stack.push(Work::Number(sep));
                    stack.push(Work::Split(right));
                    stack.push(Work::Split(keep));
                }
                Work::Split(v) => perm.extend(v),
            }
        }
        let mut inv = vec![0; n];
        for (new, &old) in perm.iter().enumerate() {
            inv[old as usize] = new as u32;
        }
        Ordering { perm, inv }
    }
}

/// Pattern of a symmetric matrix in the new order, ready for adding elements, and of its factor.
pub struct Pattern {
    pub order: Ordering,
    ptr: Vec<usize>,
    col: Vec<u32>,
    panels: Vec<Panel>,
    /// Panel of each column.
    of: Vec<u32>,
    /// Place in the factor of each value of the matrix.
    into: Vec<usize>,
}

/// Neighbouring columns of the factor with (almost) the same rows, stored as one dense block, column by column.
struct Panel {
    start: usize,
    width: usize,
    /// Rows below the panel's own columns.
    rows: Vec<u32>,
    /// Where its block starts.
    at: usize,
}

impl Panel {
    fn height(&self) -> usize {
        self.width + self.rows.len()
    }
}

const ROOT: u32 = u32::MAX;

impl Pattern {
    /// `edges`: pairs of coupled unknowns, any order, repeats allowed.
    pub fn new(n: usize, edges: &[(u32, u32)], at: &[[f64; 2]]) -> Pattern {
        let csr = |lower: Option<&[u32]>| {
            let mut count = vec![0usize; n + 1];
            let map = |i: u32| lower.map_or(i, |p| p[i as usize]);
            let each = |f: &mut dyn FnMut(u32, u32)| {
                for &(a, b) in edges {
                    let (a, b) = (map(a), map(b));
                    if a != b {
                        if lower.is_some() {
                            f(a.max(b), a.min(b));
                        } else {
                            f(a, b);
                            f(b, a);
                        }
                    }
                }
                if lower.is_some() {
                    (0..n as u32).for_each(|i| f(i, i));
                }
            };
            each(&mut |r, _| count[r as usize + 1] += 1);
            for i in 0..n {
                count[i + 1] += count[i];
            }
            let mut col = vec![0u32; count[n]];
            let mut next = count.clone();
            each(&mut |r, c| {
                col[next[r as usize]] = c;
                next[r as usize] += 1;
            });
            // sort and remove repeats
            let (mut ptr, mut out) = (vec![0], Vec::with_capacity(col.len() / 2));
            for i in 0..n {
                let row = &mut col[count[i]..count[i + 1]];
                row.sort_unstable();
                for (k, c) in row.iter().enumerate() {
                    if k == 0 || row[k - 1] != *c {
                        out.push(*c);
                    }
                }
                ptr.push(out.len());
            }
            (ptr, out)
        };
        let (gp, ga) = csr(None);
        let order = Ordering::new(&gp, &ga, at);
        let (ptr, col) = csr(Some(&order.inv));
        // elimination tree and column counts of the factor
        let mut parent = vec![ROOT; n];
        let mut up = vec![ROOT; n];
        let mut mark = vec![ROOT; n];
        let mut count = vec![1usize; n];
        for i in 0..n {
            for &c in &col[ptr[i]..ptr[i + 1]] {
                let mut j = c;
                while j != ROOT && (j as usize) < i {
                    let next = up[j as usize];
                    up[j as usize] = i as u32;
                    if next == ROOT {
                        parent[j as usize] = i as u32;
                    }
                    j = next;
                }
            }
            mark[i] = i as u32;
            for &c in &col[ptr[i]..ptr[i + 1]] {
                let mut j = c as usize;
                while mark[j] != i as u32 {
                    mark[j] = i as u32;
                    count[j] += 1;
                    j = parent[j] as usize;
                }
            }
        }
        // columns that differ only by the one before make a panel
        let mut panels: Vec<Panel> = vec![];
        for i in 0..n {
            match panels.last_mut() {
                Some(p) if parent[i - 1] == i as u32 && count[i - 1] == count[i] + 1 => p.width += 1,
                _ => panels.push(Panel { start: i, width: 1, rows: vec![], at: 0 }),
            }
        }
        let owner = |panels: &[Panel]| {
            let mut of = vec![0u32; n];
            panels.iter().enumerate().for_each(|(k, p)| of[p.start..p.start + p.width].fill(k as u32));
            of
        };
        let of = owner(&panels);
        // rows: the matrix's own, and those of the panels that lead here
        let mut rows: Vec<Vec<u32>> = vec![vec![]; panels.len()];
        for i in 0..n {
            for &c in &col[ptr[i]..ptr[i + 1]] {
                if of[c as usize] != of[i] {
                    rows[of[c as usize] as usize].push(i as u32);
                }
            }
        }
        for k in 0..panels.len() {
            let mut v = std::mem::take(&mut rows[k]);
            v.sort_unstable();
            v.dedup();
            if let Some(&up) = v.first() {
                let up = of[up as usize] as usize;
                let end = (panels[up].start + panels[up].width) as u32;
                rows[up].extend(v.iter().filter(|&&r| r >= end));
            }
            panels[k].rows = v;
        }
        // joining a small panel with the next one stores some zeros but saves more in bookkeeping
        let mut joined: Vec<(Panel, usize)> = vec![];
        for p in panels {
            if let Some((q, zeros)) = joined.last_mut()
                && q.rows.first() == Some(&(p.start as u32))
            {
                let zeros_now = *zeros + q.width * (p.width + p.rows.len() - q.rows.len());
                let width = q.width + p.width;
                if zeros_now * if width <= 16 { 3 } else { 10 } <= width * (width + p.rows.len()) {
                    (q.width, q.rows, *zeros) = (width, p.rows, zeros_now);
                    continue;
                }
            }
            joined.push((p, 0));
        }
        let mut panels: Vec<Panel> = joined.into_iter().map(|x| x.0).collect();
        let mut at = 0;
        for p in &mut panels {
            p.at = at;
            at += p.height() * p.width;
        }
        let of = owner(&panels);
        let mut into = vec![0; col.len()];
        for i in 0..n {
            for k in ptr[i]..ptr[i + 1] {
                let p = &panels[of[col[k] as usize] as usize];
                let row = if i < p.start + p.width { i - p.start } else { p.width + p.rows.binary_search(&(i as u32)).expect("rows of a panel") };
                into[k] = p.at + (col[k] as usize - p.start) * p.height() + row;
            }
        }
        Pattern { order, ptr, col, panels, of, into }
    }
    pub fn zeros(&self) -> Vec<f64> {
        vec![0.0; self.col.len()]
    }
    pub fn factor_entries(&self) -> usize {
        self.panels.last().map_or(0, |p| p.at + p.height() * p.width)
    }
    /// Place of entry (a, b) in the values, for a and b in the old order.
    #[inline]
    pub fn place(&self, a: u32, b: u32) -> usize {
        let (a, b) = (self.order.inv[a as usize], self.order.inv[b as usize]);
        let (r, c) = (a.max(b) as usize, a.min(b));
        self.ptr[r] + self.col[self.ptr[r]..self.ptr[r + 1]].binary_search(&c).expect("sparsity pattern")
    }
    /// y = K x, in the old order.
    pub fn product(&self, val: &[f64], x: &[f64], y: &mut [f64]) {
        y.fill(0.0);
        for i in 0..self.ptr.len() - 1 {
            let oi = self.order.perm[i] as usize;
            let mut s = 0.0;
            for k in self.ptr[i]..self.ptr[i + 1] {
                let oj = self.order.perm[self.col[k] as usize] as usize;
                s += val[k] * x[oj];
                if oj != oi {
                    y[oj] += val[k] * x[oi];
                }
            }
            y[oi] += s;
        }
    }

    /// Panel by panel, each corrected by the finished panels that reach into it.
    pub fn factor(&self, val: &[f64]) -> Result<Factor<'_>> {
        #[cfg(target_arch = "x86_64")]
        if std::arch::is_x86_feature_detected!("avx") {
            // SAFETY: the processor has AVX; the function uses no other requirement
            return unsafe { self.factor_avx(val) };
        }
        self.factor_plain(val)
    }
    /// The same operations in the same order, so the result does not depend on the processor.
    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx")]
    unsafe fn factor_avx(&self, val: &[f64]) -> Result<Factor<'_>> {
        self.factor_plain(val)
    }
    #[inline(always)]
    fn factor_plain(&self, val: &[f64]) -> Result<Factor<'_>> {
        let mut lx = vec![0.0; self.factor_entries()];
        for (v, &k) in val.iter().zip(&self.into) {
            lx[k] = *v;
        }
        let none = usize::MAX;
        // finished panels waiting for the panel they correct next, as linked lists, and how far each has got
        let (mut head, mut next, mut reached) = (vec![none; self.panels.len()], vec![none; self.panels.len()], vec![0; self.panels.len()]);
        let mut place = vec![0u32; self.of.len()];
        let mut work: Vec<f64> = vec![];
        for (k, p) in self.panels.iter().enumerate() {
            let h = p.height();
            let (done, rest) = lx.split_at_mut(p.at);
            let block = &mut rest[..h * p.width];
            for (i, r) in p.rows.iter().enumerate() {
                place[*r as usize] = (p.width + i) as u32;
            }
            for i in 0..p.width {
                place[p.start + i] = i as u32;
            }
            let mut d = head[k];
            while d != none {
                let q = &self.panels[d];
                let (hq, from) = (q.height(), reached[d]);
                let upto = from + q.rows[from..].partition_point(|&r| (r as usize) < p.start + p.width);
                let (rows, l) = (&q.rows[from..], &done[q.at..q.at + hq * q.width]);
                work.resize(rows.len(), 0.0);
                for j in 0..upto - from {
                    let w = &mut work[j..];
                    w.fill(0.0);
                    subtract(w, l, hq, q.width, q.width + from + j);
                    let c = &mut block[(rows[j] as usize - p.start) * h..][..h];
                    for (r, w) in rows[j..].iter().zip(w) {
                        c[place[*r as usize] as usize] += *w;
                    }
                }
                let after = next[d];
                reached[d] = upto;
                if let Some(&r) = q.rows.get(upto) {
                    let to = self.of[r as usize] as usize;
                    (next[d], head[to]) = (head[to], d);
                }
                d = after;
            }
            for j in 0..p.width {
                let (before, c) = block.split_at_mut(j * h);
                let c = &mut c[j..h];
                subtract(c, before, h, j, j);
                if !(c[0] > 0.0) {
                    bail!("the equations have no unique solution");
                }
                let d = c[0].sqrt();
                c[0] = d;
                c[1..].iter_mut().for_each(|x| *x /= d);
            }
            if let Some(&r) = p.rows.first() {
                let to = self.of[r as usize] as usize;
                (next[k], head[to]) = (head[to], k);
            }
        }
        Ok(Factor { p: self, lx })
    }
}

/// c −= L(row.., 0..width) · L(row, 0..width)ᵀ, with L stored in columns of height `h`.
#[inline(always)]
fn subtract(c: &mut [f64], l: &[f64], h: usize, width: usize, row: usize) {
    let n = c.len();
    let column = |k: usize| &l[k * h + row..][..n];
    let mut k = 0;
    while k + 4 <= width {
        let [a, b, d, e] = [column(k), column(k + 1), column(k + 2), column(k + 3)];
        let (x, y, z, w) = (a[0], b[0], d[0], e[0]);
        for i in 0..n {
            c[i] -= a[i] * x + b[i] * y + d[i] * z + e[i] * w;
        }
        k += 4;
    }
    for k in k..width {
        let a = column(k);
        let x = a[0];
        for i in 0..n {
            c[i] -= a[i] * x;
        }
    }
}

pub struct Factor<'a> {
    p: &'a Pattern,
    lx: Vec<f64>,
}

impl Factor<'_> {
    pub fn solve(&self, b: &[f64]) -> Vec<f64> {
        let mut x: Vec<f64> = self.p.order.perm.iter().map(|&o| b[o as usize]).collect();
        let columns = |p: &Panel, j: usize| {
            let h = p.height();
            self.lx[p.at + j * h..p.at + (j + 1) * h].split_at(p.width)
        };
        for p in &self.p.panels {
            for j in 0..p.width {
                let (own, below) = columns(p, j);
                let i = p.start + j;
                x[i] /= own[j];
                let v = x[i];
                own[j + 1..].iter().enumerate().for_each(|(k, l)| x[i + 1 + k] -= l * v);
                p.rows.iter().zip(below).for_each(|(r, l)| x[*r as usize] -= l * v);
            }
        }
        for p in self.p.panels.iter().rev() {
            for j in (0..p.width).rev() {
                let (own, below) = columns(p, j);
                let i = p.start + j;
                let v = own[j + 1..].iter().enumerate().map(|(k, l)| l * x[i + 1 + k]).sum::<f64>() + p.rows.iter().zip(below).map(|(r, l)| l * x[*r as usize]).sum::<f64>();
                x[i] = (x[i] - v) / own[j];
            }
        }
        let mut out = vec![0.0; b.len()];
        for (new, &old) in self.p.order.perm.iter().enumerate() {
            out[old as usize] = x[new];
        }
        out
    }
}
