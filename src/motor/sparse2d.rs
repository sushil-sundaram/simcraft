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
                    let k = (hi[1] - lo[1] > hi[0] - lo[0]) as usize;
                    let mid = v.len() / 2;
                    v.select_nth_unstable_by(mid, |a, b| at[*a as usize][k].total_cmp(&at[*b as usize][k]).then(a.cmp(b)));
                    stamp += 2;
                    for &i in &v[..mid] {
                        side[i as usize] = stamp;
                    }
                    for &i in &v[mid..] {
                        side[i as usize] = stamp + 1;
                    }
                    let (left, right) = v.split_at(mid);
                    let (sep, keep): (Vec<u32>, Vec<u32>) = left.iter().partition(|&&i| adj[ptr[i as usize]..ptr[i as usize + 1]].iter().any(|&j| side[j as usize] == stamp + 1));
                    stack.push(Work::Number(sep));
                    stack.push(Work::Split(right.to_vec()));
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
    parent: Vec<u32>,
    l_ptr: Vec<usize>,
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
        let mut l_ptr = vec![0; n + 1];
        for i in 0..n {
            l_ptr[i + 1] = l_ptr[i] + count[i];
        }
        Pattern { order, ptr, col, parent, l_ptr }
    }
    pub fn zeros(&self) -> Vec<f64> {
        vec![0.0; self.col.len()]
    }
    pub fn factor_entries(&self) -> usize {
        self.l_ptr[self.l_ptr.len() - 1]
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

    /// Row by row: L(i, ·) from the rows before it (Davis, Direct Methods for Sparse Linear Systems, ch. 4).
    pub fn factor(&self, val: &[f64]) -> Result<Factor<'_>> {
        let n = self.parent.len();
        let nz = self.factor_entries();
        let (mut li, mut lx) = (vec![0u32; nz], vec![0.0; nz]);
        let mut next = self.l_ptr[..n].to_vec();
        let mut x = vec![0.0; n];
        let mut mark = vec![ROOT; n];
        let mut stack = vec![0u32; n];
        for i in 0..n {
            let mut top = n;
            mark[i] = i as u32;
            for k in self.ptr[i]..self.ptr[i + 1] {
                let mut j = self.col[k];
                x[j as usize] = val[k];
                let mut len = 0;
                while mark[j as usize] != i as u32 {
                    stack[len] = j;
                    len += 1;
                    mark[j as usize] = i as u32;
                    j = self.parent[j as usize];
                }
                while len > 0 {
                    len -= 1;
                    top -= 1;
                    stack[top] = stack[len];
                }
            }
            let mut d = x[i];
            x[i] = 0.0;
            for &j in &stack[top..n] {
                let j = j as usize;
                let (s, e) = (self.l_ptr[j], next[j]);
                let v = x[j] / lx[s];
                x[j] = 0.0;
                for (r, l) in li[s + 1..e].iter().zip(&lx[s + 1..e]) {
                    // SAFETY: row numbers in li are below n = x.len()
                    unsafe { *x.get_unchecked_mut(*r as usize) -= l * v };
                }
                d -= v * v;
                li[e] = i as u32;
                lx[e] = v;
                next[j] = e + 1;
            }
            if !(d > 0.0) {
                bail!("the equations have no unique solution");
            }
            let e = next[i];
            li[e] = i as u32;
            lx[e] = d.sqrt();
            next[i] = e + 1;
        }
        Ok(Factor { p: self, li, lx })
    }
}

pub struct Factor<'a> {
    p: &'a Pattern,
    li: Vec<u32>,
    lx: Vec<f64>,
}

impl Factor<'_> {
    pub fn solve(&self, b: &[f64]) -> Vec<f64> {
        let n = b.len();
        let mut x: Vec<f64> = self.p.order.perm.iter().map(|&o| b[o as usize]).collect();
        for j in 0..n {
            let (s, e) = (self.p.l_ptr[j], self.p.l_ptr[j + 1]);
            x[j] /= self.lx[s];
            let v = x[j];
            for k in s + 1..e {
                x[self.li[k] as usize] -= self.lx[k] * v;
            }
        }
        for j in (0..n).rev() {
            let (s, e) = (self.p.l_ptr[j], self.p.l_ptr[j + 1]);
            let v: f64 = (s + 1..e).map(|k| self.lx[k] * x[self.li[k] as usize]).sum();
            x[j] = (x[j] - v) / self.lx[s];
        }
        let mut out = vec![0.0; n];
        for (new, &old) in self.p.order.perm.iter().enumerate() {
            out[old as usize] = x[new];
        }
        out
    }
}
