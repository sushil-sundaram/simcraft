//! Node-block sparse matrices, preconditioned conjugate gradients and small dense helpers.

use anyhow::{Result, bail};
use rayon::prelude::*;

/// Sparse matrix whose sparsity follows node adjacency, with `bs` dofs per node.
/// Row (node n, comp c) holds deg(n)*bs entries laid out as [neighbour][comp].
#[derive(Clone)]
pub struct NodeSparse {
    pub bs: usize,
    pub ptr: Vec<usize>,
    pub adj: Vec<u32>,
    pub vals: Vec<f64>,
    /// Hanging-node constraints of an octree mesh (`u = C q`): [`Solver`] condenses the system
    /// to the independent dofs and expands the solution. `None` for conforming meshes.
    pub hang: Option<std::sync::Arc<Hanging>>,
    /// True once `hang` has been applied (`CᵀKC` in the full numbering, hanging rows decoupled).
    pub condensed: bool,
}

/// Affine hanging-node constraints `u[node] = Σ w·u[parent]` with every parent independent.
pub struct Hanging {
    pub nodes: Vec<(u32, Vec<(u32, f64)>)>,
    index: std::collections::HashMap<u32, usize>,
}

impl Hanging {
    pub fn new(nodes: Vec<(u32, Vec<(u32, f64)>)>) -> Self {
        let index = nodes.iter().enumerate().map(|(i, t)| (t.0, i)).collect();
        Hanging { nodes, index }
    }

    pub fn is_hanging(&self, n: u32) -> bool {
        self.index.contains_key(&n)
    }

    fn terms(&self, n: u32) -> std::borrow::Cow<'_, [(u32, f64)]> {
        match self.index.get(&n) {
            Some(&i) => std::borrow::Cow::Borrowed(&self.nodes[i].1),
            None => std::borrow::Cow::Owned(vec![(n, 1.0)]),
        }
    }

    /// `Cᵀ K C` in the full numbering: hanging rows/columns are decoupled, with a typical
    /// diagonal so the system stays well scaled.
    pub fn condense(&self, k: &NodeSparse) -> NodeSparse {
        let bs = k.bs;
        let nrow = k.ptr.len() - 1;
        let mut lists: Vec<Vec<u32>> = vec![Vec::new(); nrow];
        for a in 0..nrow {
            let ta = self.terms(a as u32);
            for &b in &k.adj[k.ptr[a]..k.ptr[a + 1]] {
                let tb = self.terms(b);
                for &(i, _) in ta.iter() {
                    for &(j, _) in tb.iter() {
                        lists[i as usize].push(j);
                    }
                }
            }
        }
        let mut ptr = Vec::with_capacity(nrow + 1);
        let mut adj = Vec::new();
        ptr.push(0);
        for (i, l) in lists.iter_mut().enumerate() {
            if self.is_hanging(i as u32) {
                l.clear();
            }
            l.push(i as u32);
            l.sort_unstable();
            l.dedup();
            adj.extend_from_slice(l);
            ptr.push(adj.len());
        }
        let vals = vec![0.0; adj.len() * bs * bs];
        let mut out = NodeSparse { bs, ptr, adj, vals, hang: None, condensed: false };
        let mut blk = vec![0.0; bs * bs];
        let mut tmp = vec![0.0; bs * bs];
        for a in 0..nrow {
            let ta = self.terms(a as u32);
            let deg = k.ptr[a + 1] - k.ptr[a];
            for (pos, &b) in k.adj[k.ptr[a]..k.ptr[a + 1]].iter().enumerate() {
                for c in 0..bs {
                    let rs = k.ptr[a] * bs * bs + c * deg * bs + pos * bs;
                    blk[c * bs..(c + 1) * bs].copy_from_slice(&k.vals[rs..rs + bs]);
                }
                if blk.iter().all(|v| *v == 0.0) {
                    continue;
                }
                let tb = self.terms(b);
                for &(i, wi) in ta.iter() {
                    for &(j, wj) in tb.iter() {
                        let s = wi * wj;
                        for (t, v) in tmp.iter_mut().zip(&blk) {
                            *t = v * s;
                        }
                        out.add_block(i as usize, j as usize, &tmp);
                    }
                }
            }
        }
        let d = out.diag();
        let mut avg = vec![0.0; bs];
        let mut cnt = vec![0usize; bs];
        for (dof, v) in d.iter().enumerate() {
            if *v != 0.0 && !self.is_hanging((dof / bs) as u32) {
                avg[dof % bs] += v.abs();
                cnt[dof % bs] += 1;
            }
        }
        for c in 0..bs {
            avg[c] = if cnt[c] > 0 { avg[c] / cnt[c] as f64 } else { 1.0 };
        }
        for (h, _) in &self.nodes {
            for (c, a) in avg.iter().enumerate() {
                out.add_diag(*h as usize * bs + c, *a);
            }
        }
        out
    }

    /// `f ← Cᵀ f` in the full numbering (hanging entries moved onto their parents, then zeroed).
    pub fn condense_rhs(&self, f: &mut [f64], bs: usize) {
        for (h, terms) in &self.nodes {
            for c in 0..bs {
                let i = *h as usize * bs + c;
                if i >= f.len() {
                    continue;
                }
                let v = std::mem::take(&mut f[i]);
                if v != 0.0 {
                    for &(p, w) in terms {
                        f[p as usize * bs + c] += w * v;
                    }
                }
            }
        }
    }

    /// `u ← C u`: every hanging dof interpolated from its parents.
    pub fn expand(&self, u: &mut [f64], bs: usize) {
        for (h, terms) in &self.nodes {
            for c in 0..bs {
                let i = *h as usize * bs + c;
                if i < u.len() {
                    u[i] = terms.iter().map(|&(p, w)| w * u[p as usize * bs + c]).sum();
                }
            }
        }
    }
}

impl NodeSparse {
    pub fn new(n_nodes: usize, elems: &[[u32; 8]], bs: usize) -> Self {
        Self::new_with_edges(n_nodes, elems, &[], bs)
    }

    pub fn new_with_edges(n_nodes: usize, elems: &[[u32; 8]], extra_edges: &[(u32, u32)], bs: usize) -> Self {
        let mut lists: Vec<Vec<u32>> = vec![Vec::new(); n_nodes];
        for e in elems {
            for &a in e {
                lists[a as usize].extend_from_slice(e);
            }
        }
        for &(u, v) in extra_edges {
            if (u as usize) < n_nodes && (v as usize) < n_nodes {
                lists[u as usize].push(u);
                lists[u as usize].push(v);
                lists[v as usize].push(u);
                lists[v as usize].push(v);
            }
        }
        let mut ptr = Vec::with_capacity(n_nodes + 1);
        let mut adj = Vec::new();
        ptr.push(0);
        for (i, l) in lists.iter_mut().enumerate() {
            if l.is_empty() {
                l.push(i as u32); // isolated node: keep a diagonal entry
            }
            l.sort_unstable();
            l.dedup();
            adj.extend_from_slice(l);
            ptr.push(adj.len());
        }
        let vals = vec![0.0; adj.len() * bs * bs];
        NodeSparse { bs, ptr, adj, vals, hang: None, condensed: false }
    }

    /// Copy sparsity pattern with all values reset to zero.
    pub fn empty_like(&self) -> Self {
        NodeSparse { bs: self.bs, ptr: self.ptr.clone(), adj: self.adj.clone(), vals: vec![0.0; self.vals.len()], hang: self.hang.clone(), condensed: self.condensed }
    }

    /// Add a bs × bs row-major block into entry `(row_node, col_node)`.
    pub fn add_block(&mut self, row_node: usize, col_node: usize, block: &[f64]) {
        let bs = self.bs;
        debug_assert_eq!(block.len(), bs * bs);
        let pos = self.find(row_node, col_node as u32);
        for c in 0..bs {
            let rs = self.row_start(row_node, c) + pos * bs;
            for d in 0..bs {
                self.vals[rs + d] += block[c * bs + d];
            }
        }
    }

    /// Symmetric pair coupling `[+K, -K; -K, +K]` between nodes `a` and `b` (`K` is `bs × bs` row-major).
    pub fn add_symmetric_pair(&mut self, a: usize, b: usize, k_mat: &[f64]) {
        let bs = self.bs;
        debug_assert_eq!(k_mat.len(), bs * bs);
        self.add_block(a, a, k_mat);
        if a == b {
            return;
        }
        self.add_block(b, b, k_mat);
        let neg: Vec<f64> = k_mat.iter().map(|v| -v).collect();
        self.add_block(a, b, &neg);
        self.add_block(b, a, &neg);
    }

    pub fn n(&self) -> usize {
        (self.ptr.len() - 1) * self.bs
    }

    #[inline]
    fn row_start(&self, node: usize, c: usize) -> usize {
        let deg = self.ptr[node + 1] - self.ptr[node];
        self.ptr[node] * self.bs * self.bs + c * deg * self.bs
    }

    #[inline]
    pub fn find(&self, row_node: usize, col_node: u32) -> usize {
        let s = &self.adj[self.ptr[row_node]..self.ptr[row_node + 1]];
        s.binary_search(&col_node).expect("sparsity pattern")
    }

    /// Scatter a dense element matrix (size 8*bs square, row-major) scaled by `s`.
    pub fn add_element(&mut self, en: &[u32; 8], ke: &[f64], s: f64) {
        let bs = self.bs;
        let m = 8 * bs;
        for a in 0..8 {
            let na = en[a] as usize;
            for b in 0..8 {
                let pos = self.find(na, en[b]);
                for c in 0..bs {
                    let rs = self.row_start(na, c) + pos * bs;
                    for d in 0..bs {
                        self.vals[rs + d] += s * ke[(a * bs + c) * m + b * bs + d];
                    }
                }
            }
        }
    }

    pub fn add_diag(&mut self, dof: usize, v: f64) {
        let (n, c) = (dof / self.bs, dof % self.bs);
        let pos = self.find(n, n as u32);
        let i = self.row_start(n, c) + pos * self.bs + c;
        self.vals[i] += v;
    }

    pub fn diag(&self) -> Vec<f64> {
        (0..self.n())
            .map(|dof| {
                let (n, c) = (dof / self.bs, dof % self.bs);
                let pos = self.find(n, n as u32);
                self.vals[self.row_start(n, c) + pos * self.bs + c]
            })
            .collect()
    }

    /// `CᵀKC` with the hanging constraints still attached (marked `condensed`).
    pub fn condensed_copy(&self) -> NodeSparse {
        match &self.hang {
            Some(h) if !self.condensed => {
                let mut c = h.condense(self);
                c.hang = Some(h.clone());
                c.condensed = true;
                c
            }
            _ => self.clone(),
        }
    }

    pub fn matvec(&self, x: &[f64], y: &mut [f64]) {
        self.matvec_raw(x, y);
        // a condensed operator acts on the independent dofs only
        if self.condensed
            && let Some(h) = &self.hang
        {
            for (n, _) in &h.nodes {
                for c in 0..self.bs {
                    if let Some(v) = y.get_mut(*n as usize * self.bs + c) {
                        *v = 0.0;
                    }
                }
            }
        }
    }

    fn matvec_raw(&self, x: &[f64], y: &mut [f64]) {
        let bs = self.bs;
        let body = |(n, yn): (usize, &mut [f64])| {
            let nb = &self.adj[self.ptr[n]..self.ptr[n + 1]];
            for (c, yc) in yn.iter_mut().enumerate() {
                let rs = self.row_start(n, c);
                let row = &self.vals[rs..rs + nb.len() * bs];
                let mut acc = 0.0;
                for (k, &m) in nb.iter().enumerate() {
                    let xm = &x[m as usize * bs..m as usize * bs + bs];
                    for d in 0..bs {
                        acc += row[k * bs + d] * xm[d];
                    }
                }
                *yc = acc;
            }
        };
        if y.len() < PAR_MIN {
            y.chunks_mut(bs).enumerate().for_each(body);
        } else {
            y.par_chunks_mut(bs).enumerate().with_min_len(512).for_each(body);
        }
    }

    /// Apply Dirichlet conditions by symmetric elimination: modifies `f`, zeroes rows/cols and
    /// puts 1 on the diagonal.
    pub fn apply_dirichlet(&mut self, fixed: &[Option<f64>], f: &mut [f64]) {
        let bs = self.bs;
        // octree: eliminate hanging nodes first (K ← CᵀKC, f ← Cᵀf), then prescribe the masters
        if let Some(h) = self.hang.clone() {
            h.condense_rhs(f, bs);
            if !self.condensed {
                *self = self.condensed_copy();
            }
        }
        // hanging dofs follow their parents: never prescribe them directly
        let released: Vec<Option<f64>>;
        let fixed = match &self.hang {
            Some(h) if h.nodes.iter().any(|(n, _)| (0..bs).any(|c| fixed.get(*n as usize * bs + c).is_some_and(|g| g.is_some()))) => {
                let mut v = fixed.to_vec();
                for (n, _) in &h.nodes {
                    for c in 0..bs {
                        if let Some(g) = v.get_mut(*n as usize * bs + c) {
                            *g = None;
                        }
                    }
                }
                released = v;
                &released[..]
            }
            _ => fixed,
        };
        // RHS correction using the original matrix (symmetric => use row r).
        for (r, g) in fixed.iter().enumerate() {
            let Some(g) = g else { continue };
            if *g == 0.0 {
                continue;
            }
            let (n, c) = (r / bs, r % bs);
            let rs = self.row_start(n, c);
            for (k, &m) in self.adj[self.ptr[n]..self.ptr[n + 1]].iter().enumerate() {
                for d in 0..bs {
                    f[m as usize * bs + d] -= self.vals[rs + k * bs + d] * g;
                }
            }
        }
        // zero rows and columns
        let nn = self.ptr.len() - 1;
        let ptr = &self.ptr;
        let adj = &self.adj;
        let chunks: Vec<(usize, usize)> = (0..nn).map(|n| (ptr[n] * bs * bs, ptr[n + 1] * bs * bs)).collect();
        let mut slices: Vec<&mut [f64]> = Vec::with_capacity(nn);
        let mut rest: &mut [f64] = &mut self.vals;
        let mut off = 0;
        for &(s, e) in &chunks {
            let (_, r) = rest.split_at_mut(s - off);
            let (mine, r2) = r.split_at_mut(e - s);
            slices.push(mine);
            rest = r2;
            off = e;
        }
        slices.into_par_iter().enumerate().for_each(|(n, blk)| {
            let nb = &adj[ptr[n]..ptr[n + 1]];
            let deg = nb.len();
            for c in 0..bs {
                let row_fixed = fixed[n * bs + c].is_some();
                for (k, &m) in nb.iter().enumerate() {
                    for d in 0..bs {
                        let col = m as usize * bs + d;
                        let idx = c * deg * bs + k * bs + d;
                        if row_fixed || fixed[col].is_some() {
                            blk[idx] = if row_fixed && col == n * bs + c { 1.0 } else { 0.0 };
                        }
                    }
                }
            }
        });
        for (r, g) in fixed.iter().enumerate() {
            if let Some(g) = g {
                f[r] = *g;
            }
        }
    }
}

pub const PAR_MIN: usize = 30_000;

pub fn dotp(a: &[f64], b: &[f64]) -> f64 {
    if a.len() < PAR_MIN {
        return a.iter().zip(b).map(|(x, y)| x * y).sum();
    }
    a.par_chunks(8192).zip(b.par_chunks(8192)).map(|(x, y)| x.iter().zip(y).map(|(p, q)| p * q).sum::<f64>()).sum()
}

/// y[i] = f(y[i], x[i]) in parallel for large vectors.
pub fn zip_apply(y: &mut [f64], x: &[f64], f: impl Fn(&mut f64, f64) + Sync + Send) {
    if y.len() < PAR_MIN {
        y.iter_mut().zip(x).for_each(|(a, b)| f(a, *b));
    } else {
        y.par_chunks_mut(8192).zip(x.par_chunks(8192)).for_each(|(ya, xa)| ya.iter_mut().zip(xa).for_each(|(a, b)| f(a, *b)));
    }
}

pub struct CgStats {
    pub iterations: usize,
    pub residual: f64,
}

/// Jacobi preconditioned conjugate gradients. `x` holds the initial guess on input.
pub fn pcg(
    a: &NodeSparse,
    b: &[f64],
    x: &mut [f64],
    tol: f64,
    max_iter: usize,
    progress: &(dyn Fn(f64) -> Result<()> + Sync),
) -> Result<CgStats> {
    let n = b.len();
    let dinv: Vec<f64> = a.diag().iter().map(|d| if d.abs() > 0.0 { 1.0 / d } else { 1.0 }).collect();
    let mut r = vec![0.0; n];
    a.matvec(x, &mut r);
    zip_apply(&mut r, b, |ri, bi| *ri = bi - *ri);
    // Converge relative to the initial residual: with Dirichlet rows in b (identity rows holding
    // prescribed values) a b-relative test can stop long before the interior is solved.
    let rinit = dotp(&r, &r).sqrt();
    if rinit == 0.0 {
        return Ok(CgStats { iterations: 0, residual: 0.0 });
    }
    let bnorm = rinit;
    let mut z: Vec<f64> = r.iter().zip(&dinv).map(|(r, d)| r * d).collect();
    let mut p = z.clone();
    let mut rz = dotp(&r, &z);
    let mut ap = vec![0.0; n];
    let r0 = dotp(&r, &r).sqrt() / bnorm;
    if r0 < tol {
        return Ok(CgStats { iterations: 0, residual: r0 });
    }
    let log_r0 = r0.ln();
    let log_tol = tol.ln();
    for it in 1..=max_iter {
        a.matvec(&p, &mut ap);
        let pap = dotp(&p, &ap);
        if pap <= 0.0 || !pap.is_finite() {
            bail!("solver broke down (matrix not positive definite): the model is probably under-constrained. Add supports so it cannot move freely.");
        }
        let alpha = rz / pap;
        zip_apply(x, &p, |xi, pi| *xi += alpha * pi);
        zip_apply(&mut r, &ap, |ri, api| *ri -= alpha * api);
        let rn = dotp(&r, &r).sqrt() / bnorm;
        if it % 25 == 0 {
            progress(((log_r0 - rn.max(1e-300).ln()) / (log_r0 - log_tol)).clamp(0.0, 1.0))?;
        }
        if rn < tol {
            return Ok(CgStats { iterations: it, residual: rn });
        }
        z.iter_mut().zip(&r).zip(&dinv).for_each(|((zi, ri), di)| *zi = ri * di);
        let rz_new = dotp(&r, &z);
        let beta = rz_new / rz;
        rz = rz_new;
        zip_apply(&mut p, &z, |pi, zi| *pi = zi + beta * *pi);
    }
    let rn = dotp(&r, &r).sqrt() / bnorm;
    if rn < tol * 1e3 {
        return Ok(CgStats { iterations: max_iter, residual: rn });
    }
    bail!("solver did not converge (residual {rn:.2e}); the model may be under-constrained or ill-conditioned")
}

// ---------- small dense linear algebra ----------

pub fn dense_inverse(a: &[f64], n: usize) -> Vec<f64> {
    let mut m = a.to_vec();
    let mut inv = vec![0.0; n * n];
    for i in 0..n {
        inv[i * n + i] = 1.0;
    }
    for col in 0..n {
        let piv = (col..n).max_by(|&i, &j| m[i * n + col].abs().total_cmp(&m[j * n + col].abs())).unwrap();
        if piv != col {
            for k in 0..n {
                m.swap(col * n + k, piv * n + k);
                inv.swap(col * n + k, piv * n + k);
            }
        }
        let d = m[col * n + col];
        for k in 0..n {
            m[col * n + k] /= d;
            inv[col * n + k] /= d;
        }
        for i in 0..n {
            if i != col {
                let f = m[i * n + col];
                if f != 0.0 {
                    for k in 0..n {
                        m[i * n + k] -= f * m[col * n + k];
                        inv[i * n + k] -= f * inv[col * n + k];
                    }
                }
            }
        }
    }
    inv
}

/// Cyclic Jacobi eigen-decomposition of a symmetric matrix. Returns (eigenvalues, eigenvectors
/// stored column-wise in row-major n*n).
pub fn sym_eigen(a: &[f64], n: usize) -> (Vec<f64>, Vec<f64>) {
    let mut m = a.to_vec();
    let mut v = vec![0.0; n * n];
    for i in 0..n {
        v[i * n + i] = 1.0;
    }
    for _sweep in 0..100 {
        let off: f64 = (0..n).flat_map(|i| (0..n).filter(move |&j| j != i).map(move |j| (i, j))).map(|(i, j)| m[i * n + j].powi(2)).sum();
        let diag: f64 = (0..n).map(|i| m[i * n + i].powi(2)).sum();
        if off <= 1e-24 * diag.max(1e-300) {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                let apq = m[p * n + q];
                if apq.abs() < 1e-300 {
                    continue;
                }
                let theta = (m[q * n + q] - m[p * n + p]) / (2.0 * apq);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..n {
                    let mkp = m[k * n + p];
                    let mkq = m[k * n + q];
                    m[k * n + p] = c * mkp - s * mkq;
                    m[k * n + q] = s * mkp + c * mkq;
                }
                for k in 0..n {
                    let mpk = m[p * n + k];
                    let mqk = m[q * n + k];
                    m[p * n + k] = c * mpk - s * mqk;
                    m[q * n + k] = s * mpk + c * mqk;
                }
                for k in 0..n {
                    let vkp = v[k * n + p];
                    let vkq = v[k * n + q];
                    v[k * n + p] = c * vkp - s * vkq;
                    v[k * n + q] = s * vkp + c * vkq;
                }
            }
        }
    }
    ((0..n).map(|i| m[i * n + i]).collect(), v)
}

/// Cholesky factor (lower) of SPD matrix.
pub fn cholesky(a: &[f64], n: usize) -> Result<Vec<f64>> {
    let mut l = vec![0.0; n * n];
    for i in 0..n {
        for j in 0..=i {
            let mut s = a[i * n + j];
            for k in 0..j {
                s -= l[i * n + k] * l[j * n + k];
            }
            if i == j {
                if s <= 0.0 {
                    bail!("matrix not positive definite");
                }
                l[i * n + i] = s.sqrt();
            } else {
                l[i * n + j] = s / l[j * n + j];
            }
        }
    }
    Ok(l)
}

// ---------- direct solver: RCM-ordered skyline (envelope) Cholesky ----------

/// Reverse Cuthill-McKee ordering of the node graph. Returns perm[new] = old.
fn rcm(ptr: &[usize], adj: &[u32]) -> Vec<usize> {
    let n = ptr.len() - 1;
    let deg = |i: usize| ptr[i + 1] - ptr[i];
    let mut visited = vec![false; n];
    let mut order = Vec::with_capacity(n);
    // visit stamps shared by all searches (no per-search allocation: models can have millions
    // of isolated nodes, e.g. the air of a microwave cavity in a solid-only thermal solve)
    let mut seen = vec![0u32; n];
    let mut stamp = 0u32;
    let mut bfs_last = |start: usize| -> usize {
        stamp += 1;
        let mut q = std::collections::VecDeque::from([start]);
        seen[start] = stamp;
        let mut last = start;
        while let Some(v) = q.pop_front() {
            last = v;
            for &w in &adj[ptr[v]..ptr[v + 1]] {
                if seen[w as usize] != stamp {
                    seen[w as usize] = stamp;
                    q.push_back(w as usize);
                }
            }
        }
        last
    };
    for s0 in 0..n {
        if visited[s0] {
            continue;
        }
        if adj[ptr[s0]..ptr[s0 + 1]].iter().all(|&w| w as usize == s0) {
            visited[s0] = true;
            order.push(s0);
            continue;
        }
        // pseudo-peripheral start node
        let far = bfs_last(s0);
        let start = bfs_last(far);
        let start = if visited[start] { s0 } else { start };
        let mut q = std::collections::VecDeque::from([start]);
        visited[start] = true;
        while let Some(v) = q.pop_front() {
            order.push(v);
            let mut nb: Vec<usize> = adj[ptr[v]..ptr[v + 1]].iter().map(|&w| w as usize).filter(|&w| !visited[w]).collect();
            nb.sort_by_key(|&w| deg(w));
            for w in nb {
                visited[w] = true;
                q.push_back(w);
            }
        }
    }
    order.reverse();
    order
}

pub struct Factor {
    bs: usize,
    /// perm[new dof] = old dof
    perm: Vec<usize>,
    first: Vec<usize>,
    start: Vec<usize>,
    l: Vec<f64>,
}

/// Dot product in eight interleaved sums, which the compiler can vectorise. The AVX path does the same
/// additions in the same order, so the result does not depend on the processor.
#[inline]
fn dot_fast(a: &[f64], b: &[f64]) -> f64 {
    #[cfg(target_arch = "x86_64")]
    if std::arch::is_x86_feature_detected!("avx") {
        // SAFETY: the processor has AVX; the function uses no other requirement
        return unsafe { dot_avx(a, b) };
    }
    dot_plain(a, b)
}
#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx")]
unsafe fn dot_avx(a: &[f64], b: &[f64]) -> f64 {
    dot_plain(a, b)
}
#[inline(always)]
fn dot_plain(a: &[f64], b: &[f64]) -> f64 {
    let mut s = [0.0; 8];
    let ((ca, ta), (cb, tb)) = (a.as_chunks::<8>(), b.as_chunks::<8>());
    let tail: f64 = ta.iter().zip(tb).map(|(a, b)| a * b).sum();
    for (x, y) in ca.iter().zip(cb) {
        for k in 0..8 {
            s[k] += x[k] * y[k];
        }
    }
    s.iter().sum::<f64>() + tail
}

impl Factor {
    /// Number of stored entries the factor would need (None if over budget).
    /// `max_flops`: largest work Σ rowlen² worth doing.
    pub fn new(a: &NodeSparse, max_entries: usize, max_flops: f64) -> Option<Result<Factor>> {
        let bs = a.bs;
        let nn = a.ptr.len() - 1;
        let nperm = rcm(&a.ptr, &a.adj);
        let mut inv = vec![0usize; nn];
        for (new, &old) in nperm.iter().enumerate() {
            inv[old] = new;
        }
        let n = nn * bs;
        // envelope: first column per (new) dof row
        let mut first = vec![0usize; n];
        for newn in 0..nn {
            let old = nperm[newn];
            let minn = a.adj[a.ptr[old]..a.ptr[old + 1]].iter().map(|&m| inv[m as usize]).min().unwrap_or(newn);
            for c in 0..bs {
                first[newn * bs + c] = minn * bs;
            }
        }
        let mut start = vec![0usize; n + 1];
        for i in 0..n {
            start[i + 1] = start[i] + (i - first[i] + 1);
        }
        if start[n] > max_entries {
            return None;
        }
        // estimated factorisation work Σ rowlen²; beyond the budget PCG is faster
        let flops: f64 = (0..n).map(|i| ((i - first[i] + 1) as f64).powi(2)).sum();
        if flops > max_flops {
            return None;
        }
        let mut l = vec![0.0; start[n]];
        // scatter A (lower triangle) into the envelope
        for old in 0..nn {
            let newr = inv[old];
            let deg = a.ptr[old + 1] - a.ptr[old];
            for c in 0..bs {
                let i = newr * bs + c;
                let rs = a.ptr[old] * bs * bs + c * deg * bs;
                for (k, &m) in a.adj[a.ptr[old]..a.ptr[old + 1]].iter().enumerate() {
                    for d in 0..bs {
                        let j = inv[m as usize] * bs + d;
                        if j <= i {
                            l[start[i] + j - first[i]] = a.vals[rs + k * bs + d];
                        }
                    }
                }
            }
        }
        // row-oriented envelope Cholesky, a block of rows at a time: up to the block every row depends
        // on finished rows only, so the rows of a block run in parallel (same result on any number of cores)
        const BLOCK: usize = 64;
        const GROUP: usize = 4;
        let mut b0 = 0;
        while b0 < n {
            let b1 = (b0 + BLOCK).min(n);
            let (done, rest) = l.split_at_mut(start[b0]);
            let mut rows: Vec<&mut [f64]> = Vec::with_capacity(b1 - b0);
            let mut rest = &mut rest[..start[b1] - start[b0]];
            for i in b0..b1 {
                let (row, r) = rest.split_at_mut(start[i + 1] - start[i]);
                rows.push(row);
                rest = r;
            }
            // a few rows at a time share each finished row while it is in the cache
            let before = |(g, group): (usize, &mut [&mut [f64]])| {
                let i0 = b0 + g * GROUP;
                let lo = (0..group.len()).map(|q| first[i0 + q]).min().unwrap_or(b0);
                for j in lo..b0 {
                    let fj = first[j];
                    let rj = &done[start[j]..start[j + 1]];
                    for (q, row) in group.iter_mut().enumerate() {
                        let fi = first[i0 + q];
                        if j < fi {
                            continue;
                        }
                        let k0 = fi.max(fj);
                        let s = dot_fast(&row[k0 - fi..j - fi], &rj[k0 - fj..j - fj]);
                        row[j - fi] = (row[j - fi] - s) / rj[j - fj];
                    }
                }
            };
            if start[b1] - start[b0] > 40 * BLOCK {
                rows.par_chunks_mut(GROUP).enumerate().for_each(before);
            } else {
                rows.chunks_mut(GROUP).enumerate().for_each(before);
            }
            for i in b0..b1 {
                let fi = first[i];
                let (above, row) = rows.split_at_mut(i - b0);
                let row = &mut *row[0];
                for j in fi.max(b0)..i {
                    let fj = first[j];
                    let k0 = fi.max(fj);
                    let rj = &above[j - b0];
                    let s = dot_fast(&row[k0 - fi..j - fi], &rj[k0 - fj..j - fj]);
                    row[j - fi] = (row[j - fi] - s) / rj[j - fj];
                }
                let d = row[i - fi] - dot_fast(&row[..i - fi], &row[..i - fi]);
                if d <= 0.0 || !d.is_finite() {
                    return Some(Err(anyhow::anyhow!(
                        "stiffness matrix is singular: the model is under-constrained (add supports so it cannot move or rotate freely)"
                    )));
                }
                row[i - fi] = d.sqrt();
            }
            b0 = b1;
        }
        let perm: Vec<usize> = (0..n).map(|i| nperm[i / bs] * bs + i % bs).collect();
        Some(Ok(Factor { bs, perm, first, start, l }))
    }

    pub fn solve(&self, b: &[f64]) -> Vec<f64> {
        let _ = self.bs;
        let n = self.perm.len();
        let mut y: Vec<f64> = self.perm.iter().map(|&o| b[o]).collect();
        for i in 0..n {
            let fi = self.first[i];
            let row = &self.l[self.start[i]..self.start[i + 1] - 1];
            let s = dot_fast(row, &y[fi..i]);
            y[i] = (y[i] - s) / self.l[self.start[i + 1] - 1];
        }
        for i in (0..n).rev() {
            y[i] /= self.l[self.start[i + 1] - 1];
            let fi = self.first[i];
            let yi = y[i];
            let row = &self.l[self.start[i]..self.start[i + 1] - 1];
            for (k, v) in row.iter().enumerate() {
                y[fi + k] -= v * yi;
            }
        }
        let mut x = vec![0.0; n];
        for (i, &o) in self.perm.iter().enumerate() {
            x[o] = y[i];
        }
        x
    }
}

/// Max envelope entries for the direct solver (~1.2 GB of f64 at the limit).
pub const DIRECT_MAX: usize = 150_000_000;
/// Max estimated factorisation work for the direct solver.
pub const DIRECT_MAX_FLOPS: f64 = 2.0e10;

/// Accumulated wall time spent inside linear solves (reset per analysis).
pub static SOLVE_NANOS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

pub enum Solver {
    Direct(Factor),
    Iterative,
    Gpu(crate::gpu::GpuSystem),
    /// Octree system with hanging nodes: solves `CᵀAC q = Cᵀb` and returns `x = C q`.
    Condensed(Box<Solver>, Box<NodeSparse>, std::sync::Arc<Hanging>),
}

/// Smallest system (unknowns) sent to the GPU in Auto mode; below this the CPU is faster.
pub const GPU_AUTO_MIN: usize = 50_000;

/// Factorisation work that still pays off when one matrix serves many right-hand sides and has parts
/// of next to no stiffness, on which the iterative solvers converge slowly.
pub const DIRECT_MAX_FLOPS_MANY: f64 = 6.0e11;

impl Solver {
    /// For a matrix with many right-hand sides: factorise if at all reasonable.
    pub fn for_many(a: &NodeSparse) -> Result<Solver> {
        if a.hang.is_none()
            && crate::gpu::mode() != crate::gpu::ComputeMode::Gpu
            && std::env::var("SIMCRAFT_ITERATIVE").is_err()
            && let Some(f) = Factor::new(a, DIRECT_MAX, DIRECT_MAX_FLOPS_MANY)
        {
            return Ok(Solver::Direct(f?));
        }
        Solver::new(a)
    }
    pub fn new(a: &NodeSparse) -> Result<Solver> {
        if let Some(h) = &a.hang {
            let mut ac = if a.condensed { a.clone() } else { h.condense(a) };
            ac.hang = None;
            ac.condensed = false;
            let inner = Solver::new(&ac)?;
            return Ok(Solver::Condensed(Box::new(inner), Box::new(ac), h.clone()));
        }
        use crate::gpu::{ComputeMode, GpuSystem};
        let mode = crate::gpu::mode();
        if std::env::var("SIMCRAFT_ITERATIVE").is_ok() && mode == ComputeMode::Cpu {
            return Ok(Solver::Iterative);
        }
        let try_gpu = |why: &str| -> Option<Solver> {
            match GpuSystem::new(a) {
                Ok(g) => Some(Solver::Gpu(g)),
                Err(e) => {
                    crate::gpu::note_fallback(format!("{why}, but the GPU could not be used ({e:#}); solved on the CPU instead"));
                    None
                }
            }
        };
        if mode == ComputeMode::Gpu
            && let Some(s) = try_gpu("GPU compute was requested") {
                return Ok(s);
            }
        if std::env::var("SIMCRAFT_ITERATIVE").is_ok() {
            return Ok(Solver::Iterative);
        }
        match Factor::new(a, DIRECT_MAX, DIRECT_MAX_FLOPS) {
            Some(f) => Ok(Solver::Direct(f?)),
            None => {
                if mode == ComputeMode::Auto && a.n() >= GPU_AUTO_MIN
                    && let Some(s) = try_gpu("this large model was sent to the GPU") {
                        return Ok(s);
                    }
                Ok(Solver::Iterative)
            }
        }
    }
    pub fn name(&self) -> String {
        match self {
            Solver::Direct(_) => "direct sparse Cholesky (CPU)".into(),
            Solver::Iterative => "Jacobi-PCG iterative (CPU)".into(),
            Solver::Gpu(g) => format!("Jacobi-PCG iterative (GPU: {})", g.device_name),
            Solver::Condensed(s, ..) => s.name(),
        }
    }
    pub fn on_gpu(&self) -> bool {
        match self {
            Solver::Condensed(s, ..) => s.on_gpu(),
            s => matches!(s, Solver::Gpu(_)),
        }
    }
    /// Solve a x = b; `x` holds the initial guess for the iterative path.
    pub fn solve(&self, a: &NodeSparse, b: &[f64], x: &mut [f64], tol: f64, progress: &(dyn Fn(f64) -> Result<()> + Sync)) -> Result<usize> {
        let t = std::time::Instant::now();
        let r = self.solve_inner(a, b, x, tol, progress);
        SOLVE_NANOS.fetch_add(t.elapsed().as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
        r
    }
    fn solve_inner(&self, a: &NodeSparse, b: &[f64], x: &mut [f64], tol: f64, progress: &(dyn Fn(f64) -> Result<()> + Sync)) -> Result<usize> {
        match self {
            Solver::Condensed(inner, ac, h) => {
                let mut bc = b.to_vec();
                h.condense_rhs(&mut bc, ac.bs);
                let n = inner.solve_inner(ac, &bc, x, tol, progress)?;
                h.expand(x, ac.bs);
                Ok(n)
            }
            Solver::Direct(f) => {
                progress(0.0)?;
                let r = f.solve(b);
                x.copy_from_slice(&r);
                Ok(0)
            }
            Solver::Iterative => Ok(pcg(a, b, x, tol, 30_000, progress)?.iterations),
            Solver::Gpu(g) => match g.solve(a, b, x, tol, 30_000, progress) {
                Ok(n) => Ok(n),
                Err(e) if e.is::<crate::fem::Cancelled>() => Err(e),
                Err(e) => {
                    crate::gpu::note_fallback(format!("GPU solve failed ({e:#}); solved on the CPU instead"));
                    Ok(pcg(a, b, x, tol, 30_000, progress)?.iterations)
                }
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A bar of cubes with a stiffness-like matrix (diagonally dominant, 3 unknowns per node).
    fn bar(nx: usize, ny: usize, nz: usize) -> NodeSparse {
        let id = |i: usize, j: usize, k: usize| (i + (nx + 1) * (j + (ny + 1) * k)) as u32;
        let mut elems = vec![];
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    elems.push(crate::mesh::CORNER.map(|c| id(i + c[0], j + c[1], k + c[2])));
                }
            }
        }
        let mut a = NodeSparse::new((nx + 1) * (ny + 1) * (nz + 1), &elems, 3);
        let ke = crate::fem::hex_elastic_unit(0.3).k;
        for (e, en) in elems.iter().enumerate() {
            a.add_element(en, &ke, if e % 3 == 0 { 1e-9 } else { 1.0 });
        }
        for i in 0..a.n() {
            a.add_diag(i, 1e-3);
        }
        a
    }

    #[test]
    fn factorisation_solves_bars_of_any_shape() {
        for (x, y, z) in [(1, 1, 1), (40, 1, 1), (12, 7, 5), (20, 9, 9)] {
            let a = bar(x, y, z);
            let b: Vec<f64> = (0..a.n()).map(|i| ((i * 37) % 11) as f64 - 5.0).collect();
            let u = Factor::new(&a, usize::MAX, f64::INFINITY).unwrap().unwrap().solve(&b);
            let mut r = vec![0.0; a.n()];
            a.matvec(&u, &mut r);
            let e = r.iter().zip(&b).map(|(r, b)| (r - b).abs()).fold(0.0, f64::max);
            assert!(e < 1e-8, "{x}×{y}×{z}: residual {e}");
        }
    }

    #[test]
    #[ignore = "timing only"]
    fn factorisation_speed() {
        for (x, y, z) in [(30, 10, 20), (32, 16, 24)] {
            let a = bar(x, y, z);
            let t = std::time::Instant::now();
            let f = Factor::new(&a, usize::MAX, f64::INFINITY).unwrap().unwrap();
            eprintln!("{} unknowns, {} entries: factor {:?}", a.n(), f.l.len(), t.elapsed());
            let t = std::time::Instant::now();
            f.solve(&vec![1.0; a.n()]);
            eprintln!("  solve {:?}", t.elapsed());
        }
    }
}
