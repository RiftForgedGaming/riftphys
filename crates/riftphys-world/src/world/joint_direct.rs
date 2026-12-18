// SPDX-License-Identifier: Apache-2.0
//! docs/JOINT_DIRECT_SPEC.md: the velocity rows of one tree of joints, solved together. Rows
//! without bounds (locked axes, dampers, armature) are eliminated by a sparse Cholesky factor;
//! bounded rows (motors, limits, friction) are then solved by projected sweeps on the Schur
//! complement. f64, every sum in a fixed order, so the bits are the same on every run.

use super::bounce_lcp::{factor, solve, Csr, Factor, Symbolic};

/// Relative compliance that keeps the factor positive definite. The residual leaves it out, so
/// later passes refine it away.
const CFM: f64 = 1e-11;
const SWEEPS: usize = 100;
/// Sweeps stop once no row's velocity changes by more than this (m/s or rad/s)
const SETTLED: f64 = 1e-9;

/// One row: per dynamic body its id, Jacobian (linear, angular) and M^-1 J^T, with the row's
/// softness and impulse bounds
pub(super) struct Row { pub parts: Vec<(u32, [f64; 6], [f64; 6])>, pub gamma: f64, pub min: f64, pub max: f64 }

pub(super) struct Block {
    /// Global row index per local row: the unbounded rows, then the bounded ones
    pub rows: Vec<usize>,
    /// The dynamic bodies its rows act on
    pub bodies: std::collections::BTreeSet<u32>,
    nu: usize,
    sym: Symbolic,
    f: Factor,
    /// K between bounded (outer) and unbounded rows: (unbounded, value)
    kbu: Vec<Vec<(usize, f64)>>,
    /// Per bounded row b: K_uu^-1 K_ub
    w: Vec<Vec<f64>>,
    /// Schur complement over the bounded rows, dense
    s: Vec<f64>,
    bounds: Vec<(f64, f64)>,
}

fn coupling(a: &Row, b: &Row) -> Option<f64> {
    let mut sum = None;
    for (ba, ja, _) in &a.parts {
        for (bb, _, mb) in &b.parts {
            if ba == bb { *sum.get_or_insert(0.0) += (0..6).map(|k| ja[k] * mb[k]).sum::<f64>(); }
        }
    }
    sum
}

impl Block {
    /// `rows`: (global index, row), in a fixed order
    pub fn new(rows: Vec<(usize, Row)>) -> Block {
        let bodies = rows.iter().flat_map(|(_, r)| r.parts.iter().map(|p| p.0)).collect();
        let bounded = |r: &Row| r.min.is_finite() || r.max.is_finite();
        let (b, u): (Vec<_>, Vec<_>) = rows.into_iter().partition(|(_, r)| bounded(r));
        let nu = u.len();
        // Which unbounded rows touch each body
        let mut at: std::collections::BTreeMap<u32, Vec<usize>> = Default::default();
        for (i, (_, r)) in u.iter().enumerate() { for p in &r.parts { at.entry(p.0).or_default().push(i); } }
        let near = |r: &Row| {
            let mut n: Vec<usize> = r.parts.iter().filter_map(|p| at.get(&p.0)).flatten().copied().collect();
            n.sort_unstable();
            n.dedup();
            n.into_iter().filter_map(|j| coupling(r, &u[j].1).map(|v| (j, v))).collect::<Vec<_>>()
        };
        let k = Csr::from_rows(u.iter().enumerate().map(|(i, (_, r))| {
            let mut row = near(r);
            for e in &mut row { if e.0 == i { e.1 = e.1 * (1.0 + CFM) + r.gamma; } }
            row
        }).collect());
        let sym = Symbolic::min_degree(&k);
        let f = factor(&k, &sym, &vec![0.0; nu], false);
        let kbu: Vec<Vec<(usize, f64)>> = b.iter().map(|(_, r)| near(r)).collect();
        let w: Vec<Vec<f64>> = kbu.iter().map(|row| {
            let mut rhs = vec![0.0; nu];
            for &(j, v) in row { rhs[j] = v; }
            solve(&f, &sym, &rhs)
        }).collect();
        let nb = b.len();
        let mut s = vec![0.0; nb * nb];
        for i in 0..nb {
            for j in 0..nb {
                let mut v = coupling(&b[i].1, &b[j].1).unwrap_or(0.0);
                if i == j { v = v * (1.0 + CFM) + b[i].1.gamma; }
                s[i * nb + j] = v - kbu[i].iter().map(|&(t, x)| x * w[j][t]).sum::<f64>();
            }
        }
        let bounds = b.iter().map(|(_, r)| (r.min, r.max)).collect();
        Block { rows: u.iter().chain(&b).map(|r| r.0).collect(), bodies, nu, sym, f, kbu, w, s, bounds }
    }

    /// The impulse changes that bring the rows' velocity errors `err` (target - v - gamma lam,
    /// local order) to zero, `acc` being the impulses so far
    pub fn solve(&self, err: &[f64], acc: &[f64]) -> Vec<f64> {
        let (nu, nb) = (self.nu, self.bounds.len());
        let mut y = solve(&self.f, &self.sym, &err[..nu]);
        // What is left of each bounded row's error, kept up to date as the impulses change, so rows
        // resting at a bound (most limits) cost next to nothing
        let mut left: Vec<f64> = (0..nb).map(|i| err[nu + i] - self.kbu[i].iter().map(|&(t, x)| x * y[t]).sum::<f64>()).collect();
        let mut x = vec![0.0; nb];
        for _ in 0..SWEEPS {
            let mut moved = 0.0f64;
            for i in 0..nb {
                let d = self.s[i * nb + i];
                if d <= 1e-12 { continue; }
                let (lo, hi) = self.bounds[i];
                let new = (acc[nu + i] + x[i] + left[i] / d).clamp(lo, hi) - acc[nu + i];
                let step = new - x[i];
                if step == 0.0 { continue; }
                moved = moved.max(step.abs() * d);
                x[i] = new;
                for (l, s) in left.iter_mut().zip(&self.s[i * nb..(i + 1) * nb]) { *l -= s * step; }
            }
            if moved < SETTLED { break; }
        }
        for (i, &xi) in x.iter().enumerate() {
            if xi != 0.0 { for (t, v) in y.iter_mut().enumerate() { *v -= self.w[i][t] * xi; } }
        }
        y.extend(x);
        y
    }
}
