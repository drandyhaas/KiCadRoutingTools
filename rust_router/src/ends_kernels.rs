//! The innermost loop of the bus step's search for the ends (awx/one_search.py's `Side._relax`): the prices of a lattice
//! settled along its straight runs. A run's price from a point is the difference of two running sums: one pass over a run
//! settles the whole of it. Every sum is made in one order and without a fused multiply-add: of two ways as dear the
//! search takes the first, so a last digit decides which.

use numpy::{PyReadonlyArray3, PyReadwriteArray2, PyReadwriteArray3};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use std::cell::RefCell;

thread_local! {
    /// what a call works in, kept from one to the next: a fresh 3 MB each time costs as much as a sweep over it
    static ROOM: RefCell<Vec<f64>> = const { RefCell::new(Vec::new()) };
}

#[inline(always)]
fn least(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// one line further of the runs that go from line to line, all of them side by side: every price of the line `x` the least of itself and of what was come by
/// so far, `low` the least of price less running sum on each run (infinite before the first line)
#[inline(always)]
fn next_line(x: &mut [f64], s: &[f64], low: &mut [f64]) {
    for ((x, s), m) in x.iter_mut().zip(s).zip(low) {
        *m = least(*m, *x - s);
        *x = least(*x, *m + s);
    }
}

/// the same for the runs that lie along the memory, one a line of `nj`, the lines of `x` `apart` from one another; forwards, or from each line's end back
fn along_lines(x: &mut [f64], apart: usize, s: &[f64], nj: usize, back: bool) {
    for (x, s) in x.chunks_mut(apart).zip(s.chunks_exact(nj)) {
        let mut m = f64::INFINITY;
        let mut point = |(x, s): (&mut f64, &f64)| {
            m = least(m, *x - s);
            *x = least(*x, m + s);
        };
        let line = x[..nj].iter_mut().zip(s);
        if back {
            line.rev().for_each(&mut point);
        } else {
            line.for_each(&mut point);
        }
    }
}

/// the running sums down the columns, line by line from the first (`back`: up them, from the last): the step from the line before, what standing on the point costs, and
/// `e` beside it; the first line 0
fn sums_down(sum: &mut [f64], go: &[f64], t: &[f64], e: Option<&[f64]>, ni: usize, nj: usize, back: bool) {
    let line = |i: usize| i * nj..(i + 1) * nj;
    let nth = |n: usize| if back { ni - 1 - n } else { n };
    sum[line(nth(0))].fill(0.0);
    let mut cost = vec![0.0f64; nj];
    for n in 1..ni {
        let (i, b) = (nth(n), nth(n - 1));
        match e {
            Some(e) => {
                for (((c, g), t), e) in cost.iter_mut().zip(&go[line(b)]).zip(&t[line(i)]).zip(&e[line(i)]) {
                    *c = g + (t + e);
                }
            }
            None => {
                for ((c, g), t) in cost.iter_mut().zip(&go[line(b)]).zip(&t[line(i)]) {
                    *c = g + t;
                }
            }
        }
        if n == 1 {
            sum[line(i)].copy_from_slice(&cost);
        } else {
            let (lo, hi) = sum.split_at_mut(i.max(b) * nj);
            let (to, from) = if back { (&mut lo[line(i)], &hi[..nj]) } else { (&mut hi[..nj], &lo[line(b)]) };
            for ((s, f), c) in to.iter_mut().zip(from).zip(&cost) {
                *s = f + c;
            }
        }
    }
}

/// the same along each line
fn sums_across(sum: &mut [f64], go: &[f64], t: &[f64], e: Option<&[f64]>, nj: usize, back: bool) {
    let lines = sum.chunks_exact_mut(nj).zip(go.chunks_exact(nj)).zip(t.chunks_exact(nj));
    for (i, ((s, g), t)) in lines.enumerate() {
        let e = e.map(|e| &e[i * nj..(i + 1) * nj]);
        let mut so_far = 0.0;
        for n in 0..nj {
            let j = if back { nj - 1 - n } else { n };
            if n > 0 {
                let b = if back { j + 1 } else { j - 1 };
                let c = g[b] + e.map_or(t[j], |e| t[j] + e[j]);
                so_far = if n == 1 { c } else { so_far + c };
            }
            s[j] = so_far;
        }
    }
}

fn whole<'a, T>(a: Option<&'a [T]>, what: &str) -> PyResult<&'a [T]> {
    a.ok_or_else(|| PyValueError::new_err(format!("{what}: not one piece of memory")))
}

/// one_search.Side._relax: every straight run of the rows `at` of a lattice settled along both axes in turn, until no price falls by more than 1e-6.
/// `d` [len(at), ni, nj] the prices, settled in place; `t` [rows, ni, nj] what standing on a point costs; `go` for each of the four ways (one_search.WAYS:
/// down, up, right, left) [rows, ni, nj] what a step from it costs; `e` for each of them what a step to it costs more. Each may hold more rows than are asked
#[pyfunction]
#[pyo3(signature = (d, t, go, at, e=None))]
pub fn settle_rows(
    mut d: PyReadwriteArray3<f64>,
    t: PyReadonlyArray3<f64>,
    go: Vec<PyReadonlyArray3<f64>>,
    at: Vec<usize>,
    e: Option<Vec<PyReadonlyArray3<f64>>>,
) -> PyResult<()> {
    let sh = d.as_array().raw_dim();
    let (ni, nj) = (sh[1], sh[2]);
    let m = ni * nj;
    let most = at.iter().max().map_or(0, |r| r + 1);
    let fits = |a: &PyReadonlyArray3<f64>| {
        let s = a.as_array().raw_dim();
        s[0] >= most && s[1] == ni && s[2] == nj
    };
    let four = |a: &Vec<PyReadonlyArray3<f64>>| a.len() == 4 && a.iter().all(fits);
    if sh[0] != at.len() || !fits(&t) || !four(&go) || e.as_ref().is_some_and(|e| !four(e)) {
        return Err(PyValueError::new_err("settle_rows: the arrays do not fit"));
    }
    if m == 0 || at.is_empty() {
        return Ok(());
    }
    let ta = t.as_array();
    let t = whole(ta.to_slice(), "settle_rows: t")?;
    let ga: Vec<_> = go.iter().map(|g| g.as_array()).collect();
    let go = ga.iter().map(|g| whole(g.to_slice(), "settle_rows: go")).collect::<PyResult<Vec<_>>>()?;
    let ea: Option<Vec<_>> = e.as_ref().map(|e| e.iter().map(|e| e.as_array()).collect());
    let e = match &ea {
        Some(e) => Some(e.iter().map(|e| whole(e.to_slice(), "settle_rows: e")).collect::<PyResult<Vec<_>>>()?),
        None => None,
    };
    let mut da = d.as_array_mut();
    let d = da
        .as_slice_mut()
        .ok_or_else(|| PyValueError::new_err("settle_rows: d: not one piece of memory"))?;
    ROOM.with(|room| {
        let mut room = room.borrow_mut();
        if room.len() < 5 * m + nj {
            room.resize(5 * m + nj, 0.0);
        }
        let (up, rest) = room.split_at_mut(m);
        let (dn, rest) = rest.split_at_mut(m);
        let (rt, rest) = rest.split_at_mut(m);
        let (lf, rest) = rest.split_at_mut(m);
        let (was, rest) = rest.split_at_mut(m);
        let low = &mut rest[..nj];
        for (k, &r) in at.iter().enumerate() {
            let row = r * m..(r + 1) * m;
            let t = &t[row.clone()];
            let g = |w: usize| &go[w][row.clone()];
            let more = |w: usize| e.as_ref().map(|e| &e[w][row.clone()]);
            // the running sums, as np.cumsum makes them: from the second point of a run on
            sums_down(up, g(0), t, more(0), ni, nj, false);
            sums_down(dn, g(1), t, more(1), ni, nj, true);
            sums_across(rt, g(2), t, more(2), nj, false);
            sums_across(lf, g(3), t, more(3), nj, true);
            passes(&mut d[k * m..(k + 1) * m], [up, dn, rt, lf], was, low);
        }
    });
    Ok(())
}

/// a row of prices settled along both axes in turn by the running sums of its four ways, until no price falls by more than 1e-6
fn passes(x: &mut [f64], sums: [&[f64]; 4], was: &mut [f64], low: &mut [f64]) {
    let ([up, dn, rt, lf], nj) = (sums, low.len());
    loop {
        was.copy_from_slice(x);
        low.fill(f64::INFINITY);
        for (x, s) in x.chunks_exact_mut(nj).zip(up.chunks_exact(nj)) {
            next_line(x, s, low);
        }
        low.fill(f64::INFINITY);
        for (x, s) in x.chunks_exact_mut(nj).zip(dn.chunks_exact(nj)).rev() {
            next_line(x, s, low);
        }
        along_lines(x, nj, rt, nj, false);
        along_lines(x, nj, lf, nj, true);
        let mut fell = false;
        for (o, x) in was.iter().zip(x.iter()) {
            fell |= (o - x) > 1e-6;
        }
        if !fell {
            return;
        }
    }
}

/// A ROW WITH NOBODY ON IT (one_search.Side.bare): the running sums of its steps alone, made once
#[pyclass]
pub struct BareRow {
    sums: Vec<f64>,
    ni: usize,
    nj: usize,
}

#[pymethods]
impl BareRow {
    /// `go` [way, i, j] what a step from each point costs
    #[new]
    fn new(go: PyReadonlyArray3<f64>) -> PyResult<Self> {
        let sh = go.as_array().raw_dim();
        let (ni, nj) = (sh[1], sh[2]);
        let (m, go) = (ni * nj, go.as_slice()?);
        if sh[0] != 4 || m == 0 {
            return Err(PyValueError::new_err("BareRow: what a step costs by each of four ways"));
        }
        let (none, mut sums) = (vec![0.0; m], vec![0.0; 4 * m]);
        for (k, s) in sums.chunks_exact_mut(m).enumerate() {
            let (g, back) = (&go[k * m..(k + 1) * m], k % 2 == 1);
            if k < 2 {
                sums_down(s, g, &none, None, ni, nj, back);
            } else {
                sums_across(s, g, &none, None, nj, back);
            }
        }
        Ok(BareRow { sums, ni, nj })
    }

    /// the prices `d` [i, j] settled in place
    fn settle(&self, mut d: PyReadwriteArray2<f64>) -> PyResult<()> {
        let (m, nj) = (self.ni * self.nj, self.nj);
        let d = d.as_slice_mut()?;
        if d.len() != m {
            return Err(PyValueError::new_err("BareRow: as many prices as points"));
        }
        ROOM.with(|room| {
            let mut room = room.borrow_mut();
            if room.len() < m + nj {
                room.resize(m + nj, 0.0);
            }
            let (was, low) = room.split_at_mut(m);
            passes(d, [0, 1, 2, 3].map(|k| &self.sums[k * m..(k + 1) * m]), was, &mut low[..nj]);
        });
        Ok(())
    }
}
