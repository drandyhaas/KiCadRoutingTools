//! The two kernels of the bus step's search for the ends (awx/one_search.py's `Side._relax`, awx/one_pairs.py's
//! `Walk.walked`): the prices of a lattice settled along its straight runs, for one lane and for two legs side by side.
//!
//! Each takes the same sums and minima as the numpy it replaces, value by value in the same order (no fused
//! multiply-add), so its answers are the same to the last bit; the Python keeps what is asked and why. A run's price from
//! a point is the difference of two running sums: one pass over a run settles the whole of it.

use numpy::{PyReadonlyArray3, PyReadwriteArray3};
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
            let x = &mut d[k * m..(k + 1) * m];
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
                    break;
                }
            }
        }
    });
    Ok(())
}

/// one straight way of two legs side by side (one_pairs.Walk.walked): along which axis (1 or 2), forwards or not, and what a step to each point costs
type Way<'py> = (usize, bool, PyReadonlyArray3<'py, f64>);
/// one way round a turn: from one offset to another, where the first leg stood before it (from where it stands after), and what it costs
type Turn<'py> = (usize, usize, (isize, isize), PyReadonlyArray3<'py, f64>);

/// one_pairs.Walk.walked: the least that two legs side by side cost at every point, from what stands in `d` on, along their straight `side`s and round their
/// `turns`. `d`: the prices of each of the four offsets one leg stands at from the other, [rows, ni + 2 p, nj + 2 p], `shut` all round, settled in place; `ok`
/// which of the four there are. The offsets something new has come to are walked on from, the one with the least of it first
#[pyfunction]
pub fn walk_pairs(
    d: Vec<PyReadwriteArray3<f64>>,
    p: usize,
    ok: Vec<bool>,
    side: Vec<Vec<Way>>,
    turns: Vec<Turn>,
    shut: f64,
) -> PyResult<()> {
    let bad = || PyValueError::new_err("walk_pairs: the arrays do not fit");
    if d.len() != 4 || ok.len() != 4 || side.len() != 4 {
        return Err(bad());
    }
    let sh = d[0].as_array().raw_dim();
    let (nl, high, wide) = (sh[0], sh[1], sh[2]);
    if high <= 2 * p || wide <= 2 * p || nl == 0 || d.iter().any(|a| a.as_array().raw_dim() != sh) {
        return Err(bad());
    }
    let (ni, nj) = (high - 2 * p, wide - 2 * p);
    let m = ni * nj;
    let fits = |a: &PyReadonlyArray3<f64>| a.as_array().shape() == [nl, ni, nj];
    if side.iter().flatten().any(|w| !(w.0 == 1 || w.0 == 2) || !fits(&w.2))
        || turns.iter().any(|t| {
            t.0 > 3 || t.1 > 3 || t.0 == t.1 || !fits(&t.3) || t.2 .0.unsigned_abs() > p || t.2 .1.unsigned_abs() > p
        })
    {
        return Err(bad());
    }
    let mut d = d;
    let mut views: Vec<_> = d.iter_mut().map(|a| a.as_array_mut()).collect();
    let mut d: Vec<&mut [f64]> = Vec::with_capacity(4);
    for a in views.iter_mut() {
        d.push(a.as_slice_mut().ok_or_else(|| PyValueError::new_err("walk_pairs: d: not one piece of memory"))?);
    }
    let at = |r: usize, i: usize| (r * high + i + p) * wide + p;       // (where row r's line i begins)
    // the running sums of every straight way, each laid as its array lies, the way's own first point 0
    let mut ways: [Vec<(usize, bool, usize)>; 4] = Default::default();
    let mut costs = Vec::new();
    for (q, w) in side.iter().enumerate() {
        for (ax, fwd, c) in w {
            ways[q].push((*ax, *fwd, costs.len()));
            costs.push((*ax, *fwd, c.as_array()));
        }
    }
    let mut room = ROOM.with(|room| std::mem::take(&mut *room.borrow_mut()));
    if room.len() < costs.len() * nl * m + nj {
        room.resize(costs.len() * nl * m + nj, 0.0);
    }
    let (sums, low) = room.split_at_mut(costs.len() * nl * m);
    let low = &mut low[..nj];
    for ((ax, fwd, c), s) in costs.iter().zip(sums.chunks_exact_mut(nl * m)) {
        let c = whole(c.to_slice(), "walk_pairs: side")?;
        for (c, s) in c.chunks_exact(m).zip(s.chunks_exact_mut(m)) {
            if *ax == 1 {
                let nth = |n: usize| if *fwd { n } else { ni - 1 - n };
                s[nth(0) * nj..(nth(0) + 1) * nj].fill(0.0);
                for n in 1..ni {
                    let (i, b) = (nth(n), nth(n - 1));
                    let (lo, hi) = s.split_at_mut(i.max(b) * nj);
                    let (to, from) =
                        if *fwd { (&mut hi[..nj], &lo[b * nj..(b + 1) * nj]) } else { (&mut lo[i * nj..(i + 1) * nj], &hi[..nj]) };
                    for ((s, f), c) in to.iter_mut().zip(from).zip(&c[i * nj..(i + 1) * nj]) {
                        *s = f + c;
                    }
                }
            } else {
                for (c, s) in c.chunks_exact(nj).zip(s.chunks_exact_mut(nj)) {
                    let mut so_far = 0.0;
                    for n in 0..nj {
                        let j = if *fwd { n } else { nj - 1 - n };
                        if n > 0 {
                            so_far += c[j];
                        }
                        s[j] = so_far;
                    }
                }
            }
        }
    }
    // {offset: (the rows something new is on, the least of it)} in the order they came, as a Python dict keeps them
    let mut todo: Vec<(usize, Vec<bool>, f64)> = Vec::with_capacity(4);
    for q in 0..4 {
        if ok[q] {
            let mut low = f64::INFINITY;
            for r in 0..nl {
                for i in 0..ni {
                    low = d[q][at(r, i)..at(r, i) + nj].iter().fold(low, |a, b| least(a, *b));
                }
            }
            todo.push((q, vec![true; nl], low));
        }
    }
    for _ in 0..400 {
        let mut b = 0;
        for k in 1..todo.len() {
            if todo[k].2 < todo[b].2 {
                b = k;
            }
        }
        if todo.is_empty() {
            break;
        }
        let (q, on, _) = todo.remove(b);
        for (ax, fwd, w) in &ways[q] {
            for r in (0..nl).filter(|&r| on[r]) {
                let s = &sums[(w * nl + r) * m..(w * nl + r + 1) * m];
                if *ax == 1 {
                    low.fill(f64::INFINITY);
                    for n in 0..ni {
                        let i = if *fwd { n } else { ni - 1 - n };
                        next_line(&mut d[q][at(r, i)..at(r, i) + nj], &s[i * nj..(i + 1) * nj], low);
                    }
                } else {
                    along_lines(&mut d[q][at(r, 0)..at(r, ni - 1) + nj], wide, s, nj, !*fwd);
                }
            }
        }
        for (_, q2, (di, dj), c) in turns.iter().filter(|t| t.0 == q) {
            let c = c.as_array();
            let c = whole(c.to_slice(), "walk_pairs: turns")?;
            let (from, to) = if q < *q2 {
                let (a, b) = d.split_at_mut(*q2);
                (&*a[q], &mut *b[0])
            } else {
                let (a, b) = d.split_at_mut(q);
                (&*b[0], &mut *a[*q2])
            };
            let (mut new, mut lowest, mut got) = (false, f64::INFINITY, vec![false; nl]);
            for r in (0..nl).filter(|&r| on[r]) {
                for i in 0..ni {
                    let a = at(r, i);
                    let b = (a as isize + di * wide as isize + dj) as usize;
                    let (x, w, c) = (&mut to[a..a + nj], &from[b..b + nj], &c[(r * ni + i) * nj..(r * ni + i + 1) * nj]);
                    for ((x, w), c) in x.iter_mut().zip(w).zip(c) {
                        let v = least(*x, w + c);
                        if *x - v >= 1e-6 {
                            lowest = least(lowest, v);
                            got[r] = true;
                        }
                        *x = v;
                    }
                }
                new |= got[r];
            }
            if new {
                let k = match todo.iter().position(|t| t.0 == *q2) {
                    Some(k) => k,
                    None => {
                        todo.push((*q2, vec![false; nl], shut));
                        todo.len() - 1
                    }
                };
                for r in 0..nl {
                    todo[k].1[r] |= got[r];
                }
                todo[k].2 = least(todo[k].2, lowest);
            }
        }
    }
    ROOM.with(|r| *r.borrow_mut() = room);
    Ok(())
}
