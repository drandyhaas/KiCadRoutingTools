//! Two legs of a pair side by side on a part's lattice (awx/one_pairs.py's `Walk`): what it costs them at the least to come to
//! every point together, and how they came there.
//!
//! N stands one of four offsets from P. From where the two first stand so, each come there by itself, they go on along their
//! way a step at a time, or round a turn, the one past the other. One table of prices an offset; the sums of the steps along a
//! way are run up once, so that one pass settles a whole straight, and a turn is asked again only of the lines that have
//! changed since it was asked last. The sums are those the tables of them in numpy were, value by value in the same order (no
//! fused multiply-add), so that the prices and the ways are the same to the last bit.

use numpy::ndarray::Array3;
use numpy::{IntoPyArray, PyArray2, PyArray3, PyArrayMethods, PyReadonlyArray1, PyReadonlyArray2, PyReadonlyArray3};
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use std::cell::RefCell;

/// (the ways a step goes: one_search.WAYS)
const WAYS: [(isize, isize); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];
/// (columns gone down side by side, told apart where nothing has changed)
const BLOCK: usize = 16;

thread_local! {
    /// what a question works in, kept from one to the next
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

/// a turn of the two: from one offset to another, where P stood before it (from where it stands after), the legs' steps [(way, how many)]
struct Turn {
    from: usize,
    to: usize,
    at: (isize, isize),
    /// whose steps (0 P's, 1 N's): the last of them come by `first` from `here`, those before by `then` from `there`
    leg: usize,
    first: usize,
    here: (isize, isize),
    then: usize,
    there: (isize, isize),
    more: f64,
    steps: [(usize, usize); 2],
}

/// how a pair came to each point, as it is kept: [offset, i, j] a byte (1: they first stand beside one another here; 2: along their way; from 8 on by which turn), the way along by
/// offset, and [(the offset before, where P stood, P's steps, N's)] of the turns
type Told<'py> = (Bound<'py, PyArray3<u8>>, Vec<Vec<usize>>, Vec<(usize, (isize, isize), Vec<(usize, usize)>, Vec<(usize, usize)>)>);

#[pyclass]
pub struct PairWalk {
    ni: usize,
    nj: usize,
    off: [(isize, isize); 4],
    ok: [bool; 4],
    /// where P may not stand so, None: nowhere
    unfit: [Option<Vec<bool>>; 4],
    by: [f64; 4],
    turned: i32,
    /// [way][row, i, j] what a step costs by the point it comes to
    into: Vec<Py<PyArray3<f64>>>,
    edge: Vec<usize>,
    shut: f64,
}

/// one leg's question: what stands on a point of the row, what a step to it costs beside that by each way, what it costs the leg to come there by itself
type Leg<'py> = (PyReadonlyArray1<'py, f64>, Option<Vec<PyReadonlyArray1<'py, f64>>>, PyReadonlyArray1<'py, f64>);

struct Tables<'a> {
    w: &'a PairWalk,
    /// [leg][way] what a step to each point costs it, and what its last steps did, as many as the offset along that way
    step: [[&'a [f64]; 4]; 2],
    last: [[&'a [f64]; 4]; 2],
}

impl PairWalk {
    /// the lines and the stretch of each on which (i + di, j + dj) is a point
    fn within(&self, d: (isize, isize)) -> (std::ops::Range<usize>, std::ops::Range<usize>) {
        let one = |n: usize, d: isize| (-d).max(0) as usize..(n as isize - d.max(0)).max(0) as usize;
        (one(self.ni, d.0), one(self.nj, d.1))
    }

    fn across(&self, k: usize, q: usize) -> isize {
        WAYS[k].0 * self.off[q].1 - WAYS[k].1 * self.off[q].0
    }

    /// (how many steps an offset along way k is)
    fn size(&self, k: usize) -> usize {
        let (u, v) = self.off[if k < 2 { 0 } else { 2 }];
        (u.abs() + v.abs()) as usize
    }

    /// the way the two go along at offset q, N on the side `hand` of it
    fn along(&self, q: usize, hand: isize) -> usize {
        let ks = if self.off[q].1 == 0 { [2, 3] } else { [0, 1] };
        if self.across(ks[0], q) * hand > 0 {
            ks[0]
        } else {
            ks[1]
        }
    }

    /// the turns of the two with N on the side `hand` of their way, in their order
    fn turns(&self, hand: isize) -> Vec<Turn> {
        let mut out = Vec::new();
        for q in (0..4).filter(|&q| self.ok[q]) {
            let (u, v) = self.off[q];
            let n = (u.abs() + v.abs()) as usize;
            let w = WAYS.iter().position(|w| *w == (u.signum(), v.signum())).unwrap_or(0);
            let (k, back) = (self.along(q, hand), w ^ 1);
            let ((a, b), m) = (WAYS[k], self.size(k));
            let (x, y) = (m as isize * a, m as isize * b);
            let at = |o: (isize, isize)| self.off.iter().position(|p| *p == o);
            // (toward N: N stands, P goes past it and round behind)
            if let Some(q2) = at((-x, -y)).filter(|&q| self.ok[q]) {
                let more = (m + n) as f64 * self.by[q].max(self.by[q2]);
                out.push(Turn { from: q, to: q2, at: (-u - x, -v - y), leg: 0, first: w, here: (0, 0), then: k, there: (-u, -v), more, steps: [(k, m), (w, n)] });
            }
            // (away from it: P stands, N goes round)
            if let Some(q2) = at((x, y)).filter(|&q| self.ok[q]) {
                let more = (m + n) as f64 * self.by[q].max(self.by[q2]);
                out.push(Turn { from: q, to: q2, at: (0, 0), leg: 1, first: back, here: (x, y), then: k, there: (u + x, v + y), more, steps: [(k, m), (back, n)] });
            }
        }
        out
    }

    /// z = x + y as it stands `off` from there, `shut` where that is no point
    fn summed(&self, x: &[f64], y: &[f64], off: (isize, isize), z: &mut [f64]) {
        let (is, js) = self.within(off);
        let nj = self.nj;
        for i in 0..self.ni {
            let z = &mut z[i * nj..(i + 1) * nj];
            if !is.contains(&i) || js.is_empty() {
                z.fill(self.shut);
                continue;
            }
            z[..js.start].fill(self.shut);
            z[js.end..].fill(self.shut);
            let b = ((i as isize + off.0) as usize * nj) as isize + off.1;
            let (x, y) = (&x[i * nj + js.start..i * nj + js.end], &y[(b + js.start as isize) as usize..(b + js.end as isize) as usize]);
            for ((z, x), y) in z[js.clone()].iter_mut().zip(x).zip(y) {
                *z = x + y;
            }
        }
    }
}

impl Tables<'_> {
    /// what turn t costs to the points of line i on the stretch js, where the whole of it lies within the lattice (turn_within): elsewhere it is no less than `shut`
    #[inline(always)]
    fn turn_cost(&self, t: &Turn, i: usize, js: &std::ops::Range<usize>, out: &mut [f64]) {
        let (w, nj) = (self.w, self.w.nj);
        let of = |o: (isize, isize)| {
            let a = (i as isize + o.0) * nj as isize + o.1;
            (a + js.start as isize) as usize..(a + js.end as isize) as usize
        };
        let (x, y) = (&self.last[t.leg][t.first][of(t.here)], &self.last[t.leg][t.then][of(t.there)]);
        for ((c, x), y) in out.iter_mut().zip(x).zip(y) {
            *c = x + y + t.more;
        }
        if let Some(no) = &w.unfit[t.to] {
            for (c, no) in out.iter_mut().zip(&no[i * nj + js.start..i * nj + js.end]) {
                if *no {
                    *c = w.shut;
                }
            }
        }
    }

    /// where the whole of turn t lies within the lattice
    fn turn_within(&self, t: &Turn) -> (std::ops::Range<usize>, std::ops::Range<usize>) {
        let w = self.w;
        let meet = |a: (std::ops::Range<usize>, std::ops::Range<usize>), b: (std::ops::Range<usize>, std::ops::Range<usize>)| {
            (a.0.start.max(b.0.start)..a.0.end.min(b.0.end), a.1.start.max(b.1.start)..a.1.end.min(b.1.end))
        };
        meet(meet(w.within(t.at), w.within(t.here)), w.within(t.there))
    }
}

#[pymethods]
impl PairWalk {
    #[new]
    #[allow(clippy::too_many_arguments)]
    fn new(
        ni: usize,
        nj: usize,
        off: [(isize, isize); 4],
        ok: [bool; 4],
        every: [bool; 4],
        unfit: Vec<PyReadonlyArray2<bool>>,
        by: [f64; 4],
        turned: i32,
        into: Vec<Py<PyArray3<f64>>>,
        edge: Vec<usize>,
        shut: f64,
    ) -> PyResult<Self> {
        if into.len() != 4 || unfit.len() != 4 || unfit.iter().any(|u| u.as_array().shape() != [ni, nj]) || edge.iter().any(|c| *c >= ni * nj) {
            return Err(PyValueError::new_err("PairWalk: the tables do not fit"));
        }
        let mut no = [None, None, None, None];
        for (q, u) in unfit.iter().enumerate() {
            if ok[q] && !every[q] {
                no[q] = Some(u.as_array().iter().copied().collect());
            }
        }
        Ok(PairWalk { ni, nj, off, ok, unfit: no, by, turned, into, edge, shut })
    }

    /// WHAT THE TWO COST AT THE LEAST ON ROW r, P there and N its offset from it, by each of `hands` (1, -1: on which side of the way out N is): ([offset, edge point] that, how they came:
    /// where `told` asks for it). `one`, `two`: the legs' questions
    fn settle<'py>(
        &self,
        py: Python<'py>,
        r: usize,
        hands: Vec<i32>,
        one: Leg,
        two: Leg,
        told: bool,
    ) -> PyResult<Vec<(Bound<'py, PyArray2<f64>>, Option<Told<'py>>)>> {
        let bad = || PyValueError::new_err("PairWalk.settle: the tables do not fit");
        let (ni, nj) = (self.ni, self.nj);
        let n = ni * nj;
        let into: Vec<PyReadonlyArray3<f64>> = self.into.iter().map(|a| a.bind(py).readonly()).collect();
        let mut go = Vec::with_capacity(4);
        for a in &into {
            let sh = a.as_array().raw_dim();
            if sh[1] != ni || sh[2] != nj || r >= sh[0] {
                return Err(bad());
            }
            go.push(&a.as_slice()?[r * n..(r + 1) * n]);
        }
        let mut room = ROOM.with(|room| std::mem::take(&mut *room.borrow_mut()));
        let need = 16 * n + 13 * n + nj.max(ni);
        if room.len() < need {
            room.resize(need, 0.0);
        }
        // ---- what a step to each point costs either leg, by each way; and the last steps of an offset's length
        let (legs, rest) = room.split_at_mut(16 * n);
        {
            let (step, last) = legs.split_at_mut(8 * n);
            for (l, leg) in [&one, &two].iter().enumerate() {
                let t = leg.0.as_slice()?;
                if t.len() != n || leg.2.as_slice()?.len() != n || leg.1.as_ref().is_some_and(|e| e.len() != 4) {
                    return Err(bad());
                }
                for k in 0..4 {
                    let a = &mut step[(l * 4 + k) * n..(l * 4 + k + 1) * n];
                    for ((a, g), t) in a.iter_mut().zip(go[k]).zip(t) {
                        *a = g + t;
                    }
                    if let Some(e) = &leg.1 {
                        let e = e[k].as_slice()?;
                        if e.len() != n {
                            return Err(bad());
                        }
                        for (a, e) in a.iter_mut().zip(e) {
                            *a += e;
                        }
                    }
                    let x = &step[(l * 4 + k) * n..(l * 4 + k + 1) * n];
                    let z = &mut last[(l * 4 + k) * n..(l * 4 + k + 1) * n];
                    // (the sum from the last step back, a step more at a time)
                    z.copy_from_slice(x);
                    let (a, b) = WAYS[k];
                    for s in 1..self.size(k) as isize {
                        let (is, js) = self.within((-s * a, -s * b));
                        for i in 0..ni {
                            let z = &mut z[i * nj..(i + 1) * nj];
                            if !is.contains(&i) || js.is_empty() {
                                z.fill(self.shut);
                                continue;
                            }
                            z[..js.start].fill(self.shut);
                            z[js.end..].fill(self.shut);
                            let f = ((i as isize - s * a) as usize * nj) as isize - s * b;
                            for (z, x) in z[js.clone()].iter_mut().zip(&x[(f + js.start as isize) as usize..(f + js.end as isize) as usize]) {
                                *z += x;
                            }
                        }
                    }
                }
            }
        }
        let legs = &*legs;
        let tab = |from: usize, l: usize, k: usize| &legs[(from + l * 4 + k) * n..(from + l * 4 + k + 1) * n];
        let t = Tables {
            w: self,
            step: [0, 1].map(|l| [0, 1, 2, 3].map(|k| tab(0, l, k))),
            last: [0, 1].map(|l| [0, 1, 2, 3].map(|k| tab(8, l, k))),
        };
        // ---- where the two first stand beside one another, each come there by itself
        let (init, rest) = rest.split_at_mut(4 * n);
        let (dp, dn) = (one.2.as_slice()?, two.2.as_slice()?);
        for q in 0..4 {
            let z = &mut init[q * n..(q + 1) * n];
            if !self.ok[q] {
                z.fill(self.shut);
                continue;
            }
            self.summed(dp, dn, self.off[q], z);
            for z in z.iter_mut() {
                *z = least(*z, self.shut);
            }
            if let Some(no) = &self.unfit[q] {
                for (z, no) in z.iter_mut().zip(no) {
                    if *no {
                        *z = self.shut;
                    }
                }
            }
        }
        let init = &*init;
        let mut out = Vec::with_capacity(hands.len());
        for g in hands {
            let hand = (g * self.turned) as isize;
            let (d, rest) = rest.split_at_mut(4 * n);
            let (along, rest) = rest.split_at_mut(4 * n);
            let (low, line) = rest.split_at_mut(nj.max(ni));
            d.copy_from_slice(init);
            let ways = [0, 1, 2, 3].map(|q| self.along(q, hand));
            let turns = self.turns(hand);
            for q in (0..4).filter(|&q| self.ok[q]) {
                self.run_up(&t, q, ways[q], &mut along[q * n..(q + 1) * n]);
            }
            self.walked(&t, d, along, &ways, &turns, low, line);
            let d = &*d;
            let rim = numpy::ndarray::Array2::from_shape_fn((4, self.edge.len()), |(q, e)| d[q * n + self.edge[e]]).into_pyarray(py);
            let how = if told { Some(self.told(py, &t, d, init, &ways, &turns, line)?) } else { None };
            out.push((rim, how));
        }
        ROOM.with(|r| *r.borrow_mut() = room);
        Ok(out)
    }

    /// (P's points, N's) of the stretch they walk together to P at c, offset q, from the place they first stand beside one another on, and what of its price is for walking it too far apart
    /// (`far`: what that is at its end); `told` settle's
    fn back<'py>(
        &self,
        py: Python<'py>,
        marks: PyReadonlyArray3<u8>,
        along: Vec<Vec<usize>>,
        turns: Vec<(usize, (isize, isize), Vec<(usize, usize)>, Vec<(usize, usize)>)>,
        q: usize,
        c: usize,
        far: f64,
    ) -> PyResult<(Vec<usize>, Vec<usize>, f64)> {
        let _ = py;
        let (marks, nj) = (marks.as_array(), self.nj as isize);
        if marks.shape() != [4, self.ni, self.nj] || q > 3 || c >= self.ni * self.nj {
            return Err(PyValueError::new_err("PairWalk.back: the tables do not fit"));
        }
        let (mut q, mut far, mut i, mut j) = (q, far, c as isize / nj, c as isize % nj);
        let (mut p, mut n) = (vec![(i, j)], vec![(i + self.off[q].0, j + self.off[q].1)]);
        for _ in 0..8 * (self.ni * self.nj + 1) {
            let m = marks[[q, i as usize, j as usize]];
            if m & 1 != 0 {
                let of = |its: &[(isize, isize)]| its.iter().rev().map(|(a, b)| (a * nj + b) as usize).collect();
                return Ok((of(&p), of(&n), far));
            }
            let (q0, at, sp, sn) = if m & 2 != 0 {
                let k = along[q][0];
                (q, (-WAYS[k].0, -WAYS[k].1), vec![(k, 1)], vec![(k, 1)])
            } else if m >> 3 != 0 {
                turns[(m >> 3) as usize - 1].clone()
            } else {
                break;
            };
            far += self.by[q].max(self.by[q0]) * sp.iter().chain(&sn).map(|s| s.1).sum::<usize>() as f64;
            (q, i, j) = (q0, i + at.0, j + at.1);
            for (l, steps) in [(&mut p, sp), (&mut n, sn)] {
                for (w, many) in steps.into_iter().rev() {
                    for _ in 0..many {
                        let (a, b) = l[l.len() - 1];
                        l.push((a - WAYS[w].0, b - WAYS[w].1));
                    }
                }
            }
        }
        Err(PyRuntimeError::new_err(format!("the way of two to point ({i}, {j}) does not trace back")))
    }
}

impl PairWalk {
    /// what a step of the two costs them that go along at offset q by way k, run up from the way's first point
    fn run_up(&self, t: &Tables, q: usize, k: usize, sum: &mut [f64]) {
        let (ni, nj, more) = (self.ni, self.nj, 2.0 * self.by[q]);
        let (p, n) = (t.step[0][k], t.step[1][k]);
        // (each point's own first, then the sums)
        self.summed(p, n, self.off[q], sum);
        if more != 0.0 {
            for z in sum.iter_mut() {
                *z += more;
            }
        }
        for z in sum.iter_mut() {
            *z = least(*z, self.shut);
        }
        let back = WAYS[k].0 + WAYS[k].1 < 0;
        if k < 2 {
            let nth = |i: usize| if back { ni - 1 - i } else { i };
            sum[nth(0) * nj..(nth(0) + 1) * nj].fill(0.0);
            for i in 1..ni {
                let (to, from) = (nth(i), nth(i - 1));
                let (lo, hi) = sum.split_at_mut(to.max(from) * nj);
                let (to, from) = if back { (&mut lo[to * nj..(to + 1) * nj], &hi[..nj]) } else { (&mut hi[..nj], &lo[from * nj..(from + 1) * nj]) };
                for (s, f) in to.iter_mut().zip(from) {
                    *s += f;
                }
            }
        } else {
            for s in sum.chunks_exact_mut(nj) {
                let mut so_far = 0.0;
                for m in 0..nj {
                    let j = if back { nj - 1 - m } else { m };
                    if m > 0 {
                        so_far += s[j];
                    }
                    s[j] = so_far;
                }
            }
        }
    }

    /// one_pairs.Walk.walked: the prices `d` of each offset settled along their ways and round the turns: the offsets something new has come to are walked on from, the one with the least of it first
    #[allow(clippy::too_many_arguments)]
    fn walked(&self, t: &Tables, d: &mut [f64], along: &[f64], ways: &[usize; 4], turns: &[Turn], low: &mut [f64], cost: &mut [f64]) {
        let (ni, nj) = (self.ni, self.nj);
        let n = ni * nj;
        let blocks = nj.div_ceil(BLOCK);
        // (of each offset: the lines on which something has changed since its turns were asked last; and those, or the blocks of columns, that its own way would leave as they are)
        let mut fresh = vec![true; 4 * ni];
        let mut still = vec![false; 4 * ni.max(blocks)];
        let wide = ni.max(blocks);
        let mut todo: Vec<(usize, f64)> = (0..4).filter(|&q| self.ok[q]).map(|q| (q, d[q * n..(q + 1) * n].iter().fold(f64::INFINITY, |a, b| least(a, *b)))).collect();
        let within: Vec<_> = turns.iter().map(|u| t.turn_within(u)).collect();
        for _ in 0..400 {
            let Some(b) = (0..todo.len()).reduce(|a, b| if todo[b].1 < todo[a].1 { b } else { a }) else { break };
            let (q, _) = todo.remove(b);
            let (x, s) = (&mut d[q * n..(q + 1) * n], &along[q * n..(q + 1) * n]);
            let back = WAYS[ways[q]].0 + WAYS[ways[q]].1 < 0;
            if ways[q] < 2 {
                for b in 0..blocks {
                    if still[q * wide + b] {
                        continue;
                    }
                    let js = b * BLOCK..((b + 1) * BLOCK).min(nj);
                    let low = &mut low[..js.len()];
                    low.fill(f64::INFINITY);
                    let mut any = false;
                    for m in 0..ni {
                        let i = if back { ni - 1 - m } else { m };
                        let (x, s) = (&mut x[i * nj + js.start..i * nj + js.end], &s[i * nj + js.start..i * nj + js.end]);
                        let mut changed = false;
                        for ((x, s), m) in x.iter_mut().zip(s).zip(low.iter_mut()) {
                            *m = least(*m, *x - s);
                            let v = least(*x, *m + s);
                            changed |= v != *x;
                            *x = v;
                        }
                        if changed {
                            any = true;
                            fresh[q * ni + i] = true;
                        }
                    }
                    still[q * wide + b] = !any;
                }
            } else {
                for i in 0..ni {
                    if still[q * wide + i] {
                        continue;
                    }
                    let (x, s) = (&mut x[i * nj..(i + 1) * nj], &s[i * nj..(i + 1) * nj]);
                    let (mut m, mut changed) = (f64::INFINITY, false);
                    let mut point = |(x, s): (&mut f64, &f64)| {
                        m = least(m, *x - s);
                        let v = least(*x, m + s);
                        changed |= v != *x;
                        *x = v;
                    };
                    if back {
                        x.iter_mut().zip(s).rev().for_each(&mut point);
                    } else {
                        x.iter_mut().zip(s).for_each(&mut point);
                    }
                    still[q * wide + i] = !changed;
                    fresh[q * ni + i] |= changed;
                }
            }
            for (u, (is, js)) in turns.iter().zip(&within).filter(|(u, _)| u.from == q) {
                if js.is_empty() {
                    continue;
                }
                let (from, to) = if q < u.to {
                    let (a, b) = d.split_at_mut(u.to * n);
                    (&a[q * n..(q + 1) * n], &mut b[..n])
                } else {
                    let (a, b) = d.split_at_mut(q * n);
                    (&b[..n], &mut a[u.to * n..(u.to + 1) * n])
                };
                let (mut lowest, c) = (f64::INFINITY, &mut cost[..js.len()]);
                for i in is.clone() {
                    let i0 = (i as isize + u.at.0) as usize;
                    if !fresh[q * ni + i0] {
                        continue;
                    }
                    t.turn_cost(u, i, js, c);
                    let f = (i0 * nj) as isize + u.at.1;
                    let w = &from[(f + js.start as isize) as usize..(f + js.end as isize) as usize];
                    let x = &mut to[i * nj + js.start..i * nj + js.end];
                    let mut changed = false;
                    for (b, ((x, w), c)) in x.chunks_mut(BLOCK).zip(w.chunks(BLOCK)).zip(c.chunks(BLOCK)).enumerate() {
                        let (mut less, mut at) = (false, f64::INFINITY);
                        for ((x, w), c) in x.iter_mut().zip(w).zip(c) {
                            let v = least(*x, w + c);
                            less |= v != *x;
                            at = least(at, if *x - v >= 1e-6 { v } else { f64::INFINITY });
                            *x = v;
                        }
                        lowest = least(lowest, at);
                        if less {
                            changed = true;
                            if ways[u.to] < 2 {
                                let first = js.start + b * BLOCK;
                                for k in first / BLOCK..=(first + BLOCK - 1).min(nj - 1) / BLOCK {
                                    still[u.to * wide + k] = false;
                                }
                            }
                        }
                    }
                    if changed {
                        fresh[u.to * ni + i] = true;
                        if ways[u.to] >= 2 {
                            still[u.to * wide + i] = false;
                        }
                    }
                }
                if lowest < f64::INFINITY {
                    match todo.iter_mut().find(|t| t.0 == u.to) {
                        Some(t) => t.1 = least(t.1, lowest),
                        None => todo.push((u.to, least(self.shut, lowest))),
                    }
                }
            }
            fresh[q * ni..(q + 1) * ni].fill(false);
        }
    }

    /// one_pairs.packed: how they came to each point, a byte each
    #[allow(clippy::too_many_arguments)]
    fn told<'py>(&self, py: Python<'py>, t: &Tables, d: &[f64], init: &[f64], ways: &[usize; 4], turns: &[Turn], cost: &mut [f64]) -> PyResult<Told<'py>> {
        let (ni, nj) = (self.ni, self.nj);
        let n = ni * nj;
        let mut marks = vec![0u8; 4 * n];
        for q in 0..4 {
            let (d, m) = (&d[q * n..(q + 1) * n], &mut marks[q * n..(q + 1) * n]);
            for ((m, d), i) in m.iter_mut().zip(d).zip(&init[q * n..(q + 1) * n]) {
                *m = (*d >= i - 1e-6) as u8;
            }
            if !self.ok[q] {
                continue;
            }
            // along: from the point before, both legs a step on
            let (k, more) = (ways[q], 2.0 * self.by[q]);
            let (a, b) = WAYS[k];
            let (is, js) = self.within((-a, -b));
            let (i2, j2) = self.within(self.off[q]);
            let (p, s) = (t.step[0][k], t.step[1][k]);
            for i in is.start.max(i2.start)..is.end.min(i2.end) {
                for j in js.start.max(j2.start)..js.end.min(j2.end) {
                    let c = i * nj + j;
                    let o = ((i as isize + self.off[q].0) as usize * nj) as isize + j as isize + self.off[q].1;
                    let mut x = p[c] + s[o as usize];
                    if more != 0.0 {
                        x += more;
                    }
                    let x = least(x, self.shut);
                    let f = (i as isize - a) as usize * nj + (j as isize - b) as usize;
                    if (x + d[f] - d[c]).abs() < 1e-5 {
                        m[c] |= 2;
                    }
                }
            }
        }
        for (k, u) in turns.iter().enumerate().rev() {
            // (of several the first: written last)
            let (is, js) = t.turn_within(u);
            if js.is_empty() {
                continue;
            }
            for i in is {
                let c = &mut cost[..js.len()];
                t.turn_cost(u, i, &js, c);
                let f = ((i as isize + u.at.0) as usize * nj) as isize + u.at.1;
                let w = &d[u.from * n..(u.from + 1) * n][(f + js.start as isize) as usize..(f + js.end as isize) as usize];
                let at = u.to * n + i * nj;
                let (x, m) = (&d[at + js.start..at + js.end], &mut marks[at + js.start..at + js.end]);
                for (((x, m), w), c) in x.iter().zip(m).zip(w).zip(c) {
                    if (*c + w - x).abs() < 1e-5 {
                        *m = *m & 7 | (k as u8 + 1) << 3;
                    }
                }
            }
        }
        let marks = Array3::from_shape_vec((4, ni, nj), marks).map_err(|e| PyValueError::new_err(format!("{e}")))?.into_pyarray(py);
        let how = turns
            .iter()
            .map(|u| {
                let its = u.steps.iter().copied().filter(|s| s.1 > 0).collect::<Vec<_>>();
                if u.leg == 0 {
                    (u.from, u.at, its, Vec::new())
                } else {
                    (u.from, u.at, Vec::new(), its)
                }
            })
            .collect();
        Ok((marks, ways.iter().map(|k| vec![*k]).collect(), how))
    }
}

/// this file's part of the module
pub fn add(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<PairWalk>()?;
    Ok(())
}
