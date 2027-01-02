//! Two legs of a pair side by side on a part's lattice (awx/one_pairs.py's `Walk`): what it costs them at the least to come to
//! every point together; and the way to one of them (pair_place.rs).
//!
//! N stands one of four offsets from P. From where the two first stand so, each come there by itself, they go on along their
//! way a step at a time, or round a turn, the one past the other. One table of prices an offset; the sums of the steps along a
//! way are run up once, so that one pass settles a whole straight, and a turn is asked again only of the lines that have
//! changed since it was asked last. The sums are those the tables of them in numpy were, value by value in the same order (no
//! fused multiply-add), so that the prices and the ways are the same to the last bit.

use numpy::ndarray::{s, Array2};
use numpy::{IntoPyArray, PyArray1, PyArray2, PyArray3, PyArrayMethods, PyReadonlyArray1, PyReadonlyArray2, PyReadonlyArray3, PyReadonlyArray4};
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use std::cell::RefCell;

use crate::pair_place::{place, Ground, Leg as Alone};

/// (the ways a step goes: one_search.WAYS)
pub const WAYS: [(isize, isize); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];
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
pub struct Turn {
    pub from: usize,
    pub to: usize,
    pub at: (isize, isize),
    /// whose steps (0 P's, 1 N's): the last of them come by `first` from `here`, those before by `then` from `there`
    pub leg: usize,
    pub first: usize,
    pub here: (isize, isize),
    pub then: usize,
    pub there: (isize, isize),
    pub more: f64,
    pub steps: [(usize, usize); 2],
}

#[pyclass]
pub struct PairWalk {
    pub ni: usize,
    pub nj: usize,
    pub off: [(isize, isize); 4],
    pub ok: [bool; 4],
    /// where P may not stand so, None: nowhere
    pub unfit: [Option<Vec<bool>>; 4],
    pub by: [f64; 4],
    turned: i32,
    /// [way][row, i, j] what a step costs by the point it comes to
    into: Vec<Py<PyArray3<f64>>>,
    edge: Vec<usize>,
    pub shut: f64,
}

/// a leg as `place` is asked of it
#[derive(FromPyObject)]
struct Asked<'py>(
    PyReadonlyArray2<'py, f64>,
    Option<PyReadonlyArray3<'py, f64>>,
    PyReadonlyArray1<'py, f64>,
    [PyReadonlyArray1<'py, f64>; 2],
    Vec<(usize, f64)>,
    bool,
    f64,
    Vec<usize>,
    Option<(PyReadonlyArray1<'py, i64>, PyReadonlyArray1<'py, i64>)>,
);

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
    pub fn size(&self, k: usize) -> usize {
        let (u, v) = self.off[if k < 2 { 0 } else { 2 }];
        (u.abs() + v.abs()) as usize
    }

    /// the way the two go along at offset q, N on the side `hand` of it
    pub fn along(&self, q: usize, hand: isize) -> usize {
        let ks = if self.off[q].1 == 0 { [2, 3] } else { [0, 1] };
        if self.across(ks[0], q) * hand > 0 {
            ks[0]
        } else {
            ks[1]
        }
    }

    /// the turns of the two with N on the side `hand` of their way, in their order
    pub fn turns(&self, hand: isize) -> Vec<Turn> {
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

    /// WHAT THE TWO COST AT THE LEAST ON ROW r, P there and N its offset from it, by each of `hands` (1, -1: on which side of the way out N is): ([offset, edge point] that, [offset, c] the same of every
    /// point of the row). `one`, `two`: the legs' questions
    #[allow(clippy::type_complexity)]
    fn settle<'py>(&self, py: Python<'py>, r: usize, hands: Vec<i32>, one: Leg, two: Leg) -> PyResult<Vec<(Bound<'py, PyArray2<f64>>, Bound<'py, PyArray2<f64>>)>> {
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
            let rim = Array2::from_shape_fn((4, self.edge.len()), |(q, e)| d[q * n + self.edge[e]]).into_pyarray(py);
            out.push((rim, PyArray1::from_slice(py, d).reshape([4, n])?));
        }
        ROOM.with(|r| *r.borrow_mut() = room);
        Ok(out)
    }

    /// THE CHEAPEST WAY OF THE TWO TO ONE PLACE (pair_place.rs): P at point c of row r, N at its offset q from it, on the side `hand` of their way; `found` what coming to each place of that row was found
    /// to cost (settle). `legs`: of each what stands [row, c], what a step to a point costs more [way, row, c], what a via costs [c], what its way was found to cost [c] on the pads' row and on r, where
    /// it may begin [(c, price)], whether that is on row r already, and by how much less than found at the most, its pad's own points, the points shut to its tracks [row * n + c] and vias [c]. `go`
    /// [way, row, i, j] the steps of a leg by itself, `lone` what each costs more; `far` what of the price is for how far apart they end. (its price, [leg] (its points by itself [(row, c)], its via),
    /// [leg] those beside the other, `far` and what more it pays so), None: it costs `most` or more; and before that, whether looking at `enough` places was enough to say so
    #[allow(clippy::too_many_arguments, clippy::type_complexity)]
    fn place(&self, py: Python, r: usize, hand: i32, q: usize, c: usize, found: PyReadonlyArray2<f64>, legs: [Asked; 2], go: PyReadonlyArray4<f64>, lone: f64, most: f64, far: f64, enough: usize)
        -> PyResult<(bool, Option<(f64, [(Vec<(usize, usize)>, Option<usize>); 2], [Vec<usize>; 2], f64)>)> {
        let bad = || PyValueError::new_err("PairWalk.place: the tables do not fit");
        let n = self.ni * self.nj;
        let into: Vec<PyReadonlyArray3<f64>> = self.into.iter().map(|a| a.bind(py).readonly()).collect();
        let go = go.as_array();
        let fits = q < 4 && self.ok[q] && c < n && go.shape()[0] == 4 && go.shape()[2..] == [self.ni, self.nj] && r < go.shape()[1] && into.iter().all(|a| a.as_array().shape()[0] > r);
        if !fits || found.as_array().shape() != [4, n] {
            return Err(bad());
        }
        let row = |k: usize, r: usize| go.slice(s![k, r, .., ..]).to_slice().ok_or_else(bad);
        let rows = |r: usize| Ok::<_, PyErr>([row(0, r)?, row(1, r)?, row(2, r)?, row(3, r)?]);
        let here = |k: usize| into[k].as_slice().map(|a| &a[r * n..(r + 1) * n]);
        let g = Ground { w: self, flat: r == 0, go: [rows(0)?, rows(r)?], into: [here(0)?, here(1)?, here(2)?, here(3)?], lone, found: found.as_slice()? };
        let tables: Vec<_> = legs.iter().map(|l| (l.0.as_array(), l.1.as_ref().map(|e| e.as_array()))).collect();
        let mut its = Vec::with_capacity(2);
        for (l, (t, e)) in legs.iter().zip(&tables) {
            let t = |r: usize| (r < t.shape()[0] && t.shape()[1] == n).then(|| t.slice_move(s![r, ..]).to_slice()).flatten().ok_or_else(bad);
            let e = |k: usize, r: usize| e.as_ref().filter(|e| e.shape()[0] == 4 && r < e.shape()[1] && e.shape()[2] == n).and_then(|e| e.slice_move(s![k, r, ..]).to_slice()).ok_or_else(bad);
            let e = |r: usize| Ok::<_, PyErr>([e(0, r)?, e(1, r)?, e(2, r)?, e(3, r)?]);
            let shut = match &l.8 {
                None => [Vec::new(), Vec::new(), Vec::new()],
                Some((tracks, vias)) => {
                    let on = |r: usize| tracks.as_slice().map(|t| t.iter().filter(|x| **x >= 0 && **x as usize / n == r).map(|x| *x as usize % n).collect::<Vec<_>>());
                    [if r == 0 { Vec::new() } else { on(0)? }, on(r)?, vias.as_slice()?.iter().map(|x| *x as usize).collect()]
                }
            };
            let (v, found) = (l.2.as_slice()?, [l.3[0].as_slice()?, l.3[1].as_slice()?]);
            if v.len() != n || found.iter().any(|f| f.len() != n) || l.4.iter().map(|b| b.0).chain(l.7.iter().copied()).chain(shut[2].iter().copied()).any(|c| c >= n) {
                return Err(bad());
            }
            its.push(Alone { t: [t(0)?, t(r)?], e: if l.1.is_some() { Some([e(0)?, e(r)?]) } else { None }, v, found, begins: l.4.clone(), stands: l.5, less: l.6, own: l.7.clone(), shut });
        }
        let [one, two] = <[Alone; 2]>::try_from(its).map_err(|_| bad())?;
        let (sure, got) = place(&g, &[one, two], (hand * self.turned) as isize, q, c, most, far, enough).map_err(PyRuntimeError::new_err)?;
        Ok((sure, got.map(|f| (f.x, f.alone.map(|(pts, via)| (pts.into_iter().map(|(there, c)| (if there { r } else { 0 }, c)).collect(), via)), f.beside, f.far))))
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
}

/// this file's part of the module
pub fn add(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<PairWalk>()?;
    Ok(())
}
