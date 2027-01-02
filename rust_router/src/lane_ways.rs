//! The ways of a bus's lanes between two parts on a layer (awx/lane_ways.py): which corners of what stands there see one
//! another, the shortest way over them from every place on the one edge to every place on the other, and what goes across
//! all those ways at once.
//!
//! Who sees whom is asked only as far as it can shorten a way: a corner's own sight lines once it is the next on somebody's
//! shortest way, and none that lie farther off than the last place still looked for. The ways are those that the whole table of
//! them would give, corner for corner: of several as short, the one that scipy's `dijkstra` takes, which these were found by before.

use crate::standing::{Lattice, Nearby, Standing};
use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray1, PyArray2, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use rustc_hash::FxHashMap;
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::sync::Arc;

pub type P2 = [f64; 2];
/// a straight piece: x0, y0, x1, y1
pub type Seg = [f64; 4];

/// (longer than this there is no way: awx/lane_ways.NONE, and what a way that there is none of is told as)
const NO_WAY: f64 = 1e9;
/// (two whose boxes stand farther apart do not cross; and one no longer than a hair has no direction its two sides could be told by: its box is everywhere)
const ROUND: f64 = 0.01;
/// along no line a board has: by how much, and which way, one of two lines is moved (over)
const MOVED: P2 = [1e-5 * 0.540_302_305_868_139_8, 1e-5 * 0.841_470_984_807_896_5];

fn points(a: &PyReadonlyArray2<f64>) -> PyResult<Vec<P2>> {
    let a = a.as_array();
    if a.ncols() != 2 {
        return Err(PyValueError::new_err("points of two numbers"));
    }
    Ok(a.rows().into_iter().map(|p| [p[0], p[1]]).collect())
}

fn segments(a: &PyReadonlyArray2<f64>) -> PyResult<Vec<Seg>> {
    let a = a.as_array();
    if a.ncols() != 4 {
        return Err(PyValueError::new_err("segments of four numbers"));
    }
    Ok(a.rows().into_iter().map(|s| [s[0], s[1], s[2], s[3]]).collect())
}

fn table<'py>(py: Python<'py>, its: &[P2]) -> Bound<'py, PyArray2<f64>> {
    Array2::from_shape_fn((its.len(), 2), |(i, k)| its[i][k]).into_pyarray(py)
}

/// (the lesser corner, the greater) of the box of a straight, a little wider
#[inline(always)]
fn boxed(s: &Seg) -> Seg {
    let off = if (s[2] - s[0]).abs().max((s[3] - s[1]).abs()) < 1e-6 { 1e9 } else { ROUND };
    [s[0].min(s[2]) - off, s[1].min(s[3]) - off, s[0].max(s[2]) + off, s[1].max(s[3]) + off]
}

#[inline(always)]
pub fn apart(a: &Seg, b: &Seg) -> bool {
    a[0] > b[2] || a[2] < b[0] || a[1] > b[3] || a[3] < b[1]
}

pub fn box_of(its: &[Seg]) -> Seg {
    its.iter().map(boxed).fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], |a, b| {
        [a[0].min(b[0]), a[1].min(b[1]), a[2].max(b[2]), a[3].max(b[3])]
    })
}

/// whether p lies on the left of the straight from a along u: a point on it does
#[inline(always)]
fn left(a: P2, u: P2, p: P2) -> bool {
    u[0] * (p[1] - a[1]) - u[1] * (p[0] - a[0]) >= -1e-9
}

/// whether two straights cross: a point on the other's line is on its left, so that a way that turns right on it crosses it once
#[inline(always)]
pub fn across(l: &Seg, s: &Seg) -> bool {
    let (a, b, c, d) = ([l[0], l[1]], [l[2], l[3]], [s[0], s[1]], [s[2], s[3]]);
    let (u, w) = ([b[0] - a[0], b[1] - a[1]], [d[0] - c[0], d[1] - c[1]]);
    left(a, u, c) != left(a, u, d) && left(c, w, a) != left(c, w, b)
}

/// `across` once the first is moved by a hair (MOVED), both told from a point `o` among them
#[inline(always)]
pub fn over(l: &Seg, s: &Seg, o: P2) -> bool {
    let (a, c) = ([l[0] - o[0] + MOVED[0], l[1] - o[1] + MOVED[1]], [s[0] - o[0], s[1] - o[1]]);
    let (u, w) = ([l[2] - l[0], l[3] - l[1]], [s[2] - s[0], s[3] - s[1]]);
    let (p, q) = (u[0] * (c[1] - a[1]) - u[1] * (c[0] - a[0]), u[0] * w[1] - u[1] * w[0]);
    let (r, t) = (w[0] * (a[1] - c[1]) - w[1] * (a[0] - c[0]), w[0] * u[1] - w[1] * u[0]);
    (p > 0.0) != (p + q > 0.0) && (r > 0.0) != (r + t > 0.0)
}

/// of two straights that cross moved by a hair, whether they do as they stand, no end of the one on the other
pub fn stand_across(l: &Seg, s: &Seg) -> bool {
    let (a, b, c, d) = ([l[0], l[1]], [l[2], l[3]], [s[0], s[1]], [s[2], s[3]]);
    let (u, w) = ([b[0] - a[0], b[1] - a[1]], [d[0] - c[0], d[1] - c[1]]);
    let far = |v: P2, from: P2, to: P2| (v[0] * (to[1] - from[1]) - v[1] * (to[0] - from[0])).abs() > 1e-4 * v[0].hypot(v[1]);
    far(u, a, c) && far(u, a, d) && far(w, c, a) && far(w, c, b)
}

/// (does an odd number of the pieces of one line cross the straight `l`, does one as they stand) of two lines from inside their parts; from edge to edge both: does any
#[inline]
fn gone_over_by(l: &Seg, line: &[Seg], inside: bool) -> (bool, bool) {
    if !inside {
        let on = line.iter().any(|s| across(l, s));
        return (on, on);
    }
    let (o, mut odd, mut stand) = ([line[0][0], line[0][1]], false, false);
    for s in line {
        if over(l, s, o) {
            odd = !odd;
            stand = stand || stand_across(l, s);
        }
    }
    (odd, stand)
}

/// awx/lane_ways.crossings: (i, s) of the straights a[i] -> b[i] and the segments s (x0, y0, x1, y1) that cross one another, in that order; `inside`: moved by a hair (over), told from
/// `at` or the first segment's first end
#[pyfunction]
#[pyo3(signature = (a, b, s, inside=false, at=None))]
#[allow(clippy::type_complexity)]
pub fn lines_across<'py>(
    py: Python<'py>,
    a: PyReadonlyArray2<f64>,
    b: PyReadonlyArray2<f64>,
    s: PyReadonlyArray2<f64>,
    inside: bool,
    at: Option<P2>,
) -> PyResult<(Bound<'py, PyArray1<i64>>, Bound<'py, PyArray1<i64>>)> {
    let (a, b, s) = (points(&a)?, points(&b)?, segments(&s)?);
    if a.len() != b.len() {
        return Err(PyValueError::new_err("lines_across: as many ends as beginnings"));
    }
    let lines: Vec<Seg> = a.iter().zip(&b).map(|(p, q)| [p[0], p[1], q[0], q[1]]).collect();
    let (mut i_, mut s_) = (Vec::new(), Vec::new());
    if !lines.is_empty() && !s.is_empty() {
        let (all, o) = (box_of(&lines), at.unwrap_or([s[0][0], s[0][1]]));
        let near: Vec<usize> = (0..s.len()).filter(|&k| !apart(&boxed(&s[k]), &all)).collect();
        for (i, l) in lines.iter().enumerate() {
            for &k in &near {
                if if inside { over(l, &s[k], o) } else { across(l, &s[k]) } {
                    i_.push(i as i64);
                    s_.push(k as i64);
                }
            }
        }
    }
    Ok((i_.into_pyarray(py), s_.into_pyarray(py)))
}

/// awx/lane_ways.as_they_stand: of pairs of straights l[n], s[n] that cross moved by a hair, whether they do as they stand
#[pyfunction]
pub fn stands_across<'py>(py: Python<'py>, l: PyReadonlyArray2<f64>, s: PyReadonlyArray2<f64>) -> PyResult<Bound<'py, PyArray1<bool>>> {
    let (l, s) = (segments(&l)?, segments(&s)?);
    if l.len() != s.len() {
        return Err(PyValueError::new_err("stands_across: pairs"));
    }
    Ok(l.iter().zip(&s).map(|(l, s)| stand_across(l, s)).collect::<Vec<bool>>().into_pyarray(py))
}

/// awx/lane_ways.gone_over: ([i], [i]) of the straights a[i] -> b[i] and the one line of the pieces s
#[pyfunction]
#[allow(clippy::type_complexity)]
pub fn gone_over<'py>(
    py: Python<'py>,
    a: PyReadonlyArray2<f64>,
    b: PyReadonlyArray2<f64>,
    s: PyReadonlyArray2<f64>,
    inside: bool,
) -> PyResult<(Bound<'py, PyArray1<bool>>, Bound<'py, PyArray1<bool>>)> {
    let (a, b, s) = (points(&a)?, points(&b)?, segments(&s)?);
    let none = (false, false);
    let all = box_of(&s);
    let (odd, stand): (Vec<bool>, Vec<bool>) = a
        .iter()
        .zip(&b)
        .map(|(p, q)| {
            let l = [p[0], p[1], q[0], q[1]];
            if s.is_empty() || apart(&boxed(&l), &all) {
                none
            } else {
                gone_over_by(&l, &s, inside)
            }
        })
        .unzip();
    Ok((odd.into_pyarray(py), stand.into_pyarray(py)))
}

/// the straight from u to v passes an inner point of the box b (x0, y0, x1, y1), `e` in from its sides
fn passes(u: P2, v: P2, b: &Seg, e: f64) -> bool {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for k in 0..2 {
        let (lo, hi, c) = (b[k] + e, b[k + 2] - e, u[k]);
        let d = v[k] - c;
        if d.abs() < 1e-12 {
            if !(c > lo && c < hi) {
                return false;
            }
        } else {
            let (p, q) = ((lo - c) / d, (hi - c) / d);
            t0 = t0.max(p.min(q));
            t1 = t1.min(p.max(q));
        }
    }
    t1 - t0 > 1e-9
}

/// the boxes shut to a way, and on which side of each a point lies: two on one side of a box have nothing of it between them
struct Shut {
    boxes: Vec<Seg>,
}

/// (so many boxes' sides fit in one number, four bits each)
const SIDES: usize = 16;

impl Shut {
    fn code(&self, p: P2) -> Vec<u64> {
        let side = |b: &Seg| {
            (0..2).fold(0u64, |m, k| {
                let (a, c) = (b[k] + 1e-6, b[k + 2] - 1e-6);
                let (lo, hi) = if a <= c { (a, c) } else { (c, a) };
                m | ((p[k] <= lo) as u64) << (2 * k) | ((p[k] >= hi) as u64) << (2 * k + 1)
            })
        };
        self.boxes.chunks(SIDES).map(|its| its.iter().enumerate().fold(0, |m, (i, b)| m | side(b) << (4 * i))).collect()
    }

    /// whether the straight from u to v passes one of them; `cu`, `cv` their codes
    #[inline]
    fn between(&self, u: P2, cu: &[u64], v: P2, cv: &[u64]) -> bool {
        for (n, (a, b)) in cu.iter().zip(cv).enumerate() {
            let m = a & b;
            let m = (m | m >> 1 | m >> 2 | m >> 3) & 0x1111_1111_1111_1111;
            for (i, s) in self.boxes[n * SIDES..].iter().take(SIDES).enumerate() {
                if m >> (4 * i) & 1 == 0 && passes(u, v, s, 1e-6) {
                    return true;
                }
            }
        }
        false
    }
}

/// who of some points sees whom of others, a bit a pair, as far as it was asked
struct Sight {
    words: usize,
    known: Vec<u64>,
    sees: Vec<u64>,
}

impl Sight {
    fn new(n: usize, m: usize) -> Self {
        let words = m.div_ceil(64);
        Sight { words, known: vec![0; n * words], sees: vec![0; n * words] }
    }
}

/// one layer's field of what is free (Standing::field), read point by point between its four neighbours
struct Field {
    free: Vec<f32>,
    /// how many steps of FAR a straight walk may take from there and read nothing but FAR at each (lane_ways.Ways.leaps)
    leaps: Vec<f64>,
}

/// the board between the parts of a bus, as its ways are looked for there (awx/lane_ways.Ways)
#[pyclass]
pub struct LaneGround {
    standing: Py<Standing>,
    near: Nearby,
    at: Lattice,
    far: f64,
    slack: f64,
    hair: f64,
    fields: Vec<Option<Field>>,
    like: Vec<usize>,
    corners: Vec<Option<(usize, Arc<Vec<P2>>)>>,
    /// the lists of points that were asked about, and who of them sees whom of another, on which layer
    lists: Vec<Arc<Vec<P2>>>,
    sight: FxHashMap<(usize, usize, usize), Sight>,
}

/// a corner on the way, the nearest first, of several as near the last (as scipy's `dijkstra` takes them)
#[derive(PartialEq)]
struct Next(f64, u32);
impl Eq for Next {}
impl Ord for Next {
    fn cmp(&self, o: &Self) -> Ordering {
        o.0.total_cmp(&self.0).then(self.1.cmp(&o.1))
    }
}
impl PartialOrd for Next {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

/// what the sight lines of one layer are walked by
struct Walk<'a> {
    s: &'a Standing,
    near: &'a Nearby,
    f: &'a Field,
    at: Lattice,
    layer: usize,
    far: f64,
    slack: f64,
    hair: f64,
}

impl Walk<'_> {
    /// whether the straight from a to b keeps a lane's bar off everything: walked by what the field says is free at each point; where that leaves it open, by as much as it may read
    /// wrong, what stands there is asked itself
    fn clear(&self, a: P2, b: P2, open: &mut Vec<P2>) -> bool {
        let (d, w, lo, step) = ([b[0] - a[0], b[1] - a[1]], self.at.n[1], self.at.lo, self.at.step);
        let most = [self.at.n[0] as f64 - 1.001, self.at.n[1] as f64 - 1.001];
        let m = d[0].hypot(d[1]);
        let long = if m > 1e-12 { m } else { 1e-12 };
        let free = &self.f.free[..];
        let mut t = 0.0f64;
        open.clear();
        loop {
            let u = t / long;
            let (x, y) = (a[0] + d[0] * u, a[1] + d[1] * u);
            let (p, q) = (((x - lo[0]) / step).max(0.0).min(most[0]), ((y - lo[1]) / step).max(0.0).min(most[1]));
            let (i, j) = (p as usize, q as usize);
            let (f, g, o) = (p - i as f64, q - j as f64, i * w + j);
            let (f1, g1) = (1.0 - f, 1.0 - g);
            let v = free[o] as f64 * f1 * g1 + free[o + w] as f64 * f * g1 + free[o + 1] as f64 * f1 * g + free[o + w + 1] as f64 * f * g;
            if v < -self.slack {
                return false;
            }
            if v < self.slack {
                open.push([x, y]);
            }
            if t >= m - 1e-9 {
                break;
            }
            let leap = if v >= self.far - 1e-6 { self.f.leaps[o] } else { 1.0 };
            t = (t + if v > 0.05 { v } else { 0.05 } * leap).min(m);
        }
        !open.iter().any(|p| self.near.nearer(self.s, p[0], p[1], self.layer, -self.hair))
    }
}

/// who of the one list sees whom of the other past the boxes shut to a way, and how far off: asked row by row, as it is wanted
struct Legs<'a> {
    from: &'a [P2],
    to: &'a [P2],
    from_code: Vec<Vec<u64>>,
    to_code: Vec<Vec<u64>>,
    same: bool,
    rows: Vec<Option<(u32, u32)>>,
    its: Vec<(u32, f64)>,
}

impl<'a> Legs<'a> {
    fn new(from: &'a [P2], to: &'a [P2], shut: &Shut, same: bool) -> Self {
        let code = |ps: &[P2]| ps.iter().map(|p| shut.code(*p)).collect();
        Legs { from, to, from_code: code(from), to_code: code(to), same, rows: vec![None; from.len()], its: Vec::new() }
    }

    /// [(whom, how far off)] that point u sees, in order
    fn row(&mut self, u: usize, shut: &Shut, walk: &Walk, sight: &mut Sight, open: &mut Vec<P2>) -> (usize, usize) {
        if let Some((a, b)) = self.rows[u] {
            return (a as usize, b as usize);
        }
        let first = self.its.len();
        let (p, cu, at) = (self.from[u], &self.from_code[u], u * sight.words);
        for (v, (q, cv)) in self.to.iter().zip(&self.to_code).enumerate() {
            if self.same && u == v || shut.between(p, cu, *q, cv) {
                continue;
            }
            let (w, bit) = (at + v / 64, 1u64 << (v % 64));
            if sight.known[w] & bit == 0 {
                sight.known[w] |= bit;
                if walk.clear(p, *q, open) {
                    sight.sees[w] |= bit;
                }
            }
            if sight.sees[w] & bit != 0 {
                self.its.push((v as u32, (p[0] - q[0]).hypot(p[1] - q[1])));
            }
        }
        self.rows[u] = Some((first as u32, self.its.len() as u32));
        (first, self.its.len())
    }
}

const START: u32 = u32::MAX;

#[pymethods]
impl LaneGround {
    /// the field of `n` points lo + step * (i, j), no more than `far` free at any
    #[new]
    fn new(py: Python, standing: Py<Standing>, lo: P2, n: [usize; 2], step: f64, far: f64, slack: f64, hair: f64) -> PyResult<Self> {
        if n[0] < 2 || n[1] < 2 {
            return Err(PyValueError::new_err("LaneGround: a field of two lines at the least"));
        }
        let at = Lattice { lo, step, n };
        let (near, fields) = {
            let s = standing.borrow(py);
            (Nearby::new(&s, at), s.field(at, far))
        };
        let layers = fields.len();
        // (the layers nothing tells apart are kept once: the inner ones, as a rule)
        let mut like: Vec<usize> = Vec::with_capacity(layers);
        for (i, f) in fields.iter().enumerate() {
            let same = (0..i).find(|&k| like[k] == k && fields[k].iter().zip(f).all(|(a, b)| a == b));
            like.push(same.unwrap_or(i));
        }
        let fields = fields.into_iter().zip(0..).map(|(f, i)| (like[i] == i).then(|| Field { free: f, leaps: Vec::new() })).collect();
        Ok(LaneGround { standing, near, at, far, slack, hair, fields, like, corners: vec![None; layers], lists: Vec::new(), sight: FxHashMap::default() })
    }

    /// [layer] the first layer that nothing tells from it
    fn alike(&self) -> Vec<usize> {
        self.like.clone()
    }

    /// [i, j] the field of layer k (one that no other is like)
    fn field<'py>(&self, py: Python<'py>, k: usize) -> PyResult<Bound<'py, PyArray2<f32>>> {
        let f = self.read(k)?;
        let a = Array2::from_shape_vec((self.at.n[0], self.at.n[1]), f.free.clone()).map_err(|e| PyValueError::new_err(format!("{e}")))?;
        Ok(a.into_pyarray(py))
    }

    /// `leaps` [i, j] (lane_ways.Ways.leaps) of layer k, and the corners a way may turn at there
    fn corners(&mut self, k: usize, leaps: PyReadonlyArray2<f64>, nodes: PyReadonlyArray2<f64>) -> PyResult<()> {
        let n = self.read(k)?.free.len();
        let leaps: Vec<f64> = leaps.as_array().iter().copied().collect();
        if leaps.len() != n {
            return Err(PyValueError::new_err("LaneGround.corners: as many leaps as points"));
        }
        let its = self.listed(points(&nodes)?);
        self.corners[k] = Some((its, self.lists[its].clone()));
        if let Some(f) = self.fields[k].as_mut() {
            f.leaps = leaps;
        }
        Ok(())
    }

    /// whether the straights from u[i] to v[i] keep a lane's bar off everything on layer k
    fn clear<'py>(&self, py: Python<'py>, k: usize, u: PyReadonlyArray2<f64>, v: PyReadonlyArray2<f64>) -> PyResult<Bound<'py, PyArray1<bool>>> {
        let (u, v) = (points(&u)?, points(&v)?);
        let s = self.standing.borrow(py);
        let (walk, mut open) = (self.walk(&s, k)?, Vec::new());
        Ok(u.iter().zip(&v).map(|(a, b)| walk.clear(*a, *b, &mut open)).collect::<Vec<bool>>().into_pyarray(py))
    }

    /// THE SHORTEST WAY from each of `p` to each of `q` on layer k past all that stands there and through none of the boxes `shut`: ([p, q] how long it is, no less than NONE where there is none,
    /// the ways themselves: LaneTree). `keep`: who sees whom is kept for the next that asks
    fn ways<'py>(
        &mut self,
        py: Python<'py>,
        k: usize,
        p: PyReadonlyArray2<f64>,
        q: PyReadonlyArray2<f64>,
        shut: Vec<Seg>,
        keep: bool,
    ) -> PyResult<(Bound<'py, PyArray2<f64>>, LaneTree)> {
        let (p, q) = (points(&p)?, points(&q)?);
        let shut = Shut { boxes: shut };
        let (n_id, n) = self.corners[k].clone().ok_or_else(|| PyValueError::new_err("LaneGround.ways: the corners are not known"))?;
        // (who sees whom, of the corners among themselves, from `p` to them, from them to `q` and from the one to the other: what was asked before, and kept)
        let (p, q, pi, qi) = if keep {
            let (pi, qi) = (self.listed(p), self.listed(q));
            (self.lists[pi].clone(), self.lists[qi].clone(), pi, qi)
        } else {
            (Arc::new(p), Arc::new(q), usize::MAX, usize::MAX)
        };
        let its = [((k, n_id, n_id), n.len(), n.len()), ((k, pi, n_id), p.len(), n.len()), ((k, n_id, qi), n.len(), q.len()), ((k, pi, qi), p.len(), q.len())];
        let mut sight = its.map(|(key, a, b)| self.sight.remove(&key).unwrap_or_else(|| Sight::new(a, b)));
        let got = {
            let s = self.standing.borrow(py);
            let walk = self.walk(&s, k)?;
            py.detach(|| search(&n, &p, &q, &shut, &walk, &mut sight))
        };
        for (i, (s, (key, ..))) in sight.into_iter().zip(its).enumerate() {
            if keep || i == 0 {
                self.sight.insert(key, s);
            }
        }
        let (best, tree) = got;
        let best = Array2::from_shape_vec((p.len(), q.len()), best).map_err(|e| PyValueError::new_err(format!("{e}")))?;
        Ok((best.into_pyarray(py), tree))
    }

    /// how much is free at each of the points, off layer k's field (lane_ways.Ways.at)
    fn at<'py>(&self, py: Python<'py>, k: usize, q: PyReadonlyArray2<f64>) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let (f, w) = (&self.read(k)?.free, self.at.n[1]);
        let most = [self.at.n[0] as f64 - 1.001, self.at.n[1] as f64 - 1.001];
        let q = points(&q)?;
        let got = q.iter().map(|p| {
            let [u, v] = [0, 1].map(|k| ((p[k] - self.at.lo[k]) / self.at.step).max(0.0).min(most[k]));
            let (i, j) = (u as usize, v as usize);
            let (a, b, o) = (u - i as f64, v - j as f64, i * w + j);
            let (a1, b1) = (1.0 - a, 1.0 - b);
            f[o] as f64 * a1 * b1 + f[o + w] as f64 * a * b1 + f[o + 1] as f64 * a1 * b + f[o + w + 1] as f64 * a * b
        });
        Ok(got.collect::<Vec<f64>>().into_pyarray(py))
    }

    /// every way that will be asked for is found: what they were looked for by goes
    fn settled(&mut self) {
        self.sight = FxHashMap::default();
    }
}

impl LaneGround {
    fn read(&self, k: usize) -> PyResult<&Field> {
        self.fields.get(k).and_then(|f| f.as_ref()).ok_or_else(|| PyValueError::new_err("LaneGround: no such layer, or one like another"))
    }

    fn walk<'a>(&'a self, s: &'a Standing, k: usize) -> PyResult<Walk<'a>> {
        let f = self.read(k)?;
        if f.leaps.is_empty() {
            return Err(PyValueError::new_err("LaneGround: the corners are not known"));
        }
        Ok(Walk { s, near: &self.near, f, at: self.at, layer: k, far: self.far, slack: self.slack, hair: self.hair })
    }

    fn listed(&mut self, its: Vec<P2>) -> usize {
        let same = |a: &Vec<P2>| a.len() == its.len() && a.iter().zip(&its).all(|(x, y)| x[0].to_bits() == y[0].to_bits() && x[1].to_bits() == y[1].to_bits());
        if let Some(i) = self.lists.iter().position(|a| same(a)) {
            return i;
        }
        self.lists.push(Arc::new(its));
        self.lists.len() - 1
    }
}

fn search(n: &Arc<Vec<P2>>, p: &Arc<Vec<P2>>, q: &Arc<Vec<P2>>, shut: &Shut, walk: &Walk, sight: &mut [Sight]) -> (Vec<f64>, LaneTree) {
    let (np, nq, nn) = (p.len(), q.len(), n.len());
    let [nn_s, pn_s, nq_s, pq_s] = sight else { unreachable!() };
    let (mut nn_l, mut pn_l) = (Legs::new(n, n, shut, true), Legs::new(p, n, shut, false));
    let (mut nq_l, mut pq_l) = (Legs::new(n, q, shut, false), Legs::new(p, q, shut, false));
    let mut open = Vec::new();
    let mut best = vec![f64::INFINITY; np * nq];
    let mut tree = LaneTree::new(p.clone(), n.clone(), q.clone());
    let (mut dist, mut pre, mut seen) = (vec![f64::INFINITY; nn], vec![START; nn], Vec::new());
    let (mut stop, mut heap) = (vec![-1i32; nn], BinaryHeap::new());
    let (mut last, mut here) = (vec![START; nq], vec![false; nq]);
    for i in 0..np {
        let best = &mut best[i * nq..(i + 1) * nq];
        let (a, b) = pq_l.row(i, shut, walk, pq_s, &mut open);
        here.fill(false);
        last.fill(START);
        for &(v, mm) in &pq_l.its[a..b] {
            best[v as usize] = mm;
            here[v as usize] = true;
        }
        // (those with no straight way: round the corners, the nearest first, until none that is left could shorten one of theirs)
        if here.iter().any(|h| !h) {
            let bound = |best: &[f64]| best.iter().zip(&here).filter(|(_, h)| !**h).fold(0.0f64, |m, (b, _)| m.max(*b));
            let mut most = f64::INFINITY;
            let (a, b) = pn_l.row(i, shut, walk, pn_s, &mut open);
            for &(v, mm) in &pn_l.its[a..b] {
                dist[v as usize] = 0.0 + mm;
                pre[v as usize] = START;
                seen.push(v);
                heap.push(Next(0.0 + mm, v));
            }
            while let Some(Next(d, u)) = heap.pop() {
                if d > most {
                    break;
                }
                if d > dist[u as usize] {
                    continue;
                }
                let (a, b) = nq_l.row(u as usize, shut, walk, nq_s, &mut open);
                let mut less = false;
                for &(v, mm) in &nq_l.its[a..b] {
                    let (v, x) = (v as usize, d + mm);
                    if !here[v] && (x < best[v] || x == best[v] && u < last[v]) {
                        best[v] = x;
                        last[v] = u;
                        less = true;
                    }
                }
                if less {
                    most = bound(best);
                }
                let (a, b) = nn_l.row(u as usize, shut, walk, nn_s, &mut open);
                for &(v, mm) in &nn_l.its[a..b] {
                    let (w, x) = (v as usize, d + mm);
                    if x < dist[w] && x <= most {
                        if dist[w] == f64::INFINITY {
                            seen.push(v);
                        }
                        dist[w] = x;
                        pre[w] = u;
                        heap.push(Next(x, v));
                    }
                }
            }
            heap.clear();
        }
        tree.grow(i, best, &last, &pre, &mut stop, &here);
        for v in seen.drain(..) {
            dist[v as usize] = f64::INFINITY;
        }
    }
    for b in best.iter_mut().filter(|b| !b.is_finite()) {
        *b = NO_WAY;
    }
    tree.done();
    (best, tree)
}

/// THE WAYS BETWEEN TWO PARTS ON ONE LAYER and the straight pieces they are all made of, each once: `legs` come to a corner, `ends` to a place on the other edge; a `stop` is a corner one of
/// them turns at, by the way from one start: the piece that comes to it and the stop before it. What goes across them is asked of each piece once, for all the ways at once
#[pyclass]
pub struct LaneTree {
    p: Arc<Vec<P2>>,
    n: Arc<Vec<P2>>,
    q: Arc<Vec<P2>>,
    legs: Vec<Seg>,
    leg_boxes: Vec<Seg>,
    ends: Vec<Seg>,
    end_boxes: Vec<Seg>,
    /// (the piece, the stop before it or -1: the start, the corner), each after the one before it
    stops: Vec<(u32, i32, u32)>,
    /// [p, q] the way's last stop (-1: none), and its last piece (-1: no way)
    stand: Vec<i32>,
    by: Vec<i32>,
    made: (FxHashMap<u64, u32>, FxHashMap<u64, u32>),
}

/// which pieces something goes across, (an odd number of times, as they stand): None where none
type Hit = Option<Vec<(bool, bool)>>;

impl LaneTree {
    fn new(p: Arc<Vec<P2>>, n: Arc<Vec<P2>>, q: Arc<Vec<P2>>) -> Self {
        let m = p.len() * q.len();
        LaneTree {
            p,
            n,
            q,
            legs: Vec::new(),
            leg_boxes: Vec::new(),
            ends: Vec::new(),
            end_boxes: Vec::new(),
            stops: Vec::new(),
            stand: vec![-1; m],
            by: vec![-1; m],
            made: Default::default(),
        }
    }

    /// the ways from start i on, `last` the corner before each end and `pre` the one before each corner; `stop` [corner] is -1 everywhere, and is so again
    fn grow(&mut self, i: usize, best: &[f64], last: &[u32], pre: &[u32], stop: &mut [i32], here: &[bool]) {
        let (nq, first) = (self.q.len(), self.stops.len());
        let (np, nn) = (self.p.len() as u64, self.n.len() as u64);
        let mut chain = Vec::new();
        for v in 0..nq {
            if !best[v].is_finite() {
                continue;
            }
            let c = if here[v] { START } else { last[v] };
            let mut u = c;
            while u != START && stop[u as usize] < 0 {
                chain.push(u);
                u = pre[u as usize];
            }
            while let Some(u) = chain.pop() {
                let b = pre[u as usize];
                let (from, a) = if b == START { (i as u64, self.p[i]) } else { (np + b as u64, self.n[b as usize]) };
                let (z, legs) = (self.n[u as usize], &mut self.legs);
                let leg = *self.made.0.entry(from * (np + nn) + np + u as u64).or_insert_with(|| {
                    legs.push([a[0], a[1], z[0], z[1]]);
                    legs.len() as u32 - 1
                });
                let come = if b == START { -1 } else { stop[b as usize] };
                stop[u as usize] = self.stops.len() as i32;
                self.stops.push((leg, come, u));
            }
            let (from, a) = if c == START { (i as u64, self.p[i]) } else { (np + c as u64, self.n[c as usize]) };
            let (z, ends) = (self.q[v], &mut self.ends);
            let end = *self.made.1.entry(from * nq as u64 + v as u64).or_insert_with(|| {
                ends.push([a[0], a[1], z[0], z[1]]);
                ends.len() as u32 - 1
            });
            self.stand[i * nq + v] = if c == START { -1 } else { stop[c as usize] };
            self.by[i * nq + v] = end as i32;
        }
        for &(_, _, u) in &self.stops[first..] {
            stop[u as usize] = -1;
        }
    }

    fn done(&mut self) {
        self.made = Default::default();
        self.leg_boxes = self.legs.iter().map(boxed).collect();
        self.end_boxes = self.ends.iter().map(boxed).collect();
        for v in [&mut self.legs, &mut self.leg_boxes, &mut self.ends, &mut self.end_boxes] {
            v.shrink_to_fit();
        }
        self.stops.shrink_to_fit();
    }

    /// a bit a way, [p, q / 8]: what its stops and its last piece come to, by `say` (the last piece's, all its stops' together)
    fn told<'py>(&self, py: Python<'py>, turns: Hit, last: Hit, say: impl Fn(usize, usize, (bool, bool)) -> bool) -> PyResult<Option<Bound<'py, PyArray2<u8>>>> {
        let none = (false, false);
        let mut there = vec![none; self.stops.len() + 1];
        if let Some(turns) = &turns {
            for (i, (leg, come, _)) in self.stops.iter().enumerate() {
                let (a, b) = (turns[*leg as usize], if *come < 0 { none } else { there[*come as usize] });
                there[i] = (a.0 ^ b.0, a.1 || b.1);
            }
        }
        let (np, nq) = (self.p.len(), self.q.len());
        let wide = nq.div_ceil(8);
        let (mut out, mut any) = (vec![0u8; np * wide], false);
        for i in 0..np {
            for j in 0..nq {
                let by = self.by[i * nq + j];
                if by < 0 {
                    continue;
                }
                let (stand, b) = (self.stand[i * nq + j], last.as_ref().map_or(none, |l| l[by as usize]));
                let a = if stand < 0 { none } else { there[stand as usize] };
                if say(i, j, (a.0 ^ b.0, a.1 || b.1)) {
                    out[i * wide + j / 8] |= 0x80 >> (j % 8);
                    any = true;
                }
            }
        }
        if !any {
            return Ok(None);
        }
        let out = Array2::from_shape_vec((np, wide), out).map_err(|e| PyValueError::new_err(format!("{e}")))?;
        Ok(Some(out.into_pyarray(py)))
    }
}

fn hit_by(its: &[Seg], boxes: &[Seg], line: &[Seg], inside: bool) -> Hit {
    let all = box_of(line);
    let (mut any, none) = (false, (false, false));
    let hit = its
        .iter()
        .zip(boxes)
        .map(|(l, b)| {
            let h = if apart(b, &all) { none } else { gone_over_by(l, line, inside) };
            any |= h.0 || h.1;
            h
        })
        .collect();
    any.then_some(hit)
}

#[pymethods]
impl LaneTree {
    /// of ways known already, from p[i] to q[j], by one turn or straight: [(i, j, where it turns)]
    #[staticmethod]
    fn of(p: PyReadonlyArray2<f64>, q: PyReadonlyArray2<f64>, ways: Vec<(usize, usize, Option<P2>)>) -> PyResult<Self> {
        let (p, q) = (points(&p)?, points(&q)?);
        if ways.iter().any(|w| w.0 >= p.len() || w.1 >= q.len()) {
            return Err(PyValueError::new_err("LaneTree.of: no such end"));
        }
        let n = ways.iter().filter_map(|w| w.2).collect();
        let mut t = LaneTree::new(Arc::new(p), Arc::new(n), Arc::new(q));
        let mut c = 0;
        for (i, j, turn) in ways {
            let (at, b) = (i * t.q.len() + j, t.q[j]);
            let a = match turn {
                Some(v) => {
                    t.legs.push([t.p[i][0], t.p[i][1], v[0], v[1]]);
                    t.stand[at] = t.stops.len() as i32;
                    t.stops.push((t.legs.len() as u32 - 1, -1, c));
                    c += 1;
                    v
                }
                None => t.p[i],
            };
            t.by[at] = t.ends.len() as i32;
            t.ends.push([a[0], a[1], b[0], b[1]]);
        }
        t.done();
        Ok(t)
    }

    /// [x, y] the turns of the way from p to q, both ends with them; None where there is no way
    fn points<'py>(&self, py: Python<'py>, p: usize, q: usize) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        if p >= self.p.len() || q >= self.q.len() {
            return Err(PyValueError::new_err("LaneTree.points: no such way"));
        }
        let at = p * self.q.len() + q;
        if self.by[at] < 0 {
            return Ok(None);
        }
        let (mut its, mut s) = (vec![self.q[q]], self.stand[at]);
        while s >= 0 {
            let (_, come, c) = self.stops[s as usize];
            its.push(self.n[c as usize]);
            s = come;
        }
        its.push(self.p[p]);
        its.reverse();
        Ok(Some(table(py, &its)))
    }

    /// awx/lane_ways.Between.cross: does the way from p to q go over the line of the pieces `line`: a bit each, None where none does. `sides`: it is asked whether the two change sides
    /// (gone_over); `inside` ([p], [q]): ..of the way from a step inside its one part to a step inside the other
    #[pyo3(signature = (line, sides, inside=None))]
    fn cross<'py>(
        &self,
        py: Python<'py>,
        line: PyReadonlyArray2<f64>,
        sides: bool,
        inside: Option<(PyReadonlyArray2<f64>, PyReadonlyArray2<f64>)>,
    ) -> PyResult<Option<Bound<'py, PyArray2<u8>>>> {
        let line = segments(&line)?;
        if line.is_empty() {
            return Ok(None);
        }
        let (turns, last) = (hit_by(&self.legs, &self.leg_boxes, &line, sides), hit_by(&self.ends, &self.end_boxes, &line, sides));
        let (mut into, mut out) = (None, None);
        if let Some((a, b)) = &inside {
            let (a, b) = (points(a)?, points(b)?);
            if a.len() != self.p.len() || b.len() != self.q.len() {
                return Err(PyValueError::new_err("LaneTree.cross: a step inside for each end"));
            }
            let seg = |u: &[P2], v: &[P2]| u.iter().zip(v).map(|(u, v)| [u[0], u[1], v[0], v[1]]).collect::<Vec<Seg>>();
            let (a, b) = (seg(&a, &self.p), seg(&self.q, &b));
            let boxes = |s: &[Seg]| s.iter().map(boxed).collect::<Vec<Seg>>();
            into = hit_by(&a, &boxes(&a), &line, sides);
            out = hit_by(&b, &boxes(&b), &line, sides);
        }
        if turns.is_none() && last.is_none() && into.is_none() && out.is_none() {
            return Ok(None);            // (most lines go over none of them)
        }
        let odd = |h: &Hit, i: usize| h.as_ref().is_some_and(|h| h[i].0);
        self.told(py, turns, last, |i, j, h| (h.0 ^ odd(&into, i) ^ odd(&out, j)) || h.1)
    }

    /// Between.meets for segments: does a straight piece of the way cross one of `s` [m, 4]
    fn meets_lines<'py>(&self, py: Python<'py>, s: PyReadonlyArray2<f64>) -> PyResult<Option<Bound<'py, PyArray2<u8>>>> {
        let s = segments(&s)?;
        let all = box_of(&s);
        let boxes: Vec<Seg> = s.iter().map(boxed).collect();
        self.met(py, &all, |l, b| s.iter().zip(&boxes).any(|(s, c)| !apart(b, c) && across(l, s)))
    }

    /// ...for points: does one pass nearer one of `at` [m, 2] than its `r` [m]
    fn meets_points<'py>(&self, py: Python<'py>, at: PyReadonlyArray2<f64>, r: PyReadonlyArray1<f64>) -> PyResult<Option<Bound<'py, PyArray2<u8>>>> {
        let (at, r) = (points(&at)?, r.as_array().to_vec());
        if at.len() != r.len() {
            return Err(PyValueError::new_err("LaneTree.meets_points: a distance for each"));
        }
        let round: Vec<Seg> = at.iter().zip(&r).map(|(p, r)| [p[0] - r, p[1] - r, p[0] + r, p[1] + r]).collect();
        self.met(py, &box_of(&round), |l, _| {
            at.iter().zip(&r).any(|(p, r)| {
                let (d, a) = ([l[2] - l[0], l[3] - l[1]], [p[0] - l[0], p[1] - l[1]]);
                let n = d[0] * d[0] + d[1] * d[1];
                let t = ((a[0] * d[0] + a[1] * d[1]) / if n > 1e-18 { n } else { 1e-18 }).clamp(0.0, 1.0);
                let (u, v) = (a[0] - t * d[0], a[1] - t * d[1]);
                (u * u + v * v).sqrt() < *r
            })
        })
    }

    /// Between.passes: [p, q] how many of the boxes `marks` the way passes through; of two with no way what the straight does
    fn passes<'py>(&self, py: Python<'py>, marks: Vec<Seg>) -> PyResult<Bound<'py, PyArray2<i16>>> {
        let (np, nq, w) = (self.p.len(), self.q.len(), marks.len().div_ceil(64).max(1));
        let on = |s: &Seg, e: f64, out: &mut [u64]| {
            let (x, y) = ((s[0].min(s[2]), s[0].max(s[2])), (s[1].min(s[3]), s[1].max(s[3])));
            for (m, b) in marks.iter().enumerate() {
                if x.0 <= b[2] + ROUND && x.1 >= b[0] - ROUND && y.0 <= b[3] + ROUND && y.1 >= b[1] - ROUND && passes([s[0], s[1]], [s[2], s[3]], b, e) {
                    out[m / 64] |= 1 << (m % 64);
                }
            }
        };
        let of = |its: &[Seg], e: f64| {
            let mut got = vec![0u64; its.len() * w];
            for (s, out) in its.iter().zip(got.chunks_exact_mut(w)) {
                on(s, e, out);
            }
            got
        };
        let (legs, ends) = (of(&self.legs, 0.0), of(&self.ends, 1e-6));
        let mut there = vec![0u64; self.stops.len() * w];
        for (i, (leg, come, _)) in self.stops.iter().enumerate() {
            for k in 0..w {
                there[i * w + k] = legs[*leg as usize * w + k] | if *come < 0 { 0 } else { there[*come as usize * w + k] };
            }
        }
        let (mut out, mut own) = (vec![0i16; np * nq], vec![0u64; w]);
        for i in 0..np {
            for j in 0..nq {
                let (stand, by) = (self.stand[i * nq + j], self.by[i * nq + j]);
                if by < 0 {
                    let (a, b) = (self.p[i], self.q[j]);
                    own.fill(0);
                    on(&[a[0], a[1], b[0], b[1]], 1e-6, &mut own);
                } else {
                    for (k, o) in own.iter_mut().enumerate() {
                        *o = ends[by as usize * w + k] | if stand < 0 { 0 } else { there[stand as usize * w + k] };
                    }
                }
                out[i * nq + j] = own.iter().map(|o| o.count_ones()).sum::<u32>() as i16;
            }
        }
        Ok(Array2::from_shape_vec((np, nq), out).map_err(|e| PyValueError::new_err(format!("{e}")))?.into_pyarray(py))
    }
}

impl LaneTree {
    fn met<'py>(&self, py: Python<'py>, all: &Seg, hit: impl Fn(&Seg, &Seg) -> bool) -> PyResult<Option<Bound<'py, PyArray2<u8>>>> {
        let of = |its: &[Seg], boxes: &[Seg]| {
            let mut any = false;
            let got = its
                .iter()
                .zip(boxes)
                .map(|(l, b)| {
                    let h = !apart(b, all) && hit(l, b);
                    any |= h;
                    (false, h)
                })
                .collect();
            any.then_some(got)
        };
        let (turns, last) = (of(&self.legs, &self.leg_boxes), of(&self.ends, &self.end_boxes));
        if turns.is_none() && last.is_none() {
            return Ok(None);
        }
        self.told(py, turns, last, |_, _, h| h.1)
    }
}

/// a thing that stands at some of a layer's passages: the points round it, their box, its middle, and those passages, each with the middle of what stands across it
type Stone = (Vec<P2>, Seg, P2, Vec<(i64, P2)>);

/// THE PASSAGES OF A LAYER (awx/lane_ways.Ways.passages): the straight across each, and the things that stand at them
#[pyclass]
pub struct LanePassages {
    its: Vec<Seg>,
    boxes: Vec<Seg>,
    things: Vec<Stone>,
}

#[pymethods]
impl LanePassages {
    #[new]
    fn new(its: PyReadonlyArray2<f64>, things: Vec<(PyReadonlyArray2<f64>, P2, Vec<(i64, P2)>)>) -> PyResult<Self> {
        let its = segments(&its)?;
        let things = things
            .into_iter()
            .map(|(ring, mid, at)| {
                let ring = points(&ring)?;
                let b = ring.iter().fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], |b, p| [b[0].min(p[0]), b[1].min(p[1]), b[2].max(p[0]), b[3].max(p[1])]);
                Ok((ring, b, mid, at))
            })
            .collect::<PyResult<Vec<_>>>()?;
        Ok(LanePassages { boxes: its.iter().map(boxed).collect(), its, things })
    }

    /// (those that the way by the turns `pts` goes through, in the order it comes to them; of each thing it goes round, turning nearer than `near` to it, those on whose side its straight line there
    /// passes the thing's middle)
    fn through(&self, pts: PyReadonlyArray2<f64>, near: f64) -> PyResult<(Vec<usize>, Vec<Vec<i64>>)> {
        let pts = points(&pts)?;
        let lines: Vec<Seg> = pts.windows(2).map(|w| [w[0][0], w[0][1], w[1][0], w[1][1]]).collect();
        let all = box_of(&lines);
        let some: Vec<usize> = (0..self.its.len()).filter(|&g| !apart(&self.boxes[g], &all)).collect();
        let got = lines.iter().flat_map(|l| some.iter().copied().filter(|&g| across(l, &self.its[g])).collect::<Vec<_>>()).collect();
        let mut more = Vec::new();
        if pts.len() > 2 {
            let turns = &pts[1..pts.len() - 1];
            let b = turns.iter().fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], |b, p| [b[0].min(p[0]), b[1].min(p[1]), b[2].max(p[0]), b[3].max(p[1])]);
            let b = [b[0] - near, b[1] - near, b[2] + near, b[3] + near];
            for (ring, its_box, mid, at) in &self.things {
                if !(its_box[0] <= b[2] && its_box[1] <= b[3] && its_box[2] >= b[0] && its_box[3] >= b[1]) {
                    continue;
                }
                let by = |p: &P2| ring.iter().any(|r| (r[0] - p[0]).hypot(r[1] - p[1]) < near);
                let (Some(i), Some(j)) = (turns.iter().position(by), turns.iter().rposition(by)) else { continue };
                let (u, v) = (pts[i], pts[j + 2]);
                let on: Vec<i64> = at.iter().filter(|(_, o)| across(&[u[0], u[1], v[0], v[1]], &[mid[0], mid[1], o[0], o[1]])).map(|(g, _)| *g).collect();
                if !on.is_empty() {
                    more.push(on);
                }
            }
        }
        Ok((got, more))
    }
}

/// what a whole number of vias is added up in without a rest
fn whole(w: f64) -> bool {
    w == w.trunc() && w.abs() < 1e12
}

/// one thing that costs some of the ways `w` each: where they are (a bit a way, [p, q / 8]), several tables of them where any one of them says so
type Costs<'py> = (Vec<PyReadonlyArray2<'py, u8>>, f64);
/// ...or as much as each way's place in a table says: [p, q]
type CostsEach<'py> = (PyReadonlyArray2<'py, u8>, PyReadonlyArray2<'py, f64>);

/// one_sides.Passing.least's sum: [row, q] what the ways from the starts `rows` cost by what stands across them: those to put off (`off`), then those crossed (`met`, one price, or `each`, a way's
/// own, `order` says which of the two comes next); None where nobody does. The same sums as numpy's in the same order: of what costs a whole number of vias how many there are of each price first
#[pyfunction]
pub fn ways_cost<'py>(py: Python<'py>, rows: Vec<usize>, nq: usize, off: Vec<Costs>, met: Vec<Costs>, each: Vec<CostsEach>, order: Vec<bool>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
    let bad = || PyValueError::new_err("ways_cost: the tables do not fit");
    let (most, wide) = (rows.iter().max().map_or(0, |r| r + 1), nq.div_ceil(8));
    let fits = |t: &PyReadonlyArray2<u8>| t.as_array().nrows() >= most && t.as_array().ncols() == wide && t.as_slice().is_ok();
    if off.iter().chain(&met).any(|(ts, _)| !ts.iter().all(fits)) || each.iter().any(|(t, w)| !fits(t) || w.as_array().nrows() < most || w.as_array().ncols() != nq) || order.len() != met.len() + each.len() {
        return Err(bad());
    }
    if off.iter().all(|t| t.0.is_empty()) && order.is_empty() {
        return Ok(None);
    }
    let mut c = vec![0.0f64; rows.len() * nq];
    // (each way of one of them: its place here, in order)
    fn ways(rows: &[usize], nq: usize, wide: usize, ts: &[&[u8]], mut f: impl FnMut(usize, usize, usize)) {
        for (n, &r) in rows.iter().enumerate() {
            for k in 0..wide {
                let mut b = ts.iter().fold(0u8, |b, t| b | t[r * wide + k]);
                while b != 0 {
                    let i = b.leading_zeros() as usize;
                    b &= !(0x80 >> i);
                    f(n * nq + k * 8 + i, r, k * 8 + i);
                }
            }
        }
    }
    let all_whole = off.iter().all(|t| whole(t.1));
    // {a whole price: (how many of it a way, how many tables that is)} in the order they came
    let mut tally: Vec<(f64, Vec<u8>, usize)> = Vec::new();
    for (ts, w) in &off {
        if ts.is_empty() {
            continue;
        }
        let its = ts.iter().map(|t| t.as_slice().map_err(|_| bad())).collect::<PyResult<Vec<_>>>()?;
        if all_whole || !whole(*w) {
            ways(&rows, nq, wide, &its, |at, _, _| c[at] += w);
            continue;
        }
        let k = match tally.iter().position(|t| t.0 == *w) {
            Some(k) => k,
            None => {
                tally.push((*w, vec![0; c.len()], 0));
                tally.len() - 1
            }
        };
        if tally[k].2 == 255 {
            let t = &mut tally[k];
            c.iter_mut().zip(&t.1).for_each(|(c, n)| *c += t.0 * *n as f64);
            t.1.fill(0);
            t.2 = 0;
        }
        let t = &mut tally[k];
        ways(&rows, nq, wide, &its, |at, _, _| t.1[at] += 1);
        t.2 += 1;
    }
    for (w, n, _) in &tally {
        c.iter_mut().zip(n).for_each(|(c, n)| *c += w * *n as f64);
    }
    let (mut one, mut two) = (met.iter(), each.iter());
    for own in order {
        if own {
            let (t, w) = two.next().ok_or_else(bad)?;
            let w = w.as_array();
            ways(&rows, nq, wide, &[t.as_slice().map_err(|_| bad())?], |at, p, q| c[at] += w[[p, q]]);
        } else {
            let (ts, w) = one.next().ok_or_else(bad)?;
            let its = ts.iter().map(|t| t.as_slice().map_err(|_| bad())).collect::<PyResult<Vec<_>>>()?;
            ways(&rows, nq, wide, &its, |at, _, _| c[at] += w);
        }
    }
    Ok(Some(Array2::from_shape_vec((rows.len(), nq), c).map_err(|e| PyValueError::new_err(format!("{e}")))?.into_pyarray(py)))
}

/// awx/lane_ways.distinct: the points, all below `n`, of some lists, each once and in their order
#[pyfunction]
pub fn distinct<'py>(py: Python<'py>, some: Vec<PyReadonlyArray1<i64>>, n: usize) -> PyResult<Bound<'py, PyArray1<i64>>> {
    let its: Vec<_> = some.iter().map(|a| a.as_array()).collect();
    let mut marks = Marks::new(n);
    for a in &its {
        for &c in a {
            marks.put(c)?;
        }
    }
    Ok(marks.take().into_pyarray(py))
}

thread_local! {
    /// (a bit a point, all of them off between two calls)
    static MARKS: std::cell::RefCell<Vec<u64>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// points marked, each once, and given back in their order
pub struct Marks {
    on: Vec<u64>,
    n: usize,
    low: usize,
    high: usize,
}

impl Marks {
    pub fn new(n: usize) -> Self {
        let mut on = MARKS.with(|m| std::mem::take(&mut *m.borrow_mut()));
        if on.len() < n.div_ceil(64) {
            on.resize(n.div_ceil(64), 0);
        }
        Marks { on, n, low: usize::MAX, high: 0 }
    }

    #[inline(always)]
    pub fn put(&mut self, c: i64) -> PyResult<()> {
        if c as u64 >= self.n as u64 {
            return Err(PyValueError::new_err("a point past the last one"));
        }
        let w = c as usize / 64;
        self.on[w] |= 1 << (c % 64);
        self.low = self.low.min(w);
        self.high = self.high.max(w);
        Ok(())
    }

    /// every point from a to b, b itself not
    pub fn stretch(&mut self, a: i64, b: i64) -> PyResult<()> {
        if a < 0 || b as u64 > self.n as u64 || a >= b {
            return Err(PyValueError::new_err("a stretch past the last point"));
        }
        let (i, j) = (a as usize / 64, (b - 1) as usize / 64);
        for w in i..=j {
            let (lo, hi) = (if w == i { a % 64 } else { 0 }, if w == j { (b - 1) % 64 } else { 63 });
            self.on[w] |= u64::MAX << lo & u64::MAX >> (63 - hi);
        }
        self.low = self.low.min(i);
        self.high = self.high.max(j);
        Ok(())
    }

    pub fn has(&self, c: i64) -> bool {
        c >= 0 && (c as usize) < self.n && self.on[c as usize / 64] >> (c % 64) & 1 != 0
    }

    /// those marked, in their order, none of them marked any more
    pub fn take(&mut self) -> Vec<i64> {
        if self.low == usize::MAX {
            return Vec::new();
        }
        let its = &mut self.on[self.low..=self.high];
        let mut got = Vec::with_capacity(its.iter().map(|w| w.count_ones() as usize).sum());
        for (k, w) in its.iter_mut().enumerate() {
            let mut m = std::mem::take(w);
            while m != 0 {
                got.push(((self.low + k) * 64) as i64 + m.trailing_zeros() as i64);
                m &= m - 1;
            }
        }
        (self.low, self.high) = (usize::MAX, 0);
        got
    }
}

impl Drop for Marks {
    fn drop(&mut self) {
        if self.low != usize::MAX {
            self.on[self.low..=self.high].fill(0);
        }
        MARKS.with(|m| *m.borrow_mut() = std::mem::take(&mut self.on));
    }
}

/// this file's part of the module
pub fn add(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<LaneGround>()?;
    m.add_class::<LaneTree>()?;
    m.add_class::<LanePassages>()?;
    m.add_function(wrap_pyfunction!(lines_across, m)?)?;
    m.add_function(wrap_pyfunction!(stands_across, m)?)?;
    m.add_function(wrap_pyfunction!(gone_over, m)?)?;
    m.add_function(wrap_pyfunction!(ways_cost, m)?)?;
    m.add_function(wrap_pyfunction!(distinct, m)?)?;
    Ok(())
}
