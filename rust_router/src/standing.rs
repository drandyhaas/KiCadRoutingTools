//! What stands on a board's layers, each thing by its own shape (awx/round_room.py's `Beside`): how much nearer a lane's
//! middle could stand to what is nearest, below nothing where none may.
//!
//! The same sums as the Python's own (`Beside.far`, `Outline._off`, pairs.pad_distance), value by value and in the same order,
//! so that an answer is the same to the last bit whoever asks: a whole list of points at once (`Standing.spare`), a field of
//! them a tenth of a millimetre apart (`field`), or one point that a sight line passes (`lane_ways.rs`).

use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray2, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

/// (farther off than this nobody is looked for: round_room.Beside.spare)
const NOBODY: f64 = 9.0;

/// one piece of copper, or a hole: a box of half sizes hx, hy turned by (c, s), its corners round
pub struct Thing {
    x: f64,
    y: f64,
    hx: f64,
    hy: f64,
    c: f64,
    s: f64,
    round: f64,
    more: f64,
    pub on: u64,
}

impl Thing {
    /// how far (x, y) stands past its copper, or how deep in it (pairs.pad_distance), less the lane's `bar` and what it asks more; None: no less than `most`
    #[inline(always)]
    fn spare(&self, x: f64, y: f64, bar: f64, most: f64) -> Option<f64> {
        let (dx, dy) = (x - self.x, y - self.y);
        let (u, v) = (dx * self.c + dy * self.s, dy * self.c - dx * self.s);
        let (qx, qy) = (u.abs() - (self.hx - self.round), v.abs() - (self.hy - self.round));
        let m = if qy > qx { qy } else { qx };
        // (no corner's distance is less than the greater of its two sides)
        if ((m - self.round) - bar) - self.more >= most {
            return None;
        }
        let (a, b) = (if qx > 0.0 { qx } else { 0.0 }, if qy > 0.0 { qy } else { 0.0 });
        let h = if b == 0.0 {
            a
        } else if a == 0.0 {
            b
        } else {
            a.hypot(b)
        };
        Some(((h + if m < 0.0 { m } else { 0.0 }) - self.round - bar) - self.more)
    }

    /// the half sizes of the box on the board's axes round its copper
    fn extent(&self) -> (f64, f64) {
        (self.hx * self.c.abs() + self.hy * self.s.abs(), self.hx * self.s.abs() + self.hy * self.c.abs())
    }
}

/// a closed outline with its holes: [x, y, dx, dy, its length squared] of each edge
pub struct Outline {
    edges: Vec<[f64; 5]>,
    pub lo: [f64; 2],
    pub hi: [f64; 2],
}

impl Outline {
    fn new(a: &PyReadonlyArray2<f64>, d: &PyReadonlyArray2<f64>) -> PyResult<Self> {
        let (a, d) = (a.as_array(), d.as_array());
        if a.ncols() != 2 || a.raw_dim() != d.raw_dim() || a.nrows() == 0 {
            return Err(PyValueError::new_err("an outline's corners and its edges do not fit"));
        }
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        let edges = a
            .rows()
            .into_iter()
            .zip(d.rows())
            .map(|(p, w)| {
                for k in 0..2 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
                let n = w[0] * w[0] + w[1] * w[1];
                [p[0], p[1], w[0], w[1], if n > 1e-18 { n } else { 1e-18 }]
            })
            .collect();
        Ok(Outline { edges, lo, hi })
    }

    /// how far off it a point stands, below nothing inside: an odd number of its edges cross the way out to the right
    pub fn off(&self, x: f64, y: f64) -> f64 {
        let (mut low, mut inside) = (f64::INFINITY, false);
        for &[x0, y0, dx, dy, n] in &self.edges {
            let (u, v) = (x - x0, y - y0);
            let t = (u * dx + v * dy) / n;
            let t = if t < 0.0 { 0.0 } else if t > 1.0 { 1.0 } else { t };
            let (p, q) = (u - t * dx, v - t * dy);
            let d = p * p + q * q;
            if d < low {
                low = d;
            }
            if dy != 0.0 && (v < 0.0) != (v - dy < 0.0) && u < v * dx / dy {
                inside = !inside;
            }
        }
        if inside {
            -low.sqrt()
        } else {
            low.sqrt()
        }
    }
}

/// a closed area no lane's, and how far off it one keeps, on the layers of the mask
pub struct Area {
    pub line: Outline,
    pub off: f64,
    pub on: u64,
}

/// everything that stands there (round_room.Beside): `bar` how far off copper a lane's middle keeps
#[pyclass]
pub struct Standing {
    pub things: Vec<Thing>,
    pub areas: Vec<Area>,
    pub rim: Option<(Outline, f64)>,
    pub bar: f64,
    pub layers: usize,
}

fn mask(on: impl Iterator<Item = bool>) -> u64 {
    on.enumerate().fold(0, |m, (i, b)| m | (b as u64) << i)
}

/// an outline as Python holds it: (its corners, the edge from each to the next, how far off it a lane keeps, the layers it lies on)
type Closed<'py> = (PyReadonlyArray2<'py, f64>, PyReadonlyArray2<'py, f64>, f64, PyReadonlyArray1<'py, bool>);

#[pymethods]
impl Standing {
    /// `at` [thing, 7] x, y, half x, half y, cos, sin, corner radius; `more` [thing] what it asks beyond the clearance; `on` [thing, layer]; `areas`; `rim` the board's outline
    #[new]
    fn new(
        at: PyReadonlyArray2<f64>,
        more: PyReadonlyArray1<f64>,
        on: PyReadonlyArray2<bool>,
        bar: f64,
        areas: Vec<Closed>,
        rim: Option<(PyReadonlyArray2<f64>, PyReadonlyArray2<f64>, f64)>,
    ) -> PyResult<Self> {
        let (at, more, on) = (at.as_array(), more.as_array(), on.as_array());
        if at.ncols() != 7 || more.len() != at.nrows() || on.nrows() != at.nrows() || on.ncols() > 64 {
            return Err(PyValueError::new_err("Standing: the tables do not fit"));
        }
        let things = at
            .rows()
            .into_iter()
            .zip(more)
            .zip(on.rows())
            .map(|((a, m), on)| Thing {
                x: a[0],
                y: a[1],
                hx: a[2],
                hy: a[3],
                c: a[4],
                s: a[5],
                round: a[6],
                more: *m,
                on: mask(on.iter().copied()),
            })
            .collect();
        let areas = areas
            .iter()
            .map(|(a, d, off, on)| Ok(Area { line: Outline::new(a, d)?, off: *off, on: mask(on.as_array().iter().copied()) }))
            .collect::<PyResult<Vec<_>>>()?;
        let rim = match &rim {
            Some((a, d, off)) => Some((Outline::new(a, d)?, *off)),
            None => None,
        };
        Ok(Standing { things, areas, rim, bar, layers: on.ncols() })
    }

    /// round_room.Beside.spare: ([point, layer] how much nearer a lane's middle could stand, [the same] to what: a thing's place in the list, an area's after them, the
    /// board's edge after those; -1: nothing near)
    #[allow(clippy::type_complexity)]
    fn spare<'py>(&self, py: Python<'py>, q: PyReadonlyArray2<f64>) -> PyResult<(Bound<'py, PyArray2<f64>>, Bound<'py, PyArray2<i64>>)> {
        let q = q.as_array();
        if q.ncols() != 2 {
            return Err(PyValueError::new_err("Standing.spare: points of two numbers"));
        }
        let (n, nl) = (q.nrows(), self.layers);
        let (mut best, mut who) = (vec![NOBODY; n * nl], vec![-1i64; n * nl]);
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in q.rows() {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let near: Vec<usize> = (0..self.things.len())
            .filter(|&i| {
                let t = &self.things[i];
                let r = t.hx.hypot(t.hy) + self.bar + t.more + 0.3;
                t.x + r > lo[0] && t.x - r < hi[0] && t.y + r > lo[1] && t.y - r < hi[1]
            })
            .collect();
        let areas: Vec<usize> = (0..self.areas.len())
            .filter(|&i| {
                let a = &self.areas[i];
                (0..2).all(|k| a.line.lo[k] - a.off < hi[k] && a.line.hi[k] + a.off > lo[k])
            })
            .collect();
        let (things, whole) = (self.things.len(), if nl == 64 { u64::MAX } else { (1u64 << nl) - 1 });
        for ((p, best), who) in q.rows().into_iter().zip(best.chunks_exact_mut(nl.max(1))).zip(who.chunks_exact_mut(nl.max(1))) {
            let mut take = |d: f64, on: u64, name: usize| {
                let mut m = on;
                while m != 0 {
                    let l = m.trailing_zeros() as usize;
                    m &= m - 1;
                    if d < best[l] {
                        best[l] = d;
                        who[l] = name as i64;
                    }
                }
                best.iter().fold(f64::NEG_INFINITY, |a, b| if *b > a { *b } else { a })
            };
            let mut most = NOBODY;
            for &i in &near {
                let t = &self.things[i];
                if let Some(d) = t.spare(p[0], p[1], self.bar, most) {
                    most = take(d, t.on, i);
                }
            }
            for &i in &areas {
                let a = &self.areas[i];
                take(a.line.off(p[0], p[1]) - a.off, a.on, things + i);
            }
            if let Some((rim, off)) = &self.rim {
                take(-rim.off(p[0], p[1]) - off, whole, things + self.areas.len());
            }
        }
        let shape = |e| PyValueError::new_err(format!("Standing.spare: {e}"));
        Ok((
            Array2::from_shape_vec((n, nl), best).map_err(shape)?.into_pyarray(py),
            Array2::from_shape_vec((n, nl), who).map_err(shape)?.into_pyarray(py),
        ))
    }
}

/// the points lo + step * (i, j), n[0] by n[1] of them, line by line of i
#[derive(Clone, Copy)]
pub struct Lattice {
    pub lo: [f64; 2],
    pub step: f64,
    pub n: [usize; 2],
}

impl Lattice {
    #[inline(always)]
    fn at(&self, k: usize, i: usize) -> f64 {
        self.lo[k] + self.step * i as f64
    }

    /// the lines of axis k within [a, b], and one to either side
    fn lines(&self, k: usize, a: f64, b: f64) -> std::ops::Range<usize> {
        let to = |v: f64| ((v - self.lo[k]) / self.step).clamp(0.0, self.n[k] as f64);
        let (i, j) = ((to(a).floor() - 1.0).max(0.0) as usize, (to(b).ceil() + 2.0) as usize);
        i..j.min(self.n[k]).max(i)
    }
}

/// (a field is read so many of its lines at a time: an area or a thing stands near some of them or not)
const LINES: usize = 16;

impl Standing {
    /// `spare` of every point of a lattice, no more than `far`, a table a layer: lane_ways.Ways' field
    pub fn field(&self, l: Lattice, far: f64) -> Vec<Vec<f32>> {
        let (w, whole) = (l.n[1], l.n[0] * l.n[1]);
        let mut got = vec![vec![far as f32; whole]; self.layers];
        let mut put = |c: usize, on: u64, d: f64| {
            let (mut m, d) = (on, d as f32);
            while m != 0 {
                let f = &mut got[m.trailing_zeros() as usize][c];
                m &= m - 1;
                if d < *f {
                    *f = d;
                }
            }
        };
        for t in &self.things {
            // (its points with less than `far` to spare: within so much of its box, line by line of x the stretch of y that comes that near)
            let r = self.bar + t.more + far + 1e-6;
            let (ex, _) = t.extent();
            for i in l.lines(0, t.x - ex - r, t.x + ex + r) {
                let x = l.at(0, i);
                let dx = x - t.x;
                let (mut a, mut b) = (f64::NEG_INFINITY, f64::INFINITY);
                // |dy c - dx s| <= hy + r, |dx c + dy s| <= hx + r
                for (c, at, h) in [(t.c, dx * t.s, t.hy + r), (t.s, -dx * t.c, t.hx + r)] {
                    if c.abs() > 1e-9 {
                        let (p, q) = ((at - h) / c, (at + h) / c);
                        a = a.max(p.min(q));
                        b = b.min(p.max(q));
                    }
                }
                if a > b {
                    continue;
                }
                for j in l.lines(1, t.y + a, t.y + b) {
                    if let Some(d) = t.spare(x, l.at(1, j), self.bar, far) {
                        put(i * w + j, t.on, d);
                    }
                }
            }
        }
        for a in &self.areas {
            let (lo, hi) = ([0, 1].map(|k| a.line.lo[k] - a.off), [0, 1].map(|k| a.line.hi[k] + a.off));
            if !(lo[1] < l.at(1, l.n[1] - 1) && hi[1] > l.at(1, 0)) {
                continue;
            }
            for first in (0..l.n[0]).step_by(LINES) {
                let last = (first + LINES).min(l.n[0]);
                if !(lo[0] < l.at(0, last - 1) && hi[0] > l.at(0, first)) {
                    continue;
                }
                let its = l.lines(0, lo[0] - far, hi[0] + far);
                for i in first.max(its.start)..last.min(its.end) {
                    for j in l.lines(1, lo[1] - far, hi[1] + far) {
                        let d = a.line.off(l.at(0, i), l.at(1, j)) - a.off;
                        if d < far {
                            put(i * w + j, a.on, d);
                        }
                    }
                }
            }
        }
        if let Some((rim, off)) = &self.rim {
            // (deep inside the board the edge says nothing: told of eight points by eight at once)
            let every = if self.layers == 64 { u64::MAX } else { (1u64 << self.layers) - 1 };
            let half = 3.5 * l.step;
            for i0 in (0..l.n[0]).step_by(8) {
                for j0 in (0..l.n[1]).step_by(8) {
                    if rim.off(l.at(0, i0) + half, l.at(1, j0) + half) < -(far + off + half * 1.5) {
                        continue;
                    }
                    for i in i0..(i0 + 8).min(l.n[0]) {
                        for j in j0..(j0 + 8).min(l.n[1]) {
                            let d = -rim.off(l.at(0, i), l.at(1, j)) - off;
                            if d < far {
                                put(i * w + j, every, d);
                            }
                        }
                    }
                }
            }
        }
        got
    }
}

/// what stands near each square of a board, so that one point is asked of a few things alone
pub struct Nearby {
    lo: [f64; 2],
    n: [usize; 2],
    first: Vec<u32>,
    which: Vec<u32>,
    areas: Vec<Vec<u32>>,
    rim: Vec<bool>,
}

const SQUARE: f64 = 1.0;

impl Nearby {
    /// of what stands within a lane's reach of the lattice `l`
    pub fn new(s: &Standing, l: Lattice) -> Self {
        let lo = [0, 1].map(|k| l.lo[k] - SQUARE);
        let n = [0, 1].map(|k| ((l.step * l.n[k] as f64 + 2.0 * SQUARE) / SQUARE).ceil() as usize + 1);
        let squares = |k: usize, a: f64, b: f64| {
            let to = |v: f64| ((v - lo[k]) / SQUARE).floor().clamp(0.0, n[k] as f64);
            to(a) as usize..(to(b) as usize + 1).min(n[k])
        };
        let boxes: Vec<_> = s
            .things
            .iter()
            .map(|t| {
                let ((ex, ey), r) = (t.extent(), s.bar + t.more + 1e-6);
                (squares(0, t.x - ex - r, t.x + ex + r), squares(1, t.y - ey - r, t.y + ey + r))
            })
            .collect();
        let mut first = vec![0u32; n[0] * n[1] + 1];
        for (a, b) in &boxes {
            for i in a.clone() {
                for j in b.clone() {
                    first[i * n[1] + j + 1] += 1;
                }
            }
        }
        for c in 0..n[0] * n[1] {
            first[c + 1] += first[c];
        }
        let (mut which, mut next) = (vec![0u32; first[n[0] * n[1]] as usize], first.clone());
        for (t, (a, b)) in boxes.iter().enumerate() {
            for i in a.clone() {
                for j in b.clone() {
                    let c = &mut next[i * n[1] + j];
                    which[*c as usize] = t as u32;
                    *c += 1;
                }
            }
        }
        let mut areas = vec![Vec::new(); n[0] * n[1]];
        for (k, a) in s.areas.iter().enumerate() {
            for i in squares(0, a.line.lo[0] - a.off - 1e-6, a.line.hi[0] + a.off + 1e-6) {
                for j in squares(1, a.line.lo[1] - a.off - 1e-6, a.line.hi[1] + a.off + 1e-6) {
                    areas[i * n[1] + j].push(k as u32);
                }
            }
        }
        let rim = (0..n[0] * n[1])
            .map(|c| {
                s.rim.as_ref().is_some_and(|(rim, off)| {
                    let (x, y) = (lo[0] + SQUARE * ((c / n[1]) as f64 + 0.5), lo[1] + SQUARE * ((c % n[1]) as f64 + 0.5));
                    rim.off(x, y) > -(off + SQUARE)
                })
            })
            .collect();
        Nearby { lo, n, first, which, areas, rim }
    }

    /// whether `Standing.spare` is less than `least` (no more than nothing) at (x, y) on layer l
    pub fn nearer(&self, s: &Standing, x: f64, y: f64, l: usize, least: f64) -> bool {
        let at = |v: f64, k: usize| (((v - self.lo[k]) / SQUARE).floor().max(0.0) as usize).min(self.n[k] - 1);
        let c = at(x, 0) * self.n[1] + at(y, 1);
        let bit = 1u64 << l;
        self.which[self.first[c] as usize..self.first[c + 1] as usize].iter().any(|&t| {
            let t = &s.things[t as usize];
            t.on & bit != 0 && t.spare(x, y, s.bar, least).is_some_and(|d| d < least)
        }) || self.areas[c].iter().any(|&a| {
            let a = &s.areas[a as usize];
            a.on & bit != 0 && a.line.off(x, y) - a.off < least
        }) || self.rim[c] && s.rim.as_ref().is_some_and(|(rim, off)| -rim.off(x, y) - off < least)
    }
}
