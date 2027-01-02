//! HOW FAR A TRACK STANDS FROM THE OTHER COPPER OF A LAYER, for the passes that draw, move or widen tracks after the router.
//!
//! The copper comes as columns, a row for each item, and is kept by place: `TrackRows` the tracks and vias of a layer (and the vias alone, and
//! the drilled holes: each a line with a half width), `PadRows` its pads, each a rectangle with rounded corners, `EdgeLines` the board's
//! outline. A question is a straight piece of track and the net it is of. What an item asks over the clearance the caller holds
//! (`asks`: a net class's, a pad's own, a rule's) is taken off its distance, so that the caller compares with one number.
//!
//! THE NUMBERS ARE THOSE OF THE PYTHON THEY TAKE THE PLACE OF, to the last bit: a track is measured at points 0.02 mm apart, each
//! expression in the same order, C's `hypot` as numpy's. What differs is how many items are asked: the nearest first, and none whose
//! exact distance is past the best that was found.

use numpy::{IntoPyArray, PyArray1, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use rustc_hash::FxHashMap;

/// (mm) the side of a cell of the index by place, at the least: where the rows are few for their ground it is larger, so that there are no more than SHARE cells for a
/// row (a lone outline round a board had a hundred thousand)
const CELL: f64 = 1.0;
const SHARE: f64 = 16.0;
/// (mm) how far copper is looked for at the most: no caller asks about more
const FAR: f64 = 5.0;
/// (mm) the steps in which it is looked for
const RINGS: [f64; 3] = [0.35, 1.4, FAR];
/// (mm) what a bound may be off by: far more than the last digits of any of these numbers
const SLACK: f64 = 1e-9;

#[derive(Clone, Copy)]
struct Bounds {
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
}

impl Bounds {
    fn of(x1: f64, y1: f64, x2: f64, y2: f64, by: f64) -> Bounds {
        Bounds { x0: x1.min(x2) - by, y0: y1.min(y2) - by, x1: x1.max(x2) + by, y1: y1.max(y2) + by }
    }

    #[inline]
    fn meets(&self, o: &Bounds) -> bool {
        self.x1 >= o.x0 && self.x0 <= o.x1 && self.y1 >= o.y0 && self.y0 <= o.y1
    }
}

/// Rows by place: the rows that stand in each cell of a grid, one after the other
struct Places {
    cell: f64,
    x0: f64,
    y0: f64,
    nx: i64,
    ny: i64,
    from: Vec<u32>,
    rows: Vec<u32>,
    /// of each row the question it was last met in
    met: Vec<u32>,
    question: u32,
}

impl Places {
    /// `line`: of a row the two ends of its middle line, where it stands in the cells along that alone
    fn new(boxes: &[Bounds], line: impl Fn(usize) -> Option<(f64, f64, f64, f64, f64)>) -> Places {
        let mut p = Places { cell: CELL, x0: 0.0, y0: 0.0, nx: 0, ny: 0, from: vec![0], rows: vec![], met: vec![0; boxes.len()], question: 0 };
        if boxes.is_empty() {
            return p;
        }
        let mut all = boxes[0];
        for b in boxes {
            all = Bounds { x0: all.x0.min(b.x0), y0: all.y0.min(b.y0), x1: all.x1.max(b.x1), y1: all.y1.max(b.y1) };
        }
        (p.x0, p.y0) = (all.x0, all.y0);
        p.cell = CELL.max(((all.x1 - all.x0) * (all.y1 - all.y0) / (SHARE * (boxes.len() as f64 + 4.0))).sqrt());
        let cell = p.cell;
        (p.nx, p.ny) = (((all.x1 - all.x0) / cell) as i64 + 1, ((all.y1 - all.y0) / cell) as i64 + 1);
        let mut at: Vec<(u32, u32)> = Vec::with_capacity(boxes.len() * 4);
        for (k, b) in boxes.iter().enumerate() {
            let (i0, i1, j0, j1) = p.cells(b);
            // (only a line that is long both ways leaves cells of its box out: a wide hole fills its own)
            let slanted = if i1 - i0 > 2 && j1 - j0 > 2 { line(k).filter(|l| (l.2 - l.0).abs() > cell && (l.3 - l.1).abs() > cell) } else { None };
            for i in i0..=i1 {
                let (mut from, mut to) = (j0, j1);
                if let Some((ax, ay, bx, by, half)) = slanted {
                    // (a column's cells are those the line goes through in it, its half width either side)
                    let (left, right) = (p.x0 + i as f64 * cell - half - SLACK, p.x0 + (i + 1) as f64 * cell + half + SLACK);
                    let up = (by - ay) / (bx - ax);
                    let (lo, hi) = (ax.min(bx).max(left), ax.max(bx).min(right));
                    let (u, v) = (ay + (lo - ax) * up, ay + (hi - ax) * up);
                    from = from.max(((u.min(v) - half - p.y0) / cell - 1e-6).floor() as i64);
                    to = to.min(((u.max(v) + half - p.y0) / cell + 1e-6).floor() as i64);
                }
                for j in from..=to {
                    at.push(((i * p.ny + j) as u32, k as u32));
                }
            }
        }
        p.from = vec![0; (p.nx * p.ny) as usize + 1];
        for &(c, _) in &at {
            p.from[c as usize + 1] += 1;
        }
        for c in 0..(p.nx * p.ny) as usize {
            p.from[c + 1] += p.from[c];
        }
        let mut next = p.from.clone();
        p.rows = vec![0; at.len()];
        for (c, k) in at {
            p.rows[next[c as usize] as usize] = k;
            next[c as usize] += 1;
        }
        p
    }

    /// the cells under a box: columns from, to, rows from, to
    fn cells(&self, b: &Bounds) -> (i64, i64, i64, i64) {
        let cell = |v: f64, of: f64, n: i64| (((v - of) / self.cell).floor() as i64).clamp(0, n - 1);
        (cell(b.x0, self.x0, self.nx), cell(b.x1, self.x0, self.nx), cell(b.y0, self.y0, self.ny), cell(b.y1, self.y0, self.ny))
    }

    /// Each row in a cell under `b`, once
    fn each(&mut self, b: &Bounds, mut f: impl FnMut(usize)) {
        if self.nx == 0 {
            return;
        }
        self.question = self.question.wrapping_add(1);
        if self.question == 0 {
            self.met.fill(0);
            self.question = 1;
        }
        let (i0, i1, j0, j1) = self.cells(b);
        for i in i0..=i1 {
            let (a, z) = (self.from[(i * self.ny + j0) as usize] as usize, self.from[(i * self.ny + j1) as usize + 1] as usize);
            for &k in &self.rows[a..z] {
                if self.met[k as usize] != self.question {
                    self.met[k as usize] = self.question;
                    f(k as usize);
                }
            }
        }
    }
}

/// numpy's clip(v, 0, 1)
#[inline]
fn unit(v: f64) -> f64 {
    if v < 0.0 {
        0.0
    } else if v > 1.0 {
        1.0
    } else {
        v
    }
}

/// From a point to a line between two points
#[inline]
fn to_line(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let (dx, dy) = (bx - ax, by - ay);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { unit(((px - ax) * dx + (py - ay) * dy) / l2) } else { 0.0 };
    (px - (ax + t * dx)).hypot(py - (ay + t * dy))
}

/// Between two straight lines: 0 where they cross, else from an end of one to the other
fn between(x1: f64, y1: f64, x2: f64, y2: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let d = to_line(x1, y1, ax, ay, bx, by).min(to_line(x2, y2, ax, ay, bx, by)).min(to_line(ax, ay, x1, y1, x2, y2)).min(to_line(bx, by, x1, y1, x2, y2));
    let (ux, uy, vx, vy) = (x2 - x1, y2 - y1, bx - ax, by - ay);
    let c1 = ux * (ay - y1) - uy * (ax - x1);
    let c2 = ux * (by - y1) - uy * (bx - x1);
    let c3 = vx * (y1 - ay) - vy * (x1 - ax);
    let c4 = vx * (y2 - ay) - vy * (x2 - ax);
    if c1 * c2 < 0.0 && c3 * c4 < 0.0 {
        0.0
    } else {
        d
    }
}

/// The points at which a piece of track is measured: numpy's linspace(0, 1, n + 1) along it, n points for each 0.02 mm
struct Points {
    x1: f64,
    y1: f64,
    dx: f64,
    dy: f64,
    step: f64,
    n: usize,
}

impl Points {
    fn along(x1: f64, y1: f64, x2: f64, y2: f64) -> Points {
        let n = ((exact_hypot(x2 - x1, y2 - y1) / 0.02) as i64 + 1).max(2) as usize;
        Points { x1, y1, dx: x2 - x1, dy: y2 - y1, step: 1.0 / n as f64, n }
    }

    #[inline]
    fn at(&self, k: usize) -> (f64, f64) {
        let t = if k == self.n { 1.0 } else { k as f64 * self.step };
        (self.x1 + self.dx * t, self.y1 + self.dy * t)
    }

    /// The least of `hypot(x, y)` over the points, x and y what `of` makes of each. (Most are seen to be no nearer without the root.)
    #[inline]
    fn least(&self, of: impl Fn(f64, f64) -> (f64, f64)) -> f64 {
        let (mut best, mut past) = (f64::INFINITY, f64::INFINITY);
        for k in 0..=self.n {
            let (px, py) = self.at(k);
            let (x, y) = of(px, py);
            if x * x + y * y <= past {
                let d = x.hypot(y);
                if d < best {
                    best = d;
                    past = d * d * (1.0 + 1e-12) + 1e-280;
                }
            }
        }
        best
    }
}

/// Python's `math.hypot` of two numbers: the root rounded rightly (C's is a last bit off now and then)
pub fn exact_hypot(x: f64, y: f64) -> f64 {
    let (x, y) = (x.abs().max(y.abs()), x.abs().min(y.abs()));
    if x == 0.0 || !x.is_finite() || !y.is_finite() {
        return x.hypot(y);
    }
    let scale = 2f64.powi(-(x.log2().floor() as i32) - 1);
    let (a, b) = (x * scale, y * scale);
    let h = (a * a + b * b).sqrt();
    // (what h * h is off by, its own rounding and that of the squares with it)
    let (aa, bb, hh) = (a * a, b * b, h * h);
    let off = ((aa - hh) + bb) + (a.mul_add(a, -aa) + b.mul_add(b, -bb) - h.mul_add(h, -hh));
    (h + off / (2.0 * h)) / scale
}

/// What an item asks over the clearance that is held: nothing, a number for each net id, or one for each row
enum Asks<'a> {
    Nothing,
    OfNet(&'a [f64]),
    OfRow(&'a [f64]),
}

/// ...as it is handed over: the numbers, and the largest of them
type Asked<'py> = Option<(PyReadonlyArray1<'py, f64>, f64)>;

impl Asks<'_> {
    #[inline]
    fn of(&self, row: usize, net: i64) -> f64 {
        match self {
            Asks::Nothing => 0.0,
            Asks::OfNet(its) => its.get(net as usize).copied().unwrap_or(0.0),
            Asks::OfRow(its) => its[row],
        }
    }
}

/// The least that `swept` says of any row that is asked. `near(how far, its rows)` hands over the rows within a distance, each with the least it can be;
/// past that distance nothing is nearer than it, less `most`. Where `need` is given the answer is right below it, and else some number that is no less.
fn nearest(need: Option<f64>, most: f64, mut near: impl FnMut(f64, &mut Vec<(f64, u32)>), mut swept: impl FnMut(usize) -> f64) -> f64 {
    let (mut rows, mut best) = (Vec::new(), 1e9f64);
    for (k, &ring) in RINGS.iter().enumerate() {
        let (ring, last) = match need {
            Some(n) => ((n + most).clamp(0.0, FAR) + SLACK, true),
            None => (ring, k + 1 == RINGS.len()),
        };
        rows.clear();
        near(ring, &mut rows);
        best = 1e9;
        if !rows.is_empty() {
            let first = rows.iter().copied().min_by(|a, b| a.0.total_cmp(&b.0)).unwrap().1;
            best = swept(first as usize);
            for &(least, row) in &rows {
                if row != first && least <= best + SLACK && need.map_or(true, |n| least < n + SLACK) {
                    best = best.min(swept(row as usize));
                }
            }
        }
        if last || best <= ring - most {
            break;
        }
    }
    best
}

fn same_lengths(n: usize, its: &[usize]) -> PyResult<()> {
    if its.iter().any(|&k| k != n) {
        return Err(PyValueError::new_err("the columns are of different lengths"));
    }
    Ok(())
}

/// The tracks and vias of a layer, or any lines with a half width: a row's net, the ends of its middle line, and half its width
#[pyclass]
pub struct TrackRows {
    net: Vec<i64>,
    line: Vec<(f64, f64, f64, f64)>,
    half: Vec<f64>,
    bounds: Vec<Bounds>,
    at: Places,
    /// {a row of a part's own copper: the nets that may lie on it}
    lifted: FxHashMap<u32, Vec<i64>>,
    /// vias alone: each is its middle
    dots: bool,
}

impl TrackRows {
    fn foreign(&self, k: usize, net: i64, too: Option<i64>) -> bool {
        self.net[k] != net && Some(self.net[k]) != too
    }

    /// copper of a part that the net may lie on
    fn lifted(&self, k: usize, net: i64) -> bool {
        !self.lifted.is_empty() && self.lifted.get(&(k as u32)).is_some_and(|its| its.contains(&net))
    }

    /// between a track and a row's edge
    fn off(&self, k: usize, x1: f64, y1: f64, x2: f64, y2: f64) -> f64 {
        let (ax, ay, bx, by) = self.line[k];
        (if self.dots { to_line(ax, ay, x1, y1, x2, y2) } else { between(x1, y1, x2, y2, ax, ay, bx, by) }) - self.half[k]
    }

    /// what the points of a piece of track say of a row, its half width and what it asks taken off
    fn swept(&self, points: &Points, k: usize, asks: Option<f64>) -> f64 {
        let (ax, ay, bx, by) = self.line[k];
        let (abx, aby) = (bx - ax, by - ay);
        let l2 = abx * abx + aby * aby;
        let d = points.least(|px, py| {
            let t = if l2 > 0.0 { unit(((px - ax) * abx + (py - ay) * aby) / l2) } else { 0.0 };
            (px - (ax + t * abx), py - (ay + t * aby))
        }) - self.half[k];
        match asks {
            Some(a) => d - a,
            None => d,
        }
    }
}

#[pymethods]
impl TrackRows {
    /// `lifted`: [(a row, the nets it is no foreign copper to)]; `dots`: the rows are vias, or round holes
    #[new]
    #[pyo3(signature = (net, x1, y1, x2, y2, half, lifted=vec![], dots=false))]
    #[allow(clippy::too_many_arguments)]
    fn new(net: PyReadonlyArray1<i64>, x1: PyReadonlyArray1<f64>, y1: PyReadonlyArray1<f64>, x2: PyReadonlyArray1<f64>, y2: PyReadonlyArray1<f64>,
           half: PyReadonlyArray1<f64>, lifted: Vec<(u32, Vec<i64>)>, dots: bool) -> PyResult<Self> {
        let net = net.as_array().to_vec();
        let (x1, y1, x2, y2, half) = (x1.as_array(), y1.as_array(), x2.as_array(), y2.as_array(), half.as_array());
        same_lengths(net.len(), &[x1.len(), y1.len(), x2.len(), y2.len(), half.len()])?;
        let line: Vec<_> = (0..net.len()).map(|k| (x1[k], y1[k], x2[k], y2[k])).collect();
        let half = half.to_vec();
        let bounds: Vec<_> = line.iter().zip(&half).map(|(l, &h)| Bounds::of(l.0, l.1, l.2, l.3, h)).collect();
        let at = Places::new(&bounds, |k| Some((line[k].0, line[k].1, line[k].2, line[k].3, half[k])));
        Ok(TrackRows { net, line, half, bounds, at, lifted: lifted.into_iter().collect(), dots })
    }

    /// The rows, rising, whose box comes within `far` mm of the box round a piece of track, but those of the net itself, of the net `too`, and, unless
    /// `lifted_too`, those lifted for the net
    #[pyo3(signature = (net, x1, y1, x2, y2, far, too=None, lifted_too=false))]
    #[allow(clippy::too_many_arguments)]
    fn near<'py>(&mut self, py: Python<'py>, net: i64, x1: f64, y1: f64, x2: f64, y2: f64, far: f64, too: Option<i64>, lifted_too: bool)
                 -> Bound<'py, PyArray1<i64>> {
        let window = Bounds::of(x1, y1, x2, y2, far);
        let (mut at, mut out) = (std::mem::replace(&mut self.at, Places::new(&[], |_| None)), vec![]);
        at.each(&window, |k| {
            if self.bounds[k].meets(&window) && self.foreign(k, net, too) && (lifted_too || !self.lifted(k, net)) {
                out.push(k as i64);
            }
        });
        self.at = at;
        out.sort_unstable();
        out.into_pyarray(py)
    }

    /// From the middle line of a piece of track to the nearest edge of another net's copper, 1e9 where none is near: measured at points along it, or
    /// (`exact`) between the two lines. `asks`: what each net asks over the clearance held, by its id, or (`by_row`) each row. `need`: who only asks
    /// whether it is less than that hears a right number below it and any other else.
    #[pyo3(signature = (net, x1, y1, x2, y2, asks=None, need=None, exact=false, too=None, by_row=false))]
    #[allow(clippy::too_many_arguments)]
    fn least(&mut self, net: i64, x1: f64, y1: f64, x2: f64, y2: f64, asks: Asked, need: Option<f64>, exact: bool, too: Option<i64>, by_row: bool)
             -> PyResult<f64> {
        let (some, most) = (asks.is_some(), asks.as_ref().map_or(0.0, |a| a.1));
        let asks = match &asks {
            Some(a) if by_row => Asks::OfRow(a.0.as_slice()?),
            Some(a) => Asks::OfNet(a.0.as_slice()?),
            None => Asks::Nothing,
        };
        if let Asks::OfRow(a) = asks {
            same_lengths(self.net.len(), &[a.len()])?;
        }
        let points = Points::along(x1, y1, x2, y2);
        let mut at = std::mem::replace(&mut self.at, Places::new(&[], |_| None));
        let its = &*self;
        let got = nearest(need, most, |ring, rows| {
            let window = Bounds::of(x1, y1, x2, y2, ring);
            at.each(&window, |k| {
                if its.bounds[k].meets(&window) && its.foreign(k, net, too) && !its.lifted(k, net) {
                    rows.push((its.off(k, x1, y1, x2, y2) - asks.of(k, its.net[k]), k as u32));
                }
            });
        }, |k| {
            let more = some.then(|| asks.of(k, its.net[k]));
            if exact {
                let d = its.off(k, x1, y1, x2, y2);
                return more.map_or(d, |a| d - a);
            }
            its.swept(&points, k, more)
        });
        self.at = at;
        Ok(got)
    }

    /// `least` of the rows `rows` alone, `asks` what each of those asks (or None)
    #[pyo3(signature = (rows, asks, x1, y1, x2, y2, exact=false))]
    #[allow(clippy::too_many_arguments)]
    fn least_of(&self, rows: PyReadonlyArray1<i64>, asks: Option<PyReadonlyArray1<f64>>, x1: f64, y1: f64, x2: f64, y2: f64, exact: bool) -> PyResult<f64> {
        let (rows, points, mut best) = (rows.as_slice()?, Points::along(x1, y1, x2, y2), 1e9f64);
        let asks = asks.as_ref().map(|a| a.as_slice()).transpose()?;
        same_lengths(rows.len(), &[asks.map_or(rows.len(), |a| a.len())])?;
        let bound = |k: usize, i: usize| self.off(k, x1, y1, x2, y2) - asks.map_or(0.0, |a| a[i]);
        let mut its: Vec<(f64, usize, usize)> = rows.iter().enumerate().map(|(i, &k)| (bound(k as usize, i), i, k as usize)).collect();
        its.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        for (least, i, k) in its {
            if exact {
                return Ok(least);
            }
            if least > best + SLACK {
                break;
            }
            best = best.min(self.swept(&points, k, asks.map(|a| a[i])));
        }
        Ok(best)
    }
}

/// The pads of a layer, each a rectangle with rounded corners: a row's net, its middle, half its sides, the radius of its corners, the cosine and sine of
/// its turn, and half the sides of the box round it
#[pyclass]
pub struct PadRows {
    net: Vec<i64>,
    /// (x, y, half the sides less the radius, the radius, cosine, sine)
    pad: Vec<[f64; 7]>,
    bounds: Vec<Bounds>,
    at: Places,
}

impl PadRows {
    fn swept(&self, points: &Points, k: usize, asks: Option<f64>) -> f64 {
        let [cx, cy, ix, iy, r, c, s] = self.pad[k];
        let d = points.least(|px, py| {
            let (dx, dy) = (px - cx, py - cy);
            (((dx * c + dy * s).abs() - ix).max(0.0), ((-dx * s + dy * c).abs() - iy).max(0.0))
        }) - r;
        match asks {
            Some(a) => d - a,
            None => d,
        }
    }

    /// no point of a piece of track is nearer to the pad's edge than this
    #[inline]
    fn bound(&self, k: usize, x1: f64, y1: f64, x2: f64, y2: f64) -> f64 {
        let [cx, cy, ix, iy, r, ..] = self.pad[k];
        to_line(cx, cy, x1, y1, x2, y2) - (ix.max(0.0).hypot(iy.max(0.0)) + r)
    }
}

#[pymethods]
impl PadRows {
    #[new]
    #[allow(clippy::too_many_arguments)]
    fn new(net: PyReadonlyArray1<i64>, x: PyReadonlyArray1<f64>, y: PyReadonlyArray1<f64>, hx: PyReadonlyArray1<f64>, hy: PyReadonlyArray1<f64>,
           corner: PyReadonlyArray1<f64>, cos: PyReadonlyArray1<f64>, sin: PyReadonlyArray1<f64>, ex: PyReadonlyArray1<f64>, ey: PyReadonlyArray1<f64>)
           -> PyResult<Self> {
        let net = net.as_array().to_vec();
        let cols = [x, y, hx, hy, corner, cos, sin, ex, ey];
        let [x, y, hx, hy, r, c, s, ex, ey] = cols.each_ref().map(|a| a.as_array());
        same_lengths(net.len(), &[x.len(), y.len(), hx.len(), hy.len(), r.len(), c.len(), s.len(), ex.len(), ey.len()])?;
        let pad = (0..net.len()).map(|k| [x[k], y[k], hx[k] - r[k], hy[k] - r[k], r[k], c[k], s[k]]).collect();
        let bounds: Vec<_> = (0..net.len()).map(|k| Bounds { x0: x[k] - ex[k], y0: y[k] - ey[k], x1: x[k] + ex[k], y1: y[k] + ey[k] }).collect();
        let at = Places::new(&bounds, |_| None);
        Ok(PadRows { net, pad, bounds, at })
    }

    /// `TrackRows.near`
    #[pyo3(signature = (net, x1, y1, x2, y2, far, too=None))]
    #[allow(clippy::too_many_arguments)]
    fn near<'py>(&mut self, py: Python<'py>, net: i64, x1: f64, y1: f64, x2: f64, y2: f64, far: f64, too: Option<i64>) -> Bound<'py, PyArray1<i64>> {
        let (window, mut out) = (Bounds::of(x1, y1, x2, y2, far), vec![]);
        let (bounds, nets) = (&self.bounds, &self.net);
        self.at.each(&window, |k| {
            if bounds[k].meets(&window) && nets[k] != net && Some(nets[k]) != too {
                out.push(k as i64);
            }
        });
        out.sort_unstable();
        out.into_pyarray(py)
    }

    /// `TrackRows.least`, the track measured at points along it. `asks`: what each row asks over the clearance held, or None
    #[pyo3(signature = (net, x1, y1, x2, y2, asks=None, need=None, too=None))]
    #[allow(clippy::too_many_arguments)]
    fn least(&mut self, net: i64, x1: f64, y1: f64, x2: f64, y2: f64, asks: Asked, need: Option<f64>, too: Option<i64>) -> PyResult<f64> {
        let most = asks.as_ref().map_or(0.0, |a| a.1);
        let own = match &asks {
            Some(a) => Asks::OfRow(a.0.as_slice()?),
            None => Asks::Nothing,
        };
        same_lengths(self.net.len(), &[if let Asks::OfRow(a) = own { a.len() } else { self.net.len() }])?;
        let (points, some) = (Points::along(x1, y1, x2, y2), asks.is_some());
        let mut at = std::mem::replace(&mut self.at, Places::new(&[], |_| None));
        let its = &*self;
        let got = nearest(need, most, |ring, rows| {
            let window = Bounds::of(x1, y1, x2, y2, ring);
            at.each(&window, |k| {
                if its.bounds[k].meets(&window) && its.net[k] != net && Some(its.net[k]) != too {
                    rows.push((its.bound(k, x1, y1, x2, y2) - own.of(k, 0), k as u32));
                }
            });
        }, |k| its.swept(&points, k, some.then(|| own.of(k, 0))));
        self.at = at;
        Ok(got)
    }

    /// `TrackRows.least_of`
    #[pyo3(signature = (rows, asks, x1, y1, x2, y2))]
    fn least_of(&self, rows: PyReadonlyArray1<i64>, asks: Option<PyReadonlyArray1<f64>>, x1: f64, y1: f64, x2: f64, y2: f64) -> PyResult<f64> {
        let (rows, points, mut best) = (rows.as_slice()?, Points::along(x1, y1, x2, y2), 1e9f64);
        let asks = asks.as_ref().map(|a| a.as_slice()).transpose()?;
        same_lengths(rows.len(), &[asks.map_or(rows.len(), |a| a.len())])?;
        let mut its: Vec<(f64, usize, usize)> = rows.iter().enumerate()
            .map(|(i, &k)| (self.bound(k as usize, x1, y1, x2, y2) - asks.map_or(0.0, |a| a[i]), i, k as usize)).collect();
        its.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        for (least, i, k) in its {
            if least > best + SLACK {
                break;
            }
            best = best.min(self.swept(&points, k, asks.map(|a| a[i])));
        }
        Ok(best)
    }
}

/// Python's `v ** 2`: C's `pow`, which is not always the product rounded
pub fn squared(v: f64) -> f64 {
    extern "C" {
        fn pow(x: f64, y: f64) -> f64;
    }
    unsafe { pow(v, std::hint::black_box(2.0)) }
}

/// A side of an outline: its first end, what leads to the other, and the square of its length
type Side = (f64, f64, f64, f64, f64);

/// From a point to a side: what to take the root of, as geometry_utils.point_to_segment_distance has it, by products or by powers
#[inline]
fn off_side(px: f64, py: f64, s: &Side, square: impl Fn(f64) -> f64) -> f64 {
    let t = if s.4 < 1e-10 { 0.0 } else { unit(((px - s.0) * s.2 + (py - s.1) * s.3) / s.4) };
    square(px - (s.0 + t * s.2)) + square(py - (s.1 + t * s.3))
}

#[inline]
fn left_turn(ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64) -> bool {
    (cy - ay) * (bx - ax) > (by - ay) * (cx - ax)
}

/// From a straight piece of track to each of some others, the axes of slots and holes (single_ended_routing.py, `_seg_capsule_axis_dist`): 0 where it crosses one
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn axis_distances<'py>(py: Python<'py>, x1: f64, y1: f64, x2: f64, y2: f64, ax: PyReadonlyArray1<f64>, ay: PyReadonlyArray1<f64>, bx: PyReadonlyArray1<f64>,
                           by: PyReadonlyArray1<f64>) -> PyResult<Bound<'py, PyArray1<f64>>> {
    let (ax, ay, bx, by) = (ax.as_array(), ay.as_array(), bx.as_array(), by.as_array());
    if [ay.len(), bx.len(), by.len()] != [ax.len(); 3] {
        return Err(PyValueError::new_err("the axes' ends are of different numbers"));
    }
    let (sx, sy) = (x2 - x1, y2 - y1);
    Ok((0..ax.len()).map(|k| {
        let (ax, ay, bx, by) = (ax[k], ay[k], bx[k], by[k]);
        let (hx, hy) = (bx - ax, by - ay);
        let (o1, o2) = (sx * (ay - y1) - sy * (ax - x1), sx * (by - y1) - sy * (bx - x1));
        let (o3, o4) = (hx * (y1 - ay) - hy * (x1 - ax), hx * (y2 - ay) - hy * (x2 - ax));
        if o1 * o2 < 0.0 && o3 * o4 < 0.0 {
            return 0.0;
        }
        to_line(ax, ay, x1, y1, x2, y2).min(to_line(bx, by, x1, y1, x2, y2)).min(to_line(x1, y1, ax, ay, bx, by)).min(to_line(x2, y2, ax, ay, bx, by))
    }).collect::<Vec<_>>().into_pyarray(py))
}

/// The closed lines a board is cut along, or any polygons: how far a track stands from them, and whether a point is inside one
#[pyclass]
pub struct EdgeLines {
    rings: Vec<(Bounds, Vec<(f64, f64)>)>,
    /// each side's ends
    ends: Vec<(f64, f64, f64, f64)>,
    sides: Vec<Side>,
    bounds: Vec<Bounds>,
    at: Places,
}

#[pymethods]
impl EdgeLines {
    #[new]
    fn new(rings: Vec<Vec<(f64, f64)>>) -> Self {
        let mut ends = vec![];
        for r in &rings {
            ends.extend((0..r.len()).map(|k| (r[k].0, r[k].1, r[(k + 1) % r.len()].0, r[(k + 1) % r.len()].1)));
        }
        let sides = ends.iter().map(|&(ax, ay, bx, by)| {
            let (dx, dy) = (bx - ax, by - ay);
            (ax, ay, dx, dy, dx * dx + dy * dy)
        }).collect();
        let bounds: Vec<_> = ends.iter().map(|&(ax, ay, bx, by)| Bounds::of(ax, ay, bx, by, 0.0)).collect();
        let at = Places::new(&bounds, |k| Some((ends[k].0, ends[k].1, ends[k].2, ends[k].3, 0.0)));
        let rings = rings.into_iter().map(|r| {
            let of = |f: fn(f64, f64) -> f64, from: f64| r.iter().fold((from, from), |a, p| (f(a.0, p.0), f(a.1, p.1)));
            let (lo, hi) = (of(f64::min, f64::INFINITY), of(f64::max, f64::NEG_INFINITY));
            (Bounds { x0: lo.0, y0: lo.1, x1: hi.0, y1: hi.1 }, r)
        }).collect();
        EdgeLines { rings, ends, sides, bounds, at }
    }

    /// From a straight piece of track to the nearest of the lines; 0 where it crosses one, infinity without any
    fn distance(&mut self, x1: f64, y1: f64, x2: f64, y2: f64) -> f64 {
        self.nearest(x1, y1, x2, y2, false)
    }

    /// ...and from a point
    fn point_distance(&mut self, x: f64, y: f64) -> f64 {
        self.nearest(x, y, x, y, true)
    }

    /// Whether a point is inside one of the polygons
    fn holds(&self, x: f64, y: f64) -> bool {
        self.rings.iter().any(|r| inside(r, x, y))
    }

    /// Whether a point is inside an odd number of them: in the first and in none of the holes in it
    fn within(&self, x: f64, y: f64) -> bool {
        self.rings.iter().filter(|r| inside(r, x, y)).count() % 2 == 1
    }
}

/// Whether a point is inside a closed line, the box round it beside it
fn inside((b, r): &(Bounds, Vec<(f64, f64)>), x: f64, y: f64) -> bool {
    if y < b.y0 || y > b.y1 || x > b.x1 + SLACK {
        return false;
    }
    let Some(&(mut before)) = r.last() else {
        return false;
    };
    let mut inside = false;
    for &here in r {
        if (here.1 > y) != (before.1 > y) && x < (before.0 - here.0) * (y - here.1) / (before.1 - here.1) + here.0 {
            inside = !inside;
        }
        before = here;
    }
    inside
}

impl EdgeLines {
    fn nearest(&mut self, x1: f64, y1: f64, x2: f64, y2: f64, dot: bool) -> f64 {
        if self.sides.is_empty() {
            return f64::INFINITY;
        }
        let track: Side = (x1, y1, x2 - x1, y2 - y1, (x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
        let all = Bounds::of(x1, y1, x2, y2, 0.0);
        let whole = (self.at.nx.max(self.at.ny) as f64 + 2.0) * self.at.cell;
        let away = (self.at.x0 - all.x1).max(all.x0 - self.at.x0 - whole).max(self.at.y0 - all.y1).max(all.y0 - self.at.y0 - whole).max(0.0);
        let (mut ring, mut near) = (1.0 + away, Vec::<(f64, usize)>::new());
        let (ends, sides, bounds) = (&self.ends, &self.sides, &self.bounds);
        loop {
            let window = Bounds::of(x1, y1, x2, y2, ring);
            let (mut least, mut crossed) = (f64::INFINITY, false);
            near.clear();
            self.at.each(&window, |k| {
                if crossed || !bounds[k].meets(&window) {
                    return;
                }
                let (ax, ay, bx, by) = ends[k];
                if left_turn(x1, y1, ax, ay, bx, by) != left_turn(x2, y2, ax, ay, bx, by) && left_turn(x1, y1, x2, y2, ax, ay) != left_turn(x1, y1, x2, y2, bx, by) {
                    crossed = true;
                    return;
                }
                let by_product = |v: f64| v * v;
                let mut d = off_side(x1, y1, &sides[k], by_product);
                if !dot {
                    d = d.min(off_side(x2, y2, &sides[k], by_product)).min(off_side(ax, ay, &track, by_product)).min(off_side(bx, by, &track, by_product));
                }
                least = least.min(d);
                near.push((d, k));
            });
            if crossed {
                return 0.0;
            }
            if least.sqrt() <= ring || ring > 4.0 * (whole + away) {
                // (the nearest few by the last digits, and of those the distance as Python's own formula has it)
                let past = least + 8.0 * (f64::from_bits(least.to_bits() + 1) - least);
                return near.iter().filter(|n| n.0 <= past).map(|&(_, k)| {
                    let ((ax, ay, bx, by), d) = (ends[k], off_side(x1, y1, &sides[k], squared).sqrt());
                    if dot {
                        return d;
                    }
                    d.min(off_side(x2, y2, &sides[k], squared).sqrt()).min(off_side(ax, ay, &track, squared).sqrt()).min(off_side(bx, by, &track, squared).sqrt())
                }).fold(f64::INFINITY, f64::min);
            }
            ring *= 4.0;
        }
    }
}

/// A pad with an outline of its own: its net, its polygons, the sides of all of them by place, and the place it is anchored at with half its nominal sides
struct Drawn {
    net: i64,
    shape: EdgeLines,
    bounds: Bounds,
    anchor: (f64, f64, f64, f64),
}

impl Drawn {
    /// Of the points of a piece of track no farther than FAR from the pad's nominal box, the least distance to its copper (0 inside it); infinity without one.
    /// `near`: who asks for no more than that hears a right number up to it, and any other else
    fn swept(&mut self, points: &Points, near: f64) -> f64 {
        let (gx, gy, hx, hy) = self.anchor;
        let of_it: Vec<(f64, f64)> = (0..=points.n).map(|k| points.at(k)).filter(|p| (p.0 - gx).abs() <= FAR + hx && (p.1 - gy).abs() <= FAR + hy).collect();
        let (Some(&a), Some(&b)) = (of_it.first(), of_it.last()) else {
            return f64::INFINITY;
        };
        if self.shape.holds(a.0, a.1) {
            return 0.0;
        }
        let line = Bounds::of(a.0, a.1, b.0, b.1, 0.0);
        let (ends, sides, bounds) = (&self.shape.ends, &self.shape.sides, &self.shape.bounds);
        let (mut ring, mut its) = (if near.is_finite() { near.max(0.0) + SLACK } else { RINGS[0] }, Vec::<usize>::new());
        loop {
            let window = Bounds { x0: line.x0 - ring, y0: line.y0 - ring, x1: line.x1 + ring, y1: line.y1 + ring };
            let mut crossed = false;
            its.clear();
            self.shape.at.each(&window, |k| {
                if bounds[k].meets(&window) {
                    let (px, py, qx, qy) = ends[k];
                    crossed |= between(a.0, a.1, b.0, b.1, px, py, qx, qy) <= SLACK;
                    its.push(k);
                }
            });
            if crossed && of_it.iter().any(|p| self.shape.holds(p.0, p.1)) {
                return 0.0;
            }
            let least = of_it.iter().flat_map(|&(x, y)| its.iter().map(move |&k| off_side(x, y, &sides[k], |v| v * v))).fold(f64::INFINITY, f64::min).sqrt();
            if least <= ring || near.is_finite() || ring > 4.0 * (FAR + hx + hy) + line.x1 - line.x0 + line.y1 - line.y0 {
                return least;
            }
            ring *= 4.0;
        }
    }

    /// From one point, by Python's own formula
    fn from_point(&mut self, x: f64, y: f64) -> f64 {
        let (gx, gy, hx, hy) = self.anchor;
        if (x - gx).abs() > FAR + hx || (y - gy).abs() > FAR + hy {
            f64::INFINITY
        } else if self.shape.holds(x, y) {
            0.0
        } else {
            self.shape.point_distance(x, y)
        }
    }
}

/// The pads of a layer with an outline of their own
#[pyclass]
pub struct DrawnPads {
    its: Vec<Drawn>,
}

impl DrawnPads {
    fn over(&mut self, rows: impl Iterator<Item = (usize, f64)>, track: (f64, f64, f64, f64), need: Option<f64>) -> f64 {
        let (x1, y1, x2, y2) = track;
        let (points, all, mut best) = (Points::along(x1, y1, x2, y2), Bounds::of(x1, y1, x2, y2, 0.0), 1e9f64);
        for (k, ask) in rows {
            let pad = &mut self.its[k];
            // (no nearer than the boxes round the two are)
            let (dx, dy) = ((pad.bounds.x0 - all.x1).max(all.x0 - pad.bounds.x1).max(0.0), (pad.bounds.y0 - all.y1).max(all.y0 - pad.bounds.y1).max(0.0));
            let past = need.map_or(best, |n| n.min(best)) + ask;
            if dx.hypot(dy) > past + SLACK || dx.max(dy) > FAR + SLACK {
                continue;
            }
            let d = if x1 == x2 && y1 == y2 { pad.from_point(x1, y1) } else { pad.swept(&points, if past < 1e8 { past } else { f64::INFINITY }) };
            best = best.min(d - ask);
        }
        best
    }
}

#[pymethods]
impl DrawnPads {
    /// `pads`: [(its net, its polygons, the x and y it is anchored at, half its nominal width and height)]
    #[new]
    #[allow(clippy::type_complexity)]
    fn new(pads: Vec<(i64, Vec<Vec<(f64, f64)>>, (f64, f64, f64, f64))>) -> Self {
        let its = pads.into_iter().map(|(net, polygons, anchor)| {
            let corners = || polygons.iter().flatten();
            let (x, y, hx, hy) = anchor;
            let bounds = Bounds {
                x0: corners().fold(x - hx, |a, p| a.min(p.0)), y0: corners().fold(y - hy, |a, p| a.min(p.1)),
                x1: corners().fold(x + hx, |a, p| a.max(p.0)), y1: corners().fold(y + hy, |a, p| a.max(p.1)),
            };
            Drawn { net, bounds, anchor, shape: EdgeLines::new(polygons) }
        }).collect();
        DrawnPads { its }
    }

    /// The pads, rising, whose box comes within `far` mm of the box round a piece of track, but those of the net itself and of the net `too`
    #[pyo3(signature = (net, x1, y1, x2, y2, far, too=None))]
    #[allow(clippy::too_many_arguments)]
    fn near(&self, net: i64, x1: f64, y1: f64, x2: f64, y2: f64, far: f64, too: Option<i64>) -> Vec<usize> {
        let window = Bounds::of(x1, y1, x2, y2, far);
        (0..self.its.len()).filter(|&k| self.its[k].net != net && Some(self.its[k].net) != too && self.its[k].bounds.meets(&window)).collect()
    }

    /// `PadRows.least` of these. `asks`: what each asks over the clearance held
    #[pyo3(signature = (net, x1, y1, x2, y2, asks=None, need=None, too=None))]
    #[allow(clippy::too_many_arguments)]
    fn least(&mut self, net: i64, x1: f64, y1: f64, x2: f64, y2: f64, asks: Option<PyReadonlyArray1<f64>>, need: Option<f64>, too: Option<i64>) -> PyResult<f64> {
        let asks = asks.as_ref().map(|a| a.as_slice()).transpose()?;
        same_lengths(self.its.len(), &[asks.map_or(self.its.len(), |a| a.len())])?;
        let rows = self.near(net, x1, y1, x2, y2, FAR + SLACK, too);
        Ok(self.over(rows.into_iter().map(|k| (k, asks.map_or(0.0, |a| a[k]))), (x1, y1, x2, y2), need))
    }

    /// `least` of the pads `rows` alone, `asks` what each of those asks
    #[pyo3(signature = (rows, asks, x1, y1, x2, y2, need=None))]
    #[allow(clippy::too_many_arguments)]
    fn least_of(&mut self, rows: Vec<usize>, asks: Vec<f64>, x1: f64, y1: f64, x2: f64, y2: f64, need: Option<f64>) -> PyResult<f64> {
        same_lengths(rows.len(), &[asks.len()])?;
        Ok(self.over(rows.into_iter().zip(asks), (x1, y1, x2, y2), need))
    }
}

/// Whether a corner of one polygon, of those in the box from `lo` to `hi`, lies within `near` of a side of another
#[pyfunction]
fn corner_by_side(corners: PyReadonlyArray2<f64>, ring: PyReadonlyArray2<f64>, lo: (f64, f64), hi: (f64, f64), near: f64) -> bool {
    let (corners, ring) = (corners.as_array(), ring.as_array());
    let its: Vec<(f64, f64)> = corners.rows().into_iter().map(|c| (c[0], c[1])).filter(|c| c.0 >= lo.0 && c.0 <= hi.0 && c.1 >= lo.1 && c.1 <= hi.1).collect();
    let (mut a, mut b) = ((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY));
    for c in &its {
        a = (a.0.min(c.0), a.1.min(c.1));
        b = (b.0.max(c.0), b.1.max(c.1));
    }
    let n = ring.nrows();
    (0..n).any(|k| {
        let (x1, y1, x2, y2) = (ring[[k, 0]], ring[[k, 1]], ring[[(k + 1) % n, 0]], ring[[(k + 1) % n, 1]]);
        if x1.max(x2) < a.0 - near || y1.max(y2) < a.1 - near || x1.min(x2) > b.0 + near || y1.min(y2) > b.1 + near {
            return false;
        }
        let (dx, dy) = (x2 - x1, y2 - y1);
        let l2 = dx * dx + dy * dy;
        let l2 = if l2 > 0.0 { l2 } else { 1.0 };
        its.iter().any(|&(x, y)| {
            let (u, v) = (x - x1, y - y1);
            let s = unit((u * dx + v * dy) / l2);
            let (p, q) = (u - s * dx, v - s * dy);
            p * p + q * q <= near * near
        })
    })
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(corner_by_side, m)?)?;
    m.add_function(wrap_pyfunction!(axis_distances, m)?)?;
    m.add_class::<DrawnPads>()?;
    m.add_class::<TrackRows>()?;
    m.add_class::<PadRows>()?;
    m.add_class::<EdgeLines>()?;
    Ok(())
}
