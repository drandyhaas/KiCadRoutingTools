//! The tables of the search for a group's ends (awx/one_search.py's `Side`): where on a part's lattice another's copper may not stand
//! beside a track or a via, of copper on the lattice's own points (`Footing`) and of copper beside them (`cast`).
//!
//! What a point is and what may not stand beside what is Python's to say (one_sides.read_array); each list comes back as `distinct`
//! gives it, every point once and in its order.

use crate::lane_ways::Marks;
use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray1, PyArray2, PyArrayMethods, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use rustc_hash::FxHashMap;

type Points<'py> = (Bound<'py, PyArray1<i64>>, Bound<'py, PyArray1<i64>>);

/// the lines of a lattice along one axis: in their order, or the other way round, or neither
struct Lines {
    at: Vec<f64>,
    order: Option<bool>,
}

impl Lines {
    fn new(a: &PyReadonlyArray1<f64>) -> Self {
        let at: Vec<f64> = a.as_array().iter().copied().collect();
        let order = if at.windows(2).all(|w| w[0] <= w[1]) {
            Some(true)
        } else if at.windows(2).all(|w| w[0] >= w[1]) {
            Some(false)
        } else {
            None
        };
        Lines { at, order }
    }

    /// those no farther than r from v: one stretch of them, or all of them where they stand in no order
    fn near(&self, v: f64, r: f64) -> std::ops::Range<usize> {
        let (lo, hi) = (v - r, v + r);
        match self.order {
            Some(true) => self.at.partition_point(|a| *a < lo)..self.at.partition_point(|a| *a <= hi),
            Some(false) => self.at.partition_point(|a| *a > hi)..self.at.partition_point(|a| *a >= lo),
            None => 0..self.at.len(),
        }
    }
}

/// the points of the lattice `x` by `y` nearer than `r` to (px, py), marked from `base` on (one_search.round_points)
fn round(marks: &mut Marks, base: i64, x: &Lines, y: &Lines, px: f64, py: f64, r: f64) -> PyResult<()> {
    let (nj, lim) = (y.at.len() as i64, r - 1e-9);
    let (is, js) = (x.near(px, r), y.near(py, r));
    for i in is {
        let dx = x.at[i] - px;
        let near = |j: usize| dx.hypot(y.at[j] - py) < lim;
        if y.order.is_none() {
            for j in js.clone().filter(|&j| near(j)) {
                marks.put(base + i as i64 * nj + j as i64)?;
            }
            continue;
        }
        // (the farther along the line the farther off: from either end inwards to the first that is near)
        let (mut a, mut b) = (js.start, js.end);
        while a < b && !near(a) {
            a += 1;
        }
        while a < b && !near(b - 1) {
            b -= 1;
        }
        if a < b {
            marks.stretch(base + i as i64 * nj + a as i64, base + i as i64 * nj + b as i64)?;
        }
    }
    Ok(())
}

/// one_search.Side.cast: (the points [row * n + c] shut to a foreign track, the points [c] shut to a foreign via) on a lattice of lines `x` by `y` with `na` rows, by copper that does not stand
/// on its points: `runs` [(a track's row there, how near another track may come, how near a via, the points it passes)], and `via` (x, y, [how near a track may come, by row], how near a via)
#[pyfunction]
#[pyo3(signature = (x, y, na, runs, via=None))]
#[allow(clippy::type_complexity)]
pub fn cast<'py>(
    py: Python<'py>,
    x: PyReadonlyArray1<f64>,
    y: PyReadonlyArray1<f64>,
    na: usize,
    runs: Vec<(usize, f64, f64, PyReadonlyArray2<f64>)>,
    via: Option<(f64, f64, Vec<f64>, f64)>,
) -> PyResult<Points<'py>> {
    let (x, y) = (Lines::new(&x), Lines::new(&y));
    let n = x.at.len() * y.at.len();
    let (mut st, mut sv) = (Marks::new(na * n), Marks::new(n));
    for (row, track, near, its) in &runs {
        let its = its.as_array();
        if its.ncols() != 2 || *row >= na {
            return Err(PyValueError::new_err("cast: points of two numbers, on a row there is"));
        }
        for p in its.rows() {
            round(&mut st, (row * n) as i64, &x, &y, p[0], p[1], *track)?;
            round(&mut sv, 0, &x, &y, p[0], p[1], *near)?;
        }
    }
    if let Some((px, py_, rs, r)) = &via {
        if rs.len() != na {
            return Err(PyValueError::new_err("cast: how near a track may come to the via, by row"));
        }
        for (row, r) in rs.iter().enumerate() {
            round(&mut st, (row * n) as i64, &x, &y, *px, *py_, *r)?;
        }
        round(&mut sv, 0, &x, &y, *px, *py_, *r)?;
    }
    Ok((st.take().into_pyarray(py), sv.take().into_pyarray(py)))
}

/// (the ways a step goes: one_search.WAYS)
const WAYS: [(i64, i64); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];

/// offsets (di, dj), by a point's class
type Offsets = Vec<Vec<(i64, i64)>>;

/// WHAT MAY NOT STAND BESIDE WHAT on a part's lattice: a track's points, a via's (one_search.Side: tt, tv, vv, push, rim ..)
#[pyclass]
pub struct Footing {
    ni: i64,
    nj: i64,
    na: usize,
    cls: Vec<u32>,
    tt: Vec<Offsets>,
    tv: Vec<Offsets>,
    vv: Offsets,
    push: FxHashMap<usize, Vec<i64>>,
    rim: FxHashMap<i64, Vec<i64>>,
    rim_v: FxHashMap<i64, Vec<i64>>,
    v_rim: FxHashMap<i64, Vec<i64>>,
}

impl Footing {
    fn off(&self, marks: &mut Marks, base: i64, c: i64, tabs: &Offsets) -> PyResult<()> {
        let k = if tabs.len() == 1 { 0 } else { self.cls[c as usize] as usize };
        let (i, j) = (c / self.nj, c % self.nj);
        for &(a, b) in tabs.get(k).into_iter().flatten() {
            let (i, j) = (i + a, j + b);
            if i >= 0 && i < self.ni && j >= 0 && j < self.nj {
                marks.put(base + i * self.nj + j)?;
            }
        }
        Ok(())
    }

    fn mark(&self, st: &mut Marks, sv: &mut Marks, tracks: &[(usize, i64)], via: Option<i64>) -> PyResult<()> {
        let n = self.ni * self.nj;
        if tracks.iter().any(|&(r, c)| r >= self.na || c < 0 || c >= n) || via.is_some_and(|v| v < 0 || v >= n) {
            return Err(PyValueError::new_err("Footing: no such point"));
        }
        for &(r, c) in tracks {
            let base = r as i64 * n;
            self.off(st, base, c, &self.tt[r])?;
            for q in self.rim.get(&c).into_iter().flatten() {
                st.put(base + q)?;
            }
            for q in self.rim_v.get(&c).into_iter().flatten() {
                sv.put(*q)?;
            }
            self.off(sv, 0, c, &self.tv[r])?;
            if let Some(bits) = self.push.get(&r) {
                for (b, (i, j)) in WAYS.iter().enumerate() {
                    if bits[c as usize] >> b & 1 != 0 {
                        sv.put(c - i * self.nj - j)?;
                    }
                }
            }
        }
        if let Some(v) = via {
            for r in 0..self.na {
                let base = r as i64 * n;
                self.off(st, base, v, &self.tv[r])?;
                for q in self.v_rim.get(&v).into_iter().flatten() {
                    st.put(base + q)?;
                }
                if let Some(bits) = self.push.get(&r) {
                    for (b, (i, j)) in WAYS.iter().enumerate() {
                        let q = v + i * self.nj + j;
                        if q >= 0 && q < n && bits[q as usize] >> b & 1 != 0 {
                            st.put(base + q)?;
                        }
                    }
                }
            }
            self.off(sv, 0, v, &self.vv)?;
        }
        Ok(())
    }
}

#[pymethods]
impl Footing {
    #[new]
    #[allow(clippy::too_many_arguments)]
    fn new(
        ni: i64,
        nj: i64,
        cls: PyReadonlyArray1<i64>,
        tt: Vec<Offsets>,
        tv: Vec<Offsets>,
        vv: Offsets,
        push: FxHashMap<usize, Vec<i64>>,
        rim: FxHashMap<i64, Vec<i64>>,
        rim_v: FxHashMap<i64, Vec<i64>>,
        v_rim: FxHashMap<i64, Vec<i64>>,
    ) -> PyResult<Self> {
        let cls: Vec<u32> = cls.as_array().iter().map(|c| *c as u32).collect();
        let n = (ni * nj) as usize;
        if cls.len() != n || tt.len() != tv.len() || push.values().any(|b| b.len() != n) || push.keys().any(|r| *r >= tt.len()) {
            return Err(PyValueError::new_err("Footing: the tables do not fit"));
        }
        Ok(Footing { ni, nj, na: tt.len(), cls, tt, tv, vv, push, rim, rim_v, v_rim })
    }

    /// one_search.Side.shadow: (the points [row * n + c] shut to a foreign track, the points [c] shut to a foreign via) by `tracks` [(row, c)] and the via at `via`
    #[pyo3(signature = (tracks, via=None))]
    fn shadow<'py>(&self, py: Python<'py>, tracks: Vec<(usize, i64)>, via: Option<i64>) -> PyResult<Points<'py>> {
        let n = (self.ni * self.nj) as usize;
        let (mut st, mut sv) = (Marks::new(self.na * n), Marks::new(n));
        self.mark(&mut st, &mut sv, &tracks, via)?;
        Ok((st.take().into_pyarray(py), sv.take().into_pyarray(py)))
    }

    /// one_search.Side.in_shadow: whether a point of the track `its`, or a via at `v`, stands in the shadow of `tracks` and `via`
    #[pyo3(signature = (tracks, via, its, v=None))]
    fn in_shadow(&self, tracks: Vec<(usize, i64)>, via: Option<i64>, its: Vec<(usize, i64)>, v: Option<i64>) -> PyResult<bool> {
        let n = (self.ni * self.nj) as usize;
        let (mut st, mut sv) = (Marks::new(self.na * n), Marks::new(n));
        self.mark(&mut st, &mut sv, &tracks, via)?;
        Ok(its.iter().any(|&(r, c)| st.has(r as i64 * n as i64 + c)) || v.is_some_and(|v| sv.has(v)))
    }
}

/// WHAT STANDS ON A SIDE, COUNTED (one_search.Side): how many foreign shadows lie on each point and what they weigh, the same where a way enters one alone, by way, and where a via stands in one
/// and the track to it does not -- and that again for a track that comes to a via on another row than the pads' (`row`). The tables are Python's own
#[pyclass]
pub struct SideCounts {
    ni: usize,
    nj: usize,
    na: usize,
    tracks: (Py<PyArray1<i32>>, Py<PyArray1<f64>>),
    vias: (Py<PyArray1<i32>>, Py<PyArray1<f64>>),
    entered: (Py<PyArray2<i32>>, Py<PyArray2<f64>>),
    alone: Vec<(usize, Py<PyArray1<i32>>, Py<PyArray1<f64>>)>,
}

impl SideCounts {
    /// the shadow `st` [row * n + c], `sv` [c] counted `s` times more, and heavier by `by`
    fn count(&self, py: Python, st: &[i64], sv: &[i64], s: i32, by: f64) -> PyResult<()> {
        let bad = || PyValueError::new_err("SideCounts: the tables do not fit");
        let (n, nj) = (self.ni * self.nj, self.nj);
        let mut on = Marks::new(self.na * n);
        for x in st {
            on.put(*x)?;
        }
        if sv.iter().any(|c| *c < 0 || *c as usize >= n) {
            return Err(bad());
        }
        {
            let (mut c, mut p) = (self.tracks.0.bind(py).readwrite(), self.tracks.1.bind(py).readwrite());
            let (mut e, mut w) = (self.entered.0.bind(py).readwrite(), self.entered.1.bind(py).readwrite());
            let (c, p, e, w) = (c.as_slice_mut()?, p.as_slice_mut()?, e.as_slice_mut()?, w.as_slice_mut()?);
            let m = self.na * n;
            if c.len() != m || p.len() != m || e.len() != 4 * m || w.len() != 4 * m {
                return Err(bad());
            }
            for x in st.iter().map(|x| *x as usize) {
                c[x] += s;
                p[x] += by;
                let (i, j) = (x % n / nj, x % nj);
                // (a step comes into the shadow where the point before it stands in none of it)
                let before = [(i > 0, x.wrapping_sub(nj)), (i + 1 < self.ni, x + nj), (j > 0, x.wrapping_sub(1)), (j + 1 < nj, x + 1)];
                for (k, (is, q)) in before.into_iter().enumerate() {
                    if !(is && on.has(q as i64)) {
                        e[k * m + x] += s;
                        w[k * m + x] += by;
                    }
                }
            }
        }
        let (mut c, mut p) = (self.vias.0.bind(py).readwrite(), self.vias.1.bind(py).readwrite());
        let (c, p) = (c.as_slice_mut()?, p.as_slice_mut()?);
        if c.len() != n || p.len() != n {
            return Err(bad());
        }
        for x in sv {
            c[*x as usize] += s;
            p[*x as usize] += by;
        }
        for (r, c, p) in &self.alone {
            let (mut c, mut p) = (c.bind(py).readwrite(), p.bind(py).readwrite());
            let (c, p) = (c.as_slice_mut()?, p.as_slice_mut()?);
            if c.len() != n || p.len() != n {
                return Err(bad());
            }
            for x in sv.iter().filter(|x| !on.has((r * n) as i64 + **x)) {
                c[*x as usize] += s;
                p[*x as usize] += by;
            }
        }
        Ok(())
    }
}

#[pymethods]
impl SideCounts {
    #[new]
    #[allow(clippy::too_many_arguments)]
    fn new(
        ni: usize,
        nj: usize,
        na: usize,
        tracks: (Py<PyArray1<i32>>, Py<PyArray1<f64>>),
        vias: (Py<PyArray1<i32>>, Py<PyArray1<f64>>),
        entered: (Py<PyArray2<i32>>, Py<PyArray2<f64>>),
        alone: (Py<PyArray1<i32>>, Py<PyArray1<f64>>),
    ) -> Self {
        SideCounts { ni, nj, na, tracks, vias, entered, alone: vec![(0, alone.0, alone.1)] }
    }

    /// tracks come to vias on row r here too
    fn row(&mut self, r: usize, many: Py<PyArray1<i32>>, weight: Py<PyArray1<f64>>) -> PyResult<()> {
        if r >= self.na {
            return Err(PyValueError::new_err("SideCounts: no such row"));
        }
        self.alone.push((r, many, weight));
        Ok(())
    }

    /// the shadow (`st`, `sv`) laid on (`s` 1) at weight p, or taken off (-1)
    fn lay(&self, py: Python, st: PyReadonlyArray1<i64>, sv: PyReadonlyArray1<i64>, s: i32, p: f64) -> PyResult<()> {
        self.count(py, st.as_slice()?, sv.as_slice()?, s, s as f64 * p)
    }

    /// the shadow (`st`, `sv`), which stands, weighs `by` more
    fn weigh(&self, py: Python, st: PyReadonlyArray1<i64>, sv: PyReadonlyArray1<i64>, by: f64) -> PyResult<()> {
        self.count(py, st.as_slice()?, sv.as_slice()?, 0, by)
    }
}

/// one_search.Search.maps: [point] `price` x `unit` where somebody stands (`many`), nothing where nobody does
#[pyfunction]
pub fn stood_on<'py>(py: Python<'py>, many: PyReadonlyArray1<i32>, price: PyReadonlyArray1<f64>, unit: f64) -> PyResult<Bound<'py, PyArray1<f64>>> {
    let (many, price) = (many.as_slice()?, price.as_slice()?);
    if many.len() != price.len() {
        return Err(PyValueError::new_err("stood_on: a price for each point"));
    }
    Ok(many.iter().zip(price).map(|(n, p)| if *n > 0 { p * unit } else { 0.0 }).collect::<Vec<f64>>().into_pyarray(py))
}

/// one_matched.Drawn.low: what every way from the places of `a` to those of `b` owes by its length, in vias. A way: its `run` between them by `unit`, then by `fast`, `more` one after the other, and `a`, `b` by what
/// a mm costs there (`by`); how far it reaches: that and its run by one of its `tracks`. What is owed: between the lengths `at` from `owed` to the next, past the last by `slope`, and `price` for each mm that it reaches
/// short of `most`. The sums in the order numpy made them in
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn owed_by_length<'py>(py: Python<'py>, run: PyReadonlyArray2<f64>, unit: f64, fast: f64, more: [f64; 3], a: PyReadonlyArray1<f64>, b: PyReadonlyArray1<f64>, by: (f64, f64), tracks: f64, at: PyReadonlyArray1<f64>,
                           owed: PyReadonlyArray1<f64>, slope: f64, price: f64, most: f64) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let (run, a, b, at, owed) = (run.as_array(), a.as_array(), b.as_array(), at.as_slice()?, owed.as_slice()?);
    if run.nrows() != a.len() || run.ncols() != b.len() || at.len() != owed.len() || at.is_empty() {
        return Err(PyValueError::new_err("owed_by_length: the tables do not fit"));
    }
    let last = at.len() - 1;
    let slopes: Vec<f64> = (0..last).map(|j| (owed[j + 1] - owed[j]) / (at[j + 1] - at[j])).collect();
    let (b, mut j) = (b.iter().map(|b| by.1 * b).collect::<Vec<f64>>(), 0usize);
    let mut out = Vec::with_capacity(run.len());
    for (row, a) in run.rows().into_iter().zip(a) {
        let a = by.0 * a;
        for (r, b) in row.iter().zip(&b) {
            let mid = r / unit * fast;
            let mm = mid + more[0] + more[1] + more[2] + (a + b);
            let between = if mm > at[last] {
                owed[last]
            } else if mm < at[0] {
                owed[0]
            } else {
                while j < last && mm >= at[j + 1] {
                    j += 1;
                }
                while mm < at[j] {
                    j -= 1;
                }
                // (numpy's own compiler makes one operation of the two on this processor: the last digit is its)
                if j == last || at[j] == mm {
                    owed[j]
                } else if cfg!(target_arch = "aarch64") {
                    slopes[j].mul_add(mm - at[j], owed[j])
                } else {
                    slopes[j] * (mm - at[j]) + owed[j]
                }
            };
            out.push(between + (mm - at[last]).max(0.0) * slope + price * (most - (mm + mid / tracks)).max(0.0));
        }
    }
    Ok(Array2::from_shape_vec((run.nrows(), run.ncols()), out).map_err(|e| PyValueError::new_err(format!("{e}")))?.into_pyarray(py))
}

/// this file's part of the module
pub fn add(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<Footing>()?;
    m.add_class::<SideCounts>()?;
    m.add_function(wrap_pyfunction!(cast, m)?)?;
    m.add_function(wrap_pyfunction!(stood_on, m)?)?;
    m.add_function(wrap_pyfunction!(owed_by_length, m)?)?;
    Ok(())
}
