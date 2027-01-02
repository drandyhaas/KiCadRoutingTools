//! The least of every kind of way and every two edge points of a gap between two parts (awx/one_search.py's `Choice`): some
//! hundred thousand pairs of places, times the kinds, of which a few rows -- all ways from one edge point -- are worked out.
//!
//! What a way costs beside its run is Python's to say, as tables or as a number for the rows that are asked; what is added up
//! here is added in the order the tables of numpy's were, so that each price is the same to the last bit, and of several as low
//! the first is taken as `argmin` takes it.

use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray1, PyArray2, PyArrayMethods, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use rustc_hash::FxHashMap;

fn bad(what: &str) -> PyErr {
    PyValueError::new_err(format!("EndsChoice: {what}"))
}

/// what a way costs beside its run, of the rows asked for: each way's own, the same for all that end at one place, or for all
#[derive(FromPyObject)]
enum More<'py> {
    Each(PyReadonlyArray2<'py, f64>),
    ByEnd(PyReadonlyArray1<'py, f64>),
    All(f64),
}

/// a lane that stands there: its place at the source, at the part, what a dive costs it (None: it cannot leave its layer), whether its gap is short, what it costs to put it off
type Stands = (f64, f64, Option<f64>, bool, f64);

/// THE LANES ACROSS WHICH A WAY GOES on its layers, by how many stand before it at either end (one_search.Gap.before_both): what each costs in its place among them
struct Crossed {
    a: Vec<f64>,
    b: Vec<f64>,
    /// (how many stand before it at the source, at the part, what it costs) in that order, those in one place as one
    cells: Vec<(u32, u32, f64)>,
    /// how many stand before each end of the part's, and how many before or on it
    before: Vec<(u32, u32)>,
    /// {how many stand before a place at the source: what all of those cost that do so before each at the part}
    rows: FxHashMap<usize, Vec<f64>>,
}

impl Crossed {
    fn new(got: Vec<(f64, f64, f64)>, ends: &[f64]) -> Option<Self> {
        if got.is_empty() {
            return None;
        }
        let sorted = |f: fn(&(f64, f64, f64)) -> f64| {
            let mut v: Vec<f64> = got.iter().map(f).collect();
            v.sort_by(f64::total_cmp);
            v
        };
        let (a, b) = (sorted(|o| o.0), sorted(|o| o.1));
        let mut cells: Vec<(u32, u32, f64)> = got.iter().map(|o| (a.partition_point(|v| *v < o.0) as u32, b.partition_point(|v| *v < o.1) as u32, o.2)).collect();
        cells.sort_by_key(|c| (c.0, c.1));
        cells.dedup_by(|next, had| {
            let same = (next.0, next.1) == (had.0, had.1);
            if same {
                had.2 += next.2;
            }
            same
        });
        let before = ends.iter().map(|v| (b.partition_point(|u| u < v) as u32, b.partition_point(|u| u <= v) as u32)).collect();
        Some(Crossed { a, b, cells, before, rows: FxHashMap::default() })
    }

    /// what all of those cost that stand before the n-th place at the source and before each at the part
    fn sums(&mut self, n: usize) {
        if self.rows.contains_key(&n) {
            return;
        }
        let mut row = vec![0.0f64; self.b.len() + 1];
        for c in self.cells.iter().take_while(|c| (c.0 as usize) < n) {
            row[c.1 as usize + 1] += c.2;
        }
        for j in 1..row.len() {
            row[j] += row[j - 1];
        }
        self.rows.insert(n, row);
    }

    /// Gap.out_of_order: what a way from `at` crosses to each end: what stands before it at the one and past it at the other. One in the very same place is neither
    fn across(&mut self, at: f64, out: &mut [f64]) {
        let (a0, a1, all) = (self.a.partition_point(|v| *v < at), self.a.partition_point(|v| *v <= at), self.a.len());
        for n in [a0, a1, all] {
            self.sums(n);
        }
        let (x, y, z) = (&self.rows[&a0], &self.rows[&all], &self.rows[&a1]);
        let whole = x[x.len() - 1];
        for (o, (b0, b1)) in out.iter_mut().zip(&self.before) {
            *o = whole - x[*b1 as usize] + y[*b0 as usize] - z[*b0 as usize];
        }
    }
}

/// one kind of way: on which layers it runs, what that costs, where it has a place for a change of layer, and what a dive costs it there
struct Kind {
    run: Vec<Py<PyArray2<f64>>>,
    beside: Vec<Option<Py<PyArray2<f64>>>>,
    free: Py<PyArray2<bool>>,
    on: Vec<usize>,
    ends: Py<PyArray1<f64>>,
    dive: f64,
    /// (the lanes across it as one that can dive, and as one that cannot: once they were asked for)
    crossed: [Option<Option<Crossed>>; 2],
}

type KindIn = (Vec<Py<PyArray2<f64>>>, Vec<Option<Py<PyArray2<f64>>>>, Py<PyArray2<bool>>, Vec<usize>, Py<PyArray1<f64>>, f64);

/// a kind's tables as they lie in numpy's memory
struct Read<'py> {
    run: Vec<PyReadonlyArray2<'py, f64>>,
    beside: Vec<Option<PyReadonlyArray2<'py, f64>>>,
    free: PyReadonlyArray2<'py, bool>,
}

impl Read<'_> {
    /// the run of a way from a to each end: of two layers the shorter
    fn runs(&self, a: usize, nb: usize, out: &mut [f64]) -> PyResult<()> {
        out.copy_from_slice(&self.run[0].as_slice()?[a * nb..(a + 1) * nb]);
        for r in &self.run[1..] {
            for (o, r) in out.iter_mut().zip(&r.as_slice()?[a * nb..(a + 1) * nb]) {
                if *r < *o {
                    *o = *r;
                }
            }
        }
        Ok(())
    }

    /// what stands beside it costs: of two layers the one where that is less
    fn along(&self, a: usize, nb: usize, out: &mut [f64]) -> PyResult<bool> {
        if self.beside.iter().all(|b| b.is_none()) {
            return Ok(false);
        }
        for (k, b) in self.beside.iter().enumerate() {
            let row = match b {
                Some(b) => Some(&b.as_slice()?[a * nb..(a + 1) * nb]),
                None => None,
            };
            for (j, o) in out.iter_mut().enumerate() {
                let v = row.map_or(0.0, |r| r[j]);
                if k == 0 || v < *o {
                    *o = v;
                }
            }
        }
        Ok(true)
    }
}

/// WHAT A LANE'S WAYS COST BY THE COST OF ITS TWO ENDS (one_search.Choice.put): the prices of the rows worked out, and of each row the least of them, or what it comes to at the least
/// (`asked`, Python's own: what has been asked by itself)
#[pyclass(dict)]
pub struct EndsPrices {
    nb: usize,
    ends: [Vec<f64>; 2],
    mate: Option<[Vec<i64>; 2]>,
    /// (the two legs of a pair change sides on the way: at a dive, for so much)
    cross: Option<Vec<f64>>,
    price: Vec<Vec<f64>>,
    /// what the prices not asked yet come to at the least more
    more: Option<Vec<Vec<f64>>>,
    least: Vec<f64>,
    added: Vec<Vec<(usize, usize, f64)>>,
}

impl EndsPrices {
    fn na(&self) -> usize {
        self.least.len() / self.added.len().max(1)
    }

    fn lowest(&mut self, at: usize) {
        self.least[at] = match &self.more {
            Some(m) => self.price[at].iter().zip(&m[at]).fold(f64::INFINITY, |a, (p, m)| a.min(p + m)),
            None => self.price[at].iter().fold(f64::INFINITY, |a, p| a.min(*p)),
        };
    }
}

#[pymethods]
impl EndsPrices {
    /// WHAT COMES NEXT: (price, kind, a, b) of the least of all as it stands, or (kind, rows) to work out first, those that could hold it and with them the nearly as good (`near`); neither: no way
    /// that costs less than `none`
    #[allow(clippy::type_complexity)]
    fn next(&self, none: f64, near: f64) -> (Option<(f64, usize, usize, usize)>, Option<(usize, Vec<usize>)>) {
        let na = self.na();
        let Some(at) = (0..self.least.len()).reduce(|a, b| if self.least[b] < self.least[a] { b } else { a }) else { return (None, None) };
        let x = self.least[at];
        if x >= none {
            return (None, None);
        }
        let (l, a) = (at / na, at % na);
        if self.price[at].is_empty() {
            let known = self.least.iter().zip(&self.price).filter(|(_, p)| !p.is_empty()).fold(f64::INFINITY, |m, (x, _)| m.min(*x));
            let upto = if known < f64::INFINITY { x.max(known) } else { x + near };
            return (None, Some((l, (0..na).filter(|a| self.price[l * na + a].is_empty() && self.least[l * na + a] <= upto).collect())));
        }
        let row = &self.price[at];
        let (mut b, mut low) = (0, f64::INFINITY);
        for (j, p) in row.iter().enumerate() {
            let v = match &self.more {
                Some(m) => p + m[at][j],
                None => *p,
            };
            if v < low {
                (b, low) = (j, v);
            }
        }
        (Some((x, l, a, b)), None)
    }

    /// every place of kind l by edge point i of end e costs `by` more than it was put at
    fn add(&mut self, l: usize, e: usize, i: usize, by: f64) -> PyResult<()> {
        let na = self.na();
        if l >= self.added.len() || i >= if e == 0 { na } else { self.nb } {
            return Err(bad("no such place"));
        }
        self.added[l].push((e, i, by));
        if e == 0 {
            let at = l * na + i;
            if self.price[at].is_empty() {
                self.least[at] += by;
            } else {
                self.price[at].iter_mut().for_each(|p| *p += by);
                self.lowest(at);
            }
        } else {
            for at in (l * na..(l + 1) * na).filter(|&at| !self.price[at].is_empty()).collect::<Vec<_>>() {
                self.price[at][i] += by;
                self.lowest(at);
            }
        }
        Ok(())
    }

    /// one way asked by itself: it costs `by` more than was known, and no more than that
    fn told(&mut self, l: usize, a: usize, b: usize, by: f64) -> PyResult<()> {
        let at = l * self.na() + a;
        if at >= self.price.len() || b >= self.price[at].len() {
            return Err(bad("no such way"));
        }
        self.price[at][b] += by;
        if let Some(m) = &mut self.more {
            m[at][b] = 0.0;
        }
        self.lowest(at);
        Ok(())
    }

    /// the rows of kind l that are worked out
    fn known_rows(&self, l: usize) -> Vec<usize> {
        let na = self.na();
        (0..na).filter(|a| !self.price[l * na + a].is_empty()).collect()
    }

    /// from here on what the prices not asked yet come to at the least is read with them (EndsChoice.over, for the rows known so far)
    fn bound(&mut self) {
        self.more.get_or_insert_with(|| vec![Vec::new(); self.price.len()]);
    }

    /// whether it is
    #[getter]
    fn bounded(&self) -> bool {
        self.more.is_some()
    }

    /// [kind, a] the least of each row, of one not worked out no more than that
    #[getter]
    fn least<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let a = Array2::from_shape_vec((self.added.len(), self.na()), self.least.clone());
        Ok(a.map_err(|e| bad(&e.to_string()))?.into_pyarray(py))
    }

    /// [kind, a] the rows worked out
    #[getter]
    fn known<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<bool>>> {
        let a = Array2::from_shape_vec((self.added.len(), self.na()), self.price.iter().map(|p| !p.is_empty()).collect());
        Ok(a.map_err(|e| bad(&e.to_string()))?.into_pyarray(py))
    }

    /// [a, b] the prices of kind l, every row of which is worked out
    fn table<'py>(&self, py: Python<'py>, l: usize) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let na = self.na();
        let its: Vec<f64> = self.price[l * na..(l + 1) * na].iter().flatten().copied().collect();
        Ok(Array2::from_shape_vec((na, self.nb), its).map_err(|e| bad(&e.to_string()))?.into_pyarray(py))
    }
}

/// one_search.Choice: the gap's ways as they are for one lane: what the run between costs is worked out once, whatever its ends do
#[pyclass]
pub struct EndsChoice {
    na: usize,
    nb: usize,
    legs: usize,
    at: Vec<f64>,
    kinds: Vec<Kind>,
    /// (the lanes that stand, by layer, in the order they were told)
    standing: Vec<(usize, Vec<Stands>)>,
    slot: f64,
    short: bool,
    second: Option<Py<PyArray2<f64>>>,
    mid: Vec<Vec<f64>>,
}

/// the least that the run alone costs from each place to each stretch of the ends, the ends in the order of the stretches, where each of them begins (one_search.Gap.floor)
type Floor<'py> = (PyReadonlyArray2<'py, f64>, PyReadonlyArray1<'py, i64>, PyReadonlyArray1<'py, i64>);

impl EndsChoice {
    /// what each row of a kind comes to at the least, by what its ends `a` and `b` cost
    fn at_least(&self, a: &[f64], b: &[f64], floor: &Floor, out: &mut [f64]) -> PyResult<()> {
        let (low, by, first) = (floor.0.as_array(), floor.1.as_array(), floor.2.as_array());
        if low.shape() != [self.na, first.len()] || by.iter().any(|b| *b as usize >= self.nb) {
            return Err(bad("the floors do not fit"));
        }
        let stretch = |m: usize| first[m] as usize..if m + 1 < first.len() { first[m + 1] as usize } else { by.len() };
        let near: Vec<f64> = (0..first.len()).map(|m| stretch(m).fold(f64::INFINITY, |a, i| a.min(b[by[i] as usize]))).collect();
        for (i, (x, a)) in out.iter_mut().zip(a).enumerate() {
            // (a hair under it: the last digit of a sum goes by the order it was made in)
            *x = a + low.row(i).iter().zip(&near).fold(f64::INFINITY, |a, (u, v)| a.min(u + v)) - 1e-6;
        }
        Ok(())
    }

    fn read<'py>(&self, py: Python<'py>, l: usize) -> PyResult<Read<'py>> {
        let k = self.kinds.get(l).ok_or_else(|| bad("no such kind"))?;
        let fits = |s: &[usize]| s == [self.na, self.nb];
        let of = |a: &Py<PyArray2<f64>>| {
            let a = a.bind(py).readonly();
            if fits(a.as_array().shape()) && a.as_slice().is_ok() {
                Ok(a)
            } else {
                Err(bad("a table that is not one of the gap's"))
            }
        };
        let free = k.free.bind(py).readonly();
        if !fits(free.as_array().shape()) {
            return Err(bad("a table that is not one of the gap's"));
        }
        Ok(Read {
            run: k.run.iter().map(&of).collect::<PyResult<_>>()?,
            beside: k.beside.iter().map(|b| b.as_ref().map(&of).transpose()).collect::<PyResult<_>>()?,
            free,
        })
    }

    /// the lanes across kind l's ways, for one that can dive or cannot
    fn cross(&mut self, py: Python, l: usize, dives: bool) -> PyResult<()> {
        let k = &self.kinds[l];
        if k.crossed[dives as usize].is_some() {
            return Ok(());
        }
        let dive = dives.then_some(k.dive);
        let weight = |o: &Stands| match (dive, o.2) {
            _ if self.short || o.3 => o.4,
            (None, None) => o.4,
            (Some(x), Some(y)) => x.min(y),
            (x, y) => x.or(y).unwrap_or(o.4),
        };
        let its = |l: usize| self.standing.iter().filter(move |s| s.0 == l).flat_map(|s| &s.1);
        let mut got: Vec<(f64, f64, f64)> = k.on.iter().flat_map(|l| its(*l)).map(|o| (o.0, o.1, weight(o))).collect();
        if self.slot != 0.0 {
            got.extend(self.standing.iter().filter(|s| !k.on.contains(&s.0)).flat_map(|s| &s.1).map(|o| (o.0, o.1, self.slot)));
        }
        let ends = k.ends.bind(py).readonly();
        let ends: Vec<f64> = ends.as_array().iter().copied().collect();
        if ends.len() != self.nb {
            return Err(bad("as many places as ends"));
        }
        self.kinds[l].crossed[dives as usize] = Some(Crossed::new(got, &ends));
        Ok(())
    }
}

/// `more` of a way from the n-th of the rows asked, put on each of `out`
fn put_on(more: &More, n: usize, out: &mut [f64]) -> PyResult<()> {
    match more {
        More::Each(t) => {
            let t = t.as_array();
            if t.ncols() != out.len() || n >= t.nrows() {
                return Err(bad("a table that is not one of the rows asked"));
            }
            out.iter_mut().zip(t.row(n)).for_each(|(o, t)| *o += t);
        }
        More::ByEnd(t) => {
            if t.as_array().len() != out.len() {
                return Err(bad("as many prices as ends"));
            }
            out.iter_mut().zip(t.as_array()).for_each(|(o, t)| *o += t);
        }
        More::All(t) => out.iter_mut().for_each(|o| *o += t),
    }
    Ok(())
}

#[pymethods]
impl EndsChoice {
    /// `at` the places of the edge points at the source in the bus's order; `kinds` [([its run by each of its layers], [what stands beside it by each, or None], where it is free to change its
    /// layer, its layers, the places of the ends in the order, what a dive costs it)]; `standing` [(layer, [a lane that stands])]; `second` the run of a pair's second leg, where it has its own
    #[new]
    #[allow(clippy::too_many_arguments)]
    fn new(
        at: PyReadonlyArray1<f64>,
        nb: usize,
        legs: usize,
        kinds: Vec<KindIn>,
        standing: Vec<(usize, Vec<Stands>)>,
        slot: f64,
        short: bool,
        second: Option<Py<PyArray2<f64>>>,
    ) -> PyResult<Self> {
        let at: Vec<f64> = at.as_array().iter().copied().collect();
        let kinds: Vec<Kind> = kinds.into_iter().map(|(run, beside, free, on, ends, dive)| Kind { run, beside, free, on, ends, dive, crossed: [None, None] }).collect();
        if kinds.iter().any(|k| k.run.is_empty() || k.run.len() != k.beside.len()) {
            return Err(bad("a run on each layer"));
        }
        let at_len = at.len();
        Ok(EndsChoice { na: at_len, nb, legs, at, mid: vec![Vec::new(); kinds.len() * at_len], kinds, standing, slot, short, second })
    }

    /// Prices with the ends `a` [kind, a] and `b` [kind, b]; `floors` [(the least the run alone costs from a to each stretch of the ends, those in their order, where each stretch begins)] a kind;
    /// `mate` the places of a pair's second leg by its first's; `cross` what its legs pay to change sides on the way, by kind
    #[pyo3(signature = (a, b, floors, mate=None, cross=None))]
    fn put(
        &self,
        a: PyReadonlyArray2<f64>,
        b: PyReadonlyArray2<f64>,
        floors: Vec<Floor>,
        mate: Option<(PyReadonlyArray1<i64>, PyReadonlyArray1<i64>)>,
        cross: Option<Vec<f64>>,
    ) -> PyResult<EndsPrices> {
        let (n, na, nb) = (self.kinds.len(), self.na, self.nb);
        if a.as_array().shape() != [n, na] || b.as_array().shape() != [n, nb] || floors.len() != n || cross.as_ref().is_some_and(|c| c.len() != n) {
            return Err(bad("the ends do not fit"));
        }
        let ends = [a.as_array().iter().copied().collect::<Vec<f64>>(), b.as_array().iter().copied().collect::<Vec<f64>>()];
        let mate = match &mate {
            Some((p, q)) if p.as_array().len() == na && q.as_array().len() == nb => Some([p.as_array().to_vec(), q.as_array().to_vec()]),
            Some(_) => return Err(bad("a mate for each place")),
            None => None,
        };
        let mut least = vec![0.0f64; n * na];
        for (l, floor) in floors.iter().enumerate() {
            self.at_least(&ends[0][l * na..(l + 1) * na], &ends[1][l * nb..(l + 1) * nb], floor, &mut least[l * na..(l + 1) * na])?;
        }
        Ok(EndsPrices { nb, ends, mate, cross, price: vec![Vec::new(); n * na], more: None, least, added: vec![Vec::new(); n] })
    }

    /// what the ends of kind l of `h` at its one side (`e`) cost is known now, where it was only said to be no less: its rows are to be worked out again, with all that has been put on them
    fn renew(&self, h: &mut EndsPrices, l: usize, e: usize, ends: PyReadonlyArray1<f64>, floor: Floor) -> PyResult<()> {
        let (na, nb) = (self.na, self.nb);
        let n = if e == 0 { na } else { nb };
        if l >= self.kinds.len() || e > 1 || ends.as_array().len() != n || h.nb != nb || h.price.len() != self.kinds.len() * na {
            return Err(bad("the ends do not fit"));
        }
        h.ends[e][l * n..(l + 1) * n].copy_from_slice(&ends.as_array().to_vec());
        let rows = l * na..(l + 1) * na;
        self.at_least(&h.ends[0][rows.clone()], &h.ends[1][l * nb..(l + 1) * nb], &floor, &mut h.least[rows.clone()])?;
        for &(e, i, by) in &h.added[l] {
            if e == 0 {
                h.least[l * na + i] += by;
            }
        }
        h.price[rows.clone()].iter_mut().for_each(|p| *p = Vec::new());
        if let Some(m) = &mut h.more {
            m[rows].iter_mut().for_each(|p| *p = Vec::new());
        }
        Ok(())
    }

    /// those of `rows` of kind l whose run between is not worked out yet
    fn unknown(&self, l: usize, rows: Vec<usize>) -> Vec<usize> {
        rows.into_iter().filter(|a| self.mid[l * self.na + a].is_empty()).collect()
    }

    /// `rows` of kind l of `h` worked out. `new`: those of them whose run between is not known yet, and `terms` what that costs beside its length and the lanes across it, put on in this order.
    /// `more`: what a way costs beyond its run at the least once it is asked, by each of its layers, where `h` is read with that
    #[allow(clippy::too_many_arguments)]
    fn fill(&mut self, py: Python, h: &mut EndsPrices, l: usize, rows: Vec<usize>, new: Vec<usize>, terms: Vec<More>, more: Option<Vec<More>>) -> PyResult<()> {
        let (na, nb) = (self.na, self.nb);
        if rows.iter().chain(&new).any(|a| *a >= na) || h.nb != nb || h.price.len() != self.kinds.len() * na {
            return Err(bad("no such row"));
        }
        let read = self.read(py, l)?;
        let free = read.free.as_slice()?;
        let (mut line, mut beside) = (vec![0.0f64; nb], vec![0.0f64; nb]);
        for (n, &a) in new.iter().enumerate() {
            let mut m = vec![0.0f64; nb];
            read.runs(a, nb, &mut m)?;
            if self.legs != 1 {
                m.iter_mut().for_each(|m| *m *= self.legs as f64);
            }
            if read.along(a, nb, &mut beside)? {
                m.iter_mut().zip(&beside).for_each(|(m, b)| *m += b);
            }
            self.cross(py, l, true)?;
            let ok = &free[a * nb..(a + 1) * nb];
            let at = self.at[a];
            if let Some(Some(c)) = &mut self.kinds[l].crossed[1] {
                c.across(at, &mut line);
                if ok.iter().any(|f| !f) {
                    self.cross(py, l, false)?;
                    if let Some(Some(c)) = &mut self.kinds[l].crossed[0] {
                        let mut no = vec![0.0f64; nb];
                        c.across(at, &mut no);
                        for ((x, n), f) in line.iter_mut().zip(no).zip(ok) {
                            if !f {
                                *x = n;
                            }
                        }
                    }
                }
                m.iter_mut().zip(&line).for_each(|(m, c)| *m += c);
            }
            for t in &terms {
                put_on(t, n, &mut m)?;
            }
            self.mid[l * na + a] = m;
        }
        let second = self.second.as_ref().map(|s| s.bind(py).readonly());
        for &a in &rows {
            let (e0, mid) = (h.ends[0][l * na + a], &self.mid[l * na + a]);
            if mid.is_empty() {
                return Err(bad("a row whose run between is not known"));
            }
            let mut m: Vec<f64> = mid.iter().zip(&h.ends[1][l * nb..(l + 1) * nb]).map(|(m, e1)| e0 + m + e1).collect();
            if let Some([p, q]) = &h.mate {
                if p[a] >= 0 {
                    // (what the second leg runs more than the first, by its own two places)
                    let own = p[a] as usize;
                    match &second {
                        Some(s) => line.copy_from_slice(&s.as_slice()?[own * nb..(own + 1) * nb]),
                        None => read.runs(own, nb, &mut line)?,
                    }
                    read.runs(a, nb, &mut beside)?;
                    for ((m, j), r) in m.iter_mut().zip(q).zip(&beside) {
                        if *j >= 0 {
                            *m += line[*j as usize] - r;
                        }
                    }
                }
            }
            if let Some(c) = &h.cross {
                let ok = &free[a * nb..(a + 1) * nb];
                m.iter_mut().zip(ok).for_each(|(m, f)| *m += if *f { c[l] } else { SHUT });
            }
            for &(e, i, by) in &h.added[l] {
                if e == 1 {
                    m[i] += by;
                } else if i == a {
                    m.iter_mut().for_each(|m| *m += by);
                }
            }
            h.price[l * na + a] = m;
        }
        match more {
            Some(more) => self.over(py, h, l, rows, more),
            None => {
                rows.iter().for_each(|a| h.lowest(l * na + a));
                Ok(())
            }
        }
    }

    /// `h` read, of the known `rows` of kind l, with what the prices not asked yet come to at the least more: `more` of each of its layers, what a way there costs beyond its run at the least
    fn over(&self, py: Python, h: &mut EndsPrices, l: usize, rows: Vec<usize>, more: Vec<More>) -> PyResult<()> {
        let (na, nb, read) = (self.na, self.nb, self.read(py, l)?);
        if more.len() != read.run.len() {
            return Err(bad("as many bounds as layers"));
        }
        let (mut run, mut beside) = (vec![0.0f64; nb], vec![0.0f64; nb]);
        if h.more.is_none() {
            h.more = Some(vec![Vec::new(); h.price.len()]);
        }
        for (n, &a) in rows.iter().enumerate() {
            let mut low: Vec<f64> = Vec::new();
            for (k, t) in more.iter().enumerate() {
                let mut y = read.run[k].as_slice()?[a * nb..(a + 1) * nb].to_vec();
                if let Some(b) = &read.beside[k] {
                    y.iter_mut().zip(&b.as_slice()?[a * nb..(a + 1) * nb]).for_each(|(y, b)| *y += b);
                }
                put_on(t, n, &mut y)?;
                if k == 0 {
                    low = y;
                } else {
                    low.iter_mut().zip(y).for_each(|(a, b)| *a = a.min(b));
                }
            }
            read.runs(a, nb, &mut run)?;
            let by = read.along(a, nb, &mut beside)?;
            for (j, x) in low.iter_mut().enumerate() {
                let v = *x - run[j] - if by { beside[j] } else { 0.0 } - 1e-6;
                *x = if v > 0.0 { v } else { 0.0 };
            }
            if let Some(m) = &mut h.more {
                m[l * na + a] = low;
            }
        }
        rows.iter().for_each(|a| h.lowest(l * na + a));
        Ok(())
    }

    /// ...but for the ways that have been asked: what they cost is known
    fn known(&self, h: &mut EndsPrices, its: Vec<(usize, usize, usize)>) -> PyResult<()> {
        for (l, a, b) in its {
            let at = l * self.na + a;
            if let Some(m) = &mut h.more {
                if let Some(x) = m.get_mut(at).and_then(|m| m.get_mut(b)) {
                    *x = 0.0;
                }
            }
            h.lowest(at);
        }
        Ok(())
    }
}

/// (no way: one_parties.SHUT)
const SHUT: f64 = 1e5;

/// one_search.Gap.crossings: [a, b] what a way from `a` to `b` crosses of the lanes `got` (its place at the source, at the part, what it costs)
#[pyfunction]
pub fn lanes_crossed<'py>(py: Python<'py>, got: Vec<(f64, f64, f64)>, a: PyReadonlyArray1<f64>, b: PyReadonlyArray1<f64>) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let ends: Vec<f64> = b.as_array().iter().copied().collect();
    let mut out = vec![0.0f64; a.as_array().len() * ends.len()];
    if let Some(mut c) = Crossed::new(got, &ends) {
        for (at, out) in a.as_array().iter().zip(out.chunks_exact_mut(ends.len().max(1))) {
            c.across(*at, out);
        }
    }
    Ok(Array2::from_shape_vec((a.as_array().len(), ends.len()), out).map_err(|e| bad(&e.to_string()))?.into_pyarray(py))
}

/// this file's part of the module
pub fn add(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<EndsChoice>()?;
    m.add_class::<EndsPrices>()?;
    m.add_function(wrap_pyfunction!(lanes_crossed, m)?)?;
    Ok(())
}
