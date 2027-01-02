//! A TABLE OF THE BOARD'S CELLS for the routes planned together (plan_search, py_router/plan_together.py): a whole number for each
//! cell of each layer, or for each place -- whose copper stands there, how many routes, how often it was fought over.
//!
//! It is kept in tiles of 32 x 32 cells of a layer, as the search reads it. Most of a board is one number in most of these tables
//! (no route stands there, nothing was fought over), and such a tile is that number alone; any other takes the least width that
//! holds its numbers, a byte a cell nearly everywhere. As arrays of the board's size, two to eight bytes a cell, the tables of a
//! board of 73 million cells took 1.2 GB.

use numpy::{IntoPyArray, PyArray1, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::exceptions::{PyIndexError, PyValueError};
use pyo3::prelude::*;
use rustc_hash::FxHashMap;

/// a tile is WIDE cells wide, and has TILE of them
pub(crate) const LOG: i64 = 5;
pub(crate) const WIDE: i64 = 1 << LOG;
pub(crate) const TILE: usize = (WIDE * WIDE) as usize;

pub(crate) enum Tile {
    /// every cell the same number
    One(i32),
    Byte(Box<[u8; TILE]>),
    Short(Box<[i16; TILE]>),
    Long(Box<[i32; TILE]>),
}

/// Rows of a map's columns of cells: x, y from, y to, and the layer behind where the columns are of tracks
fn columns_of(rows: &PyReadonlyArray2<i32>, at: Lie, (i0, j0): (i64, i64), mut f: impl FnMut(i64, i64, i64)) -> PyResult<()> {
    let a = rows.as_array();
    if a.nrows() > 0 && a.ncols() != 3 && a.ncols() != 4 {
        return Err(PyValueError::new_err(format!("columns of {} numbers", a.ncols())));
    }
    for r in a.rows() {
        let (i, li) = (r[0] as i64 - i0, if r.len() > 3 { r[3] as i64 } else { 0 });
        if i < 0 || i >= at.w || li < 0 || li >= at.nl {
            continue;
        }
        for j in (r[1] as i64 - j0).max(0)..=(r[2] as i64 - j0).min(at.h - 1) {
            f(li, j, i);
        }
    }
    Ok(())
}

/// whether all of them are the same
#[inline]
fn even<T: PartialEq>(t: &[T; TILE]) -> bool {
    t[1..] == t[..TILE - 1]
}

impl Tile {
    #[inline(always)]
    pub(crate) fn at(&self, k: usize) -> i32 {
        match self {
            Tile::One(v) => *v,
            Tile::Byte(t) => t[k] as i32,
            Tile::Short(t) => t[k] as i32,
            Tile::Long(t) => t[k],
        }
    }

    #[inline(always)]
    fn put(&mut self, k: usize, x: i32) {
        match self {
            Tile::One(v) if *v == x => {}
            Tile::Byte(t) if x as u32 <= u8::MAX as u32 => t[k] = x as u8,
            Tile::Short(t) if x as i16 as i32 == x => t[k] = x as i16,
            Tile::Long(t) => t[k] = x,
            _ => {
                self.widen(x);
                self.put(k, x)
            }
        }
    }

    /// `x` more on each of the `m` cells from `k` on, side by side in a row
    #[inline(always)]
    fn add(&mut self, k: usize, m: usize, x: i32) {
        let ends = |lo: i32, hi: i32, least: i32, most: i32| lo + x >= least && hi + x <= most;
        match self {
            Tile::Byte(t) => {
                let its = &mut t[k..k + m];
                let (lo, hi) = its.iter().fold((u8::MAX, 0), |(lo, hi), &v| (lo.min(v), hi.max(v)));
                if ends(lo as i32, hi as i32, 0, u8::MAX as i32) {
                    return its.iter_mut().for_each(|v| *v = (*v as i32 + x) as u8);
                }
            }
            Tile::Short(t) => {
                let its = &mut t[k..k + m];
                let (lo, hi) = its.iter().fold((i16::MAX, i16::MIN), |(lo, hi), &v| (lo.min(v), hi.max(v)));
                if ends(lo as i32, hi as i32, i16::MIN as i32, i16::MAX as i32) {
                    return its.iter_mut().for_each(|v| *v = (*v as i32 + x) as i16);
                }
            }
            _ => {}
        }
        (k..k + m).for_each(|k| self.put(k, self.at(k) + x));
    }

    /// what it holds, in a width that holds `x` too
    #[cold]
    fn widen(&mut self, x: i32) {
        let byte = |v: i32| v as u32 <= u8::MAX as u32;
        let short = |v: i32| v as i16 as i32 == v;
        *self = match self {
            Tile::One(v) if byte(*v) && byte(x) => Tile::Byte(Box::new([*v as u8; TILE])),
            Tile::One(v) if short(*v) && short(x) => Tile::Short(Box::new([*v as i16; TILE])),
            Tile::Byte(t) if short(x) => Tile::Short(Box::new(std::array::from_fn(|k| t[k] as i16))),
            _ => Tile::Long(Box::new(std::array::from_fn(|k| self.at(k)))),
        };
    }

    /// one number again, where it has come to hold no other
    fn settle(&mut self) {
        let one = match self {
            Tile::One(_) => return,
            Tile::Byte(t) => even(t),
            Tile::Short(t) => even(t),
            Tile::Long(t) => even(t),
        };
        if one {
            *self = Tile::One(self.at(0));
        }
    }

    fn bytes(&self) -> usize {
        std::mem::size_of::<Tile>()
            + match self {
                Tile::One(_) => 0,
                Tile::Byte(_) => TILE,
                Tile::Short(_) => 2 * TILE,
                Tile::Long(_) => 4 * TILE,
            }
    }
}

/// the cells a call names: an array of either kind, or a list
#[derive(FromPyObject)]
pub enum Cells<'py> {
    Short(PyReadonlyArray1<'py, i32>),
    Long(PyReadonlyArray1<'py, i64>),
    List(Vec<i64>),
}

impl Cells<'_> {
    pub(crate) fn len(&self) -> usize {
        match self {
            Cells::Short(a) => a.as_array().len(),
            Cells::Long(a) => a.as_array().len(),
            Cells::List(a) => a.len(),
        }
    }

    pub(crate) fn numbers(&self) -> Vec<i64> {
        match self {
            Cells::Short(a) => a.as_array().iter().map(|&u| u as i64).collect(),
            Cells::Long(a) => a.as_array().iter().copied().collect(),
            Cells::List(a) => a.clone(),
        }
    }

    #[inline(always)]
    fn each<E>(&self, mut f: impl FnMut(i64) -> Result<(), E>) -> Result<(), E> {
        match self {
            Cells::Short(a) => a.as_array().iter().try_for_each(|&u| f(u as i64)),
            Cells::Long(a) => a.as_array().iter().try_for_each(|&u| f(u)),
            Cells::List(a) => a.iter().try_for_each(|&u| f(u)),
        }
    }
}

/// THE CELLS `a` OF A BOARD IN RUNS, each as long as they stand side by side in a row of a tile: the tile, the number of the first in it, how many
#[inline(always)]
fn runs<I: Copy + Into<i64>>(a: &[I], at: Lie, mut f: impl FnMut(usize, usize, usize)) -> PyResult<()> {
    let (n, all, mut q) = (at.h * at.w, at.h * at.w * at.nl, 0);
    // (the row of the last one: its first cell, and its tile and place in that)
    let (mut row, mut tile, mut k) = (i64::MIN / 2, 0, 0);
    while q < a.len() {
        let u: i64 = a[q].into();
        if u < row || u >= row + at.w {
            if u < 0 || u >= all {
                return Err(PyIndexError::new_err(format!("cell {u} of {all}")));
            }
            let (li, j) = (u / n, u % n / at.w);
            (row, tile, k) = (li * n + j * at.w, at.tile(li, j >> LOG, 0), (j & (WIDE - 1)) << LOG);
        }
        let i = u - row;
        let most = ((WIDE - (i & (WIDE - 1))).min(at.w - i) as usize).min(a.len() - q);
        let m = 1 + a[q + 1..q + most].iter().zip(u + 1..).take_while(|(&v, w)| v.into() == *w).count();
        f(tile + (i >> LOG) as usize, (k | i & (WIDE - 1)) as usize, m);
        q += m;
    }
    Ok(())
}

/// what is put there: one number for all, or one for each
#[derive(FromPyObject)]
pub enum Numbers<'py> {
    One(i32),
    Short(PyReadonlyArray1<'py, i32>),
    Long(PyReadonlyArray1<'py, i64>),
    List(Vec<i32>),
}

/// a board's layers, rows and columns, and the tiles down and across a layer
#[derive(Clone, Copy, PartialEq)]
struct Lie {
    nl: i64,
    h: i64,
    w: i64,
    down: i64,
    across: i64,
}

impl Lie {
    fn new(nl: i64, h: i64, w: i64) -> PyResult<Self> {
        if nl < 1 || h < 1 || w < 1 {
            return Err(PyValueError::new_err("a table has a cell at least"));
        }
        Ok(Lie { nl, h, w, down: (h + WIDE - 1) >> LOG, across: (w + WIDE - 1) >> LOG })
    }

    #[inline(always)]
    fn tile(&self, li: i64, y: i64, x: i64) -> usize {
        ((li * self.down + y) * self.across + x) as usize
    }

    fn walk(&self) -> Walk {
        Walk { at: *self, n: self.h * self.w, all: self.h * self.w * self.nl, u: i64::MIN, i: 0, tile: 0, k: 0 }
    }
}

/// where a cell lies: its tile, and its number in it. (Cells are asked for in their order, most a step from the one before)
struct Walk {
    at: Lie,
    n: i64,
    all: i64,
    u: i64,
    i: i64,
    tile: usize,
    k: usize,
}

impl Walk {
    #[inline(always)]
    fn to(&mut self, u: i64) -> PyResult<(usize, usize)> {
        if u == self.u + 1 && self.i + 1 < self.at.w && (self.i + 1) & (WIDE - 1) != 0 {
            self.i += 1;
            self.k += 1;
        } else {
            if u < 0 || u >= self.all {
                return Err(PyIndexError::new_err(format!("cell {u} of {}", self.all)));
            }
            let (li, v) = (u / self.n, u % self.n);
            let (j, i) = (v / self.at.w, v % self.at.w);
            self.i = i;
            self.tile = self.at.tile(li, j >> LOG, i >> LOG);
            self.k = ((j & (WIDE - 1)) << LOG | i & (WIDE - 1)) as usize;
        }
        self.u = u;
        Ok((self.tile, self.k))
    }
}

#[pyclass(module = "grid_router")]
pub struct CellTable {
    at: Lie,
    tiles: Vec<Tile>,
    /// which table it is, of all there were; and of each of its tiles a sum of all it holds (0: zeros alone): who keeps what it made of a tile sees by them whether that holds (again)
    id: u64,
    sums: Vec<u64>,
}

static TABLES: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

/// what a cell of a tile counts in its sum: a number of its own, odd and drawn at random, so that two tiles that hold different numbers have different sums (but for one pair in 2^63)
const COUNTS: [u64; TILE] = {
    let (mut out, mut k) = ([0; TILE], 0);
    while k < TILE {
        let mut z = (k as u64 + 1).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        out[k] = (z ^ (z >> 31)) | 1;
        k += 1;
    }
    out
};

/// ...and the cells before it together
const BEFORE: [u64; TILE + 1] = {
    let (mut out, mut k) = ([0u64; TILE + 1], 0);
    while k < TILE {
        out[k + 1] = out[k].wrapping_add(COUNTS[k]);
        k += 1;
    }
    out
};

fn sum_of(its: &[i32; TILE]) -> u64 {
    its.iter().zip(&COUNTS).fold(0, |a, (&v, c)| a.wrapping_add(c.wrapping_mul(v as i64 as u64)))
}

impl CellTable {
    /// its layers, rows and columns
    pub(crate) fn size(&self) -> (i64, i64, i64) {
        (self.at.nl, self.at.h, self.at.w)
    }

    /// the tile of a layer so many down and across: none beyond the board's
    #[inline(always)]
    pub(crate) fn tile(&self, li: i64, y: i64, x: i64) -> Option<&Tile> {
        (y < self.at.down && x < self.at.across).then(|| &self.tiles[self.at.tile(li, y, x)])
    }

    #[inline(always)]
    pub(crate) fn at(&self, li: i64, j: i64, i: i64) -> i32 {
        self.tiles[self.at.tile(li, j >> LOG, i >> LOG)].at(((j & (WIDE - 1)) << LOG | i & (WIDE - 1)) as usize)
    }

    /// of the cell of this number
    #[inline(always)]
    pub(crate) fn num(&self, u: i64) -> i32 {
        let (n, w) = (self.at.h * self.at.w, self.at.w);
        self.at(u / n, u % n / w, u % n % w)
    }

    /// the sum of all a tile holds (one beyond the board: none), 0 where that is zeros
    #[inline(always)]
    pub(crate) fn sum(&self, li: i64, y: i64, x: i64) -> u64 {
        if y < self.at.down && x < self.at.across { self.sums[self.at.tile(li, y, x)] } else { 0 }
    }

    #[inline(always)]
    fn write(&mut self, t: usize, k: usize, x: i32) {
        let more = x as i64 - self.tiles[t].at(k) as i64;
        self.sums[t] = self.sums[t].wrapping_add(COUNTS[k].wrapping_mul(more as u64));
        self.tiles[t].put(k, x);
    }

    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    fn settle(&mut self, mut touched: Vec<usize>) {
        touched.sort_unstable();
        touched.dedup();
        for t in touched {
            self.tiles[t].settle();
        }
    }
}

#[pymethods]
impl CellTable {
    /// a table of so many layers, rows and columns, `fill` everywhere
    #[new]
    #[pyo3(signature = (layers, rows, columns, fill=0))]
    fn new(layers: i64, rows: i64, columns: i64, fill: i32) -> PyResult<Self> {
        let at = Lie::new(layers, rows, columns)?;
        let n = (at.nl * at.down * at.across) as usize;
        let id = TABLES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        Ok(CellTable { at, tiles: (0..n).map(|_| Tile::One(fill)).collect(), id, sums: vec![sum_of(&[fill; TILE]); n] })
    }

    /// the layer `li` as the array `a` (rows by columns) has it
    fn lay(&mut self, li: i64, a: PyReadonlyArray2<i32>) -> PyResult<()> {
        let (a, Lie { nl, h, w, down, across }) = (a.as_array(), self.at);
        if a.shape() != [h as usize, w as usize] || li < 0 || li >= nl {
            return Err(PyValueError::new_err(format!("layer {li} of {}, {:?} for {} rows of {}", nl, a.shape(), h, w)));
        }
        let mut its = [0i32; TILE];
        for y in 0..down {
            for x in 0..across {
                let (j0, i0) = (y * WIDE, x * WIDE);
                let (rows, cols) = ((h - j0).min(WIDE) as usize, (w - i0).min(WIDE) as usize);
                // (the cells past the board's edge as the first: a tile there is one number too)
                its.fill(a[[j0 as usize, i0 as usize]]);
                for j in 0..rows {
                    let row = a.slice(numpy::ndarray::s![j0 as usize + j, i0 as usize..i0 as usize + cols]);
                    for (to, &v) in its[j << LOG..].iter_mut().zip(row) {
                        *to = v;
                    }
                }
                let (lo, hi) = its.iter().fold((i32::MAX, i32::MIN), |(lo, hi), &v| (lo.min(v), hi.max(v)));
                self.sums[self.at.tile(li, y, x)] = sum_of(&its);
                self.tiles[self.at.tile(li, y, x)] = if lo == hi {
                    Tile::One(lo)
                } else if lo >= 0 && hi <= u8::MAX as i32 {
                    Tile::Byte(Box::new(std::array::from_fn(|k| its[k] as u8)))
                } else if lo >= i16::MIN as i32 && hi <= i16::MAX as i32 {
                    Tile::Short(Box::new(std::array::from_fn(|k| its[k] as i16)))
                } else {
                    Tile::Long(Box::new(its))
                };
            }
        }
        Ok(())
    }

    /// the numbers of the cells `cells`
    fn take<'py>(&self, py: Python<'py>, cells: Cells) -> PyResult<Bound<'py, PyArray1<i32>>> {
        let (mut walk, mut out) = (self.at.walk(), Vec::with_capacity(cells.len()));
        cells.each(|u| {
            let (t, k) = walk.to(u)?;
            out.push(self.tiles[t].at(k));
            Ok::<(), PyErr>(())
        })?;
        Ok(out.into_pyarray(py))
    }

    /// whether any of the cells `cells` holds another number than 0
    fn any(&self, cells: Cells) -> PyResult<bool> {
        let (mut walk, mut out) = (self.at.walk(), false);
        cells.each(|u| {
            let (t, k) = walk.to(u)?;
            out |= self.tiles[t].at(k) != 0;
            Ok::<(), PyErr>(())
        })?;
        Ok(out)
    }

    /// the cells `cells` hold the numbers `its` from now on
    fn put(&mut self, cells: Cells, its: Numbers) -> PyResult<()> {
        let many = match &its {
            Numbers::One(_) => None,
            Numbers::Short(a) => Some(a.as_array().to_vec()),
            Numbers::Long(a) => Some(a.as_array().iter().map(|&x| i32::try_from(x)).collect::<Result<Vec<_>, _>>()?),
            Numbers::List(a) => Some(a.clone()),
        };
        if many.as_ref().is_some_and(|a| a.len() != cells.len()) {
            return Err(PyValueError::new_err(format!("{} numbers for {} cells", many.unwrap().len(), cells.len())));
        }
        let one = if let Numbers::One(x) = its { x } else { 0 };
        let (mut walk, mut last, mut touched, mut q) = (self.at.walk(), usize::MAX, vec![], 0);
        let done = cells.each(|u| {
            let (t, k) = walk.to(u)?;
            if t != last {
                last = t;
                touched.push(t);
            }
            self.write(t, k, many.as_ref().map_or(one, |a| a[q]));
            q += 1;
            Ok::<(), PyErr>(())
        });
        self.settle(touched);
        done
    }

    /// the cells of a map's columns (x, y from, y to, and the layer) hold `x` from now on, this table's first cell being (i0, j0) of that map; what lies
    /// beyond it is left out
    fn put_columns(&mut self, columns: PyReadonlyArray2<i32>, i0: i64, j0: i64, x: i32) -> PyResult<()> {
        let (at, mut touched) = (self.at, vec![]);
        columns_of(&columns, at, (i0, j0), |li, j, i| {
            let t = at.tile(li, j >> LOG, i >> LOG);
            if touched.last() != Some(&t) {
                touched.push(t);
            }
            self.write(t, ((j & (WIDE - 1)) << LOG | i & (WIDE - 1)) as usize, x);
        })?;
        self.settle(touched);
        Ok(())
    }

    /// `x` more on each of the cells `cells` (each named once)
    fn add(&mut self, cells: Cells, x: i32) -> PyResult<()> {
        let (at, mut touched) = (self.at, vec![]);
        let more = |t: usize, k: usize, m: usize| {
            if x < 0 && touched.last() != Some(&t) {
                touched.push(t);
            }
            self.tiles[t].add(k, m, x);
            self.sums[t] = self.sums[t].wrapping_add(BEFORE[k + m].wrapping_sub(BEFORE[k]).wrapping_mul(x as i64 as u64));
        };
        let done = match &cells {
            Cells::Short(a) => match a.as_slice() {
                Ok(a) => runs(a, at, more),
                Err(_) => runs(&cells.numbers(), at, more),
            },
            _ => runs(&cells.numbers(), at, more),
        };
        // (what is taken off again leaves tiles of nothing behind)
        self.settle(touched);
        done
    }

    fn __getitem__(&self, u: i64) -> PyResult<i32> {
        let (t, k) = self.at.walk().to(u)?;
        Ok(self.tiles[t].at(k))
    }

    fn __setitem__(&mut self, u: i64, x: i32) -> PyResult<()> {
        let (t, k) = self.at.walk().to(u)?;
        self.write(t, k, x);
        Ok(())
    }

    fn __len__(&self) -> usize {
        (self.at.nl * self.at.h * self.at.w) as usize
    }

    #[getter]
    fn nbytes(&self) -> usize {
        self.tiles.iter().map(Tile::bytes).sum()
    }
}

/// SOME CELLS OF THE BOARD, a bit for each: those a keep-out closes to a net, or all the keep-outs that stand for it. Of the tiles of
/// CellTable it holds the ones that have any
#[pyclass(module = "grid_router")]
pub struct CellMask {
    at: Lie,
    /// a row of the tile in each number, its first column in the lowest bit
    tiles: FxHashMap<u32, [u32; WIDE as usize]>,
}

impl CellMask {
    #[inline(always)]
    pub(crate) fn tile(&self, li: i64, y: i64, x: i64) -> Option<&[u32; WIDE as usize]> {
        self.tiles.get(&(self.at.tile(li, y, x) as u32))
    }

    #[inline(always)]
    pub(crate) fn has(&self, li: i64, j: i64, i: i64) -> bool {
        self.tile(li, j >> LOG, i >> LOG).is_some_and(|t| t[(j & (WIDE - 1)) as usize] >> (i & (WIDE - 1)) & 1 != 0)
    }

    /// the cell of this number
    #[inline(always)]
    pub(crate) fn num(&self, u: i64) -> bool {
        let (n, w) = (self.at.h * self.at.w, self.at.w);
        self.has(u / n, u % n / w, u % n % w)
    }
}

#[pymethods]
impl CellMask {
    #[new]
    fn new(layers: i64, rows: i64, columns: i64) -> PyResult<Self> {
        Ok(CellMask { at: Lie::new(layers, rows, columns)?, tiles: FxHashMap::default() })
    }

    /// the cells `cells` as well
    fn add(&mut self, cells: Cells) -> PyResult<()> {
        let mut walk = self.at.walk();
        cells.each(|u| {
            let (t, k) = walk.to(u)?;
            self.tiles.entry(t as u32).or_insert([0; WIDE as usize])[k >> LOG] |= 1 << (k & (WIDE as usize - 1));
            Ok::<(), PyErr>(())
        })
    }

    /// the cells of a map's columns as well (CellTable.put_columns)
    fn add_columns(&mut self, columns: PyReadonlyArray2<i32>, i0: i64, j0: i64) -> PyResult<()> {
        let at = self.at;
        columns_of(&columns, at, (i0, j0), |li, j, i| {
            self.tiles.entry(at.tile(li, j >> LOG, i >> LOG) as u32).or_insert([0; WIDE as usize])[(j & (WIDE - 1)) as usize] |= 1 << (i & (WIDE - 1));
        })
    }

    /// those of `other` as well
    fn join(&mut self, other: PyRef<CellMask>) -> PyResult<()> {
        if self.at != other.at {
            return Err(PyValueError::new_err("the two are not of one board"));
        }
        for (&t, its) in &other.tiles {
            for (to, &m) in self.tiles.entry(t).or_insert([0; WIDE as usize]).iter_mut().zip(its) {
                *to |= m;
            }
        }
        Ok(())
    }

    /// which of the cells `cells` are among them
    fn take<'py>(&self, py: Python<'py>, cells: Cells) -> PyResult<Bound<'py, PyArray1<bool>>> {
        let (mut walk, mut out) = (self.at.walk(), Vec::with_capacity(cells.len()));
        cells.each(|u| {
            let (t, k) = walk.to(u)?;
            out.push(self.tiles.get(&(t as u32)).is_some_and(|its| its[k >> LOG] >> (k & (WIDE as usize - 1)) & 1 != 0));
            Ok::<(), PyErr>(())
        })?;
        Ok(out.into_pyarray(py))
    }

    fn __getitem__(&self, u: i64) -> bool {
        self.num(u)
    }
}
