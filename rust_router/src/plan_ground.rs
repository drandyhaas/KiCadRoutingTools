//! THE GROUND THAT THE ROUTES PLANNED TOGETHER TAKE FROM ONE ANOTHER (py_router/plan_together.py, `taken`, `shared`, `foes_of`): the cells within a route's reach, and
//! which of a route's own cells and vias stand on another's. Each route laid and each asked about wants it, some hundred thousand times a plan, of a few hundred to a
//! few thousand cells at a time: as arrays most of it was the calls.

use crate::cell_table::{CellTable, Cells};
use numpy::{IntoPyArray, PyArray1, PyReadonlyArray1};
use pyo3::prelude::*;

/// cells of a block, as a power of two: a block is a run of bits, made when a cell of it comes
const BLOCK: u32 = 11;
const WORDS: usize = 1 << (BLOCK - 6);

/// Cells by their numbers, each once: a bit for each
struct Once {
    below: i64,
    /// of each block where its bits stand, plus one
    at: Vec<u32>,
    bits: Vec<[u64; WORDS]>,
}

impl Once {
    fn new(below: i64) -> Once {
        Once { below, at: vec![0; (below.max(0) as usize >> BLOCK) + 1], bits: vec![] }
    }

    #[inline(always)]
    fn put(&mut self, u: i64) {
        if u < 0 || u >= self.below {
            return;
        }
        let at = &mut self.at[u as usize >> BLOCK];
        if *at == 0 {
            self.bits.push([0; WORDS]);
            *at = self.bits.len() as u32;
        }
        self.bits[*at as usize - 1][(u as usize >> 6) & (WORDS - 1)] |= 1 << (u & 63);
    }

    /// them all, rising
    fn all(&self) -> Vec<i32> {
        let mut out = Vec::with_capacity(self.bits.iter().flatten().map(|w| w.count_ones() as usize).sum());
        for (b, &at) in self.at.iter().enumerate().filter(|(_, &at)| at > 0) {
            for (k, &word) in self.bits[at as usize - 1].iter().enumerate() {
                let mut word = word;
                while word != 0 {
                    out.push(((b << BLOCK) + (k << 6)) as i32 + word.trailing_zeros() as i32);
                    word &= word - 1;
                }
            }
        }
        out
    }
}

/// The cells within reach of a route, rising, each once, those from 0 to `below`: round the cells of each of its `legs`, which go on by one of `steps`, the whole
/// reach `whole` round the first and where a leg jumps, and by each step what it adds (`rims`, one for each of `steps`); round its vias ([(places, reach)]); and `more`.
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn ground_round<'py>(py: Python<'py>, legs: Vec<Cells>, whole: Cells, rims: Vec<Cells>, steps: Vec<i64>, vias: Vec<(Cells, Cells)>, more: Vec<Cells>, below: i64)
                         -> Bound<'py, PyArray1<i32>> {
    let mut got = Once::new(below);
    let (whole, rims) = (whole.numbers(), rims.iter().map(Cells::numbers).collect::<Vec<_>>());
    for leg in &legs {
        let mut last = None;
        for u in leg.numbers() {
            let by = last.and_then(|l| steps.iter().position(|&d| d == u - l));
            for &o in by.map_or(&whole, |k| &rims[k]) {
                got.put(u + o);
            }
            last = Some(u);
        }
    }
    for (at, reach) in &vias {
        let reach = reach.numbers();
        for u in at.numbers() {
            reach.iter().for_each(|&o| got.put(u + o));
        }
    }
    for its in &more {
        its.numbers().into_iter().for_each(|u| got.put(u));
    }
    got.all().into_pyarray(py)
}

/// whether `u` is one of these numbers, which rise
fn holds(its: &PyReadonlyArray1<i32>, u: i64) -> bool {
    its.as_slice().is_ok_and(|its| its.binary_search(&(u as i32)).is_ok())
}

/// Whether one of the cells `cells` is among `its`, which rise
#[pyfunction]
pub fn meets(cells: Vec<i64>, its: PyReadonlyArray1<i32>) -> bool {
    cells.into_iter().any(|u| holds(&its, u))
}

/// WHERE A ROUTE STANDS ON ANOTHER'S GROUND -> (its cells, its vias' places), of those in `cells` and `vias`, in their order. `reach`: how many routes have each cell
/// within a track's reach, its own among them; `near`: how many have each place within a via's reach of a via, and of a track, and both for the smaller via, which
/// `small` says of each of `vias`. `own`: the ground of the route itself for its vias among tracks, and for its smaller ones. `kin`: of each route that is no foe the
/// ground it takes, [cells, places by its vias, by its tracks, and both for the smaller via].
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn on_others(reach: PyRef<CellTable>, near: (PyRef<CellTable>, PyRef<CellTable>, PyRef<CellTable>, PyRef<CellTable>), cells: Cells, vias: Vec<i64>, small: Vec<bool>,
                 own: (PyReadonlyArray1<i32>, PyReadonlyArray1<i32>), kin: Vec<Vec<PyReadonlyArray1<i32>>>) -> (Vec<i64>, Vec<i64>) {
    let of_kin = |which: usize, u: i64| kin.iter().filter(|its| holds(&its[which], u)).count() as i32;
    let on = cells.numbers().into_iter().filter(|&u| {
        let n = reach.num(u);
        n >= 2 && n - of_kin(0, u) >= 2
    });
    let on = on.collect();
    let sites = vias.into_iter().zip(small).filter(|&(i, small)| {
        let (v, t, own, k) = if small { (&near.2, &near.3, &own.1, 3) } else { (&near.0, &near.1, &own.0, 1) };
        let (v, t) = (v.num(i), t.num(i) - holds(own, i) as i32);
        v >= 2 && v - of_kin(k, i) >= 2 || t >= 1 && t - of_kin(k + 1, i) >= 1
    });
    (on, sites.map(|(i, _)| i).collect())
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(ground_round, m)?)?;
    m.add_function(wrap_pyfunction!(meets, m)?)?;
    m.add_function(wrap_pyfunction!(on_others, m)?)?;
    Ok(())
}
