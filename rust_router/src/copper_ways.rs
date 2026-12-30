//! THE WAYS OVER POURED COPPER, on a part of a board (py_router/ground_ties.py): from cell to cell of one net, through what joins the layers, and
//! through the places where a tie could stand, at its price.
//!
//! A way that is asked for is 20 mm long at most, and such a part has up to three million cells: only those are looked at that lie no farther than the
//! end that is found. (A search made for any graph set up every one of them for each way, on a list of all the steps that took ten times as much
//! memory as the copper.)

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use numpy::{IntoPyArray, PyArray1, PyReadonlyArray2};
use pyo3::prelude::*;
use rustc_hash::FxHashMap;

/// A place for a tie: the cells it would join, the mm from each of them to it, and whether the tie stands there
struct Site {
    cells: Vec<u32>,
    mm: f64,
    laid: bool,
}

/// The cells still to go on from: (mm, as bits: those of numbers from 0 on are in their order; the cell)
type Open = BinaryHeap<Reverse<(u64, u32)>>;

/// Of the tables `layers`, the net of each cell of a layer (0: no copper), a cell being `cell` mm wide. The cells are numbered through, layer by layer and
/// row by row, the sites after them. `links`: [(a cell, a cell, mm)]; `sites`: the cells that each joins, `half` mm from it
#[pyclass]
pub struct CopperWays {
    net: Vec<i32>,
    rows: i64,
    columns: i64,
    cell: f64,
    links: FxHashMap<u32, Vec<(u32, f64)>>,
    sites: Vec<Site>,
    at: FxHashMap<u32, Vec<u32>>,
    // the last search's: mm to each cell and site, where it was come to from, and which have any
    mm: Vec<f64>,
    from: Vec<u32>,
    seen: Vec<u32>,
}

impl CopperWays {
    fn come(&mut self, open: &mut Open, to: u32, mm: f64, from: u32) {
        let had = &mut self.mm[to as usize];
        if mm < *had {
            if *had == f64::INFINITY {
                self.seen.push(to);
            }
            *had = mm;
            self.from[to as usize] = from;
            open.push(Reverse((mm.to_bits(), to)));
        }
    }

    /// From the cells `from` on, no farther than `limit`, until one of `to` is reached: that one. `bare`: through no site without its tie
    fn search(&mut self, from: &[u32], to: &[u32], limit: f64, bare: bool) -> Option<u32> {
        for p in std::mem::take(&mut self.seen) {
            self.mm[p as usize] = f64::INFINITY;
        }
        let (cells, slant, mut open) = (self.net.len() as u32, self.cell * 2f64.sqrt(), Open::new());
        for &p in from {
            self.come(&mut open, p, 0.0, u32::MAX);
        }
        while let Some(Reverse((bits, p))) = open.pop() {
            let mm = f64::from_bits(bits);
            if mm > self.mm[p as usize] {
                continue;
            }
            if to.contains(&p) {
                return Some(p);
            }
            if p >= cells {
                let site = &self.sites[(p - cells) as usize];
                let (its, far) = (site.cells.clone(), mm + site.mm);
                for q in its.into_iter().filter(|_| far <= limit) {
                    self.come(&mut open, q, far, p);
                }
                continue;
            }
            let (row, column, net) = (p as i64 / self.columns % self.rows, p as i64 % self.columns, self.net[p as usize]);
            for (down, right) in [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)] {
                let far = mm + if down == 0 || right == 0 { self.cell } else { slant };
                let inside = (0..self.rows).contains(&(row + down)) && (0..self.columns).contains(&(column + right));
                let q = (p as i64 + down * self.columns + right) as u32;
                if inside && far <= limit && self.net[q as usize] == net {
                    self.come(&mut open, q, far, p);
                }
            }
            for (q, far) in self.links.get(&p).cloned().unwrap_or_default() {
                if mm + far <= limit {
                    self.come(&mut open, q, mm + far, p);
                }
            }
            for k in self.at.get(&p).cloned().unwrap_or_default() {
                let site = &self.sites[k as usize];
                if (site.laid || !bare) && mm + site.mm <= limit {
                    self.come(&mut open, cells + k, mm + site.mm, p);
                }
            }
        }
        None
    }
}

#[pymethods]
impl CopperWays {
    #[new]
    fn new(layers: Vec<PyReadonlyArray2<i32>>, cell: f64, links: Vec<(u32, u32, f64)>, sites: Vec<Vec<u32>>, half: f64) -> Self {
        let (rows, columns) = layers.first().map_or((0, 0), |l| l.as_array().dim());
        let net: Vec<i32> = layers.iter().flat_map(|l| l.as_array().iter().copied().collect::<Vec<_>>()).collect();
        let (mut joined, mut at) = (FxHashMap::<u32, Vec<(u32, f64)>>::default(), FxHashMap::<u32, Vec<u32>>::default());
        for (a, b, mm) in links {
            joined.entry(a).or_default().push((b, mm));
            joined.entry(b).or_default().push((a, mm));
        }
        for (k, its) in sites.iter().enumerate() {
            for &p in its {
                at.entry(p).or_default().push(k as u32);
            }
        }
        let all = net.len() + sites.len();
        let sites = sites.into_iter().map(|cells| Site { cells, mm: half, laid: false }).collect();
        CopperWays { net, rows: rows as i64, columns: columns as i64, cell, links: joined, sites, at, mm: vec![f64::INFINITY; all], from: vec![0; all], seen: vec![] }
    }

    /// The site `k` is `half` mm from the cells it joins from now on (infinity: none may stand there); `laid`: its tie stands
    fn price(&mut self, k: usize, half: f64, laid: bool) {
        (self.sites[k].mm, self.sites[k].laid) = (half, laid);
    }

    /// (mm, [the sites it goes through, the last first]) of the shortest way from one of the cells `from` to one of `to`, None where none is shorter than `limit`
    fn way(&mut self, from: Vec<u32>, to: Vec<u32>, limit: f64, bare: bool) -> Option<(f64, Vec<u32>)> {
        let mut p = self.search(&from, &to, limit, bare)?;
        let (mm, cells, mut through) = (self.mm[p as usize], self.net.len() as u32, vec![]);
        while p != u32::MAX {
            if p >= cells {
                through.push(p - cells);
            }
            p = self.from[p as usize];
        }
        (mm < limit).then_some((mm, through))
    }

    /// (the cells no farther than `limit` from the nearest of the cells `from`, mm to each), over the copper and the ties there are
    #[allow(clippy::type_complexity)]
    fn reach<'py>(&mut self, py: Python<'py>, from: Vec<u32>, limit: f64) -> (Bound<'py, PyArray1<u32>>, Bound<'py, PyArray1<f64>>) {
        self.search(&from, &[], limit, true);
        let mut its: Vec<u32> = self.seen.iter().copied().filter(|&p| (p as usize) < self.net.len()).collect();
        its.sort_unstable();
        let mm: Vec<f64> = its.iter().map(|&p| self.mm[p as usize]).collect();
        (its.into_pyarray(py), mm.into_pyarray(py))
    }
}
