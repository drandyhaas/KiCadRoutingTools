//! The bus step's ends on the ball lattice (awx/lattice_ends.py), the parts of it every lane's laying runs through,
//! ported exactly: ONE LANE'S WAY OUT of an array (route()), and THE OTHER BALLS' COPPER, PLANNED (serve(), of which
//! the one gate asks only the balls left) with the kept sites a lane's copper stands on (taken()).
//!
//! THE ROUTE. Dijkstra over (layer, lattice point) from the lane's ball to the array's edge: a step along a row or
//! column on a layer, the ball's first step on the pads' layer also on the diagonal, a via from the pads' layer to
//! each other layer; a step's price its length, a layer's dearness, the ring's, and what standing there costs (another
//! lane's track or via in the way, a pattern's site another ball wants, a track between two vias); the lane's end
//! priced by the caller's `exit_cost(layer, (i, j))`, asked of each edge point the search reaches, in the order it
//! reaches them.
//!
//! EXACT: every cost is formed from the same operations in the same order as the Python, so the same doubles; the heap
//! orders entries as Python's tuples (d, layer, (i, j)) do, the steps are tried in the Python's order and a point's
//! way is replaced only by a strictly cheaper one, so the same points are settled in the same order and the same path
//! comes back. The plan of the other balls' copper has no arithmetic at all: the same tests in the same order.
//!
//! THE ARRAY'S LIVE STATE -- each layer's tracks and the vias, a point's owner -- is kept here as arrays
//! (`LatticeState`), by THE VERSION OF THE ARRAY'S ROUTES the Python gives every set of them (lattice_ends: a new
//! number at each lane put or taken off, a state gone back to has the one it had). A lane put or taken off is
//! followed here point by point; a state gone back to is reached by undoing those steps; and wherever the arrays are
//! not at the version asked of them they are read again off the Python's own dicts, as every call once did -- so
//! nothing here can fall out of step with them. The kept supply sites have no version: read off their dict each call.
//!
//! A SEARCH KEPT. A lane's search on a state comes to the same points in the same order by the same ways whatever its
//! exits are charged; the prices only choose among the exits it came to, and say where it may stop. So the state keeps
//! each lane's last search with all it read (`Tree`), and a lane laid again with all of that as it was -- as every lane
//! is by a pass that moves nothing -- has that search's exits priced in their order, and is searched again only where
//! the prices send it past where the kept search stopped.
//!
//! A SEARCH THAT KNOWS WHAT THE EXITS COST. Where the caller gives the prices of all of them at once (`Ahead`), the least
//! that any way on from a point can cost is known before the search: as if nothing stood in its way. So it is asked first
//! what the best way out costs, going by what each point has before it, and then searched as above, but only on the points
//! that a way as cheap as that can pass. The ways to those are made in the same order from the same points, and the same
//! way comes back; on the half-pitch lattice of a part with eighty pins one search came to forty thousand points before.

use numpy::{PyReadonlyArray1, PyReadwriteArray1};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyString};
use rustc_hash::FxHashMap;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

const ORTH: [(i32, i32); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];
/// the eight steps: along the row and the column (ORTH), then the diagonals. A cut step's bit in a point's mask is
/// its place here: the step (DIR8[k]) out of that point does not clear a pad (Array.cut)
const DIR8: [(i32, i32); 8] = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)];
/// the steps kept to go back by, at most: past it they are dropped, and a state from before is read off the dicts
const TRAIL_MAX: usize = 1 << 20;
/// no net (a net's number is never this)
const NO_NET: i64 = i64::MIN;

/// A point of the search in the heap, least first as Python's heapq orders its tuples (d, layer, (i, j)): the cost's
/// bits -- a cost is a sum of prices none below zero, never -0.0 nor NaN, and such doubles sort as their bits do --
/// then the layer, i and j packed in that order.
type Entry = Reverse<(u64, u64)>;

#[inline]
fn entry(d: f64, li: usize, i: i32, j: i32) -> Entry {
    Reverse((d.to_bits(), ((li as u64) << 42) | ((i as u64) << 21) | (j as u64)))
}

#[derive(Clone, Copy)]
struct Grid {
    ni: i32,
    nj: i32,
}

impl Grid {
    #[inline]
    fn at(&self, i: i32, j: i32) -> Option<usize> {
        if 0 <= i && i < self.ni && 0 <= j && j < self.nj {
            Some((i * self.nj + j) as usize)
        } else {
            None
        }
    }
}

fn point(k: &Bound<'_, PyAny>, g: &Grid) -> PyResult<usize> {
    let (i, j): (i32, i32) = k.extract()?;
    g.at(i, j).ok_or_else(|| PyValueError::new_err(format!("lattice_route: a point off the lattice: ({i}, {j})")))
}

/// The array's live state as arrays: a row a layer (the owner of the track on each point, -1 none), then the vias'
/// row, then a row nothing is ever written on (a layer the array keeps no tracks of). An owner is a number: its name's
/// place in `names`, given once.
struct Mirror {
    g: Grid,
    ncell: usize,
    layers: Vec<String>,
    cells: Vec<i32>,
    /// the same, narrow: what a search kept is told to stand or not by (Tree)
    c16: Vec<i16>,
    /// the layers that carry a track on a point, counted (most points: none -- and nothing is read there)
    nocc: Vec<u8>,
    names: Vec<String>,
    /// an owner that is another net's way out ('#...'), not a bus lane
    other: Vec<bool>,
    ids: FxHashMap<String, i32>,
    tight: bool,
    vnear: Vec<(i32, i32)>,
    /// TWO TRACKS A STEP APART (lattice_ends.prepare's R.nb): a layer's row -> (the least centre to centre two
    /// tracks of two lanes stand at, how far a track a step beside a via is drawn off it along a row, along a column);
    /// empty where no two tracks a step apart can come nearer than that, however drawn off their vias -- nothing
    /// asked. `nbh`: the half pitch along a row, along a column
    nb: Vec<(f64, f64, f64)>,
    nbh: (f64, f64),
    /// FINE (lattice_ends' R.near; Array.near_tables): `fm` points to a half pitch (1: the half-pitch lattice, none
    /// of the rest asked), `fp` the lines' period (2 fm), `fpl` the pads' layer's row; what stands too near what, by a
    /// point's class ((i % fp) * fp + j % fp): another lane's track off a track (`ftt`), a via off a track or a track
    /// off a via (`ftv[0]` on the pads' layer, `ftv[1]` another), as steps; and a step on the diagonal's points beside
    /// it nearer its track than either end of it (`ftd`, a class -> the diagonal's way, DIR8's order past ORTH ->
    /// steps: lattice_ends.diag_shadow)
    fm: i32,
    fp: i32,
    fpl: usize,
    ftt: Vec<Vec<(i32, i32)>>,
    ftv: [Vec<Vec<(i32, i32)>>; 2],
    ftd: Vec<Vec<Vec<(i32, i32)>>>,
    /// HALF-PITCH (lattice_ends' R.pb; Array.pushed_into_pad): a layer's row -> a point's bits, bit b where a track on
    /// it, drawn off a via a step behind it (the point less ORTH[b]), comes too near a pad; empty: nothing asked
    pb: Vec<Vec<u8>>,
}

impl Mirror {
    fn new(ni: i32, nj: i32, layers: Vec<String>, tight: bool, vnear: Vec<(i32, i32)>) -> Self {
        let ncell = (ni * nj) as usize;
        let rows = layers.len() + 2;
        Mirror {
            g: Grid { ni, nj },
            ncell,
            layers,
            cells: vec![-1; rows * ncell],
            c16: vec![-1; rows * ncell],
            nocc: vec![0; ncell],
            names: Vec::new(),
            other: Vec::new(),
            ids: FxHashMap::default(),
            tight,
            vnear,
            nb: Vec::new(),
            nbh: (0.0, 0.0),
            fm: 1,
            fp: 2,
            fpl: 0,
            ftt: Vec::new(),
            ftv: [Vec::new(), Vec::new()],
            ftd: Vec::new(),
            pb: Vec::new(),
        }
    }

    /// FINE: the lattice's points `m` to a half pitch, `p` the period, `pl` the pads' layer's row, the near tables
    /// (`tt` a class, `tv` [pads' layer, another] a class, `td` a class the four diagonals) -- refused unless every
    /// class is given
    fn set_fine(
        &mut self,
        m: i32,
        p: i32,
        pl: usize,
        tt: Vec<Vec<(i32, i32)>>,
        tv: Vec<Vec<Vec<(i32, i32)>>>,
        td: Vec<Vec<Vec<(i32, i32)>>>,
    ) -> PyResult<()> {
        let nc = (p * p) as usize;
        if m < 2
            || p != 2 * m
            || pl >= self.layers.len()
            || tt.len() != nc
            || tv.len() != 2
            || tv.iter().any(|t| t.len() != nc)
            || td.len() != nc
            || td.iter().any(|t| t.len() != 4)
        {
            return Err(PyValueError::new_err(format!(
                "lattice_route: fine tables refused (m {m}, period {p}, pads' row {pl} of {}, {} track classes, {} via kinds, {} diagonal classes)",
                self.layers.len(),
                tt.len(),
                tv.len(),
                td.len()
            )));
        }
        let mut tv = tv;
        let t1 = tv.pop().unwrap_or_default();
        let t0 = tv.pop().unwrap_or_default();
        self.fm = m;
        self.fp = p;
        self.fpl = pl;
        self.ftt = tt;
        self.ftv = [t0, t1];
        self.ftd = td;
        Ok(())
    }

    #[inline]
    fn fine(&self) -> bool {
        self.fm > 1
    }

    /// a point's class in the fine lattice's period
    #[inline]
    fn cls(&self, i: i32, j: i32) -> usize {
        (i.rem_euclid(self.fp) * self.fp + j.rem_euclid(self.fp)) as usize
    }

    /// a layer's row's kind for the via table: 0 the pads' layer, 1 another
    #[inline]
    fn kind(&self, row: usize) -> usize {
        if row == self.fpl {
            0
        } else {
            1
        }
    }

    /// two tracks a step apart (`nb`, a layer's in the array's layer order, and `nbh`); none given: never asked
    fn set_nb(&mut self, nb: Vec<(f64, f64, f64)>, nbh: (f64, f64)) -> PyResult<()> {
        if nb.is_empty() {
            return Ok(());
        }
        if nb.len() != self.layers.len() {
            return Err(PyValueError::new_err(format!(
                "lattice_route: two tracks a step apart given for {} layers, the array has {}",
                nb.len(),
                self.layers.len()
            )));
        }
        self.nb = nb;
        self.nbh = nbh;
        Ok(())
    }

    /// HALF-PITCH: the ways a track drawn off a via beside it comes too near a pad (`rows`: a layer's row, in the
    /// array's layers' order, a point's bits) -- refused unless each row is the lattice's size
    fn set_push(&mut self, rows: Vec<Vec<u8>>) -> PyResult<()> {
        if rows.len() > self.layers.len() || rows.iter().any(|r| r.len() != self.ncell) {
            return Err(PyValueError::new_err(format!(
                "lattice_route: tracks drawn into a pad given for {} layers of {} points, the array has {} of {}",
                rows.len(),
                rows.first().map_or(0, |r| r.len()),
                self.layers.len(),
                self.ncell
            )));
        }
        self.pb = rows;
        Ok(())
    }

    /// HALF-PITCH: row k's bits at (i, j) (0 off the lattice, or where nothing is asked)
    #[inline]
    fn pb_at(&self, k: usize, i: i32, j: i32) -> u8 {
        if k >= self.pb.len() {
            return 0;
        }
        self.g.at(i, j).map_or(0, |f| self.pb[k][f])
    }

    #[inline]
    fn via_row(&self) -> usize {
        self.layers.len()
    }

    /// the row of a layer by its name: the row never written where the array keeps none of it
    fn row(&self, name: &str) -> usize {
        self.layers.iter().position(|x| x == name).unwrap_or(self.layers.len() + 1)
    }

    fn id_of(&mut self, v: &Bound<'_, PyAny>) -> PyResult<i32> {
        let cow = v.cast::<PyString>()?.to_cow()?;
        let s: &str = cow.as_ref();
        if let Some(&id) = self.ids.get(s) {
            return Ok(id);
        }
        let id = self.names.len() as i32;
        if id > i16::MAX as i32 {
            return Err(PyValueError::new_err("lattice_route: more owners of an array's copper than its state numbers"));
        }
        self.names.push(s.to_owned());
        self.other.push(s.starts_with('#'));
        self.ids.insert(s.to_owned(), id);
        Ok(id)
    }

    /// a place of `cells` written (a layer's row: the count of the point's layers with it)
    #[inline]
    fn write(&mut self, slot: usize, v: i32) {
        if slot < self.layers.len() * self.ncell {
            let was = self.cells[slot] >= 0;
            if was != (v >= 0) {
                let f = slot % self.ncell;
                if was {
                    self.nocc[f] -= 1;
                } else {
                    self.nocc[f] += 1;
                }
            }
        }
        self.cells[slot] = v;
        self.c16[slot] = v as i16;
    }

    /// the arrays read off the Python's dicts: each layer's tracks, the vias
    fn load(&mut self, occ: &Bound<'_, PyDict>, vias: &Bound<'_, PyDict>) -> PyResult<()> {
        self.cells.fill(-1);
        self.c16.fill(-1);
        self.nocc.fill(0);
        let (g, ncell) = (self.g, self.ncell);
        for k in 0..self.layers.len() {
            if let Some(d) = occ.get_item(&self.layers[k])? {
                for (p, v) in d.cast::<PyDict>()?.iter() {
                    let f = point(&p, &g)?;
                    let id = self.id_of(&v)?;
                    self.write(k * ncell + f, id);
                }
            }
        }
        let vr = self.via_row();
        for (p, v) in vias.iter() {
            let f = point(&p, &g)?;
            let id = self.id_of(&v)?;
            self.write(vr * ncell + f, id);
        }
        Ok(())
    }

    #[inline]
    fn via_at(&self, i: i32, j: i32) -> i32 {
        self.g.at(i, j).map_or(-1, |f| self.cells[self.via_row() * self.ncell + f])
    }

    /// some layer carries a track on the point (off the lattice: none)
    #[inline]
    fn any_track(&self, i: i32, j: i32) -> bool {
        self.g.at(i, j).map_or(false, |f| self.nocc[f] != 0)
    }

    /// site (i, j) can carry no reserved via (lattice_ends.taken, no lane left out): a lane's track on some layer, a
    /// lane's via on it or a step beside it -- or, where the rules leave no room beside a via, a lane's track a step
    /// beside it with a via or a kept site past that. `kept`: the kept sites, a point
    fn taken(&self, i: i32, j: i32, kept: &[bool]) -> bool {
        if self.any_track(i, j) {
            return true;
        }
        if self.tight {
            for &(a, c) in ORTH.iter() {
                let (fi, fj) = (i + 2 * a, j + 2 * c);
                if (self.via_at(fi, fj) >= 0 || self.g.at(fi, fj).map_or(false, |f| kept[f])) && self.any_track(i + a, j + c) {
                    return true;
                }
            }
        }
        if self.via_at(i, j) >= 0 {
            return true;
        }
        if self.pushes_into(i, j, kept) {
            return true;
        }
        if self.fine() {
            // (FINE: a lane's track too near a via on (i, j), on any layer)
            let cl = self.cls(i, j);
            for k in 0..self.layers.len() {
                for &(a, c) in &self.ftv[self.kind(k)][cl] {
                    if self.g.at(i + a, j + c).map_or(false, |f| self.cells[k * self.ncell + f] >= 0) {
                        return true;
                    }
                }
            }
        }
        if self.vnear.iter().any(|&(a, c)| self.via_at(i + a, j + c) >= 0) {
            return true;
        }
        // (HALF-PITCH: a lane's track a step beside (i, j) that a via there would draw into a pad, R.pb)
        for k in 0..self.pb.len() {
            for (b, &(a, c)) in ORTH.iter().enumerate() {
                if self.pb_at(k, i + a, j + c) >> b & 1 != 0
                    && self.g.at(i + a, j + c).map_or(false, |f| self.cells[k * self.ncell + f] >= 0)
                {
                    return true;
                }
            }
        }
        false
    }

    /// a via on (i, j) draws a lane's track a step beside it off it, into another lane's track a step past that --
    /// nearer than the rules once each is drawn off its vias (R.nb; lattice_ends.pushes_into)
    fn pushes_into(&self, i: i32, j: i32, kept: &[bool]) -> bool {
        if self.nb.is_empty() {
            return false;
        }
        let ncell = self.ncell;
        let track = |k: usize, ti: i32, tj: i32| self.g.at(ti, tj).map_or(-1, |f| self.cells[k * ncell + f]);
        for (k, &(need, px, py)) in self.nb.iter().enumerate() {
            for &(a, c) in ORTH.iter() {
                let o = track(k, i + a, j + c);
                if o < 0 {
                    continue;
                }
                let o2 = track(k, i + 2 * a, j + 2 * c);
                if o2 < 0 || o2 == o {
                    continue;
                }
                let (h, p) = if a != 0 { (self.nbh.0, px) } else { (self.nbh.1, py) };
                let (fi, fj) = (i + 3 * a, j + 3 * c);
                let w = self.via_at(fi, fj);
                let p2 = if (w >= 0 && w != o2) || self.g.at(fi, fj).map_or(false, |f| kept[f]) { p } else { 0.0 };
                if h - p - p2 < need - 1e-9 {
                    return true;
                }
            }
        }
        false
    }
}

/// What one route asks, beside the array's state: the lane, how it takes others' copper, the kept sites and the
/// points forbidden as the Python has them at this call, the prices.
struct Ask {
    ball: (i32, i32),
    lay: Vec<String>,
    layers: Vec<String>,
    net: i64,
    /// the lane's number among the owners (-2: it owns nothing yet), and whether it is a bus lane
    leg_id: i32,
    bus: bool,
    push: bool,
    /// the owners whose way out is never moved, by number, in order
    kept: Vec<i32>,
    /// the kept supply sites, a point; the points forbidden, a point
    mat: Vec<bool>,
    forb: Vec<bool>,
    step: f64,
    dear: Vec<f64>,
    ring: f64,
    soft_c: f64,
    rip: f64,
    sitec: f64,
    via_c: f64,
    inpad: f64,
    pat_c: f64,
    pat_site: (i32, i32),
    via_beside: bool,
}

impl Ask {
    /// the kept sites, the forbidden points and the kept owners read off the Python's own
    #[allow(clippy::too_many_arguments)]
    fn read(
        m: &Mirror,
        ball: (i32, i32),
        lay: Vec<String>,
        layers: Vec<String>,
        net: i64,
        matched: &Bound<'_, PyDict>,
        forbid: &Bound<'_, PyAny>,
        keep: &Bound<'_, PyAny>,
        leg: &str,
        push: bool,
        step: f64,
        dear: Vec<f64>,
        ring: f64,
        soft_c: f64,
        rip: f64,
        sitec: f64,
        via_c: f64,
        inpad: f64,
        pat_c: f64,
        pat_site: (i32, i32),
        via_beside: bool,
    ) -> PyResult<Ask> {
        let g = m.g;
        let mut kept: Vec<i32> = Vec::new();
        for k in keep.try_iter()? {
            let s = k?.extract::<String>()?;
            if let Some(&id) = m.ids.get(s.as_str()) {
                kept.push(id); // (a name that owns nothing stands in no one's way)
            }
        }
        kept.sort_unstable();
        kept.dedup();
        let mut mat: Vec<bool> = vec![false; m.ncell];
        for (p, _v) in matched.iter() {
            mat[point(&p, &g)?] = true;
        }
        let mut forb: Vec<bool> = vec![false; m.ncell];
        for p in forbid.try_iter()? {
            let (i, j): (i32, i32) = p?.extract()?;
            if let Some(f) = g.at(i, j) {
                forb[f] = true; // (a point off the lattice is never asked)
            }
        }
        if dear.len() != lay.len() {
            return Err(PyValueError::new_err("lattice_route: not a dearness a layer"));
        }
        Ok(Ask {
            ball,
            lay,
            layers,
            net,
            leg_id: m.ids.get(leg).copied().unwrap_or(-2),
            bus: !leg.starts_with('#'),
            push,
            kept,
            mat,
            forb,
            step,
            dear,
            ring,
            soft_c,
            rip,
            sitec,
            via_c,
            inpad,
            pat_c,
            pat_site,
            via_beside,
        })
    }
}

impl Ask {
    /// everything asked the same (the prices are numbers compared as numbers: none is NaN)
    fn same(&self, o: &Ask) -> bool {
        self.ball == o.ball
            && self.net == o.net
            && self.leg_id == o.leg_id
            && self.bus == o.bus
            && self.push == o.push
            && self.lay == o.lay
            && self.layers == o.layers
            && self.kept == o.kept
            && self.mat == o.mat
            && self.forb == o.forb
            && self.dear == o.dear
            && [self.step, self.ring, self.soft_c, self.rip, self.sitec, self.via_c, self.inpad, self.pat_c]
                == [o.step, o.ring, o.soft_c, o.rip, o.sitec, o.via_c, o.inpad, o.pat_c]
            && self.pat_site == o.pat_site
            && self.via_beside == o.via_beside
    }
}

/// What a search found: the best exit (its cost, layer index, i, j); every exit it priced, in the order it came to
/// them (the cost of the way there, the place: layer index * points + point); the cost of the way at which it
/// stopped -- every point cheaper it had gone on from (infinite: it ran out of points). Each point's way back stands on the
/// slate (`Slate::prev`): 0 none, k + 1 by the step DIR8[k] on its layer, 9 by a via from the pads' layer.
struct Found {
    best: Option<(f64, usize, i32, i32)>,
    exits: Vec<(f64, u32)>,
    stop: f64,
}

/// WHAT LIES BEFORE A POINT: the least that any way on from it to the edge can cost with the price of the exit there, its steps and its via bare, as if
/// nothing stood in its way. So it is never more than what a way costs, and from a point to the next it falls by no more than the step between them. A way
/// of steps along the rows and the columns to a side goes straight to it and along it: what lies along each side is worked out once (`sides`), and a
/// point asks the four.
struct Ahead {
    g: Grid,
    /// what an exit costs at each point, a layer of the route's
    price: Vec<Vec<f64>>,
    /// (the layer, what a step costs, the via's price, along the first row's points, the last's, the first column's, the last's): a layer by itself,
    /// and from the pads' layer by a via to each other
    sides: Vec<(usize, f64, f64, [Vec<f64>; 4])>,
}

impl Ahead {
    /// `edge`: the flat points of the edge, `prices`: of each of the route's layers what the exits cost there, in that order
    fn new(g: Grid, q: &Ask, edge: &[i64], prices: &[PyReadonlyArray1<'_, f64>]) -> PyResult<Ahead> {
        let (ni, nj, nl) = (g.ni as usize, g.nj as usize, q.lay.len());
        let round = 2 * (ni + nj) - 4;
        if prices.len() != nl || edge.len() != round || prices.iter().any(|p| p.len().ok() != Some(round)) {
            return Err(PyValueError::new_err("lattice_route: not a price a layer for each point of the edge"));
        }
        let (mut price, mut sides) = (Vec::with_capacity(nl), Vec::with_capacity(2 * nl));
        for its in prices {
            // (a layer's as its four sides, one after the other; a corner is in two)
            let mut at = vec![f64::NAN; 2 * (ni + nj)];
            for (&f, &x) in edge.iter().zip(its.as_slice()?) {
                let (i, j) = (f as usize / nj, f as usize % nj);
                if f < 0 || i >= ni {
                    return Err(PyValueError::new_err("lattice_route: an exit off the lattice"));
                }
                for (on, k) in [(i == 0, j), (i + 1 == ni, nj + j), (j == 0, 2 * nj + i), (j + 1 == nj, 2 * nj + ni + i)] {
                    if on {
                        at[k] = x;
                    }
                }
            }
            if at.iter().any(|x| x.is_nan()) {
                return Err(PyValueError::new_err("lattice_route: a point of the edge without a price"));
            }
            price.push(at);
        }
        let along = |its: &[f64], w: f64| {
            let mut v = its.to_vec();
            for k in 1..v.len() {
                v[k] = v[k].min(v[k - 1] + w);
            }
            for k in (1..v.len()).rev() {
                v[k - 1] = v[k - 1].min(v[k] + w);
            }
            v
        };
        let step = |li: usize| q.step + q.dear[li];
        for li in 0..nl {
            // (a way that goes on by a via to another layer costs the less of the two a step)
            for (of, w, via) in [(li, step(li), 0.0), (0, step(li).min(step(0)), q.via_c)].into_iter().take(if li == 0 { 1 } else { 2 }) {
                let a = &price[li];
                sides.push((of, w, via, [along(&a[..nj], w), along(&a[nj..2 * nj], w), along(&a[2 * nj..2 * nj + ni], w), along(&a[2 * nj + ni..], w)]));
            }
        }
        Ok(Ahead { g, price, sides })
    }

    /// what the exit costs at (i, j), a point of the edge
    #[inline]
    fn exit(&self, li: usize, i: i32, j: i32) -> f64 {
        let (ni, nj, a) = (self.g.ni as usize, self.g.nj as usize, &self.price[li]);
        let (i, j) = (i as usize, j as usize);
        if i == 0 { a[j] } else if i + 1 == ni { a[nj + j] } else if j == 0 { a[2 * nj + i] } else { a[2 * nj + ni + i] }
    }

    /// what lies before (i, j) on layer li
    #[inline]
    fn from(&self, li: usize, i: i32, j: i32) -> f64 {
        let (ni1, nj1) = (self.g.ni - 1, self.g.nj - 1);
        if i == 0 || i == ni1 || j == 0 || j == nj1 {
            return self.exit(li, i, j);
        }
        let mut least = f64::INFINITY;
        for (of, w, via, v) in &self.sides {
            if *of == li {
                let rows = (i as f64 * w + v[0][j as usize]).min((ni1 - i) as f64 * w + v[1][j as usize]);
                let cols = (j as f64 * w + v[2][i as usize]).min((nj1 - j) as f64 * w + v[3][i as usize]);
                least = least.min(rows.min(cols) + via);
            }
        }
        least
    }
}

/// What a search writes as it goes, kept from one to the next: an array's points times its layers, of which most searches come to some hundreds. What was
/// written is cleared, no more.
#[derive(Default)]
struct Slate {
    /// the cost of the way to each point of each layer, 1e18 none yet; and the points that have one
    dist: Vec<f64>,
    came: Vec<u32>,
    /// each point's way back (Found), of those the last search came to
    prev: Vec<u8>,
    /// (`search`: what standing on a point costs more, on a layer and beside two vias) and the points asked
    cell_x: Vec<f64>,
    asked: Vec<u32>,
    sq_st: Vec<u8>,
    sq_x: Vec<[f64; 2]>,
    sq: Vec<u32>,
}

impl Slate {
    fn ready(&mut self, ncell: usize, nl: usize, tight: bool) {
        self.came.drain(..).for_each(|s| self.dist[s as usize] = 1e18);
        self.asked.drain(..).for_each(|s| self.cell_x[s as usize] = f64::NAN);
        self.sq.drain(..).for_each(|f| self.sq_st[f as usize] = 0);
        if self.dist.len() < nl * ncell {
            self.dist.resize(nl * ncell, 1e18);
            self.cell_x.resize(nl * ncell, f64::NAN);
            self.prev.resize(nl * ncell, 0);
        }
        if tight && self.sq_st.len() < ncell {
            self.sq_st.resize(ncell, 0);
            self.sq_x.resize(ncell, [f64::NAN; 2]);
        }
    }
}

type Way = (f64, Vec<(usize, i32, i32)>, Option<(i32, i32)>, (usize, i32, i32));

/// FINE (lattice_ends.fine_args): (m, the period, the pads' layer's row, the track table a class, the via tables [the
/// pads' layer, another] a class)
type FineArgs = (i32, i32, usize, Vec<Vec<(i32, i32)>>, Vec<Vec<Vec<(i32, i32)>>>, Vec<Vec<Vec<(i32, i32)>>>);

/// the best exit's way from the ball, read back off the points' ways back
fn way(g: Grid, ncell: usize, prev: &[u8], best: Option<(f64, usize, i32, i32)>, fm: i32) -> Option<Way> {
    let (cost, bl, bi, bj) = best?;
    let mut pts: Vec<(usize, i32, i32)> = Vec::new();
    let (mut l, mut i, mut j) = (bl, bi, bj);
    loop {
        pts.push((l, i, j));
        match prev[l * ncell + (i * g.nj + j) as usize] {
            0 => break,
            9 => l = 0,
            k if k >= 17 => {
                // (FINE: a ball's first step along the row or the column past its own pad, fm points)
                let (a, c) = DIR8[(k - 17) as usize];
                for _ in 1..fm {
                    i -= a;
                    j -= c;
                    pts.push((l, i, j));
                }
                i -= a;
                j -= c;
            }
            k => {
                let (a, c) = DIR8[(k - 1) as usize];
                // (a ball's first step on the diagonal: fm points of the lattice, each on the way)
                if k > 4 {
                    for _ in 1..fm {
                        i -= a;
                        j -= c;
                        pts.push((l, i, j));
                    }
                }
                i -= a;
                j -= c;
            }
        }
    }
    pts.reverse();
    let via = pts.windows(2).find(|w| w[0].0 != w[1].0).map(|w| (w[1].1, w[1].2));
    Some((cost, pts, via, (bl, bi, bj)))
}

/// One lane's cheapest way out of the array on the state `m` (lattice_ends.route), searched. `seen`: the prices of
/// the first exits it will come to, where they were asked already (a kept search gone over again that did not reach
/// far enough: the same exits in the same order, not asked twice). `ahead`: what the exits cost, where it is known of all
/// (then none is asked of `exit_cost`, and what is found has the best way alone, no other exits).
#[allow(clippy::too_many_arguments)]
fn search<'py>(
    py: Python<'py>,
    m: &Mirror,
    q: &Ask,
    free: &Bound<'py, PyDict>,
    cut: &Bound<'py, PyDict>,
    pat: &[i32],
    vc: &mut [u8],
    valid: &Bound<'py, PyAny>,
    exit_cost: &Bound<'py, PyAny>,
    seen: &[f64],
    ahead: Option<&Ahead>,
    slate: &mut Slate,
) -> PyResult<Found> {
    let g = m.g;
    let (ni, nj) = (g.ni, g.nj);
    let ncell = m.ncell;
    let (lay, layers) = (&q.lay, &q.layers);
    let nl = lay.len();
    let (tight, vnear) = (m.tight, &m.vnear);
    let (ball, net, push, bus, leg_id) = (q.ball, q.net, q.push, q.bus, q.leg_id);
    let (step, dear, ring, soft_c, sitec, via_c, inpad, pat_c, pat_site, via_beside) =
        (q.step, &q.dear, q.ring, q.soft_c, q.sitec, q.via_c, q.inpad, q.pat_c, q.pat_site, q.via_beside);
    let (mat_a, forb) = (&q.mat, &q.forb);
    if pat.len() != ncell || vc.len() != ncell {
        return Err(PyValueError::new_err("lattice_route: pat / vcache not the lattice's size"));
    }
    // ---- the owners: what each is to this lane (hard: in its way, no going through; soft: a price to go through --
    // lattice_ends.route's hard() and soft()), read off its number
    let kept_o = &q.kept;
    let soft_push = q.rip / soft_c;
    let hard = |id: i32| -> bool {
        if id < 0 || id == leg_id {
            return false;
        }
        (!kept_o.is_empty() && kept_o.binary_search(&id).is_ok()) || !(bus && (push || m.other[id as usize]))
    };
    let soft = |id: i32| -> f64 {
        if id < 0 || !bus || id == leg_id {
            0.0
        } else if m.other[id as usize] {
            1.0
        } else if push {
            soft_push
        } else {
            0.0
        }
    };
    let not_leg = |id: i32| id >= 0 && id != leg_id;
    // ---- the fixed facts of the route's layers
    let mut free_l: Vec<PyReadonlyArray1<'py, u8>> = Vec::with_capacity(nl);
    let mut cut_l: Vec<PyReadonlyArray1<'py, u8>> = Vec::with_capacity(nl);
    for l in lay {
        free_l.push(
            free.get_item(l)?
                .ok_or_else(|| PyValueError::new_err(format!("lattice_route: no free points for {l}")))?
                .extract()?,
        );
        cut_l.push(
            cut.get_item(l)?
                .ok_or_else(|| PyValueError::new_err(format!("lattice_route: no cut steps for {l}")))?
                .extract()?,
        );
    }
    let free_s: Vec<&[u8]> = free_l.iter().map(|a| a.as_slice()).collect::<Result<_, _>>()?;
    let cut_s: Vec<&[u8]> = cut_l.iter().map(|a| a.as_slice()).collect::<Result<_, _>>()?;
    let lay_k: Vec<usize> = lay.iter().map(|l| m.row(l)).collect();
    let all_k: Vec<usize> = layers.iter().map(|l| m.row(l)).collect();
    let lay_py: Vec<Bound<'py, PyString>> = lay.iter().map(|l| PyString::new(py, l)).collect();
    let fball = g.at(ball.0, ball.1).ok_or_else(|| PyValueError::new_err("lattice_route: the ball off the lattice"))?;
    // (where each route layer's dearness is paid: its mask, None everywhere)

    let cells = &m.cells;
    let vrow = m.via_row() * ncell;
    let via_at_cell = |i: i32, j: i32| g.at(i, j).map_or(-1, |f| cells[vrow + f]);
    let mat_at = |i: i32, j: i32| g.at(i, j).map_or(false, |f| mat_a[f]);
    let occ_at = |k: usize, i: i32, j: i32| g.at(i, j).map_or(-1, |f| cells[k * ncell + f]);

    let nocc = &m.nocc;
    let nocc_at = |i: i32, j: i32| g.at(i, j).map_or(0, |f| nocc[f]);
    // ---- TWO TRACKS A STEP APART (m.nb; empty: never asked): how far owner `own`'s track on (i, j) of row k is drawn
    // off a via a step behind it, toward (a, c) -- a via not its own, or a kept site; and whether `me`'s track on
    // (i, j) and `other`'s a step on, toward (a, c), stand nearer than the rules once each is drawn off its vias
    let nb_on = !m.nb.is_empty();
    let (fine, fm) = (m.fine(), m.fm);
    let drawn_off = |k: usize, i: i32, j: i32, a: i32, c: i32, own: i32| -> f64 {
        let (bi, bj) = (i - a, j - c);
        let w = via_at_cell(bi, bj);
        if (w >= 0 && w != own) || mat_at(bi, bj) {
            if a != 0 {
                m.nb[k].1
            } else {
                m.nb[k].2
            }
        } else {
            0.0
        }
    };
    let too_near = |k: usize, i: i32, j: i32, a: i32, c: i32, me: i32, other: i32| -> bool {
        let h = if a != 0 { m.nbh.0 } else { m.nbh.1 };
        h - drawn_off(k, i, j, a, c, me) - drawn_off(k, i + a, j + c, -a, -c, other) < m.nb[k].0 - 1e-9
    };

    // ---- what standing on a point costs a track of this lane more -- asked from each point beside it, answered once:
    // nothing it reads moves while the lane is routed.
    // (where the rules leave no room beside a via: the point between two vias or kept sites, along the row and along the
    // column -- no layer's matter: 1 no track of this lane stands there; 2 with what each of the two costs more, NaN
    // nothing)
    slate.ready(ncell, nl, tight);
    let Slate { dist, came, prev, cell_x, asked, sq_st, sq_x, sq } = slate;
    // (`cell_x`, a layer's: NaN not asked yet, infinite where no track of this lane stands there)
    let mut cell = |li: usize, mi: i32, mj: i32, f: usize| -> Option<f64> {
        let had = cell_x[li * ncell + f];
        if !had.is_nan() {
            return if had.is_infinite() { None } else { Some(had) };
        }
        let got: Option<f64> = (|| {
            if forb[f] || free_s[li][f] == 0 {
                return None;
            }
            let (o, v) = (cells[lay_k[li] * ncell + f], cells[vrow + f]);
            let mut x = if o < 0 && v < 0 {
                0.0
            } else if hard(o) || hard(v) {
                return None;
            } else {
                soft_c * (soft(o) + soft(v))
            };
            if pat[f] >= 0 && pat[f] != fball as i32 {
                x += sitec;
            }
            if tight {
                if sq_st[f] == 0 {
                    let mut shut = false;
                    let mut more = [f64::NAN; 2];
                    for (n, ((a1, b1), (a2, b2))) in
                        [((mi + 1, mj), (mi - 1, mj)), ((mi, mj + 1), (mi, mj - 1))].into_iter().enumerate()
                    {
                        let w1 = via_at_cell(a1, b1);
                        if !((w1 >= 0 && not_leg(w1)) || mat_at(a1, b1)) {
                            continue;
                        }
                        let w2 = via_at_cell(a2, b2);
                        let v2 = (w2 >= 0 && not_leg(w2)) || mat_at(a2, b2);
                        if v2 {
                            if hard(w1) && hard(w2) {
                                shut = true;
                                break;
                            }
                            let m1 = if mat_at(a1, b1) { 1.0 } else { 0.0 };
                            let m2 = if mat_at(a2, b2) { 1.0 } else { 0.0 };
                            more[n] = soft_c * (soft(w1) + soft(w2) + m1 + m2) + 0.0;
                            if (hard(w1) && !(mat_at(a2, b2) || soft(w2) != 0.0))
                                || (hard(w2) && !(mat_at(a1, b1) || soft(w1) != 0.0))
                            {
                                shut = true;
                                break;
                            }
                        }
                    }
                    sq_st[f] = if shut { 1 } else { 2 };
                    sq.push(f as u32);
                    sq_x[f] = more;
                }
                if sq_st[f] == 1 {
                    return None;
                }
                for t in sq_x[f] {
                    if !t.is_nan() {
                        x += t;
                    }
                }
            }
            if nb_on {
                // (another lane's track a step beside it on this layer, nearer than the rules once both are drawn
                // off their vias: in the way, as a track on the point itself is)
                let k = lay_k[li];
                if k < m.nb.len() {
                    for &(a, c) in ORTH.iter() {
                        let o2 = occ_at(k, mi + a, mj + c);
                        if !not_leg(o2) || !too_near(k, mi, mj, a, c, leg_id, o2) {
                            continue;
                        }
                        if hard(o2) {
                            return None;
                        }
                        x += soft_c * soft(o2);
                    }
                }
            }
            let pbits = m.pb_at(lay_k[li], mi, mj);
            if pbits != 0 {
                // (HALF-PITCH: a via a step behind the point that would draw its track into a pad -- another lane's
                // in the way as a track on the point is; a site another ball wants, priced as a track on it)
                for (b, &(a, c)) in ORTH.iter().enumerate() {
                    if pbits >> b & 1 == 0 {
                        continue;
                    }
                    let (si, sj) = (mi - a, mj - c);
                    let w = via_at_cell(si, sj);
                    if not_leg(w) {
                        if hard(w) {
                            return None;
                        }
                        x += soft_c * soft(w);
                    } else if w < 0 {
                        if let Some(f2) = g.at(si, sj) {
                            if (pat[f2] >= 0 && pat[f2] != fball as i32) || mat_a[f2] {
                                x += sitec;
                            }
                        }
                    }
                }
            }
            if fine {
                // (FINE: another lane's track too near on this layer, a via too near -- in the way as on the point)
                let cl = m.cls(mi, mj);
                let k = lay_k[li];
                if k < m.layers.len() {
                    for &(a, c) in &m.ftt[cl] {
                        let o2 = occ_at(k, mi + a, mj + c);
                        if !not_leg(o2) {
                            continue;
                        }
                        if hard(o2) {
                            return None;
                        }
                        x += soft_c * soft(o2);
                    }
                }
                for &(a, c) in &m.ftv[m.kind(k)][cl] {
                    let w = via_at_cell(mi + a, mj + c);
                    if !not_leg(w) {
                        continue;
                    }
                    if hard(w) {
                        return None;
                    }
                    x += soft_c * soft(w);
                }
                // (...and a site of the pattern another ball wants, too near the track to keep its via: priced as a
                // track on the site is -- where the site stands on the point's row or its column, so a track that
                // passes it beside pays once, as one through it on the half-pitch lattice does)
                for &(a, c) in &m.ftv[m.kind(k)][cl] {
                    if (a == 0) == (c == 0) {
                        continue;
                    }
                    if let Some(f2) = g.at(mi + a, mj + c) {
                        if pat[f2] >= 0 && pat[f2] != fball as i32 {
                            x += sitec;
                        }
                    }
                }
            }
            Some(x)
        })();
        cell_x[li * ncell + f] = got.unwrap_or(f64::INFINITY);
        asked.push((li * ncell + f) as u32);
        got
    };

    let mut exits: Vec<(f64, u32)> = Vec::new();
    let mut stop = f64::INFINITY;
    let mut hq: BinaryHeap<Entry> = BinaryHeap::new();
    let mut best: Option<(f64, usize, i32, i32)> = None;
    let (ni1, nj1) = (ni - 1, nj - 1);
    // (with what lies before each point: first by that, for what the best way costs; then as without it, where a way can cost that)
    let mut most = f64::INFINITY;
    for first in if ahead.is_some() { &[true, false][..] } else { &[false][..] } {
    let first = *first;
    if let (false, Some(b)) = (first, best) {
        most = b.0 + 1e-6;
        came.drain(..).for_each(|s| dist[s as usize] = 1e18);
        hq.clear();
        best = None;
    } else if !first && ahead.is_some() {
        break; // (no way at all)
    }
    dist[fball] = 0.0;
    prev[fball] = 0;
    came.push(fball as u32);
    hq.push(entry(0.0, 0, ball.0, ball.1));
    while let Some(Reverse((db, at))) = hq.pop() {
        let (li, i, j) = ((at >> 42) as usize, ((at >> 21) & 0x1f_ffff) as i32, (at & 0x1f_ffff) as i32);
        let f = (i * nj + j) as usize;
        let d = match ahead {
            Some(h) if first => {
                let d = dist[li * ncell + f];
                if f64::from_bits(db) > d + h.from(li, i, j) {
                    continue;
                }
                d
            }
            _ => f64::from_bits(db),
        };
        if d > dist[li * ncell + f] + 1e-12 {
            continue;
        }
        if let Some(b) = best {
            if d >= b.0 {
                stop = d;
                break;
            }
        }
        if i == 0 || i == ni1 || j == 0 || j == nj1 {
            let x = match (ahead, seen.get(exits.len())) {
                (Some(h), _) => h.exit(li, i, j),
                (None, Some(&x)) => x,
                (None, None) => exit_cost.call1((&lay_py[li], (i, j)))?.extract::<f64>()?,
            };
            exits.push((d, (li * ncell + f) as u32));
            let c = d + x;
            if best.map_or(true, |b| c < b.0) {
                best = Some((c, li, i, j));
            }
            if first {
                break;
            }
            continue;
        }
        // (the steps, in the Python's order: along the row and the column -- in the ring round the balls a step that
        // stays as near the edge costs the ring's more -- then, a ball's first on the pads' layer, the diagonals. A
        // step's place here is its bit in a point's cut mask, DIR8's)
        let base = step + dear[li];
        let dp = i.min(ni1 - i).min(j).min(nj1 - j);
        let ringed = ring != 0.0 && dp <= 2 * fm - 1;
        let at_ball = li == 0 && (i, j) == ball;
        let nsteps = if at_ball { 8 } else { 4 };
        for (k, &(a, c)) in DIR8.iter().enumerate().take(nsteps) {
            // (a ball's first step on the diagonal goes fm points on: to the site beside it. FINE: so does its first
            // along the row or the column where the point beside it is in its own pad, no track's -- past it)
            let long_o = fine && at_ball && k < 4 && g.at(i + a, j + c).map_or(true, |tf| free_s[li][tf] == 0);
            let n = if k < 4 && !long_o { 1 } else { fm };
            let (mi, mj) = (i + a * n, j + c * n);
            let (lj, w0) = if long_o {
                (li, base * n as f64)
            } else if k < 4 {
                // (base + 0.0 where the step leaves the ring's depth, as the Python adds it: base itself)
                (li, if ringed && mi.min(ni1 - mi).min(mj).min(nj1 - mj) == dp { base + ring } else { base })
            } else {
                (0, step * 1.4 * n as f64)
            };
            let mf = match g.at(mi, mj) {
                Some(x) => x,
                None => continue,
            };
            let s = lj * ncell + mf;
            // (a point already reached as cheaply as the bare step reaches it: what standing there costs more is
            // never below zero, and sums round in order -- the step cannot better it, and is not priced)
            if d + w0 >= dist[s] {
                continue;
            }
            if cut_s[lj][f] & (1u8 << k) != 0 {
                continue;
            }
            let mut cx = match cell(lj, mi, mj, mf) {
                Some(x) => x,
                None => continue,
            };
            if n > 1 {
                // (...each point on the way stood on as the last -- but one in the ball's own pad, no track's: the
                // step's cut bit has the track past it clear of every other pad)
                let mut ok = true;
                for t in 1..n {
                    let (ti, tj) = (i + a * t, j + c * t);
                    let tf = match g.at(ti, tj) {
                        Some(x) => x,
                        None => {
                            ok = false;
                            break;
                        }
                    };
                    if at_ball && free_s[lj][tf] == 0 {
                        continue;
                    }
                    match cell(lj, ti, tj, tf) {
                        Some(x) => cx += x,
                        None => {
                            ok = false;
                            break;
                        }
                    }
                }
                if !ok {
                    continue;
                }
            }
            if fine && k >= 4 {
                // (FINE: the step on the diagonal passes points beside it nearer its track than its own points stand
                // -- lattice_ends.diag_shadow: another lane's track on one is in the way, as on the step's points)
                let mut ok = true;
                'shadow: for t in 0..n {
                    let (si, sj) = (i + a * t, j + c * t);
                    for &(oa, oc) in &m.ftd[m.cls(si, sj)][k - 4] {
                        let o2 = occ_at(lay_k[lj], si + oa, sj + oc);
                        if !not_leg(o2) {
                            continue;
                        }
                        if hard(o2) {
                            ok = false;
                            break 'shadow;
                        }
                        cx += soft_c * soft(o2);
                    }
                }
                if !ok {
                    continue;
                }
            }
            let w = w0 + cx;
            if d + w < dist[s] {
                let on = ahead.map_or(0.0, |h| h.from(lj, mi, mj));
                if d + w + on > most {
                    continue;
                }
                if dist[s] == 1e18 {
                    came.push(s as u32);
                }
                dist[s] = d + w;
                prev[s] = if long_o { 17 + k as u8 } else { k as u8 + 1 };
                hq.push(entry(if first { d + w + on } else { d + w }, lj, mi, mj));
            }
        }
        // (a via costs its bare price at the least: where every other layer is reached here as cheaply as that, it
        // betters none of them, and whether one may stand here is not asked)
        if li == 0 && (1..nl).any(|lj| d + via_c < dist[lj * ncell + f]) {
            // ---- the lane's via here: None where it cannot stand on p; else what it costs more.
            // (A point no layer carries a track on is not read layer by layer: each would add 0.0, which leaves a
            // sum of prices none below zero as it is)
            let vx: Option<f64> = (|| {
                if forb[f] {
                    return Ok::<Option<f64>, PyErr>(None);
                }
                if vc[f] == 0 {
                    vc[f] = if valid.call1(((i, j), net))?.is_truthy()? { 1 } else { 2 };
                }
                if vc[f] != 1 || hard(cells[vrow + f]) {
                    return Ok(None);
                }
                let mut x = soft_c * soft(cells[vrow + f]);
                if nocc[f] != 0 {
                    for &k in &all_k {
                        let o = cells[k * ncell + f];
                        if hard(o) {
                            return Ok(None);
                        }
                        x += soft_c * soft(o);
                    }
                }
                for &(a, c) in vnear {
                    let w = via_at_cell(i + a, j + c);
                    if hard(w) {
                        return Ok(None);
                    }
                    x += soft_c * (soft(w) + if mat_at(i + a, j + c) { 1.0 } else { 0.0 });
                }
                if nb_on {
                    // (a lane's track a step beside the via, drawn off it into another lane's track a step past that:
                    // nearer than the rules -- the lane beside is in the way)
                    for &(a, c) in ORTH.iter() {
                        let (bi, bj) = (i + a, j + c);
                        if nocc_at(bi, bj) == 0 {
                            continue;
                        }
                        for &k in &all_k {
                            if k >= m.nb.len() {
                                continue;
                            }
                            let o = occ_at(k, bi, bj);
                            if !not_leg(o) {
                                continue;
                            }
                            let o2 = occ_at(k, bi + a, bj + c);
                            if !not_leg(o2) || o2 == o {
                                continue;
                            }
                            let (h, p) = if a != 0 { (m.nbh.0, m.nb[k].1) } else { (m.nbh.1, m.nb[k].2) };
                            if h - p - drawn_off(k, bi + a, bj + c, -a, -c, o2) < m.nb[k].0 - 1e-9 {
                                if hard(o) {
                                    return Ok(None);
                                }
                                x += soft_c * soft(o);
                            }
                        }
                    }
                }
                if !m.pb.is_empty() {
                    // (HALF-PITCH: a lane's track a step beside the via that it would draw into a pad: in the way)
                    for (b, &(a, c)) in ORTH.iter().enumerate() {
                        for &k in &all_k {
                            if m.pb_at(k, i + a, j + c) >> b & 1 == 0 {
                                continue;
                            }
                            let o = occ_at(k, i + a, j + c);
                            if !not_leg(o) {
                                continue;
                            }
                            if hard(o) {
                                return Ok(None);
                            }
                            x += soft_c * soft(o);
                        }
                    }
                }
                if fine {
                    // (FINE: a lane's track too near the via, on any layer)
                    let cl = m.cls(i, j);
                    for &k in &all_k {
                        if k >= m.layers.len() {
                            continue;
                        }
                        for &(a, c) in &m.ftv[m.kind(k)][cl] {
                            let o = occ_at(k, i + a, j + c);
                            if !not_leg(o) {
                                continue;
                            }
                            if hard(o) {
                                return Ok(None);
                            }
                            x += soft_c * soft(o);
                        }
                    }
                }
                if tight {
                    for &(a, c) in ORTH.iter() {
                        let (bi, bj) = (i + a, j + c);
                        if nocc_at(bi, bj) == 0 {
                            continue;
                        }
                        let (fi, fj) = (i + 2 * a, j + 2 * c);
                        let squeezed = via_beside && (via_at_cell(fi, fj) >= 0 || mat_at(fi, fj));
                        for &k in &all_k {
                            let o = occ_at(k, bi, bj);
                            if hard(o) && (squeezed || !via_beside) {
                                return Ok(None);
                            }
                            x += soft_c * (soft(o) + if hard(o) { 1.0 } else { 0.0 });
                        }
                    }
                }
                Ok(Some(x))
            })()?;
            if let Some(vx) = vx {
                let w = via_c + (if (i, j) == ball { inpad } else { 0.0 }) + vx
                    + (if pat_c != 0.0 && (i, j) != pat_site { pat_c } else { 0.0 });
                for lj in 1..nl {
                    let s = lj * ncell + f;
                    if d + w < dist[s] {
                        let on = ahead.map_or(0.0, |h| h.from(lj, i, j));
                        if d + w + on > most {
                            continue;
                        }
                        if dist[s] == 1e18 {
                            came.push(s as u32);
                        }
                        dist[s] = d + w;
                        prev[s] = 9; // (from the pads' layer at this point)
                        hq.push(entry(if first { d + w + on } else { d + w }, lj, i, j));
                    }
                }
            }
        }
    }
    }
    Ok(Found { best, exits, stop })
}

/// One lane's cheapest way out of the array, the array's state read off the Python's dicts for this one call
/// (lattice_ends.route as it first stood; `LatticeState.route` keeps the state between calls): None, or (its cost,
/// its points [(layer index, i, j)], its via (i, j) or None, its exit (layer index, i, j)). `lay` the route's layers
/// (the pads' first), `layers` every layer (a via's tests read them in this order). `free` / `cut`: layer -> the
/// array's fixed points a track may stand on (u8 a point) / the steps out of a point that do not clear a pad (a bit
/// of DIR8 a point); `pat`: the flat index of the ball a point is the pattern's site of, else -1. `vcache`: this
/// net's via sites, 0 not yet asked, 1 a via may stand there, 2 not -- filled here from `valid(point, net)`. `occ`,
/// `vias`, `matched`: the array's live dicts. `nb` / `nbh`: two tracks a step apart, as `LatticeState`'s.
#[pyfunction]
#[pyo3(signature = (ni, nj, ball, lay, layers, free, cut, pat, vcache, valid, net, occ, vias, matched, forbid, keep,
                    leg, push, tight, vnear, step, dear, ring, soft_c, rip, sitec, via_c, inpad, pat_c, pat_site,
                    via_beside, exit_cost, nb=Vec::new(), nbh=(0.0, 0.0), fine=None, pb=Vec::new()))]
#[allow(clippy::too_many_arguments)]
pub fn lattice_route<'py>(
    py: Python<'py>,
    ni: i32,
    nj: i32,
    ball: (i32, i32),
    lay: Vec<String>,
    layers: Vec<String>,
    free: &Bound<'py, PyDict>,
    cut: &Bound<'py, PyDict>,
    pat: PyReadonlyArray1<'py, i32>,
    vcache: PyReadwriteArray1<'py, u8>,
    valid: &Bound<'py, PyAny>,
    net: i64,
    occ: &Bound<'py, PyDict>,
    vias: &Bound<'py, PyDict>,
    matched: &Bound<'py, PyDict>,
    forbid: &Bound<'py, PyAny>,
    keep: &Bound<'py, PyAny>,
    leg: &str,
    push: bool,
    tight: bool,
    vnear: Vec<(i32, i32)>,
    step: f64,
    dear: Vec<f64>,
    ring: f64,
    soft_c: f64,
    rip: f64,
    sitec: f64,
    via_c: f64,
    inpad: f64,
    pat_c: f64,
    pat_site: (i32, i32),
    via_beside: bool,
    exit_cost: &Bound<'py, PyAny>,
    nb: Vec<(f64, f64, f64)>,
    nbh: (f64, f64),
    fine: Option<FineArgs>,
    pb: Vec<Vec<u8>>,
) -> PyResult<Option<Way>> {
    let mut lname: Vec<String> = layers.clone();
    for l in &lay {
        if !lname.contains(l) {
            lname.push(l.clone());
        }
    }
    let mut m = Mirror::new(ni, nj, lname, tight, vnear);
    m.set_nb(nb, nbh)?;
    if let Some((fm, fp, fpl, tt, tv, td)) = fine {
        m.set_fine(fm, fp, fpl, tt, tv, td)?;
    }
    if !pb.is_empty() {
        m.set_push(pb)?;
    }
    m.load(occ, vias)?;
    let q = Ask::read(
        &m, ball, lay, layers, net, matched, forbid, keep, leg, push, step, dear, ring, soft_c, rip, sitec, via_c, inpad,
        pat_c, pat_site, via_beside,
    )?;
    let mut vcache = vcache;
    let mut slate = Slate::default();
    let got = search(py, &m, &q, free, cut, pat.as_slice()?, vcache.as_slice_mut()?, valid, exit_cost, &[], None, &mut slate)?;
    Ok(way(m.g, m.ncell, &slate.prev, got.best, m.fm))
}

/// What the plan of the other balls' copper reads that never changes once an array is prepared (lattice_ends.serve):
/// each ball of a net that ties -- its net, its via sites beside it in the order they are asked, where a via of its
/// net fits and stands on its plane -- and the points a strap may stand on.
struct Balls {
    /// a ball's point
    cell: Vec<usize>,
    /// a point's ball, -1 none
    at: Vec<i32>,
    net: Vec<i64>,
    /// a ball of a poured net
    plane: Vec<bool>,
    /// a via fits in the ball's own pad; ...of its net (valid); ...on its plane, where it must (okp)
    inpad: Vec<bool>,
    pad_valid: Vec<bool>,
    pad_okp: Vec<bool>,
    /// a ball's sites, in order: (the point, a via of its net fits there, it stands on its plane where it must)
    sites: Vec<Vec<(usize, bool, bool)>>,
    /// the points of the pads' layer the bare board leaves a track
    free0: Vec<bool>,
    /// the pads' layer's row
    pl: usize,
    /// a kept site's balls, as steps off it in the order they are asked (itself, then lattice_ends.balls_by)
    by: Vec<(i32, i32)>,
}

/// The balls the plan of the other balls' copper leaves with none (lattice_ends.serve's third answer, as points in
/// order): `mnet` the kept sites, a point's net (NO_NET none).
fn serve_left(m: &Mirror, b: &Balls, mnet: &[i64]) -> Vec<usize> {
    let g = m.g;
    let ncell = m.ncell;
    let vrow = m.via_row() * ncell;
    let cells = &m.cells;
    let nb = b.cell.len();
    let kept: Vec<bool> = mnet.iter().map(|&n| n != NO_NET).collect();
    let xy = |f: usize| ((f as i32) / g.nj, (f as i32) % g.nj);
    let mut vnet: Vec<i64> = vec![NO_NET; ncell]; // a site's planned via's net
    let mut own: Vec<i64> = vec![-1; nb]; // a ball's via's site, or the ball it straps to: a point
    let mut mids: Vec<bool> = vec![false; ncell]; // the points a planned strap stands on
    let mut tk: Vec<i8> = vec![-1; ncell]; // (taken() asked once a site: the state does not move under the plan)

    let via_l = |i: i32, j: i32| g.at(i, j).map_or(false, |f| cells[vrow + f] >= 0);
    macro_rules! vnet_at {
        ($i:expr, $j:expr) => {
            g.at($i, $j).map_or(false, |f| vnet[f] != NO_NET)
        };
    }
    // no lane's copper keeps a via off site s -- nor does a via planned here: where the rules leave no room beside a
    // via, a lane's track a step beside s with a planned via past it
    macro_rules! free {
        ($s:expr) => {{
            let s: usize = $s;
            let (i, j) = xy(s);
            if tk[s] < 0 {
                tk[s] = if m.taken(i, j, &kept) { 0 } else { 1 };
            }
            let mut v = tk[s] == 1;
            if v && m.tight {
                for &(a, c) in ORTH.iter() {
                    if vnet_at!(i + 2 * a, j + 2 * c) && m.any_track(i + a, j + c) {
                        v = false;
                        break;
                    }
                }
            }
            v
        }};
    }
    // no via stands too near s for one there: none planned here, no lane's
    macro_rules! spaced {
        ($s:expr) => {{
            let (i, j) = xy($s);
            !m.vnear.iter().any(|&(a, c)| vnet_at!(i + a, j + c) || via_l(i + a, j + c))
        }};
    }
    // a via on s would close a strap planned: one beside s with a via on its other side
    let fm = m.fm;
    let tv_pl = |i: i32, j: i32| -> &Vec<(i32, i32)> { &m.ftv[m.kind(b.pl)][m.cls(i, j)] };
    macro_rules! closes {
        ($s:expr) => {{
            let (i, j) = xy($s);
            if m.fine() {
                // (FINE: a strap planned too near s)
                tv_pl(i, j).iter().any(|&(a, c)| g.at(i + a, j + c).map_or(false, |f| mids[f]))
            } else {
                m.tight
                    && ORTH.iter().any(|&(a, c)| {
                        g.at(i + a, j + c).map_or(false, |f| mids[f])
                            && (via_l(i + 2 * a, j + 2 * c) || vnet_at!(i + 2 * a, j + 2 * c))
                    })
            }
        }};
    }
    // every ball a strap reaches from the served ball b0
    macro_rules! spread {
        ($b0:expr) => {{
            let mut stack: Vec<usize> = vec![$b0];
            while let Some(bb) = stack.pop() {
                let net = b.net[bb];
                let (i, j) = xy(b.cell[bb]);
                for &(a, c) in ORTH.iter() {
                    let n2 = match g.at(i + 2 * fm * a, j + 2 * fm * c) {
                        Some(f) if b.at[f] >= 0 => b.at[f] as usize,
                        _ => continue,
                    };
                    if b.net[n2] != net || own[n2] >= 0 {
                        continue;
                    }
                    // (the strap's points: between the ball and the next, 2 fm - 1 of them)
                    let mut pts: Vec<usize> = Vec::with_capacity((2 * fm - 1) as usize);
                    let mut ok = true;
                    for t in 1..2 * fm {
                        let (mi, mj) = (i + t * a, j + t * c);
                        let mid = match g.at(mi, mj) {
                            Some(f) => f,
                            None => {
                                ok = false;
                                break;
                            }
                        };
                        if !b.free0[mid] || cells[b.pl * ncell + mid] >= 0 || cells[vrow + mid] >= 0 || vnet[mid] != NO_NET {
                            ok = false;
                            break;
                        }
                        if m.fine() {
                            if tv_pl(mi, mj).iter().any(|&(x, y)| via_l(mi + x, mj + y) || vnet_at!(mi + x, mj + y)) {
                                ok = false;
                                break;
                            }
                        } else if m.tight
                            && (via_l(mi + c, mj + a) || vnet_at!(mi + c, mj + a))
                            && (via_l(mi - c, mj - a) || vnet_at!(mi - c, mj - a))
                        {
                            ok = false;
                            break;
                        }
                        pts.push(mid);
                    }
                    if !ok {
                        continue;
                    }
                    own[n2] = b.cell[bb] as i64;
                    for mid in pts {
                        mids[mid] = true;
                    }
                    stack.push(n2);
                }
            }
        }};
    }
    // a via's place for ball bb: on a site a ball of its net put one on, else a free site beside it that no other
    // net's group is kept and where a via closes no strap planned, else in its pad
    macro_rules! site_for {
        ($bb:expr) => {{
            let bb: usize = $bb;
            let net = b.net[bb];
            let mut got: Option<usize> = None;
            for &(s, _va, okp) in b.sites[bb].iter() {
                if vnet[s] == net && okp {
                    got = Some(s);
                    break;
                }
            }
            if got.is_none() {
                for &(s, va, okp) in b.sites[bb].iter() {
                    if vnet[s] == NO_NET && va && okp && (mnet[s] == NO_NET || mnet[s] == net) && free!(s) && spaced!(s) && !closes!(s)
                    {
                        got = Some(s);
                        break;
                    }
                }
            }
            if got.is_none() {
                let s = b.cell[bb];
                if b.inpad[bb]
                    && vnet[s] == NO_NET
                    && b.pad_valid[bb]
                    && b.pad_okp[bb]
                    && (mnet[s] == NO_NET || mnet[s] == net)
                    && free!(s)
                    && spaced!(s)
                {
                    got = Some(s);
                }
            }
            got
        }};
    }
    // 1. (the kept sites: the matching the lanes were routed under -- in the order of the sites)
    for s in 0..ncell {
        let net = mnet[s];
        if net == NO_NET {
            continue;
        }
        let (i, j) = xy(s);
        let mut found: Option<(usize, bool, bool)> = None;
        for &(a, c) in b.by.iter() {
            let bb = match g.at(i + a, j + c) {
                Some(f) if b.at[f] >= 0 => b.at[f] as usize,
                _ => continue,
            };
            if b.net[bb] != net || own[bb] >= 0 {
                continue;
            }
            if b.cell[bb] == s {
                if b.inpad[bb] {
                    found = Some((bb, b.pad_valid[bb], b.pad_okp[bb]));
                    break;
                }
            } else if let Some(&(_s, va, okp)) = b.sites[bb].iter().find(|x| x.0 == s) {
                found = Some((bb, va, okp));
                break;
            }
        }
        if let Some((bb, va, okp)) = found {
            if va && okp && free!(s) && spaced!(s) {
                vnet[s] = net;
                own[bb] = s as i64;
            }
        }
    }
    // (the balls in the order of their points, as the Python sorts them)
    let mut by_cell: Vec<usize> = (0..nb).collect();
    by_cell.sort_by_key(|&bb| b.cell[bb]);
    // 2. (the straps from them)
    let served: Vec<usize> = by_cell.iter().copied().filter(|&bb| own[bb] >= 0).collect();
    for bb in served {
        spread!(bb);
    }
    // 3. (each ball still left a via, the ball with the fewest places for one first)
    let rest: Vec<usize> = by_cell.iter().copied().filter(|&bb| own[bb] < 0).collect();
    if !rest.is_empty() {
        let mut keyed: Vec<(bool, usize, usize, usize)> = Vec::with_capacity(rest.len());
        for &bb in &rest {
            let net = b.net[bb];
            let mut n = 0usize;
            for &(s, va, okp) in b.sites[bb].iter() {
                if (vnet[s] == NO_NET || vnet[s] == net)
                    && va
                    && okp
                    && (mnet[s] == NO_NET || mnet[s] == net)
                    && (vnet[s] != NO_NET || free!(s))
                {
                    n += 1;
                }
            }
            keyed.push((!b.plane[bb], n, b.cell[bb], bb));
        }
        keyed.sort();
        for &(_p, _n, _c, bb) in &keyed {
            if own[bb] >= 0 {
                continue;
            }
            if let Some(s) = site_for!(bb) {
                vnet[s] = b.net[bb];
                own[bb] = s as i64;
                spread!(bb);
            }
        }
    }
    // 4. (a poured net's ball that hangs on a strap: a via of its own where one stands)
    let hang: Vec<usize> = by_cell
        .iter()
        .copied()
        .filter(|&bb| {
            if own[bb] < 0 || !b.plane[bb] {
                return false;
            }
            let (bi, bj) = xy(b.cell[bb]);
            let (ti, tj) = xy(own[bb] as usize);
            (ti - bi).abs() + (tj - bj).abs() == 2 * fm && (ti == bi || tj == bj)
        })
        .collect();
    for bb in hang {
        let (bi, bj) = xy(b.cell[bb]);
        let (ti, tj) = xy(own[bb] as usize);
        let (a, c) = ((ti - bi) / (2 * fm), (tj - bj) / (2 * fm));
        let pts: Vec<usize> = (1..2 * fm).map(|t| ((bi + t * a) * g.nj + bj + t * c) as usize).collect();
        for &mid in &pts {
            mids[mid] = false; // (its own strap is no strap to close)
        }
        if let Some(s) = site_for!(bb) {
            vnet[s] = b.net[bb];
            own[bb] = s as i64;
        } else {
            for &mid in &pts {
                mids[mid] = true;
            }
        }
    }
    by_cell.iter().copied().filter(|&bb| own[bb] < 0).map(|bb| b.cell[bb]).collect()
}

/// A SEARCH KEPT: everything it read, and what it found. A lane is laid again and again on a state that has not
/// moved -- a pass that moves nothing lays every lane again -- and its search on the same state comes to the same
/// points in the same order by the same ways, whatever its exits are charged: only which exit is the cheapest, and
/// how far the search must go to know it, are the prices' matter. So a search asked again with everything it read as
/// it was is not made again: its exits are priced in the order it came to them, to the first whose way there costs
/// no less than the best found -- where the search itself would stop. Where the prices send it past where the kept
/// search stopped, it is made afresh (the prices already asked not asked twice) and kept in its place.
struct Tree {
    cells: Vec<i16>,
    q: Ask,
    /// the Python's fixed facts it read, the very objects: the layers' free points and cut steps, the pattern's
    /// sites, and the net's via sites -- the array of them the test fills, which stands for the test (held in the
    /// test's place: the test is the array's own, and a state that held it would never be let go of)
    fixed: [Py<PyAny>; 4],
    found: Found,
    prev: Vec<u8>,
}

/// a kept search's name: the lane, pushing or not, its ball, how many layers, how many points are forbidden
type TreeKey = (i32, bool, u32, u8, u32);
/// the kept searches of one array take no more than this (bytes): past it they are all dropped, and made again
const TREES_MAX: usize = 32 << 20;

/// One array's live state, kept between calls by the version of its routes (see the head of this file), with what
/// is asked of it at every lane laid: the lane's way out (`route`), the kept sites its copper stands on (`taken_of`)
/// and the other balls its copper leaves with none (`unserved`).
#[pyclass]
pub struct LatticeState {
    m: Mirror,
    trees: FxHashMap<TreeKey, Tree>,
    trees_size: usize,
    /// the routes asked; those answered off a kept search
    asked: u64,
    kept_hits: u64,
    /// the version of the routes the arrays stand at; -1 none
    ver: i64,
    /// the steps to go back by, the last first undone: (a place in `cells`, what stood there before)
    trail: Vec<(u32, i32)>,
    /// the versions the arrays went through to stand where they do: (a version, the trail's length at it)
    marks: Vec<(i64, usize)>,
    balls: Option<Balls>,
    /// how often the arrays were read off the dicts
    loads: u64,
    slate: Slate,
}

impl LatticeState {
    fn sync(&mut self, ver: i64, occ: &Bound<'_, PyDict>, vias: &Bound<'_, PyDict>) -> PyResult<()> {
        if self.ver == ver && ver >= 0 {
            return Ok(());
        }
        self.ver = -1;
        self.trail.clear();
        self.marks.clear();
        self.m.load(occ, vias)?;
        self.ver = ver;
        self.marks.push((ver, 0));
        self.loads += 1;
        Ok(())
    }

    /// the arrays now stand at version v1
    fn stepped(&mut self, v1: i64) {
        self.ver = v1;
        if self.trail.len() > TRAIL_MAX {
            self.trail.clear();
            self.marks.clear();
        }
        self.marks.push((v1, self.trail.len()));
    }

    fn set(&mut self, slot: usize, v: i32) {
        self.trail.push((slot as u32, self.m.cells[slot]));
        self.m.write(slot, v);
    }

    /// a route's points after its first as places in `cells` (lattice_ends: `r['pts'][1:]`, each (layer, point))
    fn slots(&self, pts: &Bound<'_, PyAny>) -> PyResult<Vec<usize>> {
        let mut out = Vec::new();
        for (n, it) in pts.try_iter()?.enumerate() {
            if n == 0 {
                continue;
            }
            let (l, p): (Bound<'_, PyAny>, Bound<'_, PyAny>) = it?.extract()?;
            let cow = l.cast::<PyString>()?.to_cow()?;
            let row = self
                .m
                .layers
                .iter()
                .position(|x| x == cow.as_ref())
                .ok_or_else(|| PyValueError::new_err(format!("lattice_route: a route on a layer the array has not: {cow}")))?;
            out.push(row * self.m.ncell + point(&p, &self.m.g)?);
        }
        Ok(out)
    }

    fn kept_nets(&self, matched: &Bound<'_, PyDict>) -> PyResult<Vec<i64>> {
        let mut mnet = vec![NO_NET; self.m.ncell];
        for (p, it) in matched.iter() {
            mnet[point(&p, &self.m.g)?] = it.get_item(0)?.extract::<i64>()?;
        }
        Ok(mnet)
    }
}

#[pymethods]
impl LatticeState {
    /// an array of ni x nj points whose tracks stand on `layers`; `tight`: a track a step beside a via does not clear
    /// it; `vnear`: the steps off a via too near for another (lattice_ends.prepare)
    /// `nb` / `nbh`: two tracks a step apart (Mirror.nb), a layer's in `layers`' order; none: never asked
    #[new]
    #[pyo3(signature = (ni, nj, layers, tight, vnear, nb=Vec::new(), nbh=(0.0, 0.0)))]
    fn new(ni: i32, nj: i32, layers: Vec<String>, tight: bool, vnear: Vec<(i32, i32)>, nb: Vec<(f64, f64, f64)>,
           nbh: (f64, f64)) -> PyResult<Self> {
        let mut m = Mirror::new(ni, nj, layers, tight, vnear);
        m.set_nb(nb, nbh)?;
        Ok(LatticeState {
            m,
            trees: FxHashMap::default(),
            trees_size: 0,
            asked: 0,
            kept_hits: 0,
            ver: -1,
            trail: Vec::new(),
            marks: Vec::new(),
            balls: None,
            loads: 0,
            slate: Slate::default(),
        })
    }

    /// FINE (lattice_ends.fine_args): the lattice's points m to a half pitch, and what stands too near what (Mirror)
    #[pyo3(signature = (m, p, pl, tt, tv, td))]
    fn set_fine(
        &mut self,
        m: i32,
        p: i32,
        pl: usize,
        tt: Vec<Vec<(i32, i32)>>,
        tv: Vec<Vec<Vec<(i32, i32)>>>,
        td: Vec<Vec<Vec<(i32, i32)>>>,
    ) -> PyResult<()> {
        self.m.set_fine(m, p, pl, tt, tv, td)?;
        self.trees.clear();
        self.trees_size = 0;
        Ok(())
    }

    /// HALF-PITCH (lattice_ends.push_args): the ways a track drawn off a via beside it comes too near a pad (Mirror)
    fn set_push(&mut self, rows: Vec<Vec<u8>>) -> PyResult<()> {
        self.m.set_push(rows)?;
        self.trees.clear();
        self.trees_size = 0;
        Ok(())
    }

    /// lattice_ends.put, followed: lane `leg`'s route stands on its points (all but the first) and its via, the routes
    /// going from version v0 to v1. Arrays that do not stand at v0 are left: they are read again when next asked.
    #[pyo3(signature = (v0, v1, leg, pts, via))]
    fn put(&mut self, v0: i64, v1: i64, leg: &Bound<'_, PyAny>, pts: &Bound<'_, PyAny>, via: Option<(i32, i32)>) -> PyResult<()> {
        if self.ver != v0 || v0 < 0 {
            return Ok(());
        }
        self.ver = -1; // (not at any version until the whole route is followed)
        let id = self.m.id_of(leg)?;
        for slot in self.slots(pts)? {
            self.set(slot, id);
        }
        if let Some((i, j)) = via {
            let f = self.m.g.at(i, j).ok_or_else(|| PyValueError::new_err("lattice_route: a via off the lattice"))?;
            self.set(self.m.via_row() * self.m.ncell + f, id);
        }
        self.stepped(v1);
        Ok(())
    }

    /// lattice_ends.rip, followed: lane `leg`'s route taken off the points and the via that are still its own
    #[pyo3(signature = (v0, v1, leg, pts, via))]
    fn rip(&mut self, v0: i64, v1: i64, leg: &Bound<'_, PyAny>, pts: &Bound<'_, PyAny>, via: Option<(i32, i32)>) -> PyResult<()> {
        if self.ver != v0 || v0 < 0 {
            return Ok(());
        }
        self.ver = -1;
        let id = self.m.id_of(leg)?;
        for slot in self.slots(pts)? {
            if self.m.cells[slot] == id {
                self.set(slot, -1);
            }
        }
        if let Some((i, j)) = via {
            let f = self.m.g.at(i, j).ok_or_else(|| PyValueError::new_err("lattice_route: a via off the lattice"))?;
            let slot = self.m.via_row() * self.m.ncell + f;
            if self.m.cells[slot] == id {
                self.set(slot, -1);
            }
        }
        self.stepped(v1);
        Ok(())
    }

    /// lattice_ends.restore, followed: the routes gone back to version `ver` -- the steps since undone where the
    /// arrays came by it; else they are left, and read again when next asked. True where they now stand at `ver`
    fn back(&mut self, ver: i64) -> bool {
        if self.ver < 0 {
            return false;
        }
        match self.marks.iter().rposition(|&(v, _)| v == ver) {
            None => false,
            Some(mi) => {
                let n = self.marks[mi].1;
                while self.trail.len() > n {
                    let (slot, old) = self.trail.pop().unwrap();
                    self.m.write(slot as usize, old);
                }
                self.marks.truncate(mi + 1);
                self.ver = ver;
                true
            }
        }
    }

    /// the points where the arrays, if they stand at version `ver`, are not as the dicts are (0: as they are, or at
    /// another version and so read again when asked) -- the audit's reading of them
    fn differs(&self, ver: i64, occ: &Bound<'_, PyDict>, vias: &Bound<'_, PyDict>) -> PyResult<usize> {
        if self.ver != ver {
            return Ok(0);
        }
        let mut m2 = Mirror::new(self.m.g.ni, self.m.g.nj, self.m.layers.clone(), self.m.tight, self.m.vnear.clone());
        m2.load(occ, vias)?;
        let name = |m: &Mirror, id: i32| if id < 0 { None } else { Some(m.names[id as usize].clone()) };
        Ok((0..self.m.cells.len()).filter(|&s| name(&self.m, self.m.cells[s]) != name(&m2, m2.cells[s])).count())
    }

    /// (how often the arrays were read off the dicts, the routes asked, those answered off a kept search)
    #[getter]
    fn counts(&self) -> (u64, u64, u64) {
        (self.loads, self.asked, self.kept_hits)
    }

    /// lattice_ends.route on the routes at version `ver` (`occ`, `vias`: their dicts, read where the arrays are not
    /// at it); the rest as `lattice_route`. `prices`: what all the exits cost, where the caller has it at once -- (the flat
    /// points of the edge, [what an exit costs at each, a layer of `lay`]) -- as `exit_cost` would say it of each (Ahead)
    #[pyo3(signature = (ver, occ, vias, ball, lay, layers, free, cut, pat, vcache, valid, net, matched, forbid, keep,
                        leg, push, step, dear, ring, soft_c, rip, sitec, via_c, inpad, pat_c, pat_site, via_beside,
                        exit_cost, prices=None))]
    #[allow(clippy::too_many_arguments)]
    fn route<'py>(
        &mut self,
        py: Python<'py>,
        ver: i64,
        occ: &Bound<'py, PyDict>,
        vias: &Bound<'py, PyDict>,
        ball: (i32, i32),
        lay: Vec<String>,
        layers: Vec<String>,
        free: &Bound<'py, PyDict>,
        cut: &Bound<'py, PyDict>,
        pat: PyReadonlyArray1<'py, i32>,
        vcache: PyReadwriteArray1<'py, u8>,
        valid: &Bound<'py, PyAny>,
        net: i64,
        matched: &Bound<'py, PyDict>,
        forbid: &Bound<'py, PyAny>,
        keep: &Bound<'py, PyAny>,
        leg: &str,
        push: bool,
        step: f64,
        dear: Vec<f64>,
        ring: f64,
        soft_c: f64,
        rip: f64,
        sitec: f64,
        via_c: f64,
        inpad: f64,
        pat_c: f64,
        pat_site: (i32, i32),
        via_beside: bool,
        exit_cost: &Bound<'py, PyAny>,
        prices: Option<(PyReadonlyArray1<'py, i64>, Vec<PyReadonlyArray1<'py, f64>>)>,
    ) -> PyResult<Option<Way>> {
        self.sync(ver, occ, vias)?;
        self.asked += 1;
        let m = &self.m;
        let (g, ncell) = (m.g, m.ncell);
        let q = Ask::read(
            m, ball, lay, layers, net, matched, forbid, keep, leg, push, step, dear, ring, soft_c, rip, sitec, via_c,
            inpad, pat_c, pat_site, via_beside,
        )?;
        if let Some((edge, its)) = prices {
            // (no other asking is answered off such a search: it is not kept)
            let (h, mut vcache) = (Ahead::new(g, &q, edge.as_slice()?, &its)?, vcache);
            let found = search(py, m, &q, free, cut, pat.as_slice()?, vcache.as_slice_mut()?, valid, exit_cost, &[], Some(&h), &mut self.slate)?;
            return Ok(way(g, ncell, &self.slate.prev, found.best, m.fm));
        }
        let fball = g.at(ball.0, ball.1).ok_or_else(|| PyValueError::new_err("lattice_route: the ball off the lattice"))?;
        let key: TreeKey =
            (q.leg_id, push, fball as u32, q.lay.len() as u8, q.forb.iter().filter(|&&x| x).count() as u32);
        let vsites = vcache.as_any().clone();
        let fixed = [free.as_any(), cut.as_any(), pat.as_any(), &vsites];
        // ---- a search of this lane kept, with everything it read as it is now: gone over again, not made again
        let mut seen: Vec<f64> = Vec::new();
        if let Some(t) = self.trees.get(&key) {
            if t.cells == m.c16 && t.q.same(&q) && t.fixed.iter().zip(fixed.iter()).all(|(a, b)| a.is(*b)) {
                let lay_py: Vec<Bound<'py, PyString>> = q.lay.iter().map(|l| PyString::new(py, l)).collect();
                let mut best: Option<(f64, usize, i32, i32)> = None;
                let mut done = false;
                for &(d, at) in &t.found.exits {
                    if best.map_or(false, |b| d >= b.0) {
                        done = true;
                        break;
                    }
                    let (li, f) = ((at as usize) / ncell, (at as usize) % ncell);
                    let (i, j) = ((f as i32) / g.nj, (f as i32) % g.nj);
                    let x = exit_cost.call1((&lay_py[li], (i, j)))?.extract::<f64>()?;
                    seen.push(x);
                    let c = d + x;
                    if best.map_or(true, |b| c < b.0) {
                        best = Some((c, li, i, j));
                    }
                }
                // (every exit it came to priced, and none ended it: the search itself goes on to where the way
                // costs no less than the best -- no farther than the kept one went, or the kept one ran out)
                if done || t.found.stop.is_infinite() || best.map_or(false, |b| b.0 <= t.found.stop) {
                    self.kept_hits += 1;
                    return Ok(way(g, ncell, &t.prev, best, self.m.fm));
                }
            }
        }
        let mut vcache = vcache;
        let found = search(py, m, &q, free, cut, pat.as_slice()?, vcache.as_slice_mut()?, valid, exit_cost, &seen, None, &mut self.slate)?;
        let prev = self.slate.prev[..q.lay.len() * ncell].to_vec();
        let got = way(g, ncell, &prev, found.best, self.m.fm);
        // ---- kept, in the place of the one of its name
        let size = m.c16.len() * 2 + 2 * ncell + prev.len() + 16 * found.exits.len() + 256;
        if self.trees_size + size > TREES_MAX {
            self.trees.clear();
            self.trees_size = 0;
        }
        let t = Tree { cells: m.c16.clone(), q, fixed: fixed.map(|o| o.clone().unbind()), found, prev };
        if self.trees.insert(key, t).is_none() {
            self.trees_size += size;
        }
        Ok(got)
    }

    /// the other owners that the way `pts` of lane `leg` with its via stands on, or beside where the rules forbid it (lattice_ends.moved_by), the routes at version `ver`:
    /// what has to give way to it. `layers`: those the via passes
    #[pyo3(signature = (ver, occ, vias, matched, leg, pts, via, layers, via_beside))]
    #[allow(clippy::too_many_arguments)]
    fn moved_by(
        &mut self,
        ver: i64,
        occ: &Bound<'_, PyDict>,
        vias: &Bound<'_, PyDict>,
        matched: &Bound<'_, PyDict>,
        leg: &str,
        pts: Vec<(String, (i32, i32))>,
        via: Option<(i32, i32)>,
        layers: Vec<String>,
        via_beside: bool,
    ) -> PyResult<Vec<String>> {
        self.sync(ver, occ, vias)?;
        let m = &self.m;
        let (g, me) = (m.g, m.ids.get(leg).copied().unwrap_or(-2));
        let mut kept = vec![false; m.ncell];
        for (p, _v) in matched.iter() {
            kept[point(&p, &g)?] = true;
        }
        let kept_at = |i: i32, j: i32| g.at(i, j).is_some_and(|f| kept[f]);
        let on = |k: usize, i: i32, j: i32| g.at(i, j).map_or(-1, |f| m.cells[k * m.ncell + f]);
        let (via_at, other) = (|i: i32, j: i32| m.via_at(i, j), |o: i32| o >= 0 && o != me);
        let mut out = vec![false; m.names.len()];
        let mut put = |o: i32| {
            if other(o) {
                out[o as usize] = true;
            }
        };
        let way: Vec<(usize, i32, i32)> = pts.iter().map(|(l, (i, j))| (m.row(l), *i, *j)).collect();
        let under: Vec<usize> = layers.iter().map(|l| m.row(l)).collect();
        // (two tracks a step apart nearer than the rules once drawn off their vias: how far each is, `search`'s)
        let drawn_off = |k: usize, i: i32, j: i32, a: i32, c: i32, own: i32| {
            let w = via_at(i - a, j - c);
            if w >= 0 && w != own || kept_at(i - a, j - c) { if a != 0 { m.nb[k].1 } else { m.nb[k].2 } } else { 0.0 }
        };
        for &(k, i, j) in way.iter().skip(1) {
            put(on(k, i, j));
            put(via_at(i, j));
            if m.tight {
                for (a, c) in [(1, 0), (0, 1)] {
                    let (w1, w2) = (via_at(i + a, j + c), via_at(i - a, j - c));
                    if (kept_at(i + a, j + c) || other(w1)) && (kept_at(i - a, j - c) || other(w2)) {
                        put(w1);
                        put(w2);
                    }
                }
            }
            for (b, &(a, c)) in ORTH.iter().enumerate() {
                if m.pb_at(k, i, j) >> b & 1 != 0 {
                    put(via_at(i - a, j - c));
                }
                if k < m.nb.len() {
                    let o = on(k, i + a, j + c);
                    let h = if a != 0 { m.nbh.0 } else { m.nbh.1 };
                    if other(o) && h - drawn_off(k, i, j, a, c, me) - drawn_off(k, i + a, j + c, -a, -c, o) < m.nb[k].0 - 1e-9 {
                        put(o);
                    }
                }
            }
            if m.fine() {
                let cl = m.cls(i, j);
                m.ftt[cl].iter().for_each(|&(a, c)| put(on(k, i + a, j + c)));
                m.ftv[m.kind(k)][cl].iter().for_each(|&(a, c)| put(via_at(i + a, j + c)));
            }
        }
        if m.fine() {
            // (beside its steps on the diagonal: diag_shadow)
            for w in way.windows(2) {
                let ((k, i, j), (k2, i2, j2)) = (w[0], w[1]);
                let Some(d) = DIR8[4..].iter().position(|&d| k == k2 && d == (i2 - i, j2 - j)) else { continue };
                for &(a, c) in &m.ftd[m.cls(i, j)][d] {
                    if (k, i + a, j + c) != way[0] {
                        put(on(k, i + a, j + c));
                    }
                }
            }
        }
        if let Some((i, j)) = via {
            m.vnear.iter().for_each(|&(a, c)| put(via_at(i + a, j + c)));
            for &k in &under {
                put(on(k, i, j));
                if m.fine() && k < m.layers.len() {
                    m.ftv[m.kind(k)][m.cls(i, j)].iter().for_each(|&(a, c)| put(on(k, i + a, j + c)));
                }
            }
            for (b, &(a, c)) in ORTH.iter().enumerate() {
                let (bi, bj, fi, fj) = (i + a, j + c, i + 2 * a, j + 2 * c);
                // (a track beside this via alone stands, a hair off it: moved only where it would be between two)
                let squeezed = m.tight && (!via_beside || via_at(fi, fj) >= 0 || kept_at(fi, fj));
                for &k in &under {
                    let o = on(k, bi, bj);
                    if squeezed || m.pb_at(k, bi, bj) >> b & 1 != 0 {
                        put(o);
                    }
                    if k < m.nb.len() && other(o) {
                        let o2 = on(k, fi, fj);
                        let (h, p) = if a != 0 { (m.nbh.0, m.nb[k].1) } else { (m.nbh.1, m.nb[k].2) };
                        if other(o2) && o2 != o && h - p - drawn_off(k, fi, fj, -a, -c, o2) < m.nb[k].0 - 1e-9 {
                            put(o);
                        }
                    }
                }
            }
        }
        Ok(out.iter().zip(&m.names).filter(|(&o, _n)| o).map(|(_o, n)| n.clone()).collect())
    }

    /// the kept sites a lane's copper keeps a via off (lattice_ends.taken of each key of `matched`), as the dict's own
    /// keys in the dict's order
    fn taken_of<'py>(
        &mut self,
        ver: i64,
        occ: &Bound<'py, PyDict>,
        vias: &Bound<'py, PyDict>,
        matched: &Bound<'py, PyDict>,
    ) -> PyResult<Vec<Bound<'py, PyAny>>> {
        self.sync(ver, occ, vias)?;
        let g = self.m.g;
        let mut kept = vec![false; self.m.ncell];
        let mut keys: Vec<(Bound<'py, PyAny>, (i32, i32))> = Vec::with_capacity(matched.len());
        for (p, _it) in matched.iter() {
            let (i, j): (i32, i32) = p.extract()?;
            if let Some(f) = g.at(i, j) {
                kept[f] = true;
            }
            keys.push((p, (i, j)));
        }
        Ok(keys.into_iter().filter(|(_p, (i, j))| self.m.taken(*i, *j, &kept)).map(|(p, _)| p).collect())
    }

    /// what the plan of the other balls' copper reads that never changes (lattice_ends.serve), given once an array is
    /// prepared: `pl` the pads' layer; `by` a kept site's balls as steps off it, in the order asked; `balls` each ball
    /// of a net that ties: (its point, its net, a poured net's?, a via fits in its pad?, ...of its net?, ...on its
    /// plane where it must?, its sites in order [(point, a via of its net fits?, on its plane where it must?)]);
    /// `free0` the points of the pads' layer the bare board leaves a track
    #[allow(clippy::type_complexity)]
    fn set_balls(
        &mut self,
        pl: &str,
        by: Vec<(i32, i32)>,
        balls: Vec<((i32, i32), i64, bool, bool, bool, bool, Vec<((i32, i32), bool, bool)>)>,
        free0: Vec<(i32, i32)>,
    ) -> PyResult<()> {
        let g = self.m.g;
        let ncell = self.m.ncell;
        let off = || PyValueError::new_err("lattice_route: a ball or a site off the lattice");
        let pl = self.m.layers.iter().position(|x| x == pl).ok_or_else(|| PyValueError::new_err("lattice_route: the pads' layer is none of the array's"))?;
        let mut b = Balls {
            cell: Vec::new(),
            at: vec![-1; ncell],
            net: Vec::new(),
            plane: Vec::new(),
            inpad: Vec::new(),
            pad_valid: Vec::new(),
            pad_okp: Vec::new(),
            sites: Vec::new(),
            free0: vec![false; ncell],
            pl,
            by,
        };
        for ((i, j), net, plane, inpad, pv, po, sites) in balls {
            let f = g.at(i, j).ok_or_else(off)?;
            b.at[f] = b.cell.len() as i32;
            b.cell.push(f);
            b.net.push(net);
            b.plane.push(plane);
            b.inpad.push(inpad);
            b.pad_valid.push(pv);
            b.pad_okp.push(po);
            let mut ss = Vec::with_capacity(sites.len());
            for ((si, sj), va, okp) in sites {
                ss.push((g.at(si, sj).ok_or_else(off)?, va, okp));
            }
            b.sites.push(ss);
        }
        for (i, j) in free0 {
            if let Some(f) = g.at(i, j) {
                b.free0[f] = true;
            }
        }
        self.balls = Some(b);
        Ok(())
    }

    /// the balls of the nets that tie that the lattice, as it stands at version `ver` with the kept sites `matched`,
    /// leaves without copper (lattice_ends.serve's third answer): their points, in order
    fn unserved(
        &mut self,
        ver: i64,
        occ: &Bound<'_, PyDict>,
        vias: &Bound<'_, PyDict>,
        matched: &Bound<'_, PyDict>,
    ) -> PyResult<Vec<(i32, i32)>> {
        self.sync(ver, occ, vias)?;
        let mnet = self.kept_nets(matched)?;
        let b = self.balls.as_ref().ok_or_else(|| PyValueError::new_err("lattice_route: unserved() before set_balls()"))?;
        let nj = self.m.g.nj;
        Ok(serve_left(&self.m, b, &mnet).into_iter().map(|f| ((f as i32) / nj, (f as i32) % nj)).collect())
    }
}
