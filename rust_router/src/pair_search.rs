//! The whole-route snap's grid search for a PAIR (awx/whole_snap.py, route() -> search(..., poses=True)), ported
//! exactly, as lane_search ports a single's.
//!
//! A* over (cell, heading, vias taken, straight steps owed, straight steps taken) in a lane's window, from POSE to
//! POSE: the pair moves as the pair router does (pose_router.rs) -- 45-degree turns at most, each only with no straight
//! step owed and followed by RT owed; a via only with none owed and ST taken, followed by ST owed, one heading through
//! it; an OPPOSITE-HANDS pair's first dive its crossover (XS steps taken before it, owed after it, where the crossover
//! clears: a test the Python makes, called back and kept). Each move pays its length times (1 + W_DEV x its cell's
//! distance from the smooth line), W_BEND per 45 degrees of turn, W_KEEP per mm past its cell's staircase tolerance and
//! W_SHARE on a cell in a single's share; the end pose reached on its own heading with PR straight steps taken. MULTI:
//! from every start pose to any end pose at once, with no heuristic, and with no path the farthest along the lane it
//! got.
//!
//! EXACT: every cost is formed from the same operations in the same order as the Python, so the same doubles; the heap
//! orders entries as Python's tuples do (estimate, cost, state -- the Python's state is one int in a mixed radix,
//! ordered as the tuple (i, j, heading, vias, owed, taken) is, as this one is), so the same states are expanded in the
//! same order and the same path comes back. The heuristic is hypot of two integers, sqrt(a*a + b*b) exactly; a via's
//! distance from its planned site comes in as a table math.hypot filled.
//!
//! WHETHER THERE IS A WAY AT ALL (pair_reach) needs no costs, and of two states of one cell, heading and layer the one
//! that owes no more steps and has taken no fewer can do all the other can: one or two of them are followed where the
//! search follows some sixty. A search that finds nothing goes through all it can reach first, a minute on a long lane,
//! and one pair was asked for six times over so.

use numpy::ndarray::{ArrayView2, ArrayView3};
use numpy::{PyReadonlyArray2, PyReadonlyArray3};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use rustc_hash::FxHashMap;
use std::cmp::Reverse;
use std::collections::{BinaryHeap, VecDeque};

const DIRS: [(i32, i32); 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];

type State = (i32, i32, u8, u8, u8, u8); // (i, j, heading, vias taken, straight steps owed, straight steps taken)

/// A state as one number, the numbers in the order of the states
fn key((i, j, d, k, sa, sb): State) -> u64 {
    (i as u64) << 44 | (j as u64) << 24 | (d as u64) << 20 | (k as u64) << 16 | (sa as u64) << 8 | sb as u64
}

fn state(k: u64) -> State {
    ((k >> 44) as i32, (k >> 24 & 0xf_ffff) as i32, (k >> 20 & 15) as u8, (k >> 16 & 15) as u8, (k >> 8) as u8, k as u8)
}

fn ihypot(a: i64, b: i64) -> f64 {
    ((a * a + b * b) as f64).sqrt()
}

fn bend_of(a: u8, b: u8) -> u8 {
    let d = (a as i32 - b as i32).abs();
    d.min(8 - d) as u8
}

/// A state met: what it costs, and the number of the one it was come to from
struct Node {
    key: u64,
    cost: f64,
    from: u32,
}

/// The states met, by a number each, and a table of the numbers by the state: beside each the high half of what the state is found by, so that another's is
/// seldom looked at. (In two maps by the state a search held twice as much)
struct Met {
    nodes: Vec<Node>,
    table: Vec<u64>, // 0: none
}

const NOBODY: u32 = u32::MAX;

impl Met {
    fn new() -> Self {
        Met { nodes: vec![], table: vec![0; 1 << 12] }
    }

    /// (where in the table the state `k` stands or would, the mark its number has there)
    fn place(&self, table: &[u64], k: u64) -> (usize, u64) {
        let hash = k.wrapping_mul(0x9e37_79b9_7f4a_7c15);
        let (mask, mark) = (table.len() - 1, (hash >> 8) << 32);
        let mut at = (hash >> (64 - table.len().trailing_zeros())) as usize;
        while table[at] != 0 && (table[at] >> 32 != mark >> 32 || self.nodes[(table[at] as u32) as usize - 1].key != k) {
            at = (at + 1) & mask;
        }
        (at, mark)
    }

    fn number(&self, k: u64) -> u32 {
        self.table[self.place(&self.table, k).0] as u32 - 1
    }

    /// the state `k` come to for `cost` from the state of number `from`: whether that is less than it had
    fn come(&mut self, k: u64, cost: f64, from: u32) -> bool {
        let (at, mark) = self.place(&self.table, k);
        if self.table[at] != 0 {
            let had = &mut self.nodes[(self.table[at] as u32) as usize - 1];
            let less = cost < had.cost - 1e-12;
            if less {
                (had.cost, had.from) = (cost, from);
            }
            return less;
        }
        self.nodes.push(Node { key: k, cost, from });
        self.table[at] = mark | self.nodes.len() as u64;
        if self.nodes.len() * 4 > self.table.len() * 3 {
            let mut table = vec![0u64; self.table.len() * 2];
            for (n, its) in self.nodes.iter().enumerate() {
                let (at, mark) = self.place(&table, its.key);
                table[at] = mark | (n as u64 + 1);
            }
            self.table = table;
        }
        true
    }
}

/// The states still to go on from, the least first: (estimate, cost, state) as Python's tuples are ordered, the numbers as their bits (from 0 on those are in
/// the numbers' order)
type Open = BinaryHeap<Reverse<(u64, u64, u64)>>;

/// A lane's window and the rules a pair moves by in it: what both questions ask of it (pair_search has the names)
struct Lane<'a> {
    band: ArrayView2<'a, bool>,
    bad: ArrayView3<'a, bool>,
    vbad: ArrayView3<'a, bool>,
    arc: ArrayView2<'a, f64>,
    dv: ArrayView3<'a, f64>,
    ends: FxHashMap<(i32, i32), Vec<u8>>,
    multi: bool,
    lays: &'a [u8],
    gate: &'a [(f64, f64)],
    room0: &'a [f64],
    room1: &'a [f64],
    total: f64,
    rvia: f64,
    cap: u8,
    rt: u8,
    st: u8,
    pr: u8,
    cross: bool,
    xs: &'a [(u8, u8)],
    xo: Option<Py<PyAny>>,
    clears: FxHashMap<(i32, i32, u8), bool>, // where a crossover does, as far as asked
}

impl Lane<'_> {
    fn last(&self) -> u8 {
        (self.lays.len() - 1) as u8
    }

    /// whether the pair is there: at an end, on its last layer, straight for as long as the end asks. (One end alone is come to on its own heading only: `steps`)
    fn there(&self, (i, j, d, k, _sa, sb): State) -> bool {
        self.ends.get(&(i, j)).is_some_and(|ds| !self.multi || ds.contains(&d)) && k == self.last() && sb >= self.pr
    }

    fn crossover(&mut self, py: Python<'_>, at: (i32, i32, u8)) -> PyResult<bool> {
        if let Some(&v) = self.clears.get(&at) {
            return Ok(v);
        }
        let v = match &self.xo {
            Some(f) => f.call1(py, at)?.extract(py)?,
            None => false,
        };
        self.clears.insert(at, v);
        Ok(v)
    }

    /// The via from a state, if it may take one: (the state behind it, how far it stands from the plan's). An opposite-hands pair swaps its legs ONCE, its
    /// first dive the crossover, any later one a plain dive
    fn via(&mut self, py: Python<'_>, (i, j, d, k, sa, sb): State) -> PyResult<Option<(State, f64)>> {
        let (iu, ju, du) = (i as usize, j as usize, d as usize);
        let swaps = self.cross && k == 0;
        if k >= self.last() || sa != 0 || sb < (if swaps { self.xs[du].0 } else { self.st }) || !swaps && self.vbad[[du % 4, iu, ju]] {
            return Ok(None);
        }
        let (a, off) = (self.arc[[iu, ju]], self.dv[[k as usize, iu, ju]]);
        if !(self.room0[du] <= a && a <= self.total - self.room1[du]) || off > self.rvia || self.bad[[self.lays[k as usize + 1] as usize, iu, ju]] {
            return Ok(None);
        }
        if swaps && !self.crossover(py, (i, j, d))? {
            return Ok(None);
        }
        Ok(Some(((i, j, d, k + 1, if swaps { self.xs[du].1 } else { self.st }, 0), off)))
    }

    /// The steps from a state, each to `f`: (the state it comes to, how many times 45 degrees it turns). A turn is 45 degrees at most, and only with no
    /// straight step owed
    fn steps(&self, (i, j, d, k, sa, sb): State, mut f: impl FnMut(State, u8)) {
        let l = self.lays[k as usize] as usize;
        let (glo, ghi) = self.gate[k as usize];
        let (ni_, nj_) = self.band.dim();
        for nd in 0..8u8 {
            let bend = bend_of(d, nd);
            if bend >= 2 || (bend > 0 && sa > 0) {
                continue;
            }
            let (di, dj) = DIRS[nd as usize];
            let (ni, nj) = (i + di, j + dj);
            if !(0 <= ni && (ni as usize) < ni_ && 0 <= nj && (nj as usize) < nj_) {
                continue;
            }
            let at = [ni as usize, nj as usize];
            if !self.band[at] || self.bad[[l, at[0], at[1]]] || !(glo <= self.arc[at] && self.arc[at] <= ghi) {
                continue;
            }
            // (a pose is reached on its own heading)
            if !self.multi && self.ends.get(&(ni, nj)).is_some_and(|ds| bend_of(nd, ds[0]) > 0) {
                continue;
            }
            f(if bend == 0 { (ni, nj, nd, k, sa.saturating_sub(1), (sb + 1).min(self.cap)) } else { (ni, nj, nd, k, self.rt, 1) }, bend);
        }
    }
}

fn by_cell(ends: &[(i32, i32, u8)], multi: bool) -> FxHashMap<(i32, i32), Vec<u8>> {
    let mut out: FxHashMap<(i32, i32), Vec<u8>> = FxHashMap::default();
    for &(i, j, d) in if multi { ends } else { &ends[..1] } {
        out.entry((i, j)).or_default().push(d);
    }
    out
}

/// The search. Maps are the window's (NI x NJ): band, bad[layer], vbad[heading % 4], arc, dist, tol (or None),
/// soft[layer] (or None), and dv[k] (a via's distance from the plan's k-th via site, math.hypot's, +inf out of its
/// reach). `starts` [(i, j, heading)]; `ends` [(i, j, heading)] -- one, or (multi) every end pose. `xs` [(taken
/// before, owed after)] per heading, and `xo(i, j, heading) -> bool` the crossover's clearance, for a crossed pair.
/// Returns (the path's states or None, the states expanded, the farthest arc reached (multi), its state).
#[pyfunction]
#[pyo3(signature = (band, bad, vbad, arc, dist, tol, soft, dv, starts, ends, multi, lays, gate, room0, room1, total,
                    rvia, w_via, w_dev, w_bend, w_keep, w_share, g, step, cap, rt, st, pr, cross, xs, xo))]
#[allow(clippy::too_many_arguments)]
pub fn pair_search(
    py: Python<'_>,
    band: PyReadonlyArray2<bool>,
    bad: PyReadonlyArray3<bool>,
    vbad: PyReadonlyArray3<bool>,
    arc: PyReadonlyArray2<f64>,
    dist: PyReadonlyArray2<f64>,
    tol: Option<PyReadonlyArray2<f64>>,
    soft: Option<PyReadonlyArray3<bool>>,
    dv: PyReadonlyArray3<f64>,
    starts: Vec<(i32, i32, u8)>,
    ends: Vec<(i32, i32, u8)>,
    multi: bool,
    lays: Vec<u8>,
    gate: Vec<(f64, f64)>,
    room0: Vec<f64>,
    room1: Vec<f64>,
    total: f64,
    rvia: f64,
    w_via: f64,
    w_dev: f64,
    w_bend: f64,
    w_keep: f64,
    w_share: f64,
    g: f64,
    step: Vec<f64>,
    cap: u8,
    rt: u8,
    st: u8,
    pr: u8,
    cross: bool,
    xs: Vec<(u8, u8)>,
    xo: Option<Py<PyAny>>,
) -> PyResult<(Option<Vec<State>>, usize, f64, Option<State>)> {
    let dist = dist.as_array();
    let tol = tol.as_ref().map(|t| t.as_array());
    let soft = soft.as_ref().map(|t| t.as_array());
    let mut lane = Lane {
        band: band.as_array(), bad: bad.as_array(), vbad: vbad.as_array(), arc: arc.as_array(), dv: dv.as_array(), ends: by_cell(&ends, multi), multi,
        lays: &lays, gate: &gate, room0: &room0, room1: &room1, total, rvia, cap, rt, st, pr, cross, xs: &xs, xo, clears: FxHashMap::default(),
    };
    fits(&lane)?;
    let (ei, ej, _) = ends[0];
    let h = |i: i32, j: i32| -> f64 {
        if multi {
            0.0
        } else {
            ihypot((i - ei) as i64, (j - ej) as i64) * g
        }
    };
    let (mut met, mut pq) = (Met::new(), Open::new());
    let come = |met: &mut Met, pq: &mut Open, st: State, cost: f64, from: u32| {
        if met.come(key(st), cost, from) {
            pq.push(Reverse(((cost + h(st.0, st.1)).to_bits(), cost.to_bits(), key(st))));
        }
    };
    for &(si, sj, sd) in &starts {
        come(&mut met, &mut pq, (si, sj, sd, 0, pr, 0), 0.0, NOBODY);
    }
    let mut goal = NOBODY;
    let mut npop = 0usize;
    let mut far: (f64, Option<State>) = (f64::NEG_INFINITY, None);
    while let Some(Reverse((_, c_, stt))) = pq.pop() {
        let (c_, at, stt) = (f64::from_bits(c_), met.number(stt), state(stt));
        if met.nodes[at as usize].cost < c_ - 1e-12 {
            continue;
        }
        npop += 1;
        let (i, j, _, k, _, _) = stt;
        let along = lane.arc[[i as usize, j as usize]];
        if multi && along > far.0 {
            far = (along, Some(stt));
        }
        if lane.there(stt) {
            goal = at;
            break;
        }
        if let Some((nst, off)) = lane.via(py, stt)? {
            come(&mut met, &mut pq, nst, c_ + w_via * off, at);
        }
        let l = lays[k as usize] as usize;
        lane.steps(stt, |nst, bend| {
            let (niu, nju, stp) = (nst.0 as usize, nst.1 as usize, step[nst.2 as usize]);
            let dd = dist[[niu, nju]];
            let mut nc = c_ + stp * (1.0 + w_dev * dd) + w_bend * (bend as f64);
            if let Some(t) = &tol {
                let tt = t[[niu, nju]];
                if dd > tt {
                    nc += stp * w_keep * (dd - tt);
                }
            }
            if soft.as_ref().is_some_and(|sm| sm[[l, niu, nju]]) {
                nc += w_share * stp;
            }
            come(&mut met, &mut pq, nst, nc, at);
        });
    }
    if goal == NOBODY {
        return Ok((None, npop, far.0, far.1));
    }
    let mut path = vec![];
    while goal != NOBODY {
        path.push(state(met.nodes[goal as usize].key));
        goal = met.nodes[goal as usize].from;
    }
    path.reverse();
    Ok((Some(path), npop, far.0, far.1))
}

fn fits(lane: &Lane) -> PyResult<()> {
    let (ni, nj) = lane.band.dim();
    if ni.max(nj) >= 1 << 20 || lane.lays.len() > 16 {
        return Err(PyValueError::new_err("a window or a lane larger than a state can say"));
    }
    Ok(())
}

/// Whether pair_search would find a way, its arguments but for the prices: (that, how far along the lane a pair gets, the cell there and the layer's place in
/// `lays`). Of the cells as far the one nearest the lane's own line (`dist`) is named, for the farthest is often its end's height, all across the band
#[pyfunction]
#[pyo3(signature = (band, bad, vbad, arc, dist, dv, starts, ends, multi, lays, gate, room0, room1, total, rvia, cap, rt, st, pr, cross, xs, xo))]
#[allow(clippy::too_many_arguments)]
#[allow(clippy::type_complexity)]
pub fn pair_reach(
    py: Python<'_>,
    band: PyReadonlyArray2<bool>,
    bad: PyReadonlyArray3<bool>,
    vbad: PyReadonlyArray3<bool>,
    arc: PyReadonlyArray2<f64>,
    dist: PyReadonlyArray2<f64>,
    dv: PyReadonlyArray3<f64>,
    starts: Vec<(i32, i32, u8)>,
    ends: Vec<(i32, i32, u8)>,
    multi: bool,
    lays: Vec<u8>,
    gate: Vec<(f64, f64)>,
    room0: Vec<f64>,
    room1: Vec<f64>,
    total: f64,
    rvia: f64,
    cap: u8,
    rt: u8,
    st: u8,
    pr: u8,
    cross: bool,
    xs: Vec<(u8, u8)>,
    xo: Option<Py<PyAny>>,
) -> PyResult<(bool, f64, Option<(i32, i32, u8)>)> {
    let dist = dist.as_array();
    let mut lane = Lane {
        band: band.as_array(), bad: bad.as_array(), vbad: vbad.as_array(), arc: arc.as_array(), dv: dv.as_array(), ends: by_cell(&ends, multi), multi,
        lays: &lays, gate: &gate, room0: &room0, room1: &room1, total, rvia, cap, rt, st, pr, cross, xs: &xs, xo, clears: FxHashMap::default(),
    };
    fits(&lane)?;
    let (ni, nj) = lane.band.dim();
    // what stands of a cell, a layer and a heading: (steps owed, steps taken) of those of which none can do all that another can, plus one for one that stands. There
    // are four at the most, one since a turn, one since a via, one since the crossover, one since the start: of two since the same the later can do more
    let (deep, mut best) = (8 * lays.len(), vec![[0u16; 4]; 0]);
    best.resize(ni * nj * deep, [0u16; 4]);
    let slot = |(i, j, d, k, _, _): State| (i as usize * nj + j as usize) * deep + k as usize * 8 + d as usize;
    let label = |sa: u8, sb: u8| ((sa as u16) << 8 | sb as u16) + 1;
    let mut open: VecDeque<State> = VecDeque::new();
    let come = |best: &mut Vec<[u16; 4]>, open: &mut VecDeque<State>, s: State| {
        let its = &mut best[slot(s)];
        let as_good = |v: u16, (sa, sb): (u8, u8)| v != 0 && ((v - 1) >> 8) as u8 <= sa && (v - 1) as u8 >= sb;
        if its.iter().any(|&v| as_good(v, (s.4, s.5))) {
            return;
        }
        for v in its.iter_mut().filter(|v| **v != 0) {
            let (sa, sb) = (((*v - 1) >> 8) as u8, (*v - 1) as u8);
            if s.4 <= sa && s.5 >= sb {
                *v = 0;
            }
        }
        *its.iter_mut().find(|v| **v == 0).expect("four states of one place, none as good as another") = label(s.4, s.5);
        open.push_back(s);
    };
    for &(si, sj, sd) in &starts {
        come(&mut best, &mut open, (si, sj, sd, 0, pr, 0));
    }
    let mut far: (f64, f64, Option<(i32, i32, u8)>) = (f64::NEG_INFINITY, 0.0, None);
    while let Some(s) = open.pop_front() {
        if !best[slot(s)].contains(&label(s.4, s.5)) {
            continue; // (a better one has come since)
        }
        let at = [s.0 as usize, s.1 as usize];
        if lane.arc[at] > far.0 || lane.arc[at] == far.0 && dist[at] < far.1 {
            far = (lane.arc[at], dist[at], Some((s.0, s.1, s.3)));
        }
        if lane.there(s) {
            return Ok((true, far.0, far.2));
        }
        if let Some((n, _)) = lane.via(py, s)? {
            come(&mut best, &mut open, n);
        }
        lane.steps(s, |n, _| come(&mut best, &mut open, n));
    }
    Ok((false, far.0, far.2))
}
